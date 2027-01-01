#pragma once

#include "vg/vg_animation_clip.hpp"
#include "vg/vg_asset_types.hpp"
#include "vg/vg_skeleton.hpp"
#include "vg/vg_types.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <fstream>
#include <iomanip>
#include <locale>
#include <sstream>
#include <string>
#include <vector>

namespace vg {

struct VG_GlbExportOptions {
    std::string m_clip_name = "BiomechSimulation";
    bool m_include_materials = true;
    bool m_include_images = true;
    bool m_include_scale_channels = false;
    VG_Real m_time_scale = 1.0f;
};

namespace detail {
namespace glb_export {

struct GlbBufferView {
    VG_Size m_byte_offset = 0;
    VG_Size m_byte_length = 0;
    uint32_t m_target = 0; // 0 = omitir, 34962 = ARRAY_BUFFER, 34963 = ELEMENT_ARRAY_BUFFER
};

struct GlbAccessor {
    int32_t m_buffer_view = -1;
    uint32_t m_component_type = 5126; // 5126 = FLOAT, 5123 = UNSIGNED_SHORT, 5125 = UNSIGNED_INT
    VG_Size m_count = 0;
    const char* m_type = "SCALAR";
    bool m_has_min_max = false;
    int m_min_max_dim = 0;
    float m_min[4] = {0.0f, 0.0f, 0.0f, 0.0f};
    float m_max[4] = {0.0f, 0.0f, 0.0f, 0.0f};
};

struct GlbSampler {
    int32_t m_input = -1;
    int32_t m_output = -1;
    const char* m_interpolation = "LINEAR";
};

struct GlbChannel {
    int32_t m_sampler = -1;
    int32_t m_node = -1;
    const char* m_path = "translation";
};

struct GlbBinWriter {
    std::vector<uint8_t> m_bin;
    std::vector<GlbBufferView> m_buffer_views;
    std::vector<GlbAccessor> m_accessors;

    void align4() {
        while ((m_bin.size() & 3u) != 0u) {
            m_bin.push_back(0u);
        }
    }

    int32_t appendBytes(const void* data, VG_Size byte_len, uint32_t target = 0u) {
        align4();
        const VG_Size offset = m_bin.size();
        if (byte_len > 0 && data != nullptr) {
            const uint8_t* ptr = static_cast<const uint8_t*>(data);
            m_bin.insert(m_bin.end(), ptr, ptr + byte_len);
        }
        GlbBufferView bv{};
        bv.m_byte_offset = offset;
        bv.m_byte_length = byte_len;
        bv.m_target = target;
        m_buffer_views.push_back(bv);
        return static_cast<int32_t>(m_buffer_views.size() - 1);
    }

    int32_t addAccessor(
        int32_t bv_idx,
        uint32_t component_type,
        VG_Size count,
        const char* type_str
    ) {
        GlbAccessor acc{};
        acc.m_buffer_view = bv_idx;
        acc.m_component_type = component_type;
        acc.m_count = count;
        acc.m_type = type_str;
        m_accessors.push_back(acc);
        return static_cast<int32_t>(m_accessors.size() - 1);
    }
};

inline float safeFloat(VG_Real v, float fallback = 0.0f) {
    return std::isfinite(v) ? static_cast<float>(v) : fallback;
}

inline void writeU32LE(std::ofstream& out, uint32_t v) {
    const uint8_t b[4] = {
        static_cast<uint8_t>(v & 0xFFu),
        static_cast<uint8_t>((v >> 8) & 0xFFu),
        static_cast<uint8_t>((v >> 16) & 0xFFu),
        static_cast<uint8_t>((v >> 24) & 0xFFu)
    };
    out.write(reinterpret_cast<const char*>(b), 4);
}

inline void writeFloatVec3(std::ostringstream& os, float x, float y, float z) {
    os << "[" << x << "," << y << "," << z << "]";
}

inline void writeFloatVec4(std::ostringstream& os, float x, float y, float z, float w) {
    os << "[" << x << "," << y << "," << z << "," << w << "]";
}

} // namespace glb_export
} // namespace detail

// Exportador binario glTF 2.0 (.glb) puro C++20: malla PBR + materiales + imágenes + skin + animación esquelética.
inline bool vg_exportBiomechGlb(
    const std::string& path,
    const VG_GlbAsset& asset,
    const VG_AnimationClip& clip,
    const VG_GlbExportOptions& opts = VG_GlbExportOptions{}
) {
    using namespace detail::glb_export;

    if (path.empty() || asset.m_armature.empty() || !clip.hasBiomechFrames()) {
        return false;
    }

    const VG_Size bone_count = asset.m_armature.boneCount();
    std::vector<VG_Size> valid_frames;
    valid_frames.reserve(clip.m_frames.size());
    for (VG_Size f = 0; f < clip.m_frames.size(); ++f) {
        if (clip.m_frames[f].m_biomech.m_bones.size() == bone_count) {
            valid_frames.push_back(f);
        }
    }
    if (valid_frames.empty()) {
        return false;
    }

    const VG_SkinnedMesh& mesh = asset.m_mesh;
    const VG_Size vcount = mesh.m_positions.size();
    const bool has_mesh = (vcount > 0 && mesh.m_indices.size() >= 3);
    const bool has_skin = has_mesh && mesh.hasSkinning();

    GlbBinWriter writer;

    // 1. Atributos de geometría (compactados por primitiva/submesh)
    struct ExportPrim {
        int32_t m_pos_acc = -1;
        int32_t m_nrm_acc = -1;
        int32_t m_uv_acc = -1;
        int32_t m_col_acc = -1;
        int32_t m_tan_acc = -1;
        int32_t m_joints_acc = -1;
        int32_t m_weights_acc = -1;
        int32_t m_indices_acc = -1;
        int32_t m_material = -1;
    };
    std::vector<ExportPrim> primitives;

    // 2. Imágenes y texturas embebidas (solo si se incluyen materiales)
    struct ExportImage {
        int32_t m_bv = -1;
        std::string m_mime_type;
        std::string m_name;
    };
    std::vector<ExportImage> export_images;
    std::vector<int32_t> orig_img_to_tex(asset.m_images.size(), -1);

    if (has_mesh) {
        const bool exp_nrm = mesh.hasNormals();
        const bool exp_uv = mesh.hasUvs();
        const bool exp_col = mesh.hasColors();
        const bool exp_tan = (mesh.m_tangents.size() == vcount);
        const uint32_t max_bone_idx = has_skin ? static_cast<uint32_t>(std::min<VG_Size>(bone_count - 1u, 65535u)) : 0u;

        // Compacta los atributos solo para los vértices referenciados por cada primitiva/submesh
        // (evita duplicar toda la malla N veces al reimportar en motores/loaders por primitiva).
        auto appendPrimitiveSlice = [&](VG_Size offset, VG_Size count, int32_t mat_idx) {
            if (count < 3 || offset >= mesh.m_indices.size() || count > mesh.m_indices.size() - offset) {
                return;
            }
            const VG_Size tri_count = (count / 3u) * 3u;
            std::vector<uint8_t> used(vcount, 0u);
            for (VG_Size k = 0; k < tri_count; ++k) {
                const VG_Index raw = mesh.m_indices[offset + k];
                used[raw < vcount ? raw : 0u] = 1u;
            }

            std::vector<int32_t> remap(vcount, -1);
            std::vector<VG_Index> orig_verts;
            orig_verts.reserve(vcount);
            for (VG_Size vi = 0; vi < vcount; ++vi) {
                if (used[vi]) {
                    remap[vi] = static_cast<int32_t>(orig_verts.size());
                    orig_verts.push_back(static_cast<VG_Index>(vi));
                }
            }

            std::vector<VG_Index> local_indices(tri_count);
            for (VG_Size k = 0; k < tri_count; ++k) {
                const VG_Index raw = mesh.m_indices[offset + k];
                const VG_Index vi = (raw < vcount) ? raw : 0u;
                local_indices[k] = static_cast<VG_Index>(remap[vi]);
            }

            const VG_Size pvcount = orig_verts.size();
            if (pvcount == 0) return;

            ExportPrim ep{};

            // POSITION + min/max obligatorio en glTF 2.0
            std::vector<float> pos_buf(pvcount * 3u);
            float min_p[3] = {0.0f, 0.0f, 0.0f};
            float max_p[3] = {0.0f, 0.0f, 0.0f};
            for (VG_Size i = 0; i < pvcount; ++i) {
                const VG_Vec3& p = mesh.m_positions[orig_verts[i]];
                const float x = safeFloat(p.x, 0.0f);
                const float y = safeFloat(p.y, 0.0f);
                const float z = safeFloat(p.z, 0.0f);
                pos_buf[i * 3u + 0u] = x;
                pos_buf[i * 3u + 1u] = y;
                pos_buf[i * 3u + 2u] = z;
                if (i == 0) {
                    min_p[0] = max_p[0] = x;
                    min_p[1] = max_p[1] = y;
                    min_p[2] = max_p[2] = z;
                } else {
                    min_p[0] = std::min(min_p[0], x);
                    min_p[1] = std::min(min_p[1], y);
                    min_p[2] = std::min(min_p[2], z);
                    max_p[0] = std::max(max_p[0], x);
                    max_p[1] = std::max(max_p[1], y);
                    max_p[2] = std::max(max_p[2], z);
                }
            }
            const int32_t pos_bv = writer.appendBytes(pos_buf.data(), pos_buf.size() * sizeof(float), 34962u);
            ep.m_pos_acc = writer.addAccessor(pos_bv, 5126u, pvcount, "VEC3");
            writer.m_accessors[static_cast<VG_Size>(ep.m_pos_acc)].m_has_min_max = true;
            writer.m_accessors[static_cast<VG_Size>(ep.m_pos_acc)].m_min_max_dim = 3;
            for (int k = 0; k < 3; ++k) {
                writer.m_accessors[static_cast<VG_Size>(ep.m_pos_acc)].m_min[k] = min_p[k];
                writer.m_accessors[static_cast<VG_Size>(ep.m_pos_acc)].m_max[k] = max_p[k];
            }

            // NORMAL
            if (exp_nrm) {
                std::vector<float> nrm_buf(pvcount * 3u);
                for (VG_Size i = 0; i < pvcount; ++i) {
                    const VG_Vec3& src = mesh.m_normals[orig_verts[i]];
                    VG_Vec3 n(safeFloat(src.x, 0.0f), safeFloat(src.y, 1.0f), safeFloat(src.z, 0.0f));
                    const VG_Real l2 = glm::dot(n, n);
                    if (std::isfinite(l2) && l2 > 1e-12f) {
                        n /= std::sqrt(l2);
                    } else {
                        n = VG_Vec3(0.0f, 1.0f, 0.0f);
                    }
                    nrm_buf[i * 3u + 0u] = n.x;
                    nrm_buf[i * 3u + 1u] = n.y;
                    nrm_buf[i * 3u + 2u] = n.z;
                }
                const int32_t nrm_bv = writer.appendBytes(nrm_buf.data(), nrm_buf.size() * sizeof(float), 34962u);
                ep.m_nrm_acc = writer.addAccessor(nrm_bv, 5126u, pvcount, "VEC3");
            }

            // TEXCOORD_0
            if (exp_uv) {
                std::vector<float> uv_buf(pvcount * 2u);
                for (VG_Size i = 0; i < pvcount; ++i) {
                    const VG_Vec2& src = mesh.m_uvs[orig_verts[i]];
                    uv_buf[i * 2u + 0u] = safeFloat(src.x, 0.0f);
                    uv_buf[i * 2u + 1u] = safeFloat(src.y, 0.0f);
                }
                const int32_t uv_bv = writer.appendBytes(uv_buf.data(), uv_buf.size() * sizeof(float), 34962u);
                ep.m_uv_acc = writer.addAccessor(uv_bv, 5126u, pvcount, "VEC2");
            }

            // COLOR_0 (UNSIGNED_BYTE 5121 normalized VEC4)
            if (exp_col) {
                std::vector<uint8_t> col_buf(pvcount * 4u);
                for (VG_Size i = 0; i < pvcount; ++i) {
                    const VG_Vec4& c = mesh.m_colors[orig_verts[i]];
                    col_buf[i * 4u + 0u] = static_cast<uint8_t>(std::clamp(safeFloat(c.r, 1.0f) * 255.0f + 0.5f, 0.0f, 255.0f));
                    col_buf[i * 4u + 1u] = static_cast<uint8_t>(std::clamp(safeFloat(c.g, 1.0f) * 255.0f + 0.5f, 0.0f, 255.0f));
                    col_buf[i * 4u + 2u] = static_cast<uint8_t>(std::clamp(safeFloat(c.b, 1.0f) * 255.0f + 0.5f, 0.0f, 255.0f));
                    col_buf[i * 4u + 3u] = static_cast<uint8_t>(std::clamp(safeFloat(c.a, 1.0f) * 255.0f + 0.5f, 0.0f, 255.0f));
                }
                const int32_t col_bv = writer.appendBytes(col_buf.data(), col_buf.size(), 34962u);
                ep.m_col_acc = writer.addAccessor(col_bv, 5121u, pvcount, "VEC4");
            }

            // TANGENT
            if (exp_tan) {
                std::vector<float> tan_buf(pvcount * 4u);
                for (VG_Size i = 0; i < pvcount; ++i) {
                    const VG_Vec4& src = mesh.m_tangents[orig_verts[i]];
                    VG_Vec3 tv(safeFloat(src.x, 1.0f), safeFloat(src.y, 0.0f), safeFloat(src.z, 0.0f));
                    const VG_Real tl2 = glm::dot(tv, tv);
                    if (std::isfinite(tl2) && tl2 > 1e-12f) {
                        tv /= std::sqrt(tl2);
                    } else {
                        tv = VG_Vec3(1.0f, 0.0f, 0.0f);
                    }
                    const float tw = (safeFloat(src.w, 1.0f) < 0.0f) ? -1.0f : 1.0f;
                    tan_buf[i * 4u + 0u] = tv.x;
                    tan_buf[i * 4u + 1u] = tv.y;
                    tan_buf[i * 4u + 2u] = tv.z;
                    tan_buf[i * 4u + 3u] = tw;
                }
                const int32_t tan_bv = writer.appendBytes(tan_buf.data(), tan_buf.size() * sizeof(float), 34962u);
                ep.m_tan_acc = writer.addAccessor(tan_bv, 5126u, pvcount, "VEC4");
            }

            // JOINTS_0 (UNSIGNED_SHORT 5123) y WEIGHTS_0 (FLOAT 5126)
            if (has_skin) {
                std::vector<uint16_t> j_buf(pvcount * 4u);
                std::vector<float> w_buf(pvcount * 4u);
                for (VG_Size i = 0; i < pvcount; ++i) {
                    const VG_UVec4& ji = mesh.m_joint_indices[orig_verts[i]];
                    const VG_Vec4& wi = mesh.m_joint_weights[orig_verts[i]];
                    j_buf[i * 4u + 0u] = static_cast<uint16_t>(std::min<uint32_t>(ji.x, max_bone_idx));
                    j_buf[i * 4u + 1u] = static_cast<uint16_t>(std::min<uint32_t>(ji.y, max_bone_idx));
                    j_buf[i * 4u + 2u] = static_cast<uint16_t>(std::min<uint32_t>(ji.z, max_bone_idx));
                    j_buf[i * 4u + 3u] = static_cast<uint16_t>(std::min<uint32_t>(ji.w, max_bone_idx));

                    float w0 = std::max(0.0f, safeFloat(wi.x, 0.0f));
                    float w1 = std::max(0.0f, safeFloat(wi.y, 0.0f));
                    float w2 = std::max(0.0f, safeFloat(wi.z, 0.0f));
                    float w3 = std::max(0.0f, safeFloat(wi.w, 0.0f));
                    const float wsum = w0 + w1 + w2 + w3;
                    if (std::isfinite(wsum) && wsum > 1e-6f) {
                        const float inv = 1.0f / wsum;
                        w0 *= inv; w1 *= inv; w2 *= inv; w3 *= inv;
                    } else {
                        w0 = 1.0f; w1 = 0.0f; w2 = 0.0f; w3 = 0.0f;
                    }
                    w_buf[i * 4u + 0u] = w0;
                    w_buf[i * 4u + 1u] = w1;
                    w_buf[i * 4u + 2u] = w2;
                    w_buf[i * 4u + 3u] = w3;
                }
                const int32_t j_bv = writer.appendBytes(j_buf.data(), j_buf.size() * sizeof(uint16_t), 34962u);
                ep.m_joints_acc = writer.addAccessor(j_bv, 5123u, pvcount, "VEC4");

                const int32_t w_bv = writer.appendBytes(w_buf.data(), w_buf.size() * sizeof(float), 34962u);
                ep.m_weights_acc = writer.addAccessor(w_bv, 5126u, pvcount, "VEC4");
            }

            // Índices locales (ELEMENT_ARRAY_BUFFER = 34963)
            if (pvcount <= 65535u) {
                std::vector<uint16_t> ib(tri_count);
                for (VG_Size k = 0; k < tri_count; ++k) {
                    ib[k] = static_cast<uint16_t>(local_indices[k]);
                }
                const int32_t ibv = writer.appendBytes(ib.data(), ib.size() * sizeof(uint16_t), 34963u);
                ep.m_indices_acc = writer.addAccessor(ibv, 5123u, tri_count, "SCALAR");
            } else {
                std::vector<uint32_t> ib(tri_count);
                for (VG_Size k = 0; k < tri_count; ++k) {
                    ib[k] = static_cast<uint32_t>(local_indices[k]);
                }
                const int32_t ibv = writer.appendBytes(ib.data(), ib.size() * sizeof(uint32_t), 34963u);
                ep.m_indices_acc = writer.addAccessor(ibv, 5125u, tri_count, "SCALAR");
            }

            if (opts.m_include_materials && mat_idx >= 0 && static_cast<VG_Size>(mat_idx) < asset.m_materials.size()) {
                ep.m_material = mat_idx;
            }
            primitives.push_back(ep);
        };

        if (mesh.m_submeshes.empty()) {
            appendPrimitiveSlice(0u, mesh.m_indices.size(), -1);
        } else {
            for (const VG_SubMesh& sub : mesh.m_submeshes) {
                appendPrimitiveSlice(sub.m_index_offset, sub.m_index_count, sub.m_material_index);
            }
            if (primitives.empty()) {
                appendPrimitiveSlice(0u, mesh.m_indices.size(), -1);
            }
        }
    }

    // Imágenes embebidas (sin target en bufferView)
    if (opts.m_include_materials && opts.m_include_images && !asset.m_images.empty()) {
        for (VG_Size i = 0; i < asset.m_images.size(); ++i) {
            const VG_EmbeddedImage& img = asset.m_images[i];
            if (img.m_bytes.empty()) continue;
            ExportImage ei{};
            ei.m_bv = writer.appendBytes(img.m_bytes.data(), img.m_bytes.size(), 0u);
            ei.m_mime_type = img.m_mime_type.empty() ? "image/png" : img.m_mime_type;
            ei.m_name = img.m_name;
            orig_img_to_tex[i] = static_cast<int32_t>(export_images.size());
            export_images.push_back(std::move(ei));
        }
    }

    // 3. Inverse Bind Matrices (sin target en bufferView)
    const int32_t bone_node_base = has_mesh ? 1 : 0;
    int32_t ibm_acc = -1;
    if (has_skin) {
        std::vector<float> ibm_buf(bone_count * 16u);
        for (VG_Size b = 0; b < bone_count; ++b) {
            const VG_Mat4& ibm = asset.m_armature.m_bones[b].m_inverse_bind_matrix;
            for (int col = 0; col < 4; ++col) {
                for (int row = 0; row < 4; ++row) {
                    ibm_buf[b * 16u + static_cast<VG_Size>(col * 4 + row)] = safeFloat(ibm[col][row], (col == row) ? 1.0f : 0.0f);
                }
            }
        }
        const int32_t ibm_bv = writer.appendBytes(ibm_buf.data(), ibm_buf.size() * sizeof(float), 0u);
        ibm_acc = writer.addAccessor(ibm_bv, 5126u, bone_count, "MAT4");
    }

    // 4. Timestamps y canales de animación (sin target en bufferView)
    const VG_Size frame_count = valid_frames.size();
    const float safe_scale = (std::isfinite(opts.m_time_scale) && opts.m_time_scale > 1e-4f)
        ? static_cast<float>(opts.m_time_scale)
        : 1.0f;
    const float t0 = safeFloat(clip.m_frames[valid_frames[0]].m_time_sec, 0.0f);

    std::vector<float> times(frame_count);
    for (VG_Size k = 0; k < frame_count; ++k) {
        const float tk = (safeFloat(clip.m_frames[valid_frames[k]].m_time_sec, t0) - t0) * safe_scale;
        if (k == 0) {
            times[k] = 0.0f;
        } else {
            times[k] = (tk > times[k - 1]) ? tk : (times[k - 1] + 1e-4f);
        }
    }
    const int32_t time_bv = writer.appendBytes(times.data(), times.size() * sizeof(float), 0u);
    const int32_t time_acc = writer.addAccessor(time_bv, 5126u, frame_count, "SCALAR");
    writer.m_accessors[static_cast<VG_Size>(time_acc)].m_has_min_max = true;
    writer.m_accessors[static_cast<VG_Size>(time_acc)].m_min_max_dim = 1;
    writer.m_accessors[static_cast<VG_Size>(time_acc)].m_min[0] = times.front();
    writer.m_accessors[static_cast<VG_Size>(time_acc)].m_max[0] = times.back();

    std::vector<GlbSampler> samplers;
    std::vector<GlbChannel> channels;
    samplers.reserve(bone_count * 3u);
    channels.reserve(bone_count * 3u);

    std::vector<float> t_buf(frame_count * 3u);
    std::vector<float> r_buf(frame_count * 4u);
    std::vector<float> s_buf(frame_count * 3u);

    for (VG_Size b = 0; b < bone_count; ++b) {
        const int32_t target_node = bone_node_base + static_cast<int32_t>(b);
        bool emit_scale = opts.m_include_scale_channels;
        VG_Quat prev_q(1.0f, 0.0f, 0.0f, 0.0f);

        for (VG_Size k = 0; k < frame_count; ++k) {
            const VG_BonePoseKey& bk = clip.m_frames[valid_frames[k]].m_biomech.m_bones[b];
            t_buf[k * 3u + 0u] = safeFloat(bk.m_local_translation.x, 0.0f);
            t_buf[k * 3u + 1u] = safeFloat(bk.m_local_translation.y, 0.0f);
            t_buf[k * 3u + 2u] = safeFloat(bk.m_local_translation.z, 0.0f);

            VG_Quat q(
                safeFloat(bk.m_local_rotation.w, 1.0f),
                safeFloat(bk.m_local_rotation.x, 0.0f),
                safeFloat(bk.m_local_rotation.y, 0.0f),
                safeFloat(bk.m_local_rotation.z, 0.0f)
            );
            const VG_Real ql2 = glm::dot(q, q);
            if (std::isfinite(ql2) && ql2 > 1e-10f) {
                q /= std::sqrt(ql2);
            } else {
                q = VG_Quat(1.0f, 0.0f, 0.0f, 0.0f);
            }
            // Continuidad de hemisferio para evitar saltos/flips en interpolación slerp/nlerp
            if (k > 0 && glm::dot(q, prev_q) < 0.0f) {
                q = -q;
            }
            prev_q = q;
            r_buf[k * 4u + 0u] = q.x;
            r_buf[k * 4u + 1u] = q.y;
            r_buf[k * 4u + 2u] = q.z;
            r_buf[k * 4u + 3u] = q.w;

            const float sx = safeFloat(bk.m_local_scale.x, 1.0f);
            const float sy = safeFloat(bk.m_local_scale.y, 1.0f);
            const float sz = safeFloat(bk.m_local_scale.z, 1.0f);
            s_buf[k * 3u + 0u] = sx;
            s_buf[k * 3u + 1u] = sy;
            s_buf[k * 3u + 2u] = sz;
            if (std::abs(sx - 1.0f) > 1e-4f || std::abs(sy - 1.0f) > 1e-4f || std::abs(sz - 1.0f) > 1e-4f) {
                emit_scale = true;
            }
        }

        // Canal translation
        const int32_t t_bv = writer.appendBytes(t_buf.data(), t_buf.size() * sizeof(float), 0u);
        const int32_t t_acc = writer.addAccessor(t_bv, 5126u, frame_count, "VEC3");
        samplers.push_back({time_acc, t_acc, "LINEAR"});
        channels.push_back({static_cast<int32_t>(samplers.size() - 1), target_node, "translation"});

        // Canal rotation
        const int32_t r_bv = writer.appendBytes(r_buf.data(), r_buf.size() * sizeof(float), 0u);
        const int32_t r_acc = writer.addAccessor(r_bv, 5126u, frame_count, "VEC4");
        samplers.push_back({time_acc, r_acc, "LINEAR"});
        channels.push_back({static_cast<int32_t>(samplers.size() - 1), target_node, "rotation"});

        // Canal scale (opcional / solo si hay escala no unitaria)
        if (emit_scale) {
            const int32_t s_bv = writer.appendBytes(s_buf.data(), s_buf.size() * sizeof(float), 0u);
            const int32_t s_acc = writer.addAccessor(s_bv, 5126u, frame_count, "VEC3");
            samplers.push_back({time_acc, s_acc, "LINEAR"});
            channels.push_back({static_cast<int32_t>(samplers.size() - 1), target_node, "scale"});
        }
    }

    writer.align4();

    // 5. Construir jerarquía de nodos para el Armature
    std::vector<std::vector<int32_t>> bone_children(bone_count);
    std::vector<int32_t> root_nodes;
    if (has_mesh) {
        root_nodes.push_back(0);
    }
    int32_t first_root_bone_node = bone_node_base;
    bool found_root_bone = false;

    for (VG_Size b = 0; b < bone_count; ++b) {
        const VG_SignedIndex p = asset.m_armature.m_bones[b].m_parent_bone;
        const int32_t node_idx = bone_node_base + static_cast<int32_t>(b);
        if (p >= 0 && static_cast<VG_Size>(p) < bone_count && static_cast<VG_Size>(p) != b) {
            bone_children[static_cast<VG_Size>(p)].push_back(node_idx);
        } else {
            root_nodes.push_back(node_idx);
            if (!found_root_bone) {
                first_root_bone_node = node_idx;
                found_root_bone = true;
            }
        }
    }

    // 6. Generar JSON glTF 2.0
    std::ostringstream os;
    os.imbue(std::locale::classic());
    os << std::setprecision(7);

    const std::string arm_name = asset.m_armature.m_name.empty() ? "Armature" : asset.m_armature.m_name;
    const std::string clip_name = opts.m_clip_name.empty() ? "BiomechSimulation" : opts.m_clip_name;

    os << "{";
    os << "\"asset\":{\"version\":\"2.0\",\"generator\":\"motorvg\"}";
    os << ",\"scene\":0";

    // scenes
    os << ",\"scenes\":[{\"nodes\":[";
    for (VG_Size i = 0; i < root_nodes.size(); ++i) {
        if (i > 0) os << ",";
        os << root_nodes[i];
    }
    os << "]}]";

    // nodes
    os << ",\"nodes\":[";
    bool first_node = true;
    if (has_mesh) {
        os << "{\"name\":\"" << detail::skel_io::escapeJson(arm_name + "_Mesh") << "\",\"mesh\":0";
        if (has_skin) {
            os << ",\"skin\":0";
        }
        os << "}";
        first_node = false;
    }
    for (VG_Size b = 0; b < bone_count; ++b) {
        if (!first_node) os << ",";
        first_node = false;
        const VG_Bone& bone = asset.m_armature.m_bones[b];
        VG_Vec3 rest_t(0.0f);
        VG_Quat rest_r(1.0f, 0.0f, 0.0f, 0.0f);
        VG_Vec3 rest_s(1.0f);
        vg_decomposeTrs(bone.m_rest_local_matrix, rest_t, rest_r, rest_s);

        os << "{\"name\":\"" << detail::skel_io::escapeJson(bone.m_name) << "\"";
        os << ",\"translation\":";
        writeFloatVec3(os, safeFloat(rest_t.x), safeFloat(rest_t.y), safeFloat(rest_t.z));
        os << ",\"rotation\":";
        writeFloatVec4(os, safeFloat(rest_r.x), safeFloat(rest_r.y), safeFloat(rest_r.z), safeFloat(rest_r.w, 1.0f));
        os << ",\"scale\":";
        writeFloatVec3(os, safeFloat(rest_s.x, 1.0f), safeFloat(rest_s.y, 1.0f), safeFloat(rest_s.z, 1.0f));
        if (!bone_children[b].empty()) {
            os << ",\"children\":[";
            for (VG_Size c = 0; c < bone_children[b].size(); ++c) {
                if (c > 0) os << ",";
                os << bone_children[b][c];
            }
            os << "]";
        }
        os << "}";
    }
    os << "]";

    // skins
    if (has_skin) {
        os << ",\"skins\":[{\"name\":\"" << detail::skel_io::escapeJson(arm_name) << "\"";
        os << ",\"skeleton\":" << first_root_bone_node;
        os << ",\"inverseBindMatrices\":" << ibm_acc;
        os << ",\"joints\":[";
        for (VG_Size b = 0; b < bone_count; ++b) {
            if (b > 0) os << ",";
            os << (bone_node_base + static_cast<int32_t>(b));
        }
        os << "]}]";
    }

    // meshes
    if (has_mesh) {
        os << ",\"meshes\":[{\"name\":\"" << detail::skel_io::escapeJson(arm_name + "_Mesh") << "\",\"primitives\":[";
        for (VG_Size p = 0; p < primitives.size(); ++p) {
            if (p > 0) os << ",";
            const ExportPrim& ep = primitives[p];
            os << "{\"attributes\":{\"POSITION\":" << ep.m_pos_acc;
            if (ep.m_nrm_acc >= 0) os << ",\"NORMAL\":" << ep.m_nrm_acc;
            if (ep.m_uv_acc >= 0) os << ",\"TEXCOORD_0\":" << ep.m_uv_acc;
            if (ep.m_col_acc >= 0) os << ",\"COLOR_0\":" << ep.m_col_acc;
            if (ep.m_tan_acc >= 0) os << ",\"TANGENT\":" << ep.m_tan_acc;
            if (ep.m_joints_acc >= 0) os << ",\"JOINTS_0\":" << ep.m_joints_acc;
            if (ep.m_weights_acc >= 0) os << ",\"WEIGHTS_0\":" << ep.m_weights_acc;
            os << "},\"indices\":" << ep.m_indices_acc << ",\"mode\":4";
            if (ep.m_material >= 0) {
                os << ",\"material\":" << ep.m_material;
            }
            os << "}";
        }
        os << "]}]";
    }

    // samplers, images, textures
    if (!export_images.empty()) {
        os << ",\"samplers\":[{\"magFilter\":9729,\"minFilter\":9987,\"wrapS\":10497,\"wrapT\":10497}]";
        os << ",\"images\":[";
        for (VG_Size i = 0; i < export_images.size(); ++i) {
            if (i > 0) os << ",";
            os << "{\"bufferView\":" << export_images[i].m_bv
               << ",\"mimeType\":\"" << detail::skel_io::escapeJson(export_images[i].m_mime_type) << "\"";
            if (!export_images[i].m_name.empty()) {
                os << ",\"name\":\"" << detail::skel_io::escapeJson(export_images[i].m_name) << "\"";
            }
            os << "}";
        }
        os << "]";
        os << ",\"textures\":[";
        for (VG_Size i = 0; i < export_images.size(); ++i) {
            if (i > 0) os << ",";
            os << "{\"sampler\":0,\"source\":" << i << "}";
        }
        os << "]";
    }

    // materials
    if (opts.m_include_materials && !asset.m_materials.empty()) {
        auto resolveTex = [&](VG_SignedIndex img_idx) -> int32_t {
            if (img_idx < 0 || static_cast<VG_Size>(img_idx) >= orig_img_to_tex.size()) return -1;
            return orig_img_to_tex[static_cast<VG_Size>(img_idx)];
        };
        os << ",\"materials\":[";
        for (VG_Size i = 0; i < asset.m_materials.size(); ++i) {
            if (i > 0) os << ",";
            const VG_PbrMaterial& m = asset.m_materials[i];
            os << "{\"name\":\"" << detail::skel_io::escapeJson(m.m_name) << "\"";
            os << ",\"pbrMetallicRoughness\":{\"baseColorFactor\":";
            writeFloatVec4(
                os,
                safeFloat(m.m_base_color_factor.x, 1.0f),
                safeFloat(m.m_base_color_factor.y, 1.0f),
                safeFloat(m.m_base_color_factor.z, 1.0f),
                safeFloat(m.m_base_color_factor.w, 1.0f)
            );
            os << ",\"metallicFactor\":" << safeFloat(m.m_metallic_factor, 0.0f);
            os << ",\"roughnessFactor\":" << safeFloat(m.m_roughness_factor, 0.5f);
            const int32_t bc_tex = resolveTex(m.m_base_color_image);
            if (bc_tex >= 0) os << ",\"baseColorTexture\":{\"index\":" << bc_tex << "}";
            const int32_t mr_tex = resolveTex(m.m_metallic_roughness_image);
            if (mr_tex >= 0) os << ",\"metallicRoughnessTexture\":{\"index\":" << mr_tex << "}";
            os << "}";
            const int32_t n_tex = resolveTex(m.m_normal_image);
            if (n_tex >= 0) os << ",\"normalTexture\":{\"index\":" << n_tex << "}";
            const int32_t occ_tex = resolveTex(m.m_occlusion_image);
            if (occ_tex >= 0) os << ",\"occlusionTexture\":{\"index\":" << occ_tex << "}";
            const int32_t em_tex = resolveTex(m.m_emissive_image);
            if (em_tex >= 0) os << ",\"emissiveTexture\":{\"index\":" << em_tex << "}";
            if (m.m_emissive_factor.x != 0.0f || m.m_emissive_factor.y != 0.0f || m.m_emissive_factor.z != 0.0f) {
                os << ",\"emissiveFactor\":";
                writeFloatVec3(os, safeFloat(m.m_emissive_factor.x), safeFloat(m.m_emissive_factor.y), safeFloat(m.m_emissive_factor.z));
            }
            if (m.m_double_sided) {
                os << ",\"doubleSided\":true";
            }
            os << "}";
        }
        os << "]";
    }

    // animations
    os << ",\"animations\":[{\"name\":\"" << detail::skel_io::escapeJson(clip_name) << "\"";
    os << ",\"samplers\":[";
    for (VG_Size i = 0; i < samplers.size(); ++i) {
        if (i > 0) os << ",";
        os << "{\"input\":" << samplers[i].m_input
           << ",\"output\":" << samplers[i].m_output
           << ",\"interpolation\":\"" << samplers[i].m_interpolation << "\"}";
    }
    os << "],\"channels\":[";
    for (VG_Size i = 0; i < channels.size(); ++i) {
        if (i > 0) os << ",";
        os << "{\"sampler\":" << channels[i].m_sampler
           << ",\"target\":{\"node\":" << channels[i].m_node
           << ",\"path\":\"" << channels[i].m_path << "\"}}";
    }
    os << "]}]";

    // buffers
    os << ",\"buffers\":[{\"byteLength\":" << writer.m_bin.size() << "}]";

    // bufferViews
    os << ",\"bufferViews\":[";
    for (VG_Size i = 0; i < writer.m_buffer_views.size(); ++i) {
        if (i > 0) os << ",";
        const GlbBufferView& bv = writer.m_buffer_views[i];
        os << "{\"buffer\":0,\"byteOffset\":" << bv.m_byte_offset << ",\"byteLength\":" << bv.m_byte_length;
        if (bv.m_target != 0u) {
            os << ",\"target\":" << bv.m_target;
        }
        os << "}";
    }
    os << "]";

    // accessors
    os << ",\"accessors\":[";
    for (VG_Size i = 0; i < writer.m_accessors.size(); ++i) {
        if (i > 0) os << ",";
        const GlbAccessor& acc = writer.m_accessors[i];
        os << "{\"bufferView\":" << acc.m_buffer_view
           << ",\"componentType\":" << acc.m_component_type
           << (acc.m_component_type == 5121u ? ",\"normalized\":true" : "")
           << ",\"count\":" << acc.m_count
           << ",\"type\":\"" << acc.m_type << "\"";
        if (acc.m_has_min_max) {
            os << ",\"min\":[";
            for (int k = 0; k < acc.m_min_max_dim; ++k) {
                if (k > 0) os << ",";
                os << acc.m_min[k];
            }
            os << "],\"max\":[";
            for (int k = 0; k < acc.m_min_max_dim; ++k) {
                if (k > 0) os << ",";
                os << acc.m_max[k];
            }
            os << "]";
        }
        os << "}";
    }
    os << "]";

    os << "}";

    std::string json_str = os.str();
    while ((json_str.size() & 3u) != 0u) {
        json_str.push_back(' ');
    }

    const uint32_t json_len = static_cast<uint32_t>(json_str.size());
    const uint32_t bin_len = static_cast<uint32_t>(writer.m_bin.size());
    const uint32_t total_len = 12u + 8u + json_len + 8u + bin_len;

    std::ofstream out(path, std::ios::binary);
    if (!out.is_open()) {
        return false;
    }

    // GLB header
    writeU32LE(out, 0x46546C67u); // "glTF"
    writeU32LE(out, 2u);          // version 2
    writeU32LE(out, total_len);

    // JSON chunk
    writeU32LE(out, json_len);
    writeU32LE(out, 0x4E4F534Au); // "JSON"
    out.write(json_str.data(), static_cast<std::streamsize>(json_len));

    // BIN chunk
    writeU32LE(out, bin_len);
    writeU32LE(out, 0x004E4942u); // "BIN\0"
    if (bin_len > 0) {
        out.write(reinterpret_cast<const char*>(writer.m_bin.data()), static_cast<std::streamsize>(bin_len));
    }

    return out.good();
}

// Guarda un VG_GlbAsset completo (malla estática o con Armature/Skin, materiales PBR, texturas
// embebidas y animaciones esqueléticas opcionales) en un único binario glTF 2.0 (.glb).
inline bool vg_saveGlbAsset(
    const std::string& path,
    const VG_GlbAsset& asset,
    bool include_animations = true
) {
    using namespace detail::glb_export;

    const VG_SkinnedMesh& mesh = asset.m_mesh;
    const VG_Size vcount = mesh.m_positions.size();
    const bool has_mesh = (vcount > 0 && mesh.m_indices.size() >= 3);
    if (path.empty() || !has_mesh) {
        return false;
    }

    const VG_Size bone_count = asset.m_armature.boneCount();
    const bool has_armature = (bone_count > 0);
    const bool has_skin = has_armature && mesh.hasSkinning();

    GlbBinWriter writer;

    struct ExportPrim {
        int32_t m_pos_acc = -1;
        int32_t m_nrm_acc = -1;
        int32_t m_uv_acc = -1;
        int32_t m_col_acc = -1;
        int32_t m_tan_acc = -1;
        int32_t m_joints_acc = -1;
        int32_t m_weights_acc = -1;
        int32_t m_indices_acc = -1;
        int32_t m_material = -1;
    };
    std::vector<ExportPrim> primitives;

    struct ExportImage {
        int32_t m_bv = -1;
        std::string m_mime_type;
        std::string m_name;
    };
    std::vector<ExportImage> export_images;
    std::vector<int32_t> orig_img_to_tex(asset.m_images.size(), -1);

    const bool exp_nrm = mesh.hasNormals();
    const bool exp_uv = mesh.hasUvs();
    const bool exp_col = mesh.hasColors();
    const bool exp_tan = (mesh.m_tangents.size() == vcount);
    const uint32_t max_bone_idx = has_skin ? static_cast<uint32_t>(std::min<VG_Size>(bone_count - 1u, 65535u)) : 0u;

    auto appendPrimitiveSlice = [&](VG_Size offset, VG_Size count, int32_t mat_idx) {
        if (count < 3 || offset >= mesh.m_indices.size() || count > mesh.m_indices.size() - offset) {
            return;
        }
        const VG_Size tri_count = (count / 3u) * 3u;
        std::vector<uint8_t> used(vcount, 0u);
        for (VG_Size k = 0; k < tri_count; ++k) {
            const VG_Index raw = mesh.m_indices[offset + k];
            used[raw < vcount ? raw : 0u] = 1u;
        }

        std::vector<int32_t> remap(vcount, -1);
        std::vector<VG_Index> orig_verts;
        orig_verts.reserve(vcount);
        for (VG_Size vi = 0; vi < vcount; ++vi) {
            if (used[vi]) {
                remap[vi] = static_cast<int32_t>(orig_verts.size());
                orig_verts.push_back(static_cast<VG_Index>(vi));
            }
        }

        std::vector<VG_Index> local_indices(tri_count);
        for (VG_Size k = 0; k < tri_count; ++k) {
            const VG_Index raw = mesh.m_indices[offset + k];
            const VG_Index vi = (raw < vcount) ? raw : 0u;
            local_indices[k] = static_cast<VG_Index>(remap[vi]);
        }

        const VG_Size pvcount = orig_verts.size();
        if (pvcount == 0) return;

        ExportPrim ep{};

        std::vector<float> pos_buf(pvcount * 3u);
        float min_p[3] = {0.0f, 0.0f, 0.0f};
        float max_p[3] = {0.0f, 0.0f, 0.0f};
        for (VG_Size i = 0; i < pvcount; ++i) {
            const VG_Vec3& p = mesh.m_positions[orig_verts[i]];
            const float x = safeFloat(p.x, 0.0f);
            const float y = safeFloat(p.y, 0.0f);
            const float z = safeFloat(p.z, 0.0f);
            pos_buf[i * 3u + 0u] = x;
            pos_buf[i * 3u + 1u] = y;
            pos_buf[i * 3u + 2u] = z;
            if (i == 0) {
                min_p[0] = max_p[0] = x;
                min_p[1] = max_p[1] = y;
                min_p[2] = max_p[2] = z;
            } else {
                min_p[0] = std::min(min_p[0], x);
                min_p[1] = std::min(min_p[1], y);
                min_p[2] = std::min(min_p[2], z);
                max_p[0] = std::max(max_p[0], x);
                max_p[1] = std::max(max_p[1], y);
                max_p[2] = std::max(max_p[2], z);
            }
        }
        const int32_t pos_bv = writer.appendBytes(pos_buf.data(), pos_buf.size() * sizeof(float), 34962u);
        ep.m_pos_acc = writer.addAccessor(pos_bv, 5126u, pvcount, "VEC3");
        writer.m_accessors[static_cast<VG_Size>(ep.m_pos_acc)].m_has_min_max = true;
        writer.m_accessors[static_cast<VG_Size>(ep.m_pos_acc)].m_min_max_dim = 3;
        for (int k = 0; k < 3; ++k) {
            writer.m_accessors[static_cast<VG_Size>(ep.m_pos_acc)].m_min[k] = min_p[k];
            writer.m_accessors[static_cast<VG_Size>(ep.m_pos_acc)].m_max[k] = max_p[k];
        }

        if (exp_nrm) {
            std::vector<float> nrm_buf(pvcount * 3u);
            for (VG_Size i = 0; i < pvcount; ++i) {
                const VG_Vec3& src = mesh.m_normals[orig_verts[i]];
                VG_Vec3 n(safeFloat(src.x, 0.0f), safeFloat(src.y, 1.0f), safeFloat(src.z, 0.0f));
                const VG_Real l2 = glm::dot(n, n);
                n = (std::isfinite(l2) && l2 > 1e-12f) ? (n / std::sqrt(l2)) : VG_Vec3(0.0f, 1.0f, 0.0f);
                nrm_buf[i * 3u + 0u] = n.x;
                nrm_buf[i * 3u + 1u] = n.y;
                nrm_buf[i * 3u + 2u] = n.z;
            }
            const int32_t nrm_bv = writer.appendBytes(nrm_buf.data(), nrm_buf.size() * sizeof(float), 34962u);
            ep.m_nrm_acc = writer.addAccessor(nrm_bv, 5126u, pvcount, "VEC3");
        }

        if (exp_uv) {
            std::vector<float> uv_buf(pvcount * 2u);
            for (VG_Size i = 0; i < pvcount; ++i) {
                const VG_Vec2& src = mesh.m_uvs[orig_verts[i]];
                uv_buf[i * 2u + 0u] = safeFloat(src.x, 0.0f);
                uv_buf[i * 2u + 1u] = safeFloat(src.y, 0.0f);
            }
            const int32_t uv_bv = writer.appendBytes(uv_buf.data(), uv_buf.size() * sizeof(float), 34962u);
            ep.m_uv_acc = writer.addAccessor(uv_bv, 5126u, pvcount, "VEC2");
        }

        if (exp_col) {
            std::vector<uint8_t> col_buf(pvcount * 4u);
            for (VG_Size i = 0; i < pvcount; ++i) {
                const VG_Vec4& c = mesh.m_colors[orig_verts[i]];
                col_buf[i * 4u + 0u] = static_cast<uint8_t>(std::clamp(safeFloat(c.r, 1.0f) * 255.0f + 0.5f, 0.0f, 255.0f));
                col_buf[i * 4u + 1u] = static_cast<uint8_t>(std::clamp(safeFloat(c.g, 1.0f) * 255.0f + 0.5f, 0.0f, 255.0f));
                col_buf[i * 4u + 2u] = static_cast<uint8_t>(std::clamp(safeFloat(c.b, 1.0f) * 255.0f + 0.5f, 0.0f, 255.0f));
                col_buf[i * 4u + 3u] = static_cast<uint8_t>(std::clamp(safeFloat(c.a, 1.0f) * 255.0f + 0.5f, 0.0f, 255.0f));
            }
            const int32_t col_bv = writer.appendBytes(col_buf.data(), col_buf.size(), 34962u);
            ep.m_col_acc = writer.addAccessor(col_bv, 5121u, pvcount, "VEC4");
        }

        if (exp_tan) {
            std::vector<float> tan_buf(pvcount * 4u);
            for (VG_Size i = 0; i < pvcount; ++i) {
                const VG_Vec4& src = mesh.m_tangents[orig_verts[i]];
                VG_Vec3 tv(safeFloat(src.x, 1.0f), safeFloat(src.y, 0.0f), safeFloat(src.z, 0.0f));
                const VG_Real tl2 = glm::dot(tv, tv);
                tv = (std::isfinite(tl2) && tl2 > 1e-12f) ? (tv / std::sqrt(tl2)) : VG_Vec3(1.0f, 0.0f, 0.0f);
                const float tw = (safeFloat(src.w, 1.0f) < 0.0f) ? -1.0f : 1.0f;
                tan_buf[i * 4u + 0u] = tv.x;
                tan_buf[i * 4u + 1u] = tv.y;
                tan_buf[i * 4u + 2u] = tv.z;
                tan_buf[i * 4u + 3u] = tw;
            }
            const int32_t tan_bv = writer.appendBytes(tan_buf.data(), tan_buf.size() * sizeof(float), 34962u);
            ep.m_tan_acc = writer.addAccessor(tan_bv, 5126u, pvcount, "VEC4");
        }

        if (has_skin) {
            std::vector<uint16_t> j_buf(pvcount * 4u);
            std::vector<float> w_buf(pvcount * 4u);
            for (VG_Size i = 0; i < pvcount; ++i) {
                const VG_UVec4& ji = mesh.m_joint_indices[orig_verts[i]];
                const VG_Vec4& wi = mesh.m_joint_weights[orig_verts[i]];
                j_buf[i * 4u + 0u] = static_cast<uint16_t>(std::min<uint32_t>(ji.x, max_bone_idx));
                j_buf[i * 4u + 1u] = static_cast<uint16_t>(std::min<uint32_t>(ji.y, max_bone_idx));
                j_buf[i * 4u + 2u] = static_cast<uint16_t>(std::min<uint32_t>(ji.z, max_bone_idx));
                j_buf[i * 4u + 3u] = static_cast<uint16_t>(std::min<uint32_t>(ji.w, max_bone_idx));

                float w0 = std::max(0.0f, safeFloat(wi.x, 0.0f));
                float w1 = std::max(0.0f, safeFloat(wi.y, 0.0f));
                float w2 = std::max(0.0f, safeFloat(wi.z, 0.0f));
                float w3 = std::max(0.0f, safeFloat(wi.w, 0.0f));
                const float wsum = w0 + w1 + w2 + w3;
                if (std::isfinite(wsum) && wsum > 1e-6f) {
                    const float inv = 1.0f / wsum;
                    w0 *= inv; w1 *= inv; w2 *= inv; w3 *= inv;
                } else {
                    w0 = 1.0f; w1 = 0.0f; w2 = 0.0f; w3 = 0.0f;
                }
                w_buf[i * 4u + 0u] = w0;
                w_buf[i * 4u + 1u] = w1;
                w_buf[i * 4u + 2u] = w2;
                w_buf[i * 4u + 3u] = w3;
            }
            const int32_t j_bv = writer.appendBytes(j_buf.data(), j_buf.size() * sizeof(uint16_t), 34962u);
            ep.m_joints_acc = writer.addAccessor(j_bv, 5123u, pvcount, "VEC4");
            const int32_t w_bv = writer.appendBytes(w_buf.data(), w_buf.size() * sizeof(float), 34962u);
            ep.m_weights_acc = writer.addAccessor(w_bv, 5126u, pvcount, "VEC4");
        }

        if (pvcount <= 65535u) {
            std::vector<uint16_t> ib(tri_count);
            for (VG_Size k = 0; k < tri_count; ++k) ib[k] = static_cast<uint16_t>(local_indices[k]);
            const int32_t ibv = writer.appendBytes(ib.data(), ib.size() * sizeof(uint16_t), 34963u);
            ep.m_indices_acc = writer.addAccessor(ibv, 5123u, tri_count, "SCALAR");
        } else {
            std::vector<uint32_t> ib(tri_count);
            for (VG_Size k = 0; k < tri_count; ++k) ib[k] = static_cast<uint32_t>(local_indices[k]);
            const int32_t ibv = writer.appendBytes(ib.data(), ib.size() * sizeof(uint32_t), 34963u);
            ep.m_indices_acc = writer.addAccessor(ibv, 5125u, tri_count, "SCALAR");
        }

        if (mat_idx >= 0 && static_cast<VG_Size>(mat_idx) < asset.m_materials.size()) {
            ep.m_material = mat_idx;
        }
        primitives.push_back(ep);
    };

    if (mesh.m_submeshes.empty()) {
        appendPrimitiveSlice(0u, mesh.m_indices.size(), -1);
    } else {
        for (const VG_SubMesh& sub : mesh.m_submeshes) {
            appendPrimitiveSlice(sub.m_index_offset, sub.m_index_count, sub.m_material_index);
        }
        if (primitives.empty()) {
            appendPrimitiveSlice(0u, mesh.m_indices.size(), -1);
        }
    }
    if (primitives.empty()) {
        return false;
    }

    // Imágenes embebidas
    for (VG_Size i = 0; i < asset.m_images.size(); ++i) {
        const VG_EmbeddedImage& img = asset.m_images[i];
        if (img.m_bytes.empty()) continue;
        ExportImage ei{};
        ei.m_bv = writer.appendBytes(img.m_bytes.data(), img.m_bytes.size(), 0u);
        ei.m_mime_type = img.m_mime_type.empty() ? "image/png" : img.m_mime_type;
        ei.m_name = img.m_name;
        orig_img_to_tex[i] = static_cast<int32_t>(export_images.size());
        export_images.push_back(std::move(ei));
    }

    // Inverse Bind Matrices (si tiene skinning)
    const int32_t bone_node_base = 1;
    int32_t ibm_acc = -1;
    if (has_skin) {
        std::vector<float> ibm_buf(bone_count * 16u);
        for (VG_Size b = 0; b < bone_count; ++b) {
            const VG_Mat4& ibm = asset.m_armature.m_bones[b].m_inverse_bind_matrix;
            for (int col = 0; col < 4; ++col) {
                for (int row = 0; row < 4; ++row) {
                    ibm_buf[b * 16u + static_cast<VG_Size>(col * 4 + row)] = safeFloat(ibm[col][row], (col == row) ? 1.0f : 0.0f);
                }
            }
        }
        const int32_t ibm_bv = writer.appendBytes(ibm_buf.data(), ibm_buf.size() * sizeof(float), 0u);
        ibm_acc = writer.addAccessor(ibm_bv, 5126u, bone_count, "MAT4");
    }

    // Animaciones esqueléticas existentes en el asset (opcional)
    struct SavedAnim {
        std::string m_name;
        std::vector<GlbSampler> m_samplers;
        std::vector<GlbChannel> m_channels;
    };
    std::vector<SavedAnim> saved_anims;
    if (include_animations && has_armature && !asset.m_animations.empty()) {
        for (const VG_GlbAnimation& src_anim : asset.m_animations) {
            SavedAnim sa{};
            sa.m_name = src_anim.m_name.empty() ? "Animation" : src_anim.m_name;
            for (const VG_GlbAnimChannel& ch : src_anim.m_channels) {
                if (ch.m_bone_index < 0 || static_cast<VG_Size>(ch.m_bone_index) >= bone_count) continue;
                const VG_Size kcount = ch.m_times_sec.size();
                if (kcount == 0) continue;
                const bool is_rot = (ch.m_path == VG_GlbAnimPath::Rotation);
                if (is_rot && ch.m_quat_values.size() < kcount) continue;
                if (!is_rot && ch.m_vec3_values.size() < kcount) continue;

                std::vector<float> tbuf(kcount);
                for (VG_Size k = 0; k < kcount; ++k) {
                    const float tk = safeFloat(ch.m_times_sec[k], 0.0f);
                    tbuf[k] = (k == 0) ? std::max(0.0f, tk) : std::max(tk, tbuf[k - 1]);
                }
                const int32_t tbv = writer.appendBytes(tbuf.data(), tbuf.size() * sizeof(float), 0u);
                const int32_t tacc = writer.addAccessor(tbv, 5126u, kcount, "SCALAR");
                writer.m_accessors[static_cast<VG_Size>(tacc)].m_has_min_max = true;
                writer.m_accessors[static_cast<VG_Size>(tacc)].m_min_max_dim = 1;
                writer.m_accessors[static_cast<VG_Size>(tacc)].m_min[0] = tbuf.front();
                writer.m_accessors[static_cast<VG_Size>(tacc)].m_max[0] = tbuf.back();

                int32_t oacc = -1;
                const char* path_str = "translation";
                if (is_rot) {
                    path_str = "rotation";
                    std::vector<float> qbuf(kcount * 4u);
                    for (VG_Size k = 0; k < kcount; ++k) {
                        VG_Quat q = ch.m_quat_values[k];
                        const VG_Real ql2 = glm::dot(q, q);
                        q = (std::isfinite(ql2) && ql2 > 1e-10f) ? (q / std::sqrt(ql2)) : VG_Quat(1.0f, 0.0f, 0.0f, 0.0f);
                        qbuf[k * 4u + 0u] = safeFloat(q.x, 0.0f);
                        qbuf[k * 4u + 1u] = safeFloat(q.y, 0.0f);
                        qbuf[k * 4u + 2u] = safeFloat(q.z, 0.0f);
                        qbuf[k * 4u + 3u] = safeFloat(q.w, 1.0f);
                    }
                    const int32_t obv = writer.appendBytes(qbuf.data(), qbuf.size() * sizeof(float), 0u);
                    oacc = writer.addAccessor(obv, 5126u, kcount, "VEC4");
                } else {
                    path_str = (ch.m_path == VG_GlbAnimPath::Scale) ? "scale" : "translation";
                    const float fb = (ch.m_path == VG_GlbAnimPath::Scale) ? 1.0f : 0.0f;
                    std::vector<float> vbuf(kcount * 3u);
                    for (VG_Size k = 0; k < kcount; ++k) {
                        const VG_Vec3& v = ch.m_vec3_values[k];
                        vbuf[k * 3u + 0u] = safeFloat(v.x, fb);
                        vbuf[k * 3u + 1u] = safeFloat(v.y, fb);
                        vbuf[k * 3u + 2u] = safeFloat(v.z, fb);
                    }
                    const int32_t obv = writer.appendBytes(vbuf.data(), vbuf.size() * sizeof(float), 0u);
                    oacc = writer.addAccessor(obv, 5126u, kcount, "VEC3");
                }

                sa.m_samplers.push_back({tacc, oacc, "LINEAR"});
                sa.m_channels.push_back({
                    static_cast<int32_t>(sa.m_samplers.size() - 1),
                    bone_node_base + static_cast<int32_t>(ch.m_bone_index),
                    path_str
                });
            }
            if (!sa.m_channels.empty()) {
                saved_anims.push_back(std::move(sa));
            }
        }
    }

    writer.align4();

    // Jerarquía de nodos
    std::vector<std::vector<int32_t>> bone_children(bone_count);
    std::vector<int32_t> root_nodes;
    root_nodes.push_back(0); // Nodo 0 = Mesh
    int32_t first_root_bone_node = bone_node_base;
    bool found_root_bone = false;

    for (VG_Size b = 0; b < bone_count; ++b) {
        const VG_SignedIndex p = asset.m_armature.m_bones[b].m_parent_bone;
        const int32_t node_idx = bone_node_base + static_cast<int32_t>(b);
        if (p >= 0 && static_cast<VG_Size>(p) < bone_count && static_cast<VG_Size>(p) != b) {
            bone_children[static_cast<VG_Size>(p)].push_back(node_idx);
        } else {
            root_nodes.push_back(node_idx);
            if (!found_root_bone) {
                first_root_bone_node = node_idx;
                found_root_bone = true;
            }
        }
    }

    std::ostringstream os;
    os.imbue(std::locale::classic());
    os << std::setprecision(7);

    const std::string base_name = !asset.m_armature.m_name.empty() ? asset.m_armature.m_name : "Asset";

    os << "{\"asset\":{\"version\":\"2.0\",\"generator\":\"motorvg\"},\"scene\":0";
    os << ",\"scenes\":[{\"nodes\":[";
    for (VG_Size i = 0; i < root_nodes.size(); ++i) {
        if (i > 0) os << ",";
        os << root_nodes[i];
    }
    os << "]}]";

    os << ",\"nodes\":[{\"name\":\"" << detail::skel_io::escapeJson(base_name + "_Mesh") << "\",\"mesh\":0";
    if (has_skin) {
        os << ",\"skin\":0";
    }
    os << "}";
    for (VG_Size b = 0; b < bone_count; ++b) {
        const VG_Bone& bone = asset.m_armature.m_bones[b];
        VG_Vec3 rest_t(0.0f);
        VG_Quat rest_r(1.0f, 0.0f, 0.0f, 0.0f);
        VG_Vec3 rest_s(1.0f);
        vg_decomposeTrs(bone.m_rest_local_matrix, rest_t, rest_r, rest_s);

        os << ",{\"name\":\"" << detail::skel_io::escapeJson(bone.m_name) << "\"";
        os << ",\"translation\":";
        writeFloatVec3(os, safeFloat(rest_t.x), safeFloat(rest_t.y), safeFloat(rest_t.z));
        os << ",\"rotation\":";
        writeFloatVec4(os, safeFloat(rest_r.x), safeFloat(rest_r.y), safeFloat(rest_r.z), safeFloat(rest_r.w, 1.0f));
        os << ",\"scale\":";
        writeFloatVec3(os, safeFloat(rest_s.x, 1.0f), safeFloat(rest_s.y, 1.0f), safeFloat(rest_s.z, 1.0f));
        if (!bone_children[b].empty()) {
            os << ",\"children\":[";
            for (VG_Size c = 0; c < bone_children[b].size(); ++c) {
                if (c > 0) os << ",";
                os << bone_children[b][c];
            }
            os << "]";
        }
        os << "}";
    }
    os << "]";

    if (has_skin) {
        os << ",\"skins\":[{\"name\":\"" << detail::skel_io::escapeJson(base_name) << "\"";
        os << ",\"skeleton\":" << first_root_bone_node;
        os << ",\"inverseBindMatrices\":" << ibm_acc;
        os << ",\"joints\":[";
        for (VG_Size b = 0; b < bone_count; ++b) {
            if (b > 0) os << ",";
            os << (bone_node_base + static_cast<int32_t>(b));
        }
        os << "]}]";
    }

    os << ",\"meshes\":[{\"name\":\"" << detail::skel_io::escapeJson(base_name + "_Mesh") << "\",\"primitives\":[";
    for (VG_Size p = 0; p < primitives.size(); ++p) {
        if (p > 0) os << ",";
        const ExportPrim& ep = primitives[p];
        os << "{\"attributes\":{\"POSITION\":" << ep.m_pos_acc;
        if (ep.m_nrm_acc >= 0) os << ",\"NORMAL\":" << ep.m_nrm_acc;
        if (ep.m_uv_acc >= 0) os << ",\"TEXCOORD_0\":" << ep.m_uv_acc;
        if (ep.m_col_acc >= 0) os << ",\"COLOR_0\":" << ep.m_col_acc;
        if (ep.m_tan_acc >= 0) os << ",\"TANGENT\":" << ep.m_tan_acc;
        if (ep.m_joints_acc >= 0) os << ",\"JOINTS_0\":" << ep.m_joints_acc;
        if (ep.m_weights_acc >= 0) os << ",\"WEIGHTS_0\":" << ep.m_weights_acc;
        os << "},\"indices\":" << ep.m_indices_acc << ",\"mode\":4";
        if (ep.m_material >= 0) {
            os << ",\"material\":" << ep.m_material;
        }
        os << "}";
    }
    os << "]}]";

    if (!export_images.empty()) {
        os << ",\"samplers\":[{\"magFilter\":9729,\"minFilter\":9987,\"wrapS\":10497,\"wrapT\":10497}]";
        os << ",\"images\":[";
        for (VG_Size i = 0; i < export_images.size(); ++i) {
            if (i > 0) os << ",";
            os << "{\"bufferView\":" << export_images[i].m_bv
               << ",\"mimeType\":\"" << detail::skel_io::escapeJson(export_images[i].m_mime_type) << "\"";
            if (!export_images[i].m_name.empty()) {
                os << ",\"name\":\"" << detail::skel_io::escapeJson(export_images[i].m_name) << "\"";
            }
            os << "}";
        }
        os << "],\"textures\":[";
        for (VG_Size i = 0; i < export_images.size(); ++i) {
            if (i > 0) os << ",";
            os << "{\"sampler\":0,\"source\":" << i << "}";
        }
        os << "]";
    }

    if (!asset.m_materials.empty()) {
        auto resolveTex = [&](VG_SignedIndex img_idx) -> int32_t {
            if (img_idx < 0 || static_cast<VG_Size>(img_idx) >= orig_img_to_tex.size()) return -1;
            return orig_img_to_tex[static_cast<VG_Size>(img_idx)];
        };
        os << ",\"materials\":[";
        for (VG_Size i = 0; i < asset.m_materials.size(); ++i) {
            if (i > 0) os << ",";
            const VG_PbrMaterial& m = asset.m_materials[i];
            os << "{\"name\":\"" << detail::skel_io::escapeJson(m.m_name) << "\"";
            os << ",\"pbrMetallicRoughness\":{\"baseColorFactor\":";
            writeFloatVec4(
                os,
                safeFloat(m.m_base_color_factor.x, 1.0f),
                safeFloat(m.m_base_color_factor.y, 1.0f),
                safeFloat(m.m_base_color_factor.z, 1.0f),
                safeFloat(m.m_base_color_factor.w, 1.0f)
            );
            os << ",\"metallicFactor\":" << safeFloat(m.m_metallic_factor, 0.0f);
            os << ",\"roughnessFactor\":" << safeFloat(m.m_roughness_factor, 0.5f);
            const int32_t bc_tex = resolveTex(m.m_base_color_image);
            if (bc_tex >= 0) os << ",\"baseColorTexture\":{\"index\":" << bc_tex << "}";
            const int32_t mr_tex = resolveTex(m.m_metallic_roughness_image);
            if (mr_tex >= 0) os << ",\"metallicRoughnessTexture\":{\"index\":" << mr_tex << "}";
            os << "}";
            const int32_t n_tex = resolveTex(m.m_normal_image);
            if (n_tex >= 0) os << ",\"normalTexture\":{\"index\":" << n_tex << "}";
            const int32_t occ_tex = resolveTex(m.m_occlusion_image);
            if (occ_tex >= 0) os << ",\"occlusionTexture\":{\"index\":" << occ_tex << "}";
            const int32_t em_tex = resolveTex(m.m_emissive_image);
            if (em_tex >= 0) os << ",\"emissiveTexture\":{\"index\":" << em_tex << "}";
            if (m.m_emissive_factor.x != 0.0f || m.m_emissive_factor.y != 0.0f || m.m_emissive_factor.z != 0.0f) {
                os << ",\"emissiveFactor\":";
                writeFloatVec3(os, safeFloat(m.m_emissive_factor.x), safeFloat(m.m_emissive_factor.y), safeFloat(m.m_emissive_factor.z));
            }
            if (m.m_double_sided) {
                os << ",\"doubleSided\":true";
            }
            os << "}";
        }
        os << "]";
    }

    if (!saved_anims.empty()) {
        os << ",\"animations\":[";
        for (VG_Size a = 0; a < saved_anims.size(); ++a) {
            if (a > 0) os << ",";
            const SavedAnim& sa = saved_anims[a];
            os << "{\"name\":\"" << detail::skel_io::escapeJson(sa.m_name) << "\",\"samplers\":[";
            for (VG_Size s = 0; s < sa.m_samplers.size(); ++s) {
                if (s > 0) os << ",";
                os << "{\"input\":" << sa.m_samplers[s].m_input
                   << ",\"output\":" << sa.m_samplers[s].m_output
                   << ",\"interpolation\":\"" << sa.m_samplers[s].m_interpolation << "\"}";
            }
            os << "],\"channels\":[";
            for (VG_Size c = 0; c < sa.m_channels.size(); ++c) {
                if (c > 0) os << ",";
                os << "{\"sampler\":" << sa.m_channels[c].m_sampler
                   << ",\"target\":{\"node\":" << sa.m_channels[c].m_node
                   << ",\"path\":\"" << sa.m_channels[c].m_path << "\"}}";
            }
            os << "]}";
        }
        os << "]";
    }

    os << ",\"buffers\":[{\"byteLength\":" << writer.m_bin.size() << "}]";
    os << ",\"bufferViews\":[";
    for (VG_Size i = 0; i < writer.m_buffer_views.size(); ++i) {
        if (i > 0) os << ",";
        const GlbBufferView& bv = writer.m_buffer_views[i];
        os << "{\"buffer\":0,\"byteOffset\":" << bv.m_byte_offset << ",\"byteLength\":" << bv.m_byte_length;
        if (bv.m_target != 0u) os << ",\"target\":" << bv.m_target;
        os << "}";
    }
    os << "],\"accessors\":[";
    for (VG_Size i = 0; i < writer.m_accessors.size(); ++i) {
        if (i > 0) os << ",";
        const GlbAccessor& acc = writer.m_accessors[i];
        os << "{\"bufferView\":" << acc.m_buffer_view
           << ",\"componentType\":" << acc.m_component_type
           << (acc.m_component_type == 5121u ? ",\"normalized\":true" : "")
           << ",\"count\":" << acc.m_count
           << ",\"type\":\"" << acc.m_type << "\"";
        if (acc.m_has_min_max) {
            os << ",\"min\":[";
            for (int k = 0; k < acc.m_min_max_dim; ++k) {
                if (k > 0) os << ",";
                os << acc.m_min[k];
            }
            os << "],\"max\":[";
            for (int k = 0; k < acc.m_min_max_dim; ++k) {
                if (k > 0) os << ",";
                os << acc.m_max[k];
            }
            os << "]";
        }
        os << "}";
    }
    os << "]}";

    std::string json_str = os.str();
    while ((json_str.size() & 3u) != 0u) {
        json_str.push_back(' ');
    }

    const uint32_t json_len = static_cast<uint32_t>(json_str.size());
    const uint32_t bin_len = static_cast<uint32_t>(writer.m_bin.size());
    const uint32_t total_len = 12u + 8u + json_len + 8u + bin_len;

    std::ofstream out(path, std::ios::binary);
    if (!out.is_open()) {
        return false;
    }

    writeU32LE(out, 0x46546C67u);
    writeU32LE(out, 2u);
    writeU32LE(out, total_len);

    writeU32LE(out, json_len);
    writeU32LE(out, 0x4E4F534Au);
    out.write(json_str.data(), static_cast<std::streamsize>(json_len));

    writeU32LE(out, bin_len);
    writeU32LE(out, 0x004E4942u);
    if (bin_len > 0) {
        out.write(reinterpret_cast<const char*>(writer.m_bin.data()), static_cast<std::streamsize>(bin_len));
    }

    return out.good();
}

} // namespace vg
