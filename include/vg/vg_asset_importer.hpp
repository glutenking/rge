#pragma once

#include "vg/vg_animation_clip.hpp"
#include "vg/vg_asset_types.hpp"
#include "vg/vg_glb_exporter.hpp"
#include "vg/vg_gltf_loader.hpp"
#include "vg/vg_obj_loader.hpp"
#include "vg/vg_types.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <locale>
#include <sstream>
#include <string>
#include <system_error>
#include <vector>

#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtc/quaternion.hpp>

namespace vg {

// Conversión de ejes de orientación al importar assets desde Blender / Mixamo / herramientas 3D externas.
enum class VG_AssetUpAxis : uint8_t {
    YUpStandard      = 0, // Y-Up, +Z/-Z estándar glTF 2.0 (Identidad)
    ZUpToYUp         = 1, // Z-Up -> Y-Up (-90° alrededor de X: +Z pasa a +Y)
    FlipForward180Y  = 2, // Invertir frente (+180° alrededor de Y)
    ZUpToYUpFlip180Y = 3  // Z-Up -> Y-Up (-90° X) seguido de +180° Y
};

struct VG_AssetImportOptions {
    std::string m_dest_dir = "assets/imported";
    VG_Real m_uniform_scale = 1.0f;
    VG_AssetUpAxis m_up_axis = VG_AssetUpAxis::YUpStandard;
    VG_Vec3 m_extra_rotation_deg = VG_Vec3(0.0f);
    bool m_snap_to_ground = false;
    bool m_pack_gltf_to_glb = true;
    bool m_overwrite_existing = true;

    VG_Real sanitizedScale() const noexcept {
        if (!std::isfinite(m_uniform_scale) || m_uniform_scale <= 1e-5f) {
            return 1.0f;
        }
        return std::clamp(m_uniform_scale, 1e-4f, 10000.0f);
    }

    VG_Mat4 computeRotationMatrix() const noexcept {
        VG_Mat4 r(1.0f);
        switch (m_up_axis) {
            case VG_AssetUpAxis::YUpStandard:
                break;
            case VG_AssetUpAxis::ZUpToYUp:
                r = glm::rotate(VG_Mat4(1.0f), glm::radians(-90.0f), VG_Vec3(1.0f, 0.0f, 0.0f));
                break;
            case VG_AssetUpAxis::FlipForward180Y:
                r = glm::rotate(VG_Mat4(1.0f), glm::radians(180.0f), VG_Vec3(0.0f, 1.0f, 0.0f));
                break;
            case VG_AssetUpAxis::ZUpToYUpFlip180Y:
                r = glm::rotate(VG_Mat4(1.0f), glm::radians(180.0f), VG_Vec3(0.0f, 1.0f, 0.0f)) *
                    glm::rotate(VG_Mat4(1.0f), glm::radians(-90.0f), VG_Vec3(1.0f, 0.0f, 0.0f));
                break;
        }

        const VG_Real rx = std::isfinite(m_extra_rotation_deg.x) ? m_extra_rotation_deg.x : 0.0f;
        const VG_Real ry = std::isfinite(m_extra_rotation_deg.y) ? m_extra_rotation_deg.y : 0.0f;
        const VG_Real rz = std::isfinite(m_extra_rotation_deg.z) ? m_extra_rotation_deg.z : 0.0f;
        if (std::abs(rx) > 1e-4f || std::abs(ry) > 1e-4f || std::abs(rz) > 1e-4f) {
            VG_Mat4 extra(1.0f);
            extra = glm::rotate(extra, glm::radians(ry), VG_Vec3(0.0f, 1.0f, 0.0f));
            extra = glm::rotate(extra, glm::radians(rx), VG_Vec3(1.0f, 0.0f, 0.0f));
            extra = glm::rotate(extra, glm::radians(rz), VG_Vec3(0.0f, 0.0f, 1.0f));
            r = extra * r;
        }
        return r;
    }

    bool isIdentityTransform() const noexcept {
        const VG_Real rx = std::isfinite(m_extra_rotation_deg.x) ? m_extra_rotation_deg.x : 0.0f;
        const VG_Real ry = std::isfinite(m_extra_rotation_deg.y) ? m_extra_rotation_deg.y : 0.0f;
        const VG_Real rz = std::isfinite(m_extra_rotation_deg.z) ? m_extra_rotation_deg.z : 0.0f;
        return std::abs(sanitizedScale() - 1.0f) <= 1e-5f &&
               m_up_axis == VG_AssetUpAxis::YUpStandard &&
               std::abs(rx) <= 1e-4f &&
               std::abs(ry) <= 1e-4f &&
               std::abs(rz) <= 1e-4f &&
               !m_snap_to_ground;
    }
};

struct VG_AssetImportResult {
    bool m_success = false;
    std::string m_source_path;
    std::string m_imported_path;
    std::string m_error_msg;
    VG_Size m_vertex_count = 0;
    VG_Size m_triangle_count = 0;
    VG_Size m_bone_count = 0;
    VG_Size m_material_count = 0;
    VG_Vec3 m_aabb_min = VG_Vec3(0.0f);
    VG_Vec3 m_aabb_max = VG_Vec3(0.0f);

    VG_Vec3 dimensions() const noexcept {
        return glm::max(VG_Vec3(0.0f), m_aabb_max - m_aabb_min);
    }
};

inline std::string vg_lowercaseAssetExt(const std::string& path) {
    std::string ext = std::filesystem::path(path).extension().string();
    std::transform(ext.begin(), ext.end(), ext.begin(), [](unsigned char c) {
        return static_cast<char>(std::tolower(c));
    });
    return ext;
}

inline bool vg_isSupportedImportAssetExt(const std::string& path) {
    const std::string ext = vg_lowercaseAssetExt(path);
    return ext == ".glb" || ext == ".gltf" || ext == ".obj";
}

inline std::string vg_sanitizeAssetStem(const std::string& raw_stem) {
    std::string out;
    out.reserve(raw_stem.size());
    for (unsigned char ch : raw_stem) {
        if (std::isalnum(ch) || ch == '_' || ch == '-') {
            out.push_back(static_cast<char>(ch));
        } else if (ch == ' ' || ch == '.') {
            out.push_back('_');
        }
    }
    while (!out.empty() && out.front() == '_') out.erase(out.begin());
    while (!out.empty() && out.back() == '_') out.pop_back();
    return out.empty() ? "imported_asset" : out;
}

namespace detail {
namespace asset_import {

inline void computePositionsAabb(
    const std::vector<VG_Vec3>& positions,
    VG_Vec3& out_min,
    VG_Vec3& out_max
) {
    if (positions.empty()) {
        out_min = VG_Vec3(0.0f);
        out_max = VG_Vec3(0.0f);
        return;
    }
    out_min = positions[0];
    out_max = positions[0];
    for (VG_Size i = 1; i < positions.size(); ++i) {
        out_min = glm::min(out_min, positions[i]);
        out_max = glm::max(out_max, positions[i]);
    }
}

inline std::filesystem::path resolveTargetFilePath(
    const std::filesystem::path& dest_dir,
    const std::string& stem,
    const std::string& ext,
    bool overwrite_existing,
    const std::filesystem::path& src_path
) {
    std::filesystem::path candidate = dest_dir / (stem + ext);
    if (overwrite_existing) {
        return candidate;
    }
    std::error_code ec;
    if (!std::filesystem::exists(candidate, ec) ||
        (std::filesystem::exists(src_path, ec) && std::filesystem::equivalent(src_path, candidate, ec))) {
        return candidate;
    }
    for (uint32_t idx = 1; idx < 10000u; ++idx) {
        candidate = dest_dir / (stem + "_" + std::to_string(idx) + ext);
        if (!std::filesystem::exists(candidate, ec)) {
            return candidate;
        }
    }
    return candidate;
}

inline bool copyFileSafe(const std::filesystem::path& src, const std::filesystem::path& dst) {
    std::error_code ec;
    if (std::filesystem::exists(dst, ec) && std::filesystem::equivalent(src, dst, ec)) {
        return true;
    }
    if (dst.has_parent_path()) {
        std::filesystem::create_directories(dst.parent_path(), ec);
    }
    return std::filesystem::copy_file(src, dst, std::filesystem::copy_options::overwrite_existing, ec);
}

inline void copyGltfExternalDependencies(
    const std::filesystem::path& src_gltf,
    const std::filesystem::path& dest_dir
) {
    std::ifstream in(src_gltf, std::ios::binary);
    if (!in.is_open()) return;
    std::ostringstream ss;
    ss << in.rdbuf();
    const std::string json_text = ss.str();
    const std::filesystem::path src_dir = src_gltf.parent_path();

    auto copySectionUris = [&](const char* section_key) {
        std::string sec;
        if (!detail::glb_io::extractSectionTopLevel(json_text, section_key, '[', ']', sec)) return;
        for (const std::string& obj : detail::glb_io::splitTopLevelObjects(sec)) {
            const std::string uri = detail::glb_io::extractStringTopLevel(obj, "uri", "");
            if (uri.empty() || uri.compare(0, 5, "data:") == 0) continue;
            const std::string decoded = detail::glb_io::decodePercentUri(uri);
            const std::filesystem::path rel_p = std::filesystem::path(decoded).lexically_normal();
            if (rel_p.empty() || rel_p.is_absolute()) continue;
            const std::string rel_str = rel_p.generic_string();
            if (rel_str == ".." || rel_str.compare(0, 3, "../") == 0) continue;

            const std::filesystem::path src_dep = src_dir / rel_p;
            const std::filesystem::path dst_dep = dest_dir / rel_p;
            std::error_code ec;
            if (std::filesystem::exists(src_dep, ec) && std::filesystem::is_regular_file(src_dep, ec)) {
                copyFileSafe(src_dep, dst_dep);
            }
        }
    };

    copySectionUris("buffers");
    copySectionUris("images");
}

inline bool transformAndWriteObjFile(
    const std::filesystem::path& src_obj,
    const std::filesystem::path& dst_obj,
    VG_Real uniform_scale,
    const glm::mat3& rot3,
    bool snap_to_ground
) {
    std::ifstream in(src_obj);
    if (!in.is_open()) return false;

    std::vector<std::string> lines;
    std::string line;
    VG_Real min_y = 0.0f;
    bool has_any_v = false;

    while (std::getline(in, line)) {
        if (!line.empty() && line.back() == '\r') {
            line.pop_back();
        }
        lines.push_back(line);

        if (snap_to_ground) {
            const size_t hash_pos = line.find('#');
            const std::string clean = (hash_pos == std::string::npos) ? line : line.substr(0, hash_pos);
            std::istringstream iss(clean);
            iss.imbue(std::locale::classic());
            std::string prefix;
            if ((iss >> prefix) && prefix == "v") {
                VG_Vec3 p{};
                if ((iss >> p.x >> p.y >> p.z) && std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z)) {
                    const VG_Vec3 tp = rot3 * (p * uniform_scale);
                    if (!has_any_v || tp.y < min_y) {
                        min_y = tp.y;
                        has_any_v = true;
                    }
                }
            }
        }
    }
    in.close();

    const VG_Real offset_y = (snap_to_ground && has_any_v) ? (-min_y) : 0.0f;

    std::ofstream out(dst_obj, std::ios::binary);
    if (!out.is_open()) return false;
    out.imbue(std::locale::classic());
    out << std::setprecision(7);

    for (const std::string& raw_line : lines) {
        const size_t hash_pos = raw_line.find('#');
        const std::string code_part = (hash_pos == std::string::npos) ? raw_line : raw_line.substr(0, hash_pos);
        const std::string comment_part = (hash_pos == std::string::npos) ? "" : raw_line.substr(hash_pos);

        std::istringstream iss(code_part);
        iss.imbue(std::locale::classic());
        std::string prefix;
        if (!(iss >> prefix)) {
            out << raw_line << "\n";
            continue;
        }

        if (prefix == "v") {
            VG_Vec3 p{};
            if ((iss >> p.x >> p.y >> p.z) && std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z)) {
                VG_Vec3 tp = rot3 * (p * uniform_scale);
                tp.y += offset_y;
                out << "v " << tp.x << " " << tp.y << " " << tp.z;
                std::string extra_tok;
                while (iss >> extra_tok) {
                    out << " " << extra_tok;
                }
                if (!comment_part.empty()) out << " " << comment_part;
                out << "\n";
                continue;
            }
        } else if (prefix == "vn") {
            VG_Vec3 n{};
            if ((iss >> n.x >> n.y >> n.z) && std::isfinite(n.x) && std::isfinite(n.y) && std::isfinite(n.z)) {
                VG_Vec3 tn = rot3 * n;
                const VG_Real nl = glm::length(tn);
                tn = (nl > 1e-8f) ? (tn / nl) : VG_Vec3(0.0f, 1.0f, 0.0f);
                out << "vn " << tn.x << " " << tn.y << " " << tn.z;
                if (!comment_part.empty()) out << " " << comment_part;
                out << "\n";
                continue;
            }
        } else if (prefix == "mtllib") {
            std::string mtl_rel;
            if (iss >> mtl_rel) {
                const std::filesystem::path mtl_p = std::filesystem::path(mtl_rel).lexically_normal();
                if (!mtl_p.empty() && !mtl_p.is_absolute()) {
                    const std::string s = mtl_p.generic_string();
                    if (s != ".." && s.compare(0, 3, "../") != 0) {
                        const std::filesystem::path src_mtl = src_obj.parent_path() / mtl_p;
                        const std::filesystem::path dst_mtl = dst_obj.parent_path() / mtl_p;
                        std::error_code ec;
                        if (std::filesystem::exists(src_mtl, ec) && std::filesystem::is_regular_file(src_mtl, ec)) {
                            copyFileSafe(src_mtl, dst_mtl);
                        }
                    }
                }
            }
        }

        out << raw_line << "\n";
    }

    return out.good();
}

} // namespace asset_import
} // namespace detail

// Aplica una transformación de semejanza (escala uniforme s > 0, rotación ortogonal R en SO(3) y
// ajuste opcional de base a Y=0) sobre un VG_GlbAsset completo, preservando escala unitaria (1,1,1)
// en los huesos del Armature, consistencia exacta de skinning (G'_b * IBM'_b * p'_bind = M * p_skinned)
// y canales de animación esquelética.
inline void vg_transformGlbAsset(
    VG_GlbAsset& asset,
    VG_Real uniform_scale,
    const VG_Mat4& rot_mat,
    bool snap_to_ground
) {
    const VG_Real s = (std::isfinite(uniform_scale) && uniform_scale > 1e-5f) ? uniform_scale : 1.0f;
    const VG_Real inv_s = 1.0f / s;
    const glm::mat3 r3(rot_mat);
    const VG_Quat q_rot = glm::normalize(glm::quat_cast(r3));

    VG_SkinnedMesh& mesh = asset.m_mesh;

    // 1. Escalar y rotar vértices de bind pose (o posiciones estáticas)
    for (VG_Vec3& p : mesh.m_positions) {
        p = r3 * (p * s);
    }

    // Si hay Armature con skinning, evaluar el AABB sobre la malla en bind pose real para snap_to_ground
    VG_Vec3 offset(0.0f);
    if (snap_to_ground && !mesh.m_positions.empty()) {
        VG_Real min_y = mesh.m_positions[0].y;
        for (VG_Size i = 1; i < mesh.m_positions.size(); ++i) {
            min_y = std::min(min_y, mesh.m_positions[i].y);
        }
        offset.y = -min_y;
        for (VG_Vec3& p : mesh.m_positions) {
            p.y += offset.y;
        }
    }

    // 2. Rotar normales y tangentes (det(r3) == +1 conserva winding y signo w de bitangente)
    for (VG_Vec3& n : mesh.m_normals) {
        n = r3 * n;
        const VG_Real nl = glm::length(n);
        n = (nl > 1e-8f) ? (n / nl) : VG_Vec3(0.0f, 1.0f, 0.0f);
    }
    for (VG_Vec4& t : mesh.m_tangents) {
        VG_Vec3 tv = r3 * VG_Vec3(t.x, t.y, t.z);
        const VG_Real tl = glm::length(tv);
        tv = (tl > 1e-8f) ? (tv / tl) : VG_Vec3(1.0f, 0.0f, 0.0f);
        t = VG_Vec4(tv, t.w);
    }

    // 3. Transformar Armature, InverseBindMatrices y canales de animación manteniendo escala ósea 1:1
    if (asset.hasArmature()) {
        const VG_Mat4 mat_m = glm::translate(VG_Mat4(1.0f), offset) * rot_mat * glm::scale(VG_Mat4(1.0f), VG_Vec3(s));
        const VG_Mat4 mat_m_inv = glm::scale(VG_Mat4(1.0f), VG_Vec3(inv_s)) *
                                  glm::transpose(rot_mat) *
                                  glm::translate(VG_Mat4(1.0f), -offset);
        const VG_Mat4 mat_s = glm::scale(VG_Mat4(1.0f), VG_Vec3(s));
        const VG_Mat4 mat_inv_s = glm::scale(VG_Mat4(1.0f), VG_Vec3(inv_s));

        VG_Armature& arm = asset.m_armature;
        arm.buildEvalOrder();
        std::vector<VG_Mat4> old_local;
        std::vector<VG_Mat4> old_global;
        arm.fillRestLocalPose(old_local);
        arm.computeGlobalTransforms(old_local, old_global);

        const VG_Size nb = arm.boneCount();
        std::vector<VG_Mat4> new_global(nb, VG_Mat4(1.0f));
        for (VG_Size b = 0; b < nb; ++b) {
            new_global[b] = mat_m * old_global[b] * mat_inv_s;
        }

        for (VG_Size b = 0; b < nb; ++b) {
            VG_Bone& bone = arm.m_bones[b];
            const VG_SignedIndex p = bone.m_parent_bone;
            if (p >= 0 && static_cast<VG_Size>(p) < nb && static_cast<VG_Size>(p) != b) {
                bone.m_rest_local_matrix = glm::inverse(new_global[static_cast<VG_Size>(p)]) * new_global[b];
            } else {
                bone.m_rest_local_matrix = new_global[b];
            }
            vg_decomposeTrs(
                bone.m_rest_local_matrix,
                bone.m_rest_local_translation,
                bone.m_rest_local_rotation,
                bone.m_rest_local_scale
            );
            bone.m_inverse_bind_matrix = mat_s * bone.m_inverse_bind_matrix * mat_m_inv;
            bone.m_rest_world_head = VG_Vec3(new_global[b][3]);
        }

        // Recalcular longitudes óseas en el nuevo espacio escalado
        for (VG_Size i = 0; i < nb; ++i) {
            VG_Real sum_len = 0.0f;
            VG_Index child_count = 0;
            for (VG_Size c = 0; c < nb; ++c) {
                if (arm.m_bones[c].m_parent_bone == static_cast<VG_SignedIndex>(i)) {
                    sum_len += glm::length(arm.m_bones[c].m_rest_world_head - arm.m_bones[i].m_rest_world_head);
                    ++child_count;
                }
            }
            if (child_count > 0) {
                arm.m_bones[i].m_length_m = sum_len / static_cast<VG_Real>(child_count);
            } else if (arm.m_bones[i].m_parent_bone >= 0) {
                const VG_Size p = static_cast<VG_Size>(arm.m_bones[i].m_parent_bone);
                arm.m_bones[i].m_length_m = std::max(
                    0.08f * s,
                    0.5f * glm::length(arm.m_bones[i].m_rest_world_head - arm.m_bones[p].m_rest_world_head)
                );
            } else {
                arm.m_bones[i].m_length_m = 0.15f * s;
            }
        }

        // Actualizar canales de animación para huesos raíz e hijos
        for (VG_GlbAnimation& anim : asset.m_animations) {
            for (VG_GlbAnimChannel& ch : anim.m_channels) {
                if (ch.m_bone_index < 0 || static_cast<VG_Size>(ch.m_bone_index) >= nb) continue;
                const bool is_root = (arm.m_bones[static_cast<VG_Size>(ch.m_bone_index)].m_parent_bone < 0);
                if (ch.m_path == VG_GlbAnimPath::Translation) {
                    for (VG_Vec3& tr : ch.m_vec3_values) {
                        tr = is_root ? ((r3 * (tr * s)) + offset) : (tr * s);
                    }
                } else if (ch.m_path == VG_GlbAnimPath::Rotation && is_root) {
                    for (VG_Quat& q : ch.m_quat_values) {
                        q = glm::normalize(q_rot * q);
                    }
                }
            }
        }
    }
}

// Inspecciona rápidamente un archivo .glb / .gltf / .obj antes de importarlo para previsualizar
// vértices, triángulos, huesos y dimensiones originales en metros/unidades del archivo.
inline bool vg_probeImportAsset(const std::string& src_path, VG_AssetImportResult& out_probe) {
    out_probe = VG_AssetImportResult{};
    out_probe.m_source_path = src_path;

    if (!vg_isSupportedImportAssetExt(src_path)) {
        out_probe.m_error_msg = "Formato no soportado (usa .glb, .gltf o .obj).";
        return false;
    }

    const std::string ext = vg_lowercaseAssetExt(src_path);
    if (ext == ".obj") {
        VG_ObjMesh mesh;
        if (!vg_loadObj(src_path, mesh) || mesh.m_vertices.empty()) {
            out_probe.m_error_msg = "No se pudo leer la malla .obj.";
            return false;
        }
        out_probe.m_success = true;
        out_probe.m_vertex_count = mesh.m_vertices.size();
        out_probe.m_triangle_count = mesh.m_indices.size() / 3u;
        detail::asset_import::computePositionsAabb(mesh.m_vertices, out_probe.m_aabb_min, out_probe.m_aabb_max);
        return true;
    }

    VG_GlbAsset asset;
    if (!vg_loadGlbAsset(src_path, asset) || asset.m_mesh.m_positions.empty()) {
        out_probe.m_error_msg = "No se pudo leer el asset glTF/GLB.";
        return false;
    }
    out_probe.m_success = true;
    out_probe.m_vertex_count = asset.m_mesh.m_positions.size();
    out_probe.m_triangle_count = asset.m_mesh.m_indices.size() / 3u;
    out_probe.m_bone_count = asset.m_armature.boneCount();
    out_probe.m_material_count = asset.m_materials.size();
    detail::asset_import::computePositionsAabb(asset.m_mesh.m_positions, out_probe.m_aabb_min, out_probe.m_aabb_max);
    return true;
}

// Importa un archivo .glb, .gltf o .obj hacia opts.m_dest_dir (por defecto "assets/imported"),
// aplicando ajustes opcionales de escala uniforme, orientación de ejes y apoyo en suelo.
inline bool vg_importAssetFile(
    const std::string& src_path,
    const VG_AssetImportOptions& opts,
    VG_AssetImportResult& out_res
) {
    out_res = VG_AssetImportResult{};
    out_res.m_source_path = src_path;

    std::error_code ec;
    const std::filesystem::path src_p(src_path);
    if (src_path.empty() || !std::filesystem::exists(src_p, ec) || !std::filesystem::is_regular_file(src_p, ec)) {
        out_res.m_error_msg = "El archivo de origen no existe.";
        return false;
    }

    if (!vg_isSupportedImportAssetExt(src_path)) {
        out_res.m_error_msg = "Extensión no soportada (solo .glb, .gltf, .obj).";
        return false;
    }

    const std::filesystem::path dest_dir = opts.m_dest_dir.empty()
        ? std::filesystem::path("assets/imported")
        : std::filesystem::path(opts.m_dest_dir);
    std::filesystem::create_directories(dest_dir, ec);
    if (!std::filesystem::exists(dest_dir, ec)) {
        out_res.m_error_msg = "No se pudo crear el directorio destino.";
        return false;
    }

    const std::string ext = vg_lowercaseAssetExt(src_path);
    const std::string clean_stem = vg_sanitizeAssetStem(src_p.stem().string());
    const bool is_identity = opts.isIdentityTransform();
    const VG_Real scale = opts.sanitizedScale();
    const VG_Mat4 rot_mat = opts.computeRotationMatrix();
    const glm::mat3 rot3(rot_mat);

    if (ext == ".obj") {
        VG_ObjMesh verify_in;
        if (!vg_loadObj(src_path, verify_in) || verify_in.m_vertices.empty() || verify_in.m_indices.size() < 3) {
            out_res.m_error_msg = "Archivo .obj inválido o sin triángulos.";
            return false;
        }

        const std::filesystem::path dst_p = detail::asset_import::resolveTargetFilePath(
            dest_dir, clean_stem, ".obj", opts.m_overwrite_existing, src_p
        );

        if (is_identity) {
            if (!detail::asset_import::copyFileSafe(src_p, dst_p)) {
                out_res.m_error_msg = "Error al copiar .obj a destino.";
                return false;
            }
            // Copiar .mtl acompañante del mismo nombre si existe
            std::filesystem::path sib_mtl = src_p;
            sib_mtl.replace_extension(".mtl");
            if (std::filesystem::exists(sib_mtl, ec) && std::filesystem::is_regular_file(sib_mtl, ec)) {
                std::filesystem::path dst_mtl = dst_p;
                dst_mtl.replace_extension(".mtl");
                detail::asset_import::copyFileSafe(sib_mtl, dst_mtl);
            }
        } else {
            if (!detail::asset_import::transformAndWriteObjFile(src_p, dst_p, scale, rot3, opts.m_snap_to_ground)) {
                out_res.m_error_msg = "Error al escribir .obj transformado.";
                return false;
            }
        }

        VG_ObjMesh final_mesh;
        if (!vg_loadObj(dst_p.string(), final_mesh)) {
            out_res.m_error_msg = "Fallo al verificar .obj importado.";
            return false;
        }

        out_res.m_success = true;
        out_res.m_imported_path = dst_p.generic_string();
        out_res.m_vertex_count = final_mesh.m_vertices.size();
        out_res.m_triangle_count = final_mesh.m_indices.size() / 3u;
        detail::asset_import::computePositionsAabb(final_mesh.m_vertices, out_res.m_aabb_min, out_res.m_aabb_max);
        return true;
    }

    // Camino .glb / .gltf
    VG_GlbAsset asset;
    if (!vg_loadGlbAsset(src_path, asset) || asset.m_mesh.m_positions.empty() || asset.m_mesh.m_indices.size() < 3) {
        out_res.m_error_msg = "Archivo glTF/GLB inválido o sin geometría.";
        return false;
    }

    const bool write_as_glb = (ext == ".glb") || opts.m_pack_gltf_to_glb || !is_identity;
    const std::string out_ext = write_as_glb ? ".glb" : ".gltf";
    const std::filesystem::path dst_p = detail::asset_import::resolveTargetFilePath(
        dest_dir, clean_stem, out_ext, opts.m_overwrite_existing, src_p
    );

    if (is_identity && ext == ".glb") {
        if (!detail::asset_import::copyFileSafe(src_p, dst_p)) {
            out_res.m_error_msg = "Error al copiar .glb a destino.";
            return false;
        }
    } else if (is_identity && ext == ".gltf" && !write_as_glb) {
        if (!detail::asset_import::copyFileSafe(src_p, dst_p)) {
            out_res.m_error_msg = "Error al copiar .gltf a destino.";
            return false;
        }
        detail::asset_import::copyGltfExternalDependencies(src_p, dest_dir);
    } else {
        if (!is_identity) {
            vg_transformGlbAsset(asset, scale, rot_mat, opts.m_snap_to_ground);
        }
        if (!vg_saveGlbAsset(dst_p.string(), asset, true)) {
            out_res.m_error_msg = "Error al empaquetar/guardar .glb importado.";
            return false;
        }
    }

    // Copiar perfil companion de CLYSM (<nombre>.json) si acompaña a un personaje con Armature
    if (asset.hasArmature()) {
        std::filesystem::path src_prof = src_p;
        src_prof.replace_extension(".json");
        if (std::filesystem::exists(src_prof, ec) && std::filesystem::is_regular_file(src_prof, ec)) {
            std::filesystem::path dst_prof = dst_p;
            dst_prof.replace_extension(".json");
            detail::asset_import::copyFileSafe(src_prof, dst_prof);
        }
    }

    out_res.m_success = true;
    out_res.m_imported_path = dst_p.generic_string();
    out_res.m_vertex_count = asset.m_mesh.m_positions.size();
    out_res.m_triangle_count = asset.m_mesh.m_indices.size() / 3u;
    out_res.m_bone_count = asset.m_armature.boneCount();
    out_res.m_material_count = asset.m_materials.size();
    detail::asset_import::computePositionsAabb(asset.m_mesh.m_positions, out_res.m_aabb_min, out_res.m_aabb_max);
    return true;
}

} // namespace vg
