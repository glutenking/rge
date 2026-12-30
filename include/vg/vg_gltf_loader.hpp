#pragma once

#include "vg/vg_asset_types.hpp"
#include "vg/vg_obj_loader.hpp"
#include "vg/vg_types.hpp"

#include <algorithm>
#include <cctype>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <string>
#include <unordered_map>
#include <vector>

namespace vg {

namespace detail {
namespace glb_io {

struct VG_GlbBufferView {
    VG_Size m_byte_offset = 0;
    VG_Size m_byte_length = 0;
    VG_Size m_byte_stride = 0;
};

struct VG_GlbAccessor {
    int32_t m_buffer_view = -1;
    VG_Size m_byte_offset = 0;
    uint32_t m_component_type = 0; // 5121=UBYTE, 5123=USHORT, 5125=UINT, 5126=FLOAT
    VG_Size m_count = 0;
    std::string m_type;
};

inline bool extractSectionTopLevel(
    const std::string& content,
    const char* key,
    char open_ch,
    char close_ch,
    std::string& out_inner
) {
    const std::string pattern = std::string("\"") + key + "\"";
    int brace_depth = 0;
    int bracket_depth = 0;
    bool in_str = false;

    for (size_t i = 0; i < content.size(); ++i) {
        const char ch = content[i];
        if (ch == '"' && (i == 0 || content[i - 1] != '\\')) {
            if (!in_str && brace_depth <= 1 && bracket_depth == 0 &&
                content.compare(i, pattern.size(), pattern) == 0) {
                size_t p = content.find(':', i + pattern.size());
                if (p == std::string::npos) return false;
                ++p;
                while (p < content.size() && std::isspace(static_cast<unsigned char>(content[p]))) ++p;
                if (p >= content.size() || content[p] != open_ch) return false;

                const size_t start = p;
                int depth = 0;
                bool inner_str = false;
                for (size_t j = start; j < content.size(); ++j) {
                    const char cj = content[j];
                    if (cj == '"' && (j == 0 || content[j - 1] != '\\')) {
                        inner_str = !inner_str;
                        continue;
                    }
                    if (inner_str) continue;
                    if (cj == open_ch) {
                        ++depth;
                    } else if (cj == close_ch) {
                        --depth;
                        if (depth == 0) {
                            out_inner = content.substr(start + 1, j - start - 1);
                            return true;
                        }
                    }
                }
                return false;
            }
            in_str = !in_str;
            continue;
        }
        if (in_str) continue;
        if (ch == '{') ++brace_depth;
        else if (ch == '}') --brace_depth;
        else if (ch == '[') ++bracket_depth;
        else if (ch == ']') --bracket_depth;
    }
    return false;
}

inline std::vector<std::string> splitTopLevelObjects(const std::string& array_inner) {
    std::vector<std::string> items;
    int brace_depth = 0;
    int bracket_depth = 0;
    bool in_str = false;
    size_t obj_start = std::string::npos;

    for (size_t i = 0; i < array_inner.size(); ++i) {
        const char ch = array_inner[i];
        if (ch == '"' && (i == 0 || array_inner[i - 1] != '\\')) {
            in_str = !in_str;
            continue;
        }
        if (in_str) continue;
        if (ch == '[') {
            ++bracket_depth;
        } else if (ch == ']') {
            --bracket_depth;
        } else if (ch == '{') {
            if (brace_depth == 0 && bracket_depth == 0) {
                obj_start = i;
            }
            ++brace_depth;
        } else if (ch == '}') {
            --brace_depth;
            if (brace_depth == 0 && bracket_depth == 0 && obj_start != std::string::npos) {
                items.push_back(array_inner.substr(obj_start, i - obj_start + 1));
                obj_start = std::string::npos;
            }
        }
    }
    return items;
}

inline bool findValuePosTopLevel(const std::string& obj, const char* key, size_t& out_pos) {
    const std::string pattern = std::string("\"") + key + "\"";
    int brace_depth = 0;
    int bracket_depth = 0;
    bool in_str = false;

    for (size_t i = 0; i < obj.size(); ++i) {
        const char ch = obj[i];
        if (ch == '"' && (i == 0 || obj[i - 1] != '\\')) {
            if (!in_str && brace_depth <= 1 && bracket_depth == 0 &&
                obj.compare(i, pattern.size(), pattern) == 0) {
                size_t p = obj.find(':', i + pattern.size());
                if (p == std::string::npos) return false;
                ++p;
                while (p < obj.size() && std::isspace(static_cast<unsigned char>(obj[p]))) ++p;
                if (p >= obj.size()) return false;
                out_pos = p;
                return true;
            }
            in_str = !in_str;
            continue;
        }
        if (in_str) continue;
        if (ch == '{') ++brace_depth;
        else if (ch == '}') --brace_depth;
        else if (ch == '[') ++bracket_depth;
        else if (ch == ']') --bracket_depth;
    }
    return false;
}

inline int64_t extractIntTopLevel(const std::string& obj, const char* key, int64_t fallback) {
    size_t p = 0;
    if (!findValuePosTopLevel(obj, key, p)) return fallback;
    char* end_ptr = nullptr;
    const long long val = std::strtoll(obj.c_str() + p, &end_ptr, 10);
    if (end_ptr == obj.c_str() + p) return fallback;
    return static_cast<int64_t>(val);
}

inline float extractFloatTopLevel(const std::string& obj, const char* key, float fallback) {
    size_t p = 0;
    if (!findValuePosTopLevel(obj, key, p)) return fallback;
    char* end_ptr = nullptr;
    const float val = std::strtof(obj.c_str() + p, &end_ptr);
    if (end_ptr == obj.c_str() + p) return fallback;
    return val;
}

inline bool extractBoolTopLevel(const std::string& obj, const char* key, bool fallback) {
    size_t p = 0;
    if (!findValuePosTopLevel(obj, key, p)) return fallback;
    if (obj.compare(p, 4, "true") == 0) return true;
    if (obj.compare(p, 5, "false") == 0) return false;
    return fallback;
}

inline std::string extractStringTopLevel(const std::string& obj, const char* key, const std::string& fallback = "") {
    size_t p = 0;
    if (!findValuePosTopLevel(obj, key, p) || obj[p] != '"') return fallback;
    ++p;
    std::string out;
    while (p < obj.size()) {
        const char c = obj[p++];
        if (c == '\\' && p < obj.size()) {
            out.push_back(obj[p++]);
            continue;
        }
        if (c == '"') break;
        out.push_back(c);
    }
    return out;
}

inline std::vector<int64_t> extractIntArrayTopLevel(const std::string& obj, const char* key) {
    std::vector<int64_t> out;
    std::string inner;
    if (!extractSectionTopLevel(obj, key, '[', ']', inner)) return out;
    const char* cur = inner.c_str();
    while (*cur != '\0') {
        while (*cur != '\0' && (*cur == ' ' || *cur == '\t' || *cur == '\n' || *cur == '\r' || *cur == ',')) {
            ++cur;
        }
        if (*cur == '\0') break;
        char* end_ptr = nullptr;
        const long long v = std::strtoll(cur, &end_ptr, 10);
        if (end_ptr == cur) break;
        out.push_back(static_cast<int64_t>(v));
        cur = end_ptr;
    }
    return out;
}

inline std::vector<float> extractFloatArrayTopLevel(const std::string& obj, const char* key) {
    std::vector<float> out;
    std::string inner;
    if (!extractSectionTopLevel(obj, key, '[', ']', inner)) return out;
    const char* cur = inner.c_str();
    while (*cur != '\0') {
        while (*cur != '\0' && (*cur == ' ' || *cur == '\t' || *cur == '\n' || *cur == '\r' || *cur == ',')) {
            ++cur;
        }
        if (*cur == '\0') break;
        char* end_ptr = nullptr;
        const float v = std::strtof(cur, &end_ptr);
        if (end_ptr == cur) break;
        out.push_back(v);
        cur = end_ptr;
    }
    return out;
}

inline uint32_t readU32LE(const uint8_t* ptr) {
    uint32_t v = 0;
    std::memcpy(&v, ptr, sizeof(v));
    return v;
}

inline uint16_t readU16LE(const uint8_t* ptr) {
    uint16_t v = 0;
    std::memcpy(&v, ptr, sizeof(v));
    return v;
}

inline float readF32LE(const uint8_t* ptr) {
    float v = 0.0f;
    std::memcpy(&v, ptr, sizeof(v));
    return v;
}

inline bool readGlbChunks(
    const std::string& path,
    std::vector<uint8_t>& out_file_data,
    std::string& out_json,
    const uint8_t*& out_bin_ptr,
    VG_Size& out_bin_len
) {
    std::ifstream in(path, std::ios::binary | std::ios::ate);
    if (!in.is_open()) return false;

    const std::streamsize file_size = in.tellg();
    if (file_size < 20) return false;
    in.seekg(0, std::ios::beg);

    out_file_data.resize(static_cast<VG_Size>(file_size));
    if (!in.read(reinterpret_cast<char*>(out_file_data.data()), file_size)) return false;

    const uint32_t magic = readU32LE(out_file_data.data() + 0);
    const uint32_t version = readU32LE(out_file_data.data() + 4);
    const uint32_t total_len = readU32LE(out_file_data.data() + 8);
    if (magic != 0x46546C67u || version != 2u || total_len > out_file_data.size()) {
        return false;
    }

    out_json.clear();
    out_bin_ptr = nullptr;
    out_bin_len = 0;

    VG_Size offset = 12;
    while (offset + 8 <= total_len) {
        const uint32_t chunk_len = readU32LE(out_file_data.data() + offset);
        const uint32_t chunk_type = readU32LE(out_file_data.data() + offset + 4);
        offset += 8;
        if (offset + chunk_len > total_len) return false;
        if (chunk_type == 0x4E4F534Au) { // "JSON"
            out_json.assign(reinterpret_cast<const char*>(out_file_data.data() + offset), chunk_len);
        } else if (chunk_type == 0x004E4942u) { // "BIN\0"
            out_bin_ptr = out_file_data.data() + offset;
            out_bin_len = chunk_len;
        }
        offset += chunk_len;
    }

    return !out_json.empty() && out_bin_ptr != nullptr && out_bin_len > 0;
}

inline int32_t resolveTextureImage(
    const std::string& parent_obj,
    const char* tex_key,
    const std::vector<int32_t>& texture_sources,
    VG_Size image_count
) {
    std::string tex_inner;
    if (!extractSectionTopLevel(parent_obj, tex_key, '{', '}', tex_inner)) return -1;
    const int64_t tex_idx = extractIntTopLevel(std::string("{") + tex_inner + "}", "index", -1);
    if (tex_idx < 0 || static_cast<VG_Size>(tex_idx) >= texture_sources.size()) return -1;
    const int32_t img_idx = texture_sources[static_cast<VG_Size>(tex_idx)];
    if (img_idx < 0 || static_cast<VG_Size>(img_idx) >= image_count) return -1;
    return img_idx;
}

} // namespace glb_io
} // namespace detail

// Cargador completo puro C++20 de assets glTF 2.0 binarios (.glb) desde Blender:
// Lee posiciones, normales, UVs, tangentes, JOINTS_0, WEIGHTS_0, materiales PBR,
// imágenes embebidas, jerarquía de nodos y esqueleto (skins / inverseBindMatrices).
inline bool vg_loadGlbAsset(const std::string& path, VG_GlbAsset& out_asset) {
    std::vector<uint8_t> data;
    std::string json_text;
    const uint8_t* bin_ptr = nullptr;
    VG_Size bin_len = 0;
    if (!detail::glb_io::readGlbChunks(path, data, json_text, bin_ptr, bin_len)) {
        return false;
    }

    out_asset.clear();
    out_asset.m_source_path = path;

    // 1. BufferViews
    std::vector<detail::glb_io::VG_GlbBufferView> buffer_views;
    std::string bv_sec;
    if (detail::glb_io::extractSectionTopLevel(json_text, "bufferViews", '[', ']', bv_sec)) {
        for (const std::string& obj : detail::glb_io::splitTopLevelObjects(bv_sec)) {
            detail::glb_io::VG_GlbBufferView bv{};
            bv.m_byte_offset = static_cast<VG_Size>(std::max<int64_t>(0, detail::glb_io::extractIntTopLevel(obj, "byteOffset", 0)));
            bv.m_byte_length = static_cast<VG_Size>(std::max<int64_t>(0, detail::glb_io::extractIntTopLevel(obj, "byteLength", 0)));
            bv.m_byte_stride = static_cast<VG_Size>(std::max<int64_t>(0, detail::glb_io::extractIntTopLevel(obj, "byteStride", 0)));
            buffer_views.push_back(bv);
        }
    }

    // 2. Accessors
    std::vector<detail::glb_io::VG_GlbAccessor> accessors;
    std::string acc_sec;
    if (detail::glb_io::extractSectionTopLevel(json_text, "accessors", '[', ']', acc_sec)) {
        for (const std::string& obj : detail::glb_io::splitTopLevelObjects(acc_sec)) {
            detail::glb_io::VG_GlbAccessor acc{};
            acc.m_buffer_view = static_cast<int32_t>(detail::glb_io::extractIntTopLevel(obj, "bufferView", -1));
            acc.m_byte_offset = static_cast<VG_Size>(std::max<int64_t>(0, detail::glb_io::extractIntTopLevel(obj, "byteOffset", 0)));
            acc.m_component_type = static_cast<uint32_t>(std::max<int64_t>(0, detail::glb_io::extractIntTopLevel(obj, "componentType", 0)));
            acc.m_count = static_cast<VG_Size>(std::max<int64_t>(0, detail::glb_io::extractIntTopLevel(obj, "count", 0)));
            acc.m_type = detail::glb_io::extractStringTopLevel(obj, "type", "");
            accessors.push_back(acc);
        }
    }

    // 3. Imágenes embebidas
    std::string img_sec;
    if (detail::glb_io::extractSectionTopLevel(json_text, "images", '[', ']', img_sec)) {
        for (const std::string& obj : detail::glb_io::splitTopLevelObjects(img_sec)) {
            VG_EmbeddedImage img{};
            img.m_name = detail::glb_io::extractStringTopLevel(obj, "name", "");
            img.m_mime_type = detail::glb_io::extractStringTopLevel(obj, "mimeType", "");
            const int64_t bv_idx = detail::glb_io::extractIntTopLevel(obj, "bufferView", -1);
            if (bv_idx >= 0 && static_cast<VG_Size>(bv_idx) < buffer_views.size()) {
                const auto& bv = buffer_views[static_cast<VG_Size>(bv_idx)];
                if (bv.m_byte_offset + bv.m_byte_length <= bin_len) {
                    img.m_bytes.assign(
                        bin_ptr + bv.m_byte_offset,
                        bin_ptr + bv.m_byte_offset + bv.m_byte_length
                    );
                }
            }
            out_asset.m_images.push_back(std::move(img));
        }
    }

    // 4. Texturas -> índice de imagen
    std::vector<int32_t> texture_sources;
    std::string tex_sec;
    if (detail::glb_io::extractSectionTopLevel(json_text, "textures", '[', ']', tex_sec)) {
        for (const std::string& obj : detail::glb_io::splitTopLevelObjects(tex_sec)) {
            texture_sources.push_back(static_cast<int32_t>(detail::glb_io::extractIntTopLevel(obj, "source", -1)));
        }
    }

    // 5. Materiales PBR
    std::string mat_sec;
    if (detail::glb_io::extractSectionTopLevel(json_text, "materials", '[', ']', mat_sec)) {
        for (const std::string& obj : detail::glb_io::splitTopLevelObjects(mat_sec)) {
            VG_PbrMaterial mat{};
            mat.m_name = detail::glb_io::extractStringTopLevel(obj, "name", "Material");
            mat.m_double_sided = detail::glb_io::extractBoolTopLevel(obj, "doubleSided", false);

            const std::vector<float> em = detail::glb_io::extractFloatArrayTopLevel(obj, "emissiveFactor");
            if (em.size() >= 3) {
                mat.m_emissive_factor = VG_Vec3(em[0], em[1], em[2]);
            }

            std::string pbr_inner;
            if (detail::glb_io::extractSectionTopLevel(obj, "pbrMetallicRoughness", '{', '}', pbr_inner)) {
                const std::string pbr_obj = std::string("{") + pbr_inner + "}";
                const std::vector<float> bc = detail::glb_io::extractFloatArrayTopLevel(pbr_obj, "baseColorFactor");
                if (bc.size() >= 4) {
                    mat.m_base_color_factor = VG_Vec4(bc[0], bc[1], bc[2], bc[3]);
                }
                mat.m_metallic_factor = detail::glb_io::extractFloatTopLevel(pbr_obj, "metallicFactor", 1.0f);
                mat.m_roughness_factor = detail::glb_io::extractFloatTopLevel(pbr_obj, "roughnessFactor", 1.0f);
                mat.m_base_color_image = detail::glb_io::resolveTextureImage(
                    pbr_obj, "baseColorTexture", texture_sources, out_asset.m_images.size()
                );
                mat.m_metallic_roughness_image = detail::glb_io::resolveTextureImage(
                    pbr_obj, "metallicRoughnessTexture", texture_sources, out_asset.m_images.size()
                );
            }

            mat.m_normal_image = detail::glb_io::resolveTextureImage(
                obj, "normalTexture", texture_sources, out_asset.m_images.size()
            );
            mat.m_occlusion_image = detail::glb_io::resolveTextureImage(
                obj, "occlusionTexture", texture_sources, out_asset.m_images.size()
            );
            mat.m_emissive_image = detail::glb_io::resolveTextureImage(
                obj, "emissiveTexture", texture_sources, out_asset.m_images.size()
            );
            out_asset.m_materials.push_back(std::move(mat));
        }
    }

    // 6. Nodos de escena y jerarquía
    std::string nodes_sec;
    if (detail::glb_io::extractSectionTopLevel(json_text, "nodes", '[', ']', nodes_sec)) {
        for (const std::string& obj : detail::glb_io::splitTopLevelObjects(nodes_sec)) {
            VG_GlbNode node{};
            node.m_name = detail::glb_io::extractStringTopLevel(obj, "name", "");
            node.m_mesh_index = static_cast<VG_SignedIndex>(detail::glb_io::extractIntTopLevel(obj, "mesh", -1));
            node.m_skin_index = static_cast<VG_SignedIndex>(detail::glb_io::extractIntTopLevel(obj, "skin", -1));

            for (int64_t c : detail::glb_io::extractIntArrayTopLevel(obj, "children")) {
                if (c >= 0) node.m_children.push_back(static_cast<VG_Index>(c));
            }
            const std::vector<float> tr = detail::glb_io::extractFloatArrayTopLevel(obj, "translation");
            if (tr.size() >= 3) {
                node.m_translation = VG_Vec3(tr[0], tr[1], tr[2]);
            }
            const std::vector<float> rot = detail::glb_io::extractFloatArrayTopLevel(obj, "rotation");
            if (rot.size() >= 4) {
                // glTF almacena cuaternión como [x, y, z, w]; GLM espera (w, x, y, z)
                node.m_rotation = glm::normalize(VG_Quat(rot[3], rot[0], rot[1], rot[2]));
            }
            const std::vector<float> sc = detail::glb_io::extractFloatArrayTopLevel(obj, "scale");
            if (sc.size() >= 3) {
                node.m_scale = VG_Vec3(sc[0], sc[1], sc[2]);
            }
            const std::vector<float> mat = detail::glb_io::extractFloatArrayTopLevel(obj, "matrix");
            if (mat.size() >= 16) {
                std::memcpy(&node.m_local_matrix[0][0], mat.data(), sizeof(float) * 16);
                node.m_has_matrix = true;
            }
            out_asset.m_nodes.push_back(std::move(node));
        }
        // Enlazar padres
        for (VG_Size i = 0; i < out_asset.m_nodes.size(); ++i) {
            for (VG_Index child : out_asset.m_nodes[i].m_children) {
                if (child < out_asset.m_nodes.size()) {
                    out_asset.m_nodes[child].m_parent = static_cast<VG_SignedIndex>(i);
                }
            }
        }
    }

    // 7. Esqueleto (Armature) desde skins[0]
    std::string skins_sec;
    if (detail::glb_io::extractSectionTopLevel(json_text, "skins", '[', ']', skins_sec)) {
        const auto skin_objs = detail::glb_io::splitTopLevelObjects(skins_sec);
        if (!skin_objs.empty()) {
            const std::string& skin_obj = skin_objs[0];
            out_asset.m_armature.m_name = detail::glb_io::extractStringTopLevel(skin_obj, "name", "Armature");
            const std::vector<int64_t> joint_nodes = detail::glb_io::extractIntArrayTopLevel(skin_obj, "joints");

            std::vector<VG_Mat4> inv_binds(joint_nodes.size(), VG_Mat4(1.0f));
            const int64_t ibm_acc_idx = detail::glb_io::extractIntTopLevel(skin_obj, "inverseBindMatrices", -1);
            if (ibm_acc_idx >= 0 && static_cast<VG_Size>(ibm_acc_idx) < accessors.size()) {
                const auto& ibm_acc = accessors[static_cast<VG_Size>(ibm_acc_idx)];
                if (ibm_acc.m_component_type == 5126u && ibm_acc.m_buffer_view >= 0 &&
                    static_cast<VG_Size>(ibm_acc.m_buffer_view) < buffer_views.size()) {
                    const auto& bv = buffer_views[static_cast<VG_Size>(ibm_acc.m_buffer_view)];
                    const VG_Size stride = (bv.m_byte_stride >= 64) ? bv.m_byte_stride : 64;
                    const VG_Size base = bv.m_byte_offset + ibm_acc.m_byte_offset;
                    const VG_Size n = std::min(joint_nodes.size(), ibm_acc.m_count);
                    for (VG_Size i = 0; i < n; ++i) {
                        if (base + i * stride + 64 <= bin_len) {
                            std::memcpy(&inv_binds[i][0][0], bin_ptr + base + i * stride, 64);
                        }
                    }
                }
            }

            std::unordered_map<VG_Index, VG_Index> node_to_bone;
            node_to_bone.reserve(joint_nodes.size());
            for (VG_Size i = 0; i < joint_nodes.size(); ++i) {
                if (joint_nodes[i] >= 0) {
                    node_to_bone[static_cast<VG_Index>(joint_nodes[i])] = static_cast<VG_Index>(i);
                }
            }

            out_asset.m_armature.m_bones.resize(joint_nodes.size());
            for (VG_Size i = 0; i < joint_nodes.size(); ++i) {
                VG_Bone& bone = out_asset.m_armature.m_bones[i];
                bone.m_inverse_bind_matrix = inv_binds[i];
                if (joint_nodes[i] >= 0 && static_cast<VG_Size>(joint_nodes[i]) < out_asset.m_nodes.size()) {
                    const VG_Index nidx = static_cast<VG_Index>(joint_nodes[i]);
                    const VG_GlbNode& node = out_asset.m_nodes[nidx];
                    bone.m_node_index = nidx;
                    bone.m_name = node.m_name.empty() ? ("Bone_" + std::to_string(i)) : node.m_name;
                    bone.m_rest_local_translation = node.m_translation;
                    bone.m_rest_local_rotation = node.m_rotation;
                    bone.m_rest_local_scale = node.m_scale;
                    bone.m_rest_local_matrix = node.localTransform();
                    if (node.m_parent >= 0) {
                        const auto it = node_to_bone.find(static_cast<VG_Index>(node.m_parent));
                        if (it != node_to_bone.end()) {
                            bone.m_parent_bone = static_cast<VG_SignedIndex>(it->second);
                        }
                    }
                } else {
                    bone.m_name = "Bone_" + std::to_string(i);
                }
            }

            out_asset.m_armature.buildEvalOrder();
            std::vector<VG_Mat4> rest_local;
            std::vector<VG_Mat4> rest_global;
            out_asset.m_armature.fillRestLocalPose(rest_local);
            out_asset.m_armature.computeGlobalTransforms(rest_local, rest_global);

            for (VG_Size i = 0; i < out_asset.m_armature.m_bones.size(); ++i) {
                out_asset.m_armature.m_bones[i].m_rest_world_head = VG_Vec3(rest_global[i][3]);
            }
            for (VG_Size i = 0; i < out_asset.m_armature.m_bones.size(); ++i) {
                VG_Real sum_len = 0.0f;
                VG_Index child_count = 0;
                for (VG_Size c = 0; c < out_asset.m_armature.m_bones.size(); ++c) {
                    if (out_asset.m_armature.m_bones[c].m_parent_bone == static_cast<VG_SignedIndex>(i)) {
                        sum_len += glm::length(
                            out_asset.m_armature.m_bones[c].m_rest_world_head -
                            out_asset.m_armature.m_bones[i].m_rest_world_head
                        );
                        ++child_count;
                    }
                }
                if (child_count > 0) {
                    out_asset.m_armature.m_bones[i].m_length_m = sum_len / static_cast<VG_Real>(child_count);
                } else if (out_asset.m_armature.m_bones[i].m_parent_bone >= 0) {
                    const VG_Size p = static_cast<VG_Size>(out_asset.m_armature.m_bones[i].m_parent_bone);
                    out_asset.m_armature.m_bones[i].m_length_m = std::max(
                        0.08f,
                        0.5f * glm::length(
                            out_asset.m_armature.m_bones[i].m_rest_world_head -
                            out_asset.m_armature.m_bones[p].m_rest_world_head
                        )
                    );
                } else {
                    out_asset.m_armature.m_bones[i].m_length_m = 0.15f;
                }
            }
        }
    }

    // 8. Mallas y primitivas (POSITION, NORMAL, TEXCOORD_0, TANGENT, JOINTS_0, WEIGHTS_0, indices)
    std::string meshes_sec;
    if (!detail::glb_io::extractSectionTopLevel(json_text, "meshes", '[', ']', meshes_sec)) {
        return false;
    }

    VG_SkinnedMesh& out_mesh = out_asset.m_mesh;
    bool any_normals = false;
    bool any_uvs = false;
    bool any_tangents = false;
    bool any_skinning = false;

    for (const std::string& mesh_obj : detail::glb_io::splitTopLevelObjects(meshes_sec)) {
        std::string prims_sec;
        if (!detail::glb_io::extractSectionTopLevel(mesh_obj, "primitives", '[', ']', prims_sec)) {
            continue;
        }
        for (const std::string& prim_obj : detail::glb_io::splitTopLevelObjects(prims_sec)) {
            std::string attr_inner;
            if (!detail::glb_io::extractSectionTopLevel(prim_obj, "attributes", '{', '}', attr_inner)) {
                continue;
            }
            const std::string attr_obj = std::string("{") + attr_inner + "}";

            const int64_t pos_acc_idx = detail::glb_io::extractIntTopLevel(attr_obj, "POSITION", -1);
            if (pos_acc_idx < 0 || static_cast<VG_Size>(pos_acc_idx) >= accessors.size()) {
                continue;
            }
            const auto& pos_acc = accessors[static_cast<VG_Size>(pos_acc_idx)];
            if (pos_acc.m_component_type != 5126u || pos_acc.m_buffer_view < 0 ||
                static_cast<VG_Size>(pos_acc.m_buffer_view) >= buffer_views.size()) {
                continue;
            }
            const auto& pos_bv = buffer_views[static_cast<VG_Size>(pos_acc.m_buffer_view)];
            const VG_Size pos_stride = (pos_bv.m_byte_stride >= 12) ? pos_bv.m_byte_stride : 12;
            const VG_Size pos_base = pos_bv.m_byte_offset + pos_acc.m_byte_offset;
            if (pos_acc.m_count == 0 || pos_base + (pos_acc.m_count - 1) * pos_stride + 12 > bin_len) {
                continue;
            }

            const VG_Index base_vertex = static_cast<VG_Index>(out_mesh.m_positions.size());
            const VG_Size vcount = pos_acc.m_count;
            out_mesh.m_positions.reserve(base_vertex + vcount);
            for (VG_Size i = 0; i < vcount; ++i) {
                const uint8_t* p = bin_ptr + pos_base + i * pos_stride;
                out_mesh.m_positions.emplace_back(
                    detail::glb_io::readF32LE(p + 0),
                    detail::glb_io::readF32LE(p + 4),
                    detail::glb_io::readF32LE(p + 8)
                );
            }

            // NORMAL
            out_mesh.m_normals.resize(base_vertex + vcount, VG_Vec3(0.0f, 1.0f, 0.0f));
            const int64_t nrm_acc_idx = detail::glb_io::extractIntTopLevel(attr_obj, "NORMAL", -1);
            if (nrm_acc_idx >= 0 && static_cast<VG_Size>(nrm_acc_idx) < accessors.size()) {
                const auto& acc = accessors[static_cast<VG_Size>(nrm_acc_idx)];
                if (acc.m_component_type == 5126u && acc.m_count >= vcount &&
                    acc.m_buffer_view >= 0 && static_cast<VG_Size>(acc.m_buffer_view) < buffer_views.size()) {
                    const auto& bv = buffer_views[static_cast<VG_Size>(acc.m_buffer_view)];
                    const VG_Size stride = (bv.m_byte_stride >= 12) ? bv.m_byte_stride : 12;
                    const VG_Size base = bv.m_byte_offset + acc.m_byte_offset;
                    if (base + (vcount - 1) * stride + 12 <= bin_len) {
                        any_normals = true;
                        for (VG_Size i = 0; i < vcount; ++i) {
                            const uint8_t* p = bin_ptr + base + i * stride;
                            out_mesh.m_normals[base_vertex + i] = VG_Vec3(
                                detail::glb_io::readF32LE(p + 0),
                                detail::glb_io::readF32LE(p + 4),
                                detail::glb_io::readF32LE(p + 8)
                            );
                        }
                    }
                }
            }

            // TEXCOORD_0
            out_mesh.m_uvs.resize(base_vertex + vcount, VG_Vec2(0.0f));
            const int64_t uv_acc_idx = detail::glb_io::extractIntTopLevel(attr_obj, "TEXCOORD_0", -1);
            if (uv_acc_idx >= 0 && static_cast<VG_Size>(uv_acc_idx) < accessors.size()) {
                const auto& acc = accessors[static_cast<VG_Size>(uv_acc_idx)];
                if (acc.m_component_type == 5126u && acc.m_count >= vcount &&
                    acc.m_buffer_view >= 0 && static_cast<VG_Size>(acc.m_buffer_view) < buffer_views.size()) {
                    const auto& bv = buffer_views[static_cast<VG_Size>(acc.m_buffer_view)];
                    const VG_Size stride = (bv.m_byte_stride >= 8) ? bv.m_byte_stride : 8;
                    const VG_Size base = bv.m_byte_offset + acc.m_byte_offset;
                    if (base + (vcount - 1) * stride + 8 <= bin_len) {
                        any_uvs = true;
                        for (VG_Size i = 0; i < vcount; ++i) {
                            const uint8_t* p = bin_ptr + base + i * stride;
                            out_mesh.m_uvs[base_vertex + i] = VG_Vec2(
                                detail::glb_io::readF32LE(p + 0),
                                detail::glb_io::readF32LE(p + 4)
                            );
                        }
                    }
                }
            }

            // TANGENT (opcional)
            const int64_t tan_acc_idx = detail::glb_io::extractIntTopLevel(attr_obj, "TANGENT", -1);
            if (tan_acc_idx >= 0 && static_cast<VG_Size>(tan_acc_idx) < accessors.size()) {
                const auto& acc = accessors[static_cast<VG_Size>(tan_acc_idx)];
                if (acc.m_component_type == 5126u && acc.m_count >= vcount &&
                    acc.m_buffer_view >= 0 && static_cast<VG_Size>(acc.m_buffer_view) < buffer_views.size()) {
                    const auto& bv = buffer_views[static_cast<VG_Size>(acc.m_buffer_view)];
                    const VG_Size stride = (bv.m_byte_stride >= 16) ? bv.m_byte_stride : 16;
                    const VG_Size base = bv.m_byte_offset + acc.m_byte_offset;
                    if (base + (vcount - 1) * stride + 16 <= bin_len) {
                        any_tangents = true;
                        out_mesh.m_tangents.resize(base_vertex + vcount, VG_Vec4(1.0f, 0.0f, 0.0f, 1.0f));
                        for (VG_Size i = 0; i < vcount; ++i) {
                            const uint8_t* p = bin_ptr + base + i * stride;
                            out_mesh.m_tangents[base_vertex + i] = VG_Vec4(
                                detail::glb_io::readF32LE(p + 0),
                                detail::glb_io::readF32LE(p + 4),
                                detail::glb_io::readF32LE(p + 8),
                                detail::glb_io::readF32LE(p + 12)
                            );
                        }
                    }
                }
            }

            // JOINTS_0 y WEIGHTS_0
            out_mesh.m_joint_indices.resize(base_vertex + vcount, VG_UVec4(0u));
            out_mesh.m_joint_weights.resize(base_vertex + vcount, VG_Vec4(1.0f, 0.0f, 0.0f, 0.0f));
            const int64_t j_acc_idx = detail::glb_io::extractIntTopLevel(attr_obj, "JOINTS_0", -1);
            const int64_t w_acc_idx = detail::glb_io::extractIntTopLevel(attr_obj, "WEIGHTS_0", -1);
            if (j_acc_idx >= 0 && w_acc_idx >= 0 &&
                static_cast<VG_Size>(j_acc_idx) < accessors.size() &&
                static_cast<VG_Size>(w_acc_idx) < accessors.size()) {
                const auto& j_acc = accessors[static_cast<VG_Size>(j_acc_idx)];
                const auto& w_acc = accessors[static_cast<VG_Size>(w_acc_idx)];
                if (j_acc.m_count >= vcount && w_acc.m_count >= vcount &&
                    j_acc.m_buffer_view >= 0 && w_acc.m_buffer_view >= 0 &&
                    static_cast<VG_Size>(j_acc.m_buffer_view) < buffer_views.size() &&
                    static_cast<VG_Size>(w_acc.m_buffer_view) < buffer_views.size()) {
                    const auto& j_bv = buffer_views[static_cast<VG_Size>(j_acc.m_buffer_view)];
                    const auto& w_bv = buffer_views[static_cast<VG_Size>(w_acc.m_buffer_view)];
                    const VG_Size j_elem = (j_acc.m_component_type == 5121u) ? 4 : 8;
                    const VG_Size j_stride = (j_bv.m_byte_stride >= j_elem) ? j_bv.m_byte_stride : j_elem;
                    const VG_Size j_base = j_bv.m_byte_offset + j_acc.m_byte_offset;

                    const VG_Size w_elem = (w_acc.m_component_type == 5121u) ? 4
                                         : (w_acc.m_component_type == 5123u) ? 8 : 16;
                    const VG_Size w_stride = (w_bv.m_byte_stride >= w_elem) ? w_bv.m_byte_stride : w_elem;
                    const VG_Size w_base = w_bv.m_byte_offset + w_acc.m_byte_offset;

                    if (j_base + (vcount - 1) * j_stride + j_elem <= bin_len &&
                        w_base + (vcount - 1) * w_stride + w_elem <= bin_len) {
                        any_skinning = true;
                        for (VG_Size i = 0; i < vcount; ++i) {
                            const uint8_t* jp = bin_ptr + j_base + i * j_stride;
                            if (j_acc.m_component_type == 5121u) {
                                out_mesh.m_joint_indices[base_vertex + i] = VG_UVec4(jp[0], jp[1], jp[2], jp[3]);
                            } else if (j_acc.m_component_type == 5123u) {
                                out_mesh.m_joint_indices[base_vertex + i] = VG_UVec4(
                                    detail::glb_io::readU16LE(jp + 0),
                                    detail::glb_io::readU16LE(jp + 2),
                                    detail::glb_io::readU16LE(jp + 4),
                                    detail::glb_io::readU16LE(jp + 6)
                                );
                            }

                            const uint8_t* wp = bin_ptr + w_base + i * w_stride;
                            VG_Vec4 w(0.0f);
                            if (w_acc.m_component_type == 5126u) {
                                w = VG_Vec4(
                                    detail::glb_io::readF32LE(wp + 0),
                                    detail::glb_io::readF32LE(wp + 4),
                                    detail::glb_io::readF32LE(wp + 8),
                                    detail::glb_io::readF32LE(wp + 12)
                                );
                            } else if (w_acc.m_component_type == 5121u) {
                                w = VG_Vec4(wp[0], wp[1], wp[2], wp[3]) / 255.0f;
                            } else if (w_acc.m_component_type == 5123u) {
                                w = VG_Vec4(
                                    detail::glb_io::readU16LE(wp + 0),
                                    detail::glb_io::readU16LE(wp + 2),
                                    detail::glb_io::readU16LE(wp + 4),
                                    detail::glb_io::readU16LE(wp + 6)
                                ) / 65535.0f;
                            }
                            const VG_Real sum = w.x + w.y + w.z + w.w;
                            if (sum > 1e-6f) {
                                w /= sum;
                            }
                            out_mesh.m_joint_weights[base_vertex + i] = w;
                        }
                    }
                }
            }

            // Índices y SubMesh
            const VG_Index idx_offset = static_cast<VG_Index>(out_mesh.m_indices.size());
            const int64_t idx_acc_idx = detail::glb_io::extractIntTopLevel(prim_obj, "indices", -1);
            if (idx_acc_idx >= 0 && static_cast<VG_Size>(idx_acc_idx) < accessors.size()) {
                const auto& idx_acc = accessors[static_cast<VG_Size>(idx_acc_idx)];
                if (idx_acc.m_buffer_view >= 0 &&
                    static_cast<VG_Size>(idx_acc.m_buffer_view) < buffer_views.size()) {
                    const auto& idx_bv = buffer_views[static_cast<VG_Size>(idx_acc.m_buffer_view)];
                    const VG_Size idx_base = idx_bv.m_byte_offset + idx_acc.m_byte_offset;
                    out_mesh.m_indices.reserve(out_mesh.m_indices.size() + idx_acc.m_count);
                    if (idx_acc.m_component_type == 5121u && idx_base + idx_acc.m_count <= bin_len) {
                        for (VG_Size i = 0; i < idx_acc.m_count; ++i) {
                            out_mesh.m_indices.push_back(base_vertex + static_cast<VG_Index>(bin_ptr[idx_base + i]));
                        }
                    } else if (idx_acc.m_component_type == 5123u && idx_base + idx_acc.m_count * 2 <= bin_len) {
                        for (VG_Size i = 0; i < idx_acc.m_count; ++i) {
                            out_mesh.m_indices.push_back(base_vertex + static_cast<VG_Index>(detail::glb_io::readU16LE(bin_ptr + idx_base + i * 2)));
                        }
                    } else if (idx_acc.m_component_type == 5125u && idx_base + idx_acc.m_count * 4 <= bin_len) {
                        for (VG_Size i = 0; i < idx_acc.m_count; ++i) {
                            out_mesh.m_indices.push_back(base_vertex + detail::glb_io::readU32LE(bin_ptr + idx_base + i * 4));
                        }
                    }
                }
            } else {
                out_mesh.m_indices.reserve(out_mesh.m_indices.size() + vcount);
                for (VG_Size i = 0; i < vcount; ++i) {
                    out_mesh.m_indices.push_back(base_vertex + static_cast<VG_Index>(i));
                }
            }

            const VG_Index idx_count = static_cast<VG_Index>(out_mesh.m_indices.size()) - idx_offset;
            if (idx_count >= 3) {
                VG_SubMesh sub{};
                sub.m_index_offset = idx_offset;
                sub.m_index_count = idx_count;
                sub.m_material_index = static_cast<VG_SignedIndex>(detail::glb_io::extractIntTopLevel(prim_obj, "material", -1));
                out_mesh.m_submeshes.push_back(sub);
            }
        }
    }

    if (out_mesh.m_positions.empty() || out_mesh.m_indices.size() < 3) {
        return false;
    }

    if (!any_normals) {
        vg_computeSmoothNormals(out_mesh);
    }
    if (!any_uvs) {
        out_mesh.m_uvs.clear();
    }
    if (!any_tangents) {
        out_mesh.m_tangents.clear();
    } else if (out_mesh.m_tangents.size() < out_mesh.m_positions.size()) {
        out_mesh.m_tangents.resize(out_mesh.m_positions.size(), VG_Vec4(1.0f, 0.0f, 0.0f, 1.0f));
    }
    if (!any_skinning) {
        out_mesh.m_joint_indices.clear();
        out_mesh.m_joint_weights.clear();
    }

    return true;
}

// Cargador ligero de solo geometría (compatible con código previo de mallas/flexbodies)
inline bool vg_loadGlb(const std::string& path, VG_ObjMesh& out_mesh) {
    VG_GlbAsset asset;
    if (!vg_loadGlbAsset(path, asset)) {
        return false;
    }
    out_mesh.m_vertices = std::move(asset.m_mesh.m_positions);
    out_mesh.m_indices = std::move(asset.m_mesh.m_indices);
    return !out_mesh.m_vertices.empty() && out_mesh.m_indices.size() >= 3;
}

// Dispatcher unificado: soporta .glb (glTF 2.0 binario) y .obj (Wavefront).
inline bool vg_loadMesh(const std::string& path, VG_ObjMesh& out_mesh) {
    if (path.size() >= 4) {
        std::string tail = path.substr(path.size() - 4);
        std::transform(tail.begin(), tail.end(), tail.begin(), [](unsigned char c) {
            return static_cast<char>(std::tolower(c));
        });
        if (tail == ".glb") {
            return vg_loadGlb(path, out_mesh);
        }
    }
    return vg_loadObj(path, out_mesh);
}

} // namespace vg
