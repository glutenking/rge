#pragma once

#include "vg/vg_obj_loader.hpp"
#include "vg/vg_types.hpp"

#include <algorithm>
#include <cctype>
#include <cstdint>
#include <cstring>
#include <fstream>
#include <string>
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
};

inline bool extractSection(
    const std::string& content,
    const char* key,
    char open_ch,
    char close_ch,
    std::string& out_inner
) {
    const std::string pattern = std::string("\"") + key + "\"";
    size_t pos = content.find(pattern);
    if (pos == std::string::npos) return false;
    pos = content.find(':', pos + pattern.size());
    if (pos == std::string::npos) return false;
    while (pos + 1 < content.size() && std::isspace(static_cast<unsigned char>(content[pos + 1]))) {
        ++pos;
    }
    if (pos + 1 >= content.size() || content[pos + 1] != open_ch) return false;

    const size_t start = pos + 1;
    int depth = 0;
    bool in_str = false;
    for (size_t i = start; i < content.size(); ++i) {
        const char ch = content[i];
        if (ch == '"' && (i == 0 || content[i - 1] != '\\')) {
            in_str = !in_str;
            continue;
        }
        if (in_str) continue;
        if (ch == open_ch) {
            ++depth;
        } else if (ch == close_ch) {
            --depth;
            if (depth == 0) {
                out_inner = content.substr(start + 1, i - start - 1);
                return true;
            }
        }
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

inline int64_t extractIntTopLevel(const std::string& obj, const char* key, int64_t fallback) {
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
                if (p == std::string::npos) return fallback;
                ++p;
                while (p < obj.size() && std::isspace(static_cast<unsigned char>(obj[p]))) ++p;
                try {
                    return std::stoll(obj.substr(p));
                } catch (...) {
                    return fallback;
                }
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
    return fallback;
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

} // namespace glb_io
} // namespace detail

// Cargador puro C++20 de mallas binarias glTF 2.0 (.glb) sin dependencias externas.
inline bool vg_loadGlb(const std::string& path, VG_ObjMesh& out_mesh) {
    std::ifstream in(path, std::ios::binary | std::ios::ate);
    if (!in.is_open()) {
        return false;
    }
    const std::streamsize file_size = in.tellg();
    if (file_size < 20) {
        return false;
    }
    in.seekg(0, std::ios::beg);

    std::vector<uint8_t> data(static_cast<VG_Size>(file_size));
    if (!in.read(reinterpret_cast<char*>(data.data()), file_size)) {
        return false;
    }

    const uint32_t magic = detail::glb_io::readU32LE(data.data() + 0);
    const uint32_t version = detail::glb_io::readU32LE(data.data() + 4);
    const uint32_t total_len = detail::glb_io::readU32LE(data.data() + 8);
    if (magic != 0x46546C67u || version != 2u || total_len > data.size()) {
        return false;
    }

    std::string json_text;
    const uint8_t* bin_ptr = nullptr;
    VG_Size bin_len = 0;

    VG_Size offset = 12;
    while (offset + 8 <= total_len) {
        const uint32_t chunk_len = detail::glb_io::readU32LE(data.data() + offset);
        const uint32_t chunk_type = detail::glb_io::readU32LE(data.data() + offset + 4);
        offset += 8;
        if (offset + chunk_len > total_len) {
            return false;
        }
        if (chunk_type == 0x4E4F534Au) { // "JSON"
            json_text.assign(reinterpret_cast<const char*>(data.data() + offset), chunk_len);
        } else if (chunk_type == 0x004E4942u) { // "BIN\0"
            bin_ptr = data.data() + offset;
            bin_len = chunk_len;
        }
        offset += chunk_len;
    }

    if (json_text.empty() || bin_ptr == nullptr || bin_len == 0) {
        return false;
    }

    std::vector<detail::glb_io::VG_GlbBufferView> buffer_views;
    std::string bv_sec;
    if (detail::glb_io::extractSection(json_text, "bufferViews", '[', ']', bv_sec)) {
        for (const std::string& obj : detail::glb_io::splitTopLevelObjects(bv_sec)) {
            detail::glb_io::VG_GlbBufferView bv{};
            bv.m_byte_offset = static_cast<VG_Size>(std::max<int64_t>(0, detail::glb_io::extractIntTopLevel(obj, "byteOffset", 0)));
            bv.m_byte_length = static_cast<VG_Size>(std::max<int64_t>(0, detail::glb_io::extractIntTopLevel(obj, "byteLength", 0)));
            bv.m_byte_stride = static_cast<VG_Size>(std::max<int64_t>(0, detail::glb_io::extractIntTopLevel(obj, "byteStride", 0)));
            buffer_views.push_back(bv);
        }
    }

    std::vector<detail::glb_io::VG_GlbAccessor> accessors;
    std::string acc_sec;
    if (detail::glb_io::extractSection(json_text, "accessors", '[', ']', acc_sec)) {
        for (const std::string& obj : detail::glb_io::splitTopLevelObjects(acc_sec)) {
            detail::glb_io::VG_GlbAccessor acc{};
            acc.m_buffer_view = static_cast<int32_t>(detail::glb_io::extractIntTopLevel(obj, "bufferView", -1));
            acc.m_byte_offset = static_cast<VG_Size>(std::max<int64_t>(0, detail::glb_io::extractIntTopLevel(obj, "byteOffset", 0)));
            acc.m_component_type = static_cast<uint32_t>(std::max<int64_t>(0, detail::glb_io::extractIntTopLevel(obj, "componentType", 0)));
            acc.m_count = static_cast<VG_Size>(std::max<int64_t>(0, detail::glb_io::extractIntTopLevel(obj, "count", 0)));
            accessors.push_back(acc);
        }
    }

    std::string meshes_sec;
    if (!detail::glb_io::extractSection(json_text, "meshes", '[', ']', meshes_sec)) {
        return false;
    }

    out_mesh.clear();

    for (const std::string& mesh_obj : detail::glb_io::splitTopLevelObjects(meshes_sec)) {
        std::string prims_sec;
        if (!detail::glb_io::extractSection(mesh_obj, "primitives", '[', ']', prims_sec)) {
            continue;
        }
        for (const std::string& prim_obj : detail::glb_io::splitTopLevelObjects(prims_sec)) {
            std::string attr_obj;
            if (!detail::glb_io::extractSection(prim_obj, "attributes", '{', '}', attr_obj)) {
                continue;
            }
            const int64_t pos_acc_idx = detail::glb_io::extractIntTopLevel(std::string("{") + attr_obj + "}", "POSITION", -1);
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

            const VG_Index base_vertex = static_cast<VG_Index>(out_mesh.m_vertices.size());
            out_mesh.m_vertices.reserve(out_mesh.m_vertices.size() + pos_acc.m_count);
            for (VG_Size i = 0; i < pos_acc.m_count; ++i) {
                const uint8_t* p = bin_ptr + pos_base + i * pos_stride;
                out_mesh.m_vertices.emplace_back(
                    detail::glb_io::readF32LE(p + 0),
                    detail::glb_io::readF32LE(p + 4),
                    detail::glb_io::readF32LE(p + 8)
                );
            }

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
                out_mesh.m_indices.reserve(out_mesh.m_indices.size() + pos_acc.m_count);
                for (VG_Size i = 0; i < pos_acc.m_count; ++i) {
                    out_mesh.m_indices.push_back(base_vertex + static_cast<VG_Index>(i));
                }
            }
        }
    }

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
