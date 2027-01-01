#pragma once

#include "vg/vg_asset_types.hpp"
#include "vg/vg_obj_loader.hpp"
#include "vg/vg_types.hpp"

#include <algorithm>
#include <cctype>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <string>
#include <unordered_map>
#include <vector>

namespace vg {

namespace detail {
namespace glb_io {

struct VG_GlbBufferView {
    int32_t m_buffer = 0;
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
    bool m_has_sparse = false;
};

inline bool checkRange(VG_Size offset, VG_Size count, VG_Size stride, VG_Size elem_size, VG_Size limit) {
    if (offset > limit || elem_size > limit - offset) return false;
    if (count == 0) return true;
    const VG_Size avail = limit - offset - elem_size;
    if (stride > 0 && (count - 1) > avail / stride) return false;
    return true;
}

// Avanza desde la comilla inicial '"' respetando escapes (incluyendo "\\")
inline bool skipQuotedString(const std::string& s, size_t start, size_t& out_end) {
    if (start >= s.size() || s[start] != '"') return false;
    bool escaped = false;
    for (size_t i = start + 1; i < s.size(); ++i) {
        const char ch = s[i];
        if (escaped) {
            escaped = false;
            continue;
        }
        if (ch == '\\') {
            escaped = true;
            continue;
        }
        if (ch == '"') {
            out_end = i + 1;
            return true;
        }
    }
    return false;
}

inline bool readQuotedStringDecoded(const std::string& s, size_t start, std::string& out_str, size_t& out_end) {
    if (start >= s.size() || s[start] != '"') return false;
    out_str.clear();
    for (size_t i = start + 1; i < s.size(); ++i) {
        const char ch = s[i];
        if (ch == '\\' && i + 1 < s.size()) {
            const char nx = s[++i];
            switch (nx) {
                case '"':  out_str.push_back('"'); break;
                case '\\': out_str.push_back('\\'); break;
                case '/':  out_str.push_back('/'); break;
                case 'b':  out_str.push_back('\b'); break;
                case 'f':  out_str.push_back('\f'); break;
                case 'n':  out_str.push_back('\n'); break;
                case 'r':  out_str.push_back('\r'); break;
                case 't':  out_str.push_back('\t'); break;
                case 'u':
                    if (i + 4 < s.size()) {
                        char hex[5] = { s[i + 1], s[i + 2], s[i + 3], s[i + 4], '\0' };
                        const unsigned long cp = std::strtoul(hex, nullptr, 16);
                        out_str.push_back(cp < 128 ? static_cast<char>(cp) : '?');
                        i += 4;
                    }
                    break;
                default: out_str.push_back(nx); break;
            }
        } else if (ch == '"') {
            out_end = i + 1;
            return true;
        } else {
            out_str.push_back(ch);
        }
    }
    return false;
}

// Busca una clave de primer nivel verificando que le siga exclusivamente ':' (nunca coincide con valores string)
inline bool findValuePosTopLevel(const std::string& obj, const char* key, size_t& out_pos) {
    const std::string target(key);
    int brace_depth = 0;
    int bracket_depth = 0;
    size_t i = 0;

    while (i < obj.size()) {
        const char ch = obj[i];
        if (ch == '"') {
            std::string str;
            size_t end_i = i + 1;
            if (!readQuotedStringDecoded(obj, i, str, end_i)) {
                return false;
            }
            if (brace_depth <= 1 && bracket_depth == 0 && str == target) {
                size_t p = end_i;
                while (p < obj.size() && std::isspace(static_cast<unsigned char>(obj[p]))) ++p;
                if (p < obj.size() && obj[p] == ':') {
                    ++p;
                    while (p < obj.size() && std::isspace(static_cast<unsigned char>(obj[p]))) ++p;
                    if (p < obj.size()) {
                        out_pos = p;
                        return true;
                    }
                }
            }
            i = end_i;
            continue;
        }
        if (ch == '{') ++brace_depth;
        else if (ch == '}') --brace_depth;
        else if (ch == '[') ++bracket_depth;
        else if (ch == ']') --bracket_depth;
        ++i;
    }
    return false;
}

inline bool extractSectionTopLevel(
    const std::string& content,
    const char* key,
    char open_ch,
    char close_ch,
    std::string& out_inner
) {
    size_t p = 0;
    if (!findValuePosTopLevel(content, key, p)) return false;
    if (p >= content.size() || content[p] != open_ch) return false;

    int depth = 0;
    size_t j = p;
    while (j < content.size()) {
        const char cj = content[j];
        if (cj == '"') {
            size_t end_j = j + 1;
            if (!skipQuotedString(content, j, end_j)) return false;
            j = end_j;
            continue;
        }
        if (cj == open_ch) {
            ++depth;
        } else if (cj == close_ch) {
            --depth;
            if (depth == 0) {
                out_inner = content.substr(p + 1, j - p - 1);
                return true;
            }
        }
        ++j;
    }
    return false;
}

inline std::vector<std::string> splitTopLevelObjects(const std::string& array_inner) {
    std::vector<std::string> items;
    int brace_depth = 0;
    int bracket_depth = 0;
    size_t obj_start = std::string::npos;

    size_t i = 0;
    while (i < array_inner.size()) {
        const char ch = array_inner[i];
        if (ch == '"') {
            size_t end_i = i + 1;
            if (!skipQuotedString(array_inner, i, end_i)) break;
            i = end_i;
            continue;
        }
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
        ++i;
    }
    return items;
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
    if (end_ptr == obj.c_str() + p || !std::isfinite(val)) return fallback;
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
    std::string out;
    size_t end_p = p;
    if (!readQuotedStringDecoded(obj, p, out, end_p)) return fallback;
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
        if (end_ptr == cur || !std::isfinite(v)) break;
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
    if (magic != 0x46546C67u || version != 2u || total_len < 20u || total_len > out_file_data.size()) {
        return false;
    }

    out_json.clear();
    out_bin_ptr = nullptr;
    out_bin_len = 0;

    VG_Size offset = 12;
    bool first_chunk = true;
    while (offset < total_len) {
        if (total_len - offset < 8u) return false; // Cabecera truncada
        const uint32_t chunk_len = readU32LE(out_file_data.data() + offset);
        const uint32_t chunk_type = readU32LE(out_file_data.data() + offset + 4);
        offset += 8;
        if (chunk_len > total_len - offset) return false;
        if (first_chunk) {
            if (chunk_type != 0x4E4F534Au) return false; // Primer chunk glTF 2.0 debe ser JSON
            first_chunk = false;
        }
        if (chunk_type == 0x4E4F534Au && out_json.empty()) {
            out_json.assign(reinterpret_cast<const char*>(out_file_data.data() + offset), chunk_len);
        } else if (chunk_type == 0x004E4942u && out_bin_ptr == nullptr) {
            out_bin_ptr = out_file_data.data() + offset;
            out_bin_len = chunk_len;
        }
        offset += chunk_len;
    }

    return !out_json.empty() && out_bin_ptr != nullptr && out_bin_len > 0;
}

inline bool decodeBase64(const std::string& b64, std::vector<uint8_t>& out_bytes) {
    out_bytes.clear();
    out_bytes.reserve((b64.size() * 3u) / 4u);
    uint32_t accum = 0;
    int bits = 0;
    for (unsigned char ch : b64) {
        if (std::isspace(ch)) continue;
        if (ch == '=') break;
        int val = -1;
        if (ch >= 'A' && ch <= 'Z') val = static_cast<int>(ch - 'A');
        else if (ch >= 'a' && ch <= 'z') val = static_cast<int>(ch - 'a') + 26;
        else if (ch >= '0' && ch <= '9') val = static_cast<int>(ch - '0') + 52;
        else if (ch == '+' || ch == '-') val = 62;
        else if (ch == '/' || ch == '_') val = 63;
        else return false;

        accum = (accum << 6) | static_cast<uint32_t>(val);
        bits += 6;
        if (bits >= 8) {
            bits -= 8;
            out_bytes.push_back(static_cast<uint8_t>((accum >> bits) & 0xFFu));
        }
    }
    return true;
}

inline std::string decodePercentUri(const std::string& uri) {
    std::string out;
    out.reserve(uri.size());
    for (size_t i = 0; i < uri.size(); ++i) {
        if (uri[i] == '%' && i + 2 < uri.size() &&
            std::isxdigit(static_cast<unsigned char>(uri[i + 1])) &&
            std::isxdigit(static_cast<unsigned char>(uri[i + 2]))) {
            char hex[3] = {uri[i + 1], uri[i + 2], '\0'};
            out.push_back(static_cast<char>(std::strtoul(hex, nullptr, 16)));
            i += 2;
        } else {
            out.push_back(uri[i]);
        }
    }
    return out;
}

inline std::string inferImageMimeFromUri(const std::string& uri) {
    std::string ext = std::filesystem::path(uri).extension().string();
    std::transform(ext.begin(), ext.end(), ext.begin(), [](unsigned char c) {
        return static_cast<char>(std::tolower(c));
    });
    if (ext == ".jpg" || ext == ".jpeg") return "image/jpeg";
    if (ext == ".webp") return "image/webp";
    return "image/png";
}

inline bool resolveUriBytes(
    const std::string& uri,
    const std::filesystem::path& base_dir,
    std::vector<uint8_t>& out_bytes,
    std::string* out_mime = nullptr
) {
    out_bytes.clear();
    if (uri.empty()) return false;

    if (uri.compare(0, 5, "data:") == 0) {
        const size_t comma = uri.find(',');
        if (comma == std::string::npos) return false;
        const std::string header = uri.substr(5, comma - 5);
        const size_t semi = header.find(';');
        if (out_mime != nullptr && out_mime->empty()) {
            *out_mime = (semi == std::string::npos) ? header : header.substr(0, semi);
        }
        if (header.find("base64") == std::string::npos) {
            return false;
        }
        return decodeBase64(uri.substr(comma + 1), out_bytes);
    }

    const std::string decoded = decodePercentUri(uri);
    const std::filesystem::path rel_p = std::filesystem::path(decoded).lexically_normal();
    if (rel_p.empty() || rel_p.is_absolute()) {
        return false;
    }
    const std::string rel_str = rel_p.generic_string();
    if (rel_str == ".." || rel_str.compare(0, 3, "../") == 0) {
        return false;
    }

    const std::filesystem::path full_p = base_dir.empty() ? rel_p : (base_dir / rel_p);
    std::ifstream in(full_p, std::ios::binary | std::ios::ate);
    if (!in.is_open()) return false;
    const std::streamsize sz = in.tellg();
    if (sz <= 0) return false;
    in.seekg(0, std::ios::beg);
    out_bytes.resize(static_cast<VG_Size>(sz));
    if (!in.read(reinterpret_cast<char*>(out_bytes.data()), sz)) {
        out_bytes.clear();
        return false;
    }
    if (out_mime != nullptr && out_mime->empty()) {
        *out_mime = inferImageMimeFromUri(decoded);
    }
    return true;
}

inline bool loadGlbOrGltfData(
    const std::string& path,
    std::vector<uint8_t>& out_storage,
    std::string& out_json,
    const uint8_t*& out_bin_ptr,
    std::vector<VG_Size>& out_buf_offsets,
    std::vector<VG_Size>& out_buf_lengths,
    std::filesystem::path& out_base_dir
) {
    out_storage.clear();
    out_json.clear();
    out_bin_ptr = nullptr;
    out_buf_offsets.clear();
    out_buf_lengths.clear();
    out_base_dir = std::filesystem::path(path).parent_path();

    std::ifstream in(path, std::ios::binary | std::ios::ate);
    if (!in.is_open()) return false;
    const std::streamsize file_size = in.tellg();
    if (file_size < 16) return false;
    in.seekg(0, std::ios::beg);

    std::vector<uint8_t> raw(static_cast<VG_Size>(file_size));
    if (!in.read(reinterpret_cast<char*>(raw.data()), file_size)) return false;

    // Camino rápido: binario .glb (magic "glTF" = 0x46546C67)
    if (raw.size() >= 4u && readU32LE(raw.data()) == 0x46546C67u) {
        const uint8_t* glb_bin = nullptr;
        VG_Size glb_bin_len = 0;
        if (!readGlbChunks(path, out_storage, out_json, glb_bin, glb_bin_len)) {
            return false;
        }
        out_bin_ptr = glb_bin;
        out_buf_offsets.push_back(0u);
        out_buf_lengths.push_back(glb_bin_len);
        return true;
    }

    // Camino JSON .gltf (con buffers externos .bin o data:...;base64,...)
    size_t start_off = 0;
    if (raw.size() >= 3u && raw[0] == 0xEFu && raw[1] == 0xBBu && raw[2] == 0xBFu) {
        start_off = 3u; // UTF-8 BOM
    }
    out_json.assign(reinterpret_cast<const char*>(raw.data() + start_off), raw.size() - start_off);

    std::string asset_sec;
    if (!extractSectionTopLevel(out_json, "asset", '{', '}', asset_sec)) {
        return false;
    }

    std::string bufs_sec;
    if (extractSectionTopLevel(out_json, "buffers", '[', ']', bufs_sec)) {
        for (const std::string& bobj : splitTopLevelObjects(bufs_sec)) {
            const std::string uri = extractStringTopLevel(bobj, "uri", "");
            const VG_Size decl_len = static_cast<VG_Size>(std::max<int64_t>(0, extractIntTopLevel(bobj, "byteLength", 0)));
            std::vector<uint8_t> chunk;
            if (!resolveUriBytes(uri, out_base_dir, chunk, nullptr)) {
                return false;
            }
            if (decl_len > 0 && chunk.size() < decl_len) {
                return false;
            }
            while ((out_storage.size() & 3u) != 0u) {
                out_storage.push_back(0u);
            }
            const VG_Size off = out_storage.size();
            out_storage.insert(out_storage.end(), chunk.begin(), chunk.end());
            out_buf_offsets.push_back(off);
            out_buf_lengths.push_back(chunk.size());
        }
    }

    if (out_storage.empty()) {
        return false;
    }
    out_bin_ptr = out_storage.data();
    return true;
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
    out_asset.clear();
    std::vector<uint8_t> data;
    std::string json_text;
    const uint8_t* bin_ptr = nullptr;
    std::vector<VG_Size> buf_offsets;
    std::vector<VG_Size> buf_lengths;
    std::filesystem::path asset_base_dir;
    if (!detail::glb_io::loadGlbOrGltfData(path, data, json_text, bin_ptr, buf_offsets, buf_lengths, asset_base_dir)) {
        return false;
    }

    out_asset.m_source_path = path;

    // 1. BufferViews
    std::vector<detail::glb_io::VG_GlbBufferView> buffer_views;
    std::string bv_sec;
    if (detail::glb_io::extractSectionTopLevel(json_text, "bufferViews", '[', ']', bv_sec)) {
        for (const std::string& obj : detail::glb_io::splitTopLevelObjects(bv_sec)) {
            detail::glb_io::VG_GlbBufferView bv{};
            bv.m_buffer = static_cast<int32_t>(detail::glb_io::extractIntTopLevel(obj, "buffer", 0));
            bv.m_byte_offset = static_cast<VG_Size>(std::max<int64_t>(0, detail::glb_io::extractIntTopLevel(obj, "byteOffset", 0)));
            bv.m_byte_length = static_cast<VG_Size>(std::max<int64_t>(0, detail::glb_io::extractIntTopLevel(obj, "byteLength", 0)));
            bv.m_byte_stride = static_cast<VG_Size>(std::max<int64_t>(0, detail::glb_io::extractIntTopLevel(obj, "byteStride", 0)));
            buffer_views.push_back(bv);
        }
    }

    auto validBv = [&](int32_t bv_idx, VG_Size acc_offset, VG_Size count, VG_Size elem_size, VG_Size& out_base, VG_Size& out_stride) -> bool {
        if (bv_idx < 0 || static_cast<VG_Size>(bv_idx) >= buffer_views.size()) return false;
        const auto& bv = buffer_views[static_cast<VG_Size>(bv_idx)];
        if (bv.m_buffer < 0 || static_cast<VG_Size>(bv.m_buffer) >= buf_lengths.size()) return false;
        const VG_Size blen = buf_lengths[static_cast<VG_Size>(bv.m_buffer)];
        const VG_Size boff = buf_offsets[static_cast<VG_Size>(bv.m_buffer)];
        if (bv.m_byte_offset > blen || bv.m_byte_length > blen - bv.m_byte_offset) return false;
        if (bv.m_byte_stride != 0 && bv.m_byte_stride < elem_size) return false;
        const VG_Size stride = (bv.m_byte_stride != 0) ? bv.m_byte_stride : elem_size;
        if (!detail::glb_io::checkRange(acc_offset, count, stride, elem_size, bv.m_byte_length)) return false;
        out_base = boff + bv.m_byte_offset + acc_offset;
        out_stride = stride;
        return true;
    };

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
            size_t sp_pos = 0;
            acc.m_has_sparse = detail::glb_io::findValuePosTopLevel(obj, "sparse", sp_pos);
            accessors.push_back(acc);
        }
    }

    // 3. Imágenes embebidas o externas (.gltf data URI / archivo relativo)
    std::string img_sec;
    if (detail::glb_io::extractSectionTopLevel(json_text, "images", '[', ']', img_sec)) {
        for (const std::string& obj : detail::glb_io::splitTopLevelObjects(img_sec)) {
            VG_EmbeddedImage img{};
            img.m_name = detail::glb_io::extractStringTopLevel(obj, "name", "");
            img.m_mime_type = detail::glb_io::extractStringTopLevel(obj, "mimeType", "");
            const int64_t bv_idx = detail::glb_io::extractIntTopLevel(obj, "bufferView", -1);
            if (bv_idx >= 0 && static_cast<VG_Size>(bv_idx) < buffer_views.size()) {
                const auto& bv = buffer_views[static_cast<VG_Size>(bv_idx)];
                if (bv.m_buffer >= 0 && static_cast<VG_Size>(bv.m_buffer) < buf_lengths.size()) {
                    const VG_Size blen = buf_lengths[static_cast<VG_Size>(bv.m_buffer)];
                    const VG_Size boff = buf_offsets[static_cast<VG_Size>(bv.m_buffer)];
                    if (bv.m_byte_offset <= blen && bv.m_byte_length <= blen - bv.m_byte_offset) {
                        img.m_bytes.assign(
                            bin_ptr + boff + bv.m_byte_offset,
                            bin_ptr + boff + bv.m_byte_offset + bv.m_byte_length
                        );
                    }
                }
            } else {
                const std::string uri = detail::glb_io::extractStringTopLevel(obj, "uri", "");
                if (!uri.empty()) {
                    detail::glb_io::resolveUriBytes(uri, asset_base_dir, img.m_bytes, &img.m_mime_type);
                    if (img.m_name.empty() && uri.compare(0, 5, "data:") != 0) {
                        img.m_name = std::filesystem::path(detail::glb_io::decodePercentUri(uri)).stem().string();
                    }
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

    // 5. Materiales PBR (defaults glTF 2.0: metallic=1, roughness=1 cuando se omite)
    std::string mat_sec;
    if (detail::glb_io::extractSectionTopLevel(json_text, "materials", '[', ']', mat_sec)) {
        for (const std::string& obj : detail::glb_io::splitTopLevelObjects(mat_sec)) {
            VG_PbrMaterial mat{};
            mat.m_name = detail::glb_io::extractStringTopLevel(obj, "name", "Material");
            mat.m_double_sided = detail::glb_io::extractBoolTopLevel(obj, "doubleSided", false);
            mat.m_metallic_factor = 1.0f;
            mat.m_roughness_factor = 1.0f;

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

    // 6. Nodos de escena y jerarquía (con protección contra auto-padres y ciclos)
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
                const VG_Quat raw_q(rot[3], rot[0], rot[1], rot[2]);
                const VG_Real ql2 = glm::dot(raw_q, raw_q);
                node.m_rotation = (std::isfinite(ql2) && ql2 > 1e-8f)
                    ? (raw_q / std::sqrt(ql2))
                    : VG_Quat(1.0f, 0.0f, 0.0f, 0.0f);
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
        const VG_Size n_nodes = out_asset.m_nodes.size();
        for (VG_Size i = 0; i < n_nodes; ++i) {
            for (VG_Index child : out_asset.m_nodes[i].m_children) {
                if (child < n_nodes && child != static_cast<VG_Index>(i)) {
                    out_asset.m_nodes[child].m_parent = static_cast<VG_SignedIndex>(i);
                }
            }
        }
    }

    auto computeNodeWorldMatrix = [&](VG_Index node_idx) -> VG_Mat4 {
        VG_Mat4 world(1.0f);
        VG_SignedIndex cur = static_cast<VG_SignedIndex>(node_idx);
        const VG_Size limit = out_asset.m_nodes.size();
        for (VG_Size step = 0; step < limit && cur >= 0 && static_cast<VG_Size>(cur) < limit; ++step) {
            world = out_asset.m_nodes[static_cast<VG_Size>(cur)].localTransform() * world;
            cur = out_asset.m_nodes[static_cast<VG_Size>(cur)].m_parent;
        }
        return world;
    };

    // 7. Esqueleto (Armature) desde skins[0] (incluyendo transforms de ancestros no-joint de Blender)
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
                const VG_Size n = std::min(joint_nodes.size(), ibm_acc.m_count);
                VG_Size base = 0, stride = 0;
                if (ibm_acc.m_component_type == 5126u && !ibm_acc.m_has_sparse &&
                    (ibm_acc.m_type.empty() || ibm_acc.m_type == "MAT4") &&
                    validBv(ibm_acc.m_buffer_view, ibm_acc.m_byte_offset, n, 64, base, stride)) {
                    for (VG_Size i = 0; i < n; ++i) {
                        std::memcpy(&inv_binds[i][0][0], bin_ptr + base + i * stride, 64);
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
                        } else {
                            // Ancestro no-joint (ej. nodo Armature en Blender con escala 0.01 o rotación 90° X)
                            const VG_Mat4 anc = computeNodeWorldMatrix(static_cast<VG_Index>(node.m_parent));
                            bone.m_rest_local_matrix = anc * bone.m_rest_local_matrix;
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

    // 8. Mallas y primitivas (respetando transform de nodos para mallas no-skinned y modos TRIANGLES/STRIP/FAN)
    std::string meshes_sec;
    if (!detail::glb_io::extractSectionTopLevel(json_text, "meshes", '[', ']', meshes_sec)) {
        out_asset.clear();
        return false;
    }
    const auto mesh_objs = detail::glb_io::splitTopLevelObjects(meshes_sec);

    VG_SkinnedMesh& out_mesh = out_asset.m_mesh;
    bool any_normals = false;
    bool any_uvs = false;
    bool any_colors = false;
    bool all_have_tangents = true;
    bool any_tangents = false;
    bool any_skinning = false;
    bool any_prim_appended = false;

    auto appendMeshWithTransform = [&](const std::string& mesh_obj, const VG_Mat4& xform, bool apply_xform) {
        std::string prims_sec;
        if (!detail::glb_io::extractSectionTopLevel(mesh_obj, "primitives", '[', ']', prims_sec)) {
            return;
        }
        const glm::mat3 m3(xform);
        const VG_Real det = apply_xform ? glm::determinant(m3) : 1.0f;
        const bool flip_wind = (det < 0.0f);
        const glm::mat3 nrm_mat = (apply_xform && std::abs(det) > 1e-8f) ? glm::transpose(glm::inverse(m3)) : glm::mat3(1.0f);

        for (const std::string& prim_obj : detail::glb_io::splitTopLevelObjects(prims_sec)) {
            const int64_t mode = detail::glb_io::extractIntTopLevel(prim_obj, "mode", 4);
            if (mode < 4 || mode > 6) {
                continue; // Ignorar POINTS/LINES/LINE_LOOP/LINE_STRIP
            }

            std::string attr_inner;
            if (!detail::glb_io::extractSectionTopLevel(prim_obj, "attributes", '{', '}', attr_inner)) {
                continue;
            }
            const std::string attr_obj = std::string("{") + attr_inner + "}";

            const int64_t pos_acc_idx = detail::glb_io::extractIntTopLevel(attr_obj, "POSITION", -1);
            if (pos_acc_idx < 0 || static_cast<VG_Size>(pos_acc_idx) >= accessors.size()) continue;
            const auto& pos_acc = accessors[static_cast<VG_Size>(pos_acc_idx)];
            if (pos_acc.m_component_type != 5126u || pos_acc.m_has_sparse || pos_acc.m_count == 0 ||
                (!pos_acc.m_type.empty() && pos_acc.m_type != "VEC3")) {
                continue;
            }
            VG_Size pos_base = 0, pos_stride = 0;
            if (!validBv(pos_acc.m_buffer_view, pos_acc.m_byte_offset, pos_acc.m_count, 12, pos_base, pos_stride)) {
                continue;
            }
            const VG_Size vcount = pos_acc.m_count;

            // Validar y construir índices ANTES de añadir vértices (evita vértices huérfanos)
            std::vector<VG_Index> raw_indices;
            const int64_t idx_acc_idx = detail::glb_io::extractIntTopLevel(prim_obj, "indices", -1);
            if (idx_acc_idx >= 0) {
                if (static_cast<VG_Size>(idx_acc_idx) >= accessors.size()) continue;
                const auto& idx_acc = accessors[static_cast<VG_Size>(idx_acc_idx)];
                if (idx_acc.m_has_sparse || (!idx_acc.m_type.empty() && idx_acc.m_type != "SCALAR")) continue;
                const VG_Size elem_sz = (idx_acc.m_component_type == 5121u) ? 1
                                      : (idx_acc.m_component_type == 5123u) ? 2
                                      : (idx_acc.m_component_type == 5125u) ? 4 : 0;
                if (elem_sz == 0) continue;
                VG_Size ibase = 0, istride = 0;
                if (!validBv(idx_acc.m_buffer_view, idx_acc.m_byte_offset, idx_acc.m_count, elem_sz, ibase, istride)) continue;
                raw_indices.reserve(idx_acc.m_count);
                bool idx_ok = true;
                for (VG_Size i = 0; i < idx_acc.m_count; ++i) {
                    const uint8_t* ptr = bin_ptr + ibase + i * istride;
                    const uint32_t v = (elem_sz == 1) ? ptr[0]
                                     : (elem_sz == 2) ? detail::glb_io::readU16LE(ptr)
                                     : detail::glb_io::readU32LE(ptr);
                    if (v >= vcount) { idx_ok = false; break; }
                    raw_indices.push_back(static_cast<VG_Index>(v));
                }
                if (!idx_ok) continue;
            } else {
                raw_indices.resize(vcount);
                for (VG_Size i = 0; i < vcount; ++i) raw_indices[i] = static_cast<VG_Index>(i);
            }

            // Convertir TRIANGLE_STRIP / TRIANGLE_FAN a lista de triángulos
            std::vector<VG_Index> tri_indices;
            if (mode == 4) {
                const VG_Size usable = (raw_indices.size() / 3) * 3;
                tri_indices.assign(raw_indices.begin(), raw_indices.begin() + static_cast<std::ptrdiff_t>(usable));
            } else if (mode == 5 && raw_indices.size() >= 3) {
                for (VG_Size i = 0; i + 2 < raw_indices.size(); ++i) {
                    const VG_Index a = raw_indices[i];
                    const VG_Index b = (i & 1) ? raw_indices[i + 2] : raw_indices[i + 1];
                    const VG_Index c = (i & 1) ? raw_indices[i + 1] : raw_indices[i + 2];
                    if (a != b && b != c && a != c) {
                        tri_indices.push_back(a);
                        tri_indices.push_back(b);
                        tri_indices.push_back(c);
                    }
                }
            } else if (mode == 6 && raw_indices.size() >= 3) {
                for (VG_Size i = 1; i + 1 < raw_indices.size(); ++i) {
                    const VG_Index a = raw_indices[0];
                    const VG_Index b = raw_indices[i];
                    const VG_Index c = raw_indices[i + 1];
                    if (a != b && b != c && a != c) {
                        tri_indices.push_back(a);
                        tri_indices.push_back(b);
                        tri_indices.push_back(c);
                    }
                }
            }
            if (tri_indices.size() < 3) continue;

            const VG_Index base_vertex = static_cast<VG_Index>(out_mesh.m_positions.size());
            out_mesh.m_positions.reserve(base_vertex + vcount);
            for (VG_Size i = 0; i < vcount; ++i) {
                const uint8_t* p = bin_ptr + pos_base + i * pos_stride;
                VG_Vec3 vp(
                    detail::glb_io::readF32LE(p + 0),
                    detail::glb_io::readF32LE(p + 4),
                    detail::glb_io::readF32LE(p + 8)
                );
                if (apply_xform) vp = VG_Vec3(xform * VG_Vec4(vp, 1.0f));
                out_mesh.m_positions.push_back(vp);
            }

            // NORMAL (calcular suave por primitiva si falta)
            out_mesh.m_normals.resize(base_vertex + vcount, VG_Vec3(0.0f));
            bool prim_has_normals = false;
            const int64_t nrm_acc_idx = detail::glb_io::extractIntTopLevel(attr_obj, "NORMAL", -1);
            if (nrm_acc_idx >= 0 && static_cast<VG_Size>(nrm_acc_idx) < accessors.size()) {
                const auto& acc = accessors[static_cast<VG_Size>(nrm_acc_idx)];
                VG_Size base = 0, stride = 0;
                if (acc.m_component_type == 5126u && !acc.m_has_sparse && acc.m_count >= vcount &&
                    (acc.m_type.empty() || acc.m_type == "VEC3") &&
                    validBv(acc.m_buffer_view, acc.m_byte_offset, vcount, 12, base, stride)) {
                    prim_has_normals = true;
                    any_normals = true;
                    for (VG_Size i = 0; i < vcount; ++i) {
                        const uint8_t* p = bin_ptr + base + i * stride;
                        VG_Vec3 vn(
                            detail::glb_io::readF32LE(p + 0),
                            detail::glb_io::readF32LE(p + 4),
                            detail::glb_io::readF32LE(p + 8)
                        );
                        if (apply_xform) {
                            vn = nrm_mat * vn;
                            const VG_Real nl = glm::length(vn);
                            vn = (nl > 1e-6f) ? (vn / nl) : VG_Vec3(0.0f, 1.0f, 0.0f);
                        }
                        out_mesh.m_normals[base_vertex + i] = vn;
                    }
                }
            }
            if (!prim_has_normals) {
                for (VG_Size t = 0; t + 2 < tri_indices.size(); t += 3) {
                    const VG_Index i0 = base_vertex + tri_indices[t];
                    const VG_Index i1 = base_vertex + (flip_wind ? tri_indices[t + 2] : tri_indices[t + 1]);
                    const VG_Index i2 = base_vertex + (flip_wind ? tri_indices[t + 1] : tri_indices[t + 2]);
                    const VG_Vec3 fn = glm::cross(out_mesh.m_positions[i1] - out_mesh.m_positions[i0], out_mesh.m_positions[i2] - out_mesh.m_positions[i0]);
                    out_mesh.m_normals[i0] += fn;
                    out_mesh.m_normals[i1] += fn;
                    out_mesh.m_normals[i2] += fn;
                }
                for (VG_Size i = 0; i < vcount; ++i) {
                    VG_Vec3& n = out_mesh.m_normals[base_vertex + i];
                    const VG_Real l2 = glm::dot(n, n);
                    n = (l2 > 1e-24f) ? (n / std::sqrt(l2)) : VG_Vec3(0.0f, 1.0f, 0.0f);
                }
                any_normals = true;
            }

            // TEXCOORD_0 (soporta FLOAT, normalized UBYTE 5121 y USHORT 5123)
            out_mesh.m_uvs.resize(base_vertex + vcount, VG_Vec2(0.0f));
            const int64_t uv_acc_idx = detail::glb_io::extractIntTopLevel(attr_obj, "TEXCOORD_0", -1);
            if (uv_acc_idx >= 0 && static_cast<VG_Size>(uv_acc_idx) < accessors.size()) {
                const auto& acc = accessors[static_cast<VG_Size>(uv_acc_idx)];
                const VG_Size uv_elem = (acc.m_component_type == 5126u) ? 8
                                      : (acc.m_component_type == 5123u) ? 4
                                      : (acc.m_component_type == 5121u) ? 2 : 0;
                VG_Size base = 0, stride = 0;
                if (uv_elem > 0 && !acc.m_has_sparse && acc.m_count >= vcount &&
                    (acc.m_type.empty() || acc.m_type == "VEC2") &&
                    validBv(acc.m_buffer_view, acc.m_byte_offset, vcount, uv_elem, base, stride)) {
                    any_uvs = true;
                    for (VG_Size i = 0; i < vcount; ++i) {
                        const uint8_t* p = bin_ptr + base + i * stride;
                        if (acc.m_component_type == 5126u) {
                            out_mesh.m_uvs[base_vertex + i] = VG_Vec2(detail::glb_io::readF32LE(p), detail::glb_io::readF32LE(p + 4));
                        } else if (acc.m_component_type == 5123u) {
                            out_mesh.m_uvs[base_vertex + i] = VG_Vec2(detail::glb_io::readU16LE(p), detail::glb_io::readU16LE(p + 2)) / 65535.0f;
                        } else {
                            out_mesh.m_uvs[base_vertex + i] = VG_Vec2(p[0], p[1]) / 255.0f;
                        }
                    }
                }
            }

            // COLOR_0 (soporta VEC3/VEC4 en FLOAT 5126, USHORT 5123 y UBYTE 5121)
            out_mesh.m_colors.resize(base_vertex + vcount, VG_Vec4(1.0f));
            const int64_t col_acc_idx = detail::glb_io::extractIntTopLevel(attr_obj, "COLOR_0", -1);
            if (col_acc_idx >= 0 && static_cast<VG_Size>(col_acc_idx) < accessors.size()) {
                const auto& acc = accessors[static_cast<VG_Size>(col_acc_idx)];
                const bool is_v3 = (acc.m_type == "VEC3");
                const bool is_v4 = (acc.m_type.empty() || acc.m_type == "VEC4");
                const VG_Size comps = is_v3 ? 3u : (is_v4 ? 4u : 0u);
                const VG_Size csize = (acc.m_component_type == 5126u) ? 4u
                                    : (acc.m_component_type == 5123u) ? 2u
                                    : (acc.m_component_type == 5121u) ? 1u : 0u;
                VG_Size base = 0, stride = 0;
                if (comps > 0 && csize > 0 && !acc.m_has_sparse && acc.m_count >= vcount &&
                    validBv(acc.m_buffer_view, acc.m_byte_offset, vcount, comps * csize, base, stride)) {
                    any_colors = true;
                    for (VG_Size i = 0; i < vcount; ++i) {
                        const uint8_t* p = bin_ptr + base + i * stride;
                        VG_Vec4 col(1.0f);
                        if (acc.m_component_type == 5126u) {
                            col.r = detail::glb_io::readF32LE(p + 0);
                            col.g = detail::glb_io::readF32LE(p + 4);
                            col.b = detail::glb_io::readF32LE(p + 8);
                            col.a = (comps == 4u) ? detail::glb_io::readF32LE(p + 12) : 1.0f;
                        } else if (acc.m_component_type == 5123u) {
                            col.r = static_cast<VG_Real>(detail::glb_io::readU16LE(p + 0)) / 65535.0f;
                            col.g = static_cast<VG_Real>(detail::glb_io::readU16LE(p + 2)) / 65535.0f;
                            col.b = static_cast<VG_Real>(detail::glb_io::readU16LE(p + 4)) / 65535.0f;
                            col.a = (comps == 4u) ? (static_cast<VG_Real>(detail::glb_io::readU16LE(p + 6)) / 65535.0f) : 1.0f;
                        } else {
                            col.r = static_cast<VG_Real>(p[0]) / 255.0f;
                            col.g = static_cast<VG_Real>(p[1]) / 255.0f;
                            col.b = static_cast<VG_Real>(p[2]) / 255.0f;
                            col.a = (comps == 4u) ? (static_cast<VG_Real>(p[3]) / 255.0f) : 1.0f;
                        }
                        out_mesh.m_colors[base_vertex + i] = glm::clamp(col, VG_Vec4(0.0f), VG_Vec4(1.0f));
                    }
                }
            }

            // TANGENT (solo conservar si todas las primitivas proveen tangentes válidas)
            bool prim_has_tangents = false;
            const int64_t tan_acc_idx = detail::glb_io::extractIntTopLevel(attr_obj, "TANGENT", -1);
            if (tan_acc_idx >= 0 && static_cast<VG_Size>(tan_acc_idx) < accessors.size()) {
                const auto& acc = accessors[static_cast<VG_Size>(tan_acc_idx)];
                VG_Size base = 0, stride = 0;
                if (acc.m_component_type == 5126u && !acc.m_has_sparse && acc.m_count >= vcount &&
                    (acc.m_type.empty() || acc.m_type == "VEC4") &&
                    validBv(acc.m_buffer_view, acc.m_byte_offset, vcount, 16, base, stride)) {
                    prim_has_tangents = true;
                    any_tangents = true;
                    out_mesh.m_tangents.resize(base_vertex + vcount, VG_Vec4(1.0f, 0.0f, 0.0f, 1.0f));
                    for (VG_Size i = 0; i < vcount; ++i) {
                        const uint8_t* p = bin_ptr + base + i * stride;
                        VG_Vec3 tv(detail::glb_io::readF32LE(p), detail::glb_io::readF32LE(p + 4), detail::glb_io::readF32LE(p + 8));
                        VG_Real tw = detail::glb_io::readF32LE(p + 12);
                        if (apply_xform) {
                            tv = m3 * tv;
                            const VG_Real tl = glm::length(tv);
                            tv = (tl > 1e-6f) ? (tv / tl) : VG_Vec3(1.0f, 0.0f, 0.0f);
                            if (flip_wind) tw = -tw;
                        }
                        out_mesh.m_tangents[base_vertex + i] = VG_Vec4(tv, tw);
                    }
                }
            }
            if (!prim_has_tangents) {
                all_have_tangents = false;
            }

            // JOINTS_0 y WEIGHTS_0 (primitivas sin skinning quedan con peso 0 para mantenerse en bind pose)
            out_mesh.m_joint_indices.resize(base_vertex + vcount, VG_UVec4(0u));
            out_mesh.m_joint_weights.resize(base_vertex + vcount, VG_Vec4(0.0f));
            const int64_t j_acc_idx = detail::glb_io::extractIntTopLevel(attr_obj, "JOINTS_0", -1);
            const int64_t w_acc_idx = detail::glb_io::extractIntTopLevel(attr_obj, "WEIGHTS_0", -1);
            if (j_acc_idx >= 0 && w_acc_idx >= 0 &&
                static_cast<VG_Size>(j_acc_idx) < accessors.size() &&
                static_cast<VG_Size>(w_acc_idx) < accessors.size()) {
                const auto& j_acc = accessors[static_cast<VG_Size>(j_acc_idx)];
                const auto& w_acc = accessors[static_cast<VG_Size>(w_acc_idx)];
                const VG_Size j_elem = (j_acc.m_component_type == 5121u) ? 4
                                     : (j_acc.m_component_type == 5123u) ? 8 : 0;
                const VG_Size w_elem = (w_acc.m_component_type == 5121u) ? 4
                                     : (w_acc.m_component_type == 5123u) ? 8
                                     : (w_acc.m_component_type == 5126u) ? 16 : 0;
                VG_Size j_base = 0, j_stride = 0, w_base = 0, w_stride = 0;
                if (j_elem > 0 && w_elem > 0 && !j_acc.m_has_sparse && !w_acc.m_has_sparse &&
                    j_acc.m_count >= vcount && w_acc.m_count >= vcount &&
                    validBv(j_acc.m_buffer_view, j_acc.m_byte_offset, vcount, j_elem, j_base, j_stride) &&
                    validBv(w_acc.m_buffer_view, w_acc.m_byte_offset, vcount, w_elem, w_base, w_stride)) {
                    any_skinning = true;
                    for (VG_Size i = 0; i < vcount; ++i) {
                        const uint8_t* jp = bin_ptr + j_base + i * j_stride;
                        if (j_acc.m_component_type == 5121u) {
                            out_mesh.m_joint_indices[base_vertex + i] = VG_UVec4(jp[0], jp[1], jp[2], jp[3]);
                        } else {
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
                        } else {
                            w = VG_Vec4(
                                detail::glb_io::readU16LE(wp + 0),
                                detail::glb_io::readU16LE(wp + 2),
                                detail::glb_io::readU16LE(wp + 4),
                                detail::glb_io::readU16LE(wp + 6)
                            ) / 65535.0f;
                        }
                        w = glm::max(w, VG_Vec4(0.0f));
                        const VG_Real sum = w.x + w.y + w.z + w.w;
                        if (sum > 1e-6f) {
                            w /= sum;
                        }
                        out_mesh.m_joint_weights[base_vertex + i] = w;
                    }
                }
            }

            // Append índices validados y submesh
            const VG_Index idx_offset = static_cast<VG_Index>(out_mesh.m_indices.size());
            out_mesh.m_indices.reserve(out_mesh.m_indices.size() + tri_indices.size());
            for (VG_Size t = 0; t + 2 < tri_indices.size(); t += 3) {
                out_mesh.m_indices.push_back(base_vertex + tri_indices[t]);
                out_mesh.m_indices.push_back(base_vertex + (flip_wind ? tri_indices[t + 2] : tri_indices[t + 1]));
                out_mesh.m_indices.push_back(base_vertex + (flip_wind ? tri_indices[t + 1] : tri_indices[t + 2]));
            }

            VG_SubMesh sub{};
            sub.m_index_offset = idx_offset;
            sub.m_index_count = static_cast<VG_Index>(tri_indices.size());
            const int64_t mat_i = detail::glb_io::extractIntTopLevel(prim_obj, "material", -1);
            sub.m_material_index = (mat_i >= 0 && static_cast<VG_Size>(mat_i) < out_asset.m_materials.size())
                ? static_cast<VG_SignedIndex>(mat_i)
                : -1;
            out_mesh.m_submeshes.push_back(sub);
            any_prim_appended = true;
        }
    };

    // Recorrer escena activa si existe (aplica transforms de nodo a mallas no-skinned e instancias)
    bool emitted_via_scene = false;
    std::string scenes_sec;
    if (!out_asset.m_nodes.empty() && detail::glb_io::extractSectionTopLevel(json_text, "scenes", '[', ']', scenes_sec)) {
        const auto scene_objs = detail::glb_io::splitTopLevelObjects(scenes_sec);
        const int64_t active_scene_idx = detail::glb_io::extractIntTopLevel(json_text, "scene", 0);
        if (active_scene_idx >= 0 && static_cast<VG_Size>(active_scene_idx) < scene_objs.size()) {
            const auto root_nodes = detail::glb_io::extractIntArrayTopLevel(scene_objs[static_cast<VG_Size>(active_scene_idx)], "nodes");
            if (!root_nodes.empty()) {
                emitted_via_scene = true;
                std::vector<uint8_t> visited(out_asset.m_nodes.size(), 0);
                std::vector<std::pair<VG_Index, VG_Mat4>> stack;
                for (int64_t r : root_nodes) {
                    if (r >= 0 && static_cast<VG_Size>(r) < out_asset.m_nodes.size()) {
                        stack.emplace_back(static_cast<VG_Index>(r), VG_Mat4(1.0f));
                    }
                }
                while (!stack.empty()) {
                    const auto [nidx, parent_m] = stack.back();
                    stack.pop_back();
                    if (visited[nidx]) continue;
                    visited[nidx] = 1;
                    const VG_GlbNode& node = out_asset.m_nodes[nidx];
                    const VG_Mat4 world_m = parent_m * node.localTransform();
                    if (node.m_mesh_index >= 0 && static_cast<VG_Size>(node.m_mesh_index) < mesh_objs.size()) {
                        const bool is_skinned = (node.m_skin_index >= 0);
                        appendMeshWithTransform(mesh_objs[static_cast<VG_Size>(node.m_mesh_index)], world_m, !is_skinned);
                    }
                    for (VG_Index ch : node.m_children) {
                        if (ch < out_asset.m_nodes.size() && !visited[ch]) {
                            stack.emplace_back(ch, world_m);
                        }
                    }
                }
            }
        }
    }

    if (!emitted_via_scene || !any_prim_appended) {
        for (const std::string& mesh_obj : mesh_objs) {
            appendMeshWithTransform(mesh_obj, VG_Mat4(1.0f), false);
        }
    }

    if (out_mesh.m_positions.empty() || out_mesh.m_indices.size() < 3) {
        out_asset.clear();
        return false;
    }

    if (!any_normals) {
        vg_computeSmoothNormals(out_mesh);
    }
    if (!any_uvs) {
        out_mesh.m_uvs.clear();
    }
    if (!any_colors) {
        out_mesh.m_colors.clear();
    }
    if (!any_tangents || !all_have_tangents) {
        out_mesh.m_tangents.clear();
    }
    if (!any_skinning) {
        out_mesh.m_joint_indices.clear();
        out_mesh.m_joint_weights.clear();
    }

    // 9. Animaciones glTF 2.0 (canales translation / rotation / scale)
    std::string anims_sec;
    if (detail::glb_io::extractSectionTopLevel(json_text, "animations", '[', ']', anims_sec)) {
        std::unordered_map<VG_Index, VG_Index> node_to_bone_anim;
        node_to_bone_anim.reserve(out_asset.m_armature.m_bones.size());
        for (VG_Size b = 0; b < out_asset.m_armature.m_bones.size(); ++b) {
            node_to_bone_anim[out_asset.m_armature.m_bones[b].m_node_index] = static_cast<VG_Index>(b);
        }

        struct RawAnimSampler {
            int64_t m_input = -1;
            int64_t m_output = -1;
            bool m_is_cubic = false;
        };

        for (const std::string& anim_obj : detail::glb_io::splitTopLevelObjects(anims_sec)) {
            VG_GlbAnimation anim{};
            anim.m_name = detail::glb_io::extractStringTopLevel(anim_obj, "name", "Animation");

            std::vector<RawAnimSampler> samplers;
            std::string samplers_sec;
            if (detail::glb_io::extractSectionTopLevel(anim_obj, "samplers", '[', ']', samplers_sec)) {
                for (const std::string& s_obj : detail::glb_io::splitTopLevelObjects(samplers_sec)) {
                    RawAnimSampler s{};
                    s.m_input = detail::glb_io::extractIntTopLevel(s_obj, "input", -1);
                    s.m_output = detail::glb_io::extractIntTopLevel(s_obj, "output", -1);
                    s.m_is_cubic = (detail::glb_io::extractStringTopLevel(s_obj, "interpolation", "LINEAR") == "CUBICSPLINE");
                    samplers.push_back(s);
                }
            }

            std::string channels_sec;
            if (!detail::glb_io::extractSectionTopLevel(anim_obj, "channels", '[', ']', channels_sec)) {
                continue;
            }

            for (const std::string& c_obj : detail::glb_io::splitTopLevelObjects(channels_sec)) {
                const int64_t sampler_idx = detail::glb_io::extractIntTopLevel(c_obj, "sampler", -1);
                if (sampler_idx < 0 || static_cast<VG_Size>(sampler_idx) >= samplers.size()) continue;
                const RawAnimSampler& samp = samplers[static_cast<VG_Size>(sampler_idx)];

                std::string target_inner;
                if (!detail::glb_io::extractSectionTopLevel(c_obj, "target", '{', '}', target_inner)) continue;
                const std::string target_obj = std::string("{") + target_inner + "}";
                const int64_t target_node = detail::glb_io::extractIntTopLevel(target_obj, "node", -1);
                if (target_node < 0 || static_cast<VG_Size>(target_node) >= out_asset.m_nodes.size()) continue;
                const std::string path_str = detail::glb_io::extractStringTopLevel(target_obj, "path", "");

                VG_GlbAnimPath anim_path = VG_GlbAnimPath::Translation;
                if (path_str == "translation") {
                    anim_path = VG_GlbAnimPath::Translation;
                } else if (path_str == "rotation") {
                    anim_path = VG_GlbAnimPath::Rotation;
                } else if (path_str == "scale") {
                    anim_path = VG_GlbAnimPath::Scale;
                } else {
                    continue;
                }

                if (samp.m_input < 0 || static_cast<VG_Size>(samp.m_input) >= accessors.size() ||
                    samp.m_output < 0 || static_cast<VG_Size>(samp.m_output) >= accessors.size()) {
                    continue;
                }
                const auto& in_acc = accessors[static_cast<VG_Size>(samp.m_input)];
                const auto& out_acc = accessors[static_cast<VG_Size>(samp.m_output)];
                if (in_acc.m_component_type != 5126u || in_acc.m_has_sparse || in_acc.m_count == 0 ||
                    (!in_acc.m_type.empty() && in_acc.m_type != "SCALAR")) {
                    continue;
                }
                if (out_acc.m_component_type != 5126u || out_acc.m_has_sparse || out_acc.m_count == 0) {
                    continue;
                }

                const VG_Size count = in_acc.m_count;
                const VG_Size required_out = samp.m_is_cubic ? (count * 3u) : count;
                if (out_acc.m_count < required_out) continue;

                VG_Size in_base = 0, in_stride = 0;
                if (!validBv(in_acc.m_buffer_view, in_acc.m_byte_offset, count, 4, in_base, in_stride)) {
                    continue;
                }

                const bool is_rot = (anim_path == VG_GlbAnimPath::Rotation);
                const VG_Size out_elem = is_rot ? 16u : 12u;
                if (!out_acc.m_type.empty() && out_acc.m_type != (is_rot ? "VEC4" : "VEC3")) {
                    continue;
                }
                VG_Size out_base = 0, out_stride = 0;
                if (!validBv(out_acc.m_buffer_view, out_acc.m_byte_offset, required_out, out_elem, out_base, out_stride)) {
                    continue;
                }

                VG_GlbAnimChannel ch{};
                ch.m_node_index = static_cast<VG_Index>(target_node);
                const auto bit = node_to_bone_anim.find(ch.m_node_index);
                if (bit != node_to_bone_anim.end()) {
                    ch.m_bone_index = static_cast<VG_SignedIndex>(bit->second);
                }
                ch.m_path = anim_path;
                ch.m_times_sec.reserve(count);

                if (is_rot) {
                    ch.m_quat_values.reserve(count);
                } else {
                    ch.m_vec3_values.reserve(count);
                }

                for (VG_Size k = 0; k < count; ++k) {
                    const VG_Real t = detail::glb_io::readF32LE(bin_ptr + in_base + k * in_stride);
                    const VG_Real safe_t = std::isfinite(t) ? t : 0.0f;
                    ch.m_times_sec.push_back(safe_t);
                    if (safe_t > anim.m_duration_sec) {
                        anim.m_duration_sec = safe_t;
                    }

                    const VG_Size ok_idx = samp.m_is_cubic ? (k * 3u + 1u) : k;
                    const uint8_t* op = bin_ptr + out_base + ok_idx * out_stride;
                    if (is_rot) {
                        const VG_Real qx = detail::glb_io::readF32LE(op + 0);
                        const VG_Real qy = detail::glb_io::readF32LE(op + 4);
                        const VG_Real qz = detail::glb_io::readF32LE(op + 8);
                        const VG_Real qw = detail::glb_io::readF32LE(op + 12);
                        VG_Quat q(qw, qx, qy, qz);
                        const VG_Real ql2 = glm::dot(q, q);
                        if (std::isfinite(ql2) && ql2 > 1e-10f) {
                            q /= std::sqrt(ql2);
                        } else {
                            q = VG_Quat(1.0f, 0.0f, 0.0f, 0.0f);
                        }
                        ch.m_quat_values.push_back(q);
                    } else {
                        const VG_Real vx = detail::glb_io::readF32LE(op + 0);
                        const VG_Real vy = detail::glb_io::readF32LE(op + 4);
                        const VG_Real vz = detail::glb_io::readF32LE(op + 8);
                        const VG_Vec3 fallback = (anim_path == VG_GlbAnimPath::Scale) ? VG_Vec3(1.0f) : VG_Vec3(0.0f);
                        ch.m_vec3_values.push_back(VG_Vec3(
                            std::isfinite(vx) ? vx : fallback.x,
                            std::isfinite(vy) ? vy : fallback.y,
                            std::isfinite(vz) ? vz : fallback.z
                        ));
                    }
                }
                anim.m_channels.push_back(std::move(ch));
            }

            if (!anim.m_channels.empty()) {
                out_asset.m_animations.push_back(std::move(anim));
            }
        }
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

// Dispatcher unificado: soporta .glb, .gltf (glTF 2.0) y .obj (Wavefront).
inline bool vg_loadMesh(const std::string& path, VG_ObjMesh& out_mesh) {
    std::string ext = std::filesystem::path(path).extension().string();
    std::transform(ext.begin(), ext.end(), ext.begin(), [](unsigned char c) {
        return static_cast<char>(std::tolower(c));
    });
    if (ext == ".glb" || ext == ".gltf") {
        return vg_loadGlb(path, out_mesh);
    }
    return vg_loadObj(path, out_mesh);
}

} // namespace vg
