#pragma once

#include "vg/vg_entity.hpp"
#include "vg/vg_obj_loader.hpp"
#include "vg/vg_types.hpp"
#include "vg/vg_xpbd_solver.hpp"

#include <algorithm>
#include <cctype>
#include <cerrno>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <locale>
#include <sstream>
#include <string>
#include <unordered_set>
#include <vector>

namespace vg {

struct VG_SkeletonNode {
    VG_Vec3 m_pos{0.0f};
    VG_Real m_mass_kg = 1.0f;
    VG_Real m_friction = 0.03f;
};

struct VG_SkeletonBeam {
    VG_Index m_a = 0;
    VG_Index m_b = 0;
    VG_Real m_compliance = 0.00004f;
    VG_Real m_yield_strain = 0.035f;
    VG_Real m_plasticity_rate = 0.65f;
    VG_Real m_max_plastic_strain = 0.60f;
    VG_Real m_break_strain = 0.42f;
    std::string m_group = "chassis";
};

struct VG_SkeletonTriangle {
    VG_Index m_a = 0;
    VG_Index m_b = 0;
    VG_Index m_c = 0;
};

struct VG_Skeleton {
    std::string m_name;
    std::string m_visual_mesh_path;
    std::vector<VG_SkeletonNode> m_nodes;
    std::vector<VG_SkeletonBeam> m_beams;
    std::vector<VG_SkeletonTriangle> m_triangles;

    void clear() {
        m_name.clear();
        m_visual_mesh_path.clear();
        m_nodes.clear();
        m_beams.clear();
        m_triangles.clear();
    }
};

namespace detail {
namespace skel_io {

inline std::string escapeJson(const std::string& s) {
    std::string out;
    out.reserve(s.size() + 4);
    for (unsigned char c : s) {
        switch (c) {
            case '"':  out += "\\\""; break;
            case '\\': out += "\\\\"; break;
            case '\b': out += "\\b"; break;
            case '\f': out += "\\f"; break;
            case '\n': out += "\\n"; break;
            case '\r': out += "\\r"; break;
            case '\t': out += "\\t"; break;
            default:
                if (c < 0x20) {
                    char buf[8];
                    std::snprintf(buf, sizeof(buf), "\\u%04x", static_cast<uint32_t>(c));
                    out += buf;
                } else {
                    out.push_back(static_cast<char>(c));
                }
                break;
        }
    }
    return out;
}

inline bool readQuotedStringAt(const std::string& s, size_t start, std::string& out_str, size_t& out_end) {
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
                default:   out_str.push_back(nx); break;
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

inline size_t findTopLevelKeyColon(const std::string& block, const char* key) {
    const std::string target(key);
    int brace_depth = 0;
    int bracket_depth = 0;
    size_t i = 0;
    while (i < block.size()) {
        const char ch = block[i];
        if (ch == '"') {
            std::string str;
            size_t end_i = i + 1;
            if (!readQuotedStringAt(block, i, str, end_i)) {
                return std::string::npos;
            }
            if (brace_depth <= 1 && bracket_depth == 0 && str == target) {
                size_t p = end_i;
                while (p < block.size() && std::isspace(static_cast<unsigned char>(block[p]))) ++p;
                if (p < block.size() && block[p] == ':') {
                    return p + 1;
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
    return std::string::npos;
}

inline std::string extractString(const std::string& block, const char* key) {
    size_t pos = findTopLevelKeyColon(block, key);
    if (pos == std::string::npos) return "";
    while (pos < block.size() && std::isspace(static_cast<unsigned char>(block[pos]))) ++pos;
    std::string out;
    size_t end_pos = pos;
    if (readQuotedStringAt(block, pos, out, end_pos)) {
        return out;
    }
    return "";
}

inline VG_Real extractFloat(const std::string& block, const char* key, VG_Real fallback) {
    size_t pos = findTopLevelKeyColon(block, key);
    if (pos == std::string::npos) return fallback;
    while (pos < block.size() && std::isspace(static_cast<unsigned char>(block[pos]))) ++pos;
    const char* ptr = block.c_str() + pos;
    char* end = nullptr;
    errno = 0;
    const float val = std::strtof(ptr, &end);
    if (end == ptr || errno == ERANGE || !std::isfinite(val)) {
        return fallback;
    }
    return static_cast<VG_Real>(val);
}

inline bool extractUint(const std::string& block, const char* key, VG_Index& out_val) {
    size_t pos = findTopLevelKeyColon(block, key);
    if (pos == std::string::npos) return false;
    while (pos < block.size() && std::isspace(static_cast<unsigned char>(block[pos]))) ++pos;
    if (pos >= block.size() || block[pos] == '-') return false;
    const char* ptr = block.c_str() + pos;
    char* end = nullptr;
    errno = 0;
    const long long val = std::strtoll(ptr, &end, 10);
    if (end == ptr || errno == ERANGE || val < 0 || val > static_cast<long long>(UINT32_MAX)) {
        return false;
    }
    out_val = static_cast<VG_Index>(val);
    return true;
}

inline VG_Vec3 extractVec3(const std::string& block, const char* key, const VG_Vec3& fallback) {
    size_t pos = findTopLevelKeyColon(block, key);
    if (pos == std::string::npos) return fallback;
    while (pos < block.size() && std::isspace(static_cast<unsigned char>(block[pos]))) ++pos;
    if (pos >= block.size() || block[pos] != '[') return fallback;
    ++pos;
    VG_Real vals[3] = {0.0f, 0.0f, 0.0f};
    for (int k = 0; k < 3; ++k) {
        while (pos < block.size() && (std::isspace(static_cast<unsigned char>(block[pos])) || block[pos] == ',')) ++pos;
        const char* ptr = block.c_str() + pos;
        char* end = nullptr;
        errno = 0;
        const float v = std::strtof(ptr, &end);
        if (end == ptr || errno == ERANGE || !std::isfinite(v)) return fallback;
        vals[k] = static_cast<VG_Real>(v);
        pos = static_cast<size_t>(end - block.c_str());
    }
    return VG_Vec3(vals[0], vals[1], vals[2]);
}

inline bool extractArraySection(const std::string& content, const char* key, std::string& out_section) {
    out_section.clear();
    size_t pos = findTopLevelKeyColon(content, key);
    if (pos == std::string::npos) return false;
    while (pos < content.size() && std::isspace(static_cast<unsigned char>(content[pos]))) ++pos;
    if (pos >= content.size() || content[pos] != '[') return false;
    const size_t arr_start = pos;

    int depth = 0;
    size_t i = arr_start;
    while (i < content.size()) {
        const char ch = content[i];
        if (ch == '"') {
            std::string dummy;
            size_t end_i = i + 1;
            if (!readQuotedStringAt(content, i, dummy, end_i)) return false;
            i = end_i;
            continue;
        }
        if (ch == '[') ++depth;
        else if (ch == ']') {
            --depth;
            if (depth == 0) {
                out_section = content.substr(arr_start + 1, i - arr_start - 1);
                return true;
            }
        }
        ++i;
    }
    return false;
}

template <typename Fn>
inline void forEachObjectInArray(const std::string& section, Fn&& fn) {
    size_t i = 0;
    while (i < section.size()) {
        if (section[i] == '"') {
            std::string dummy;
            size_t end_i = i + 1;
            if (!readQuotedStringAt(section, i, dummy, end_i)) break;
            i = end_i;
            continue;
        }
        if (section[i] == '{') {
            const size_t start = i;
            int depth = 0;
            bool ok = false;
            while (i < section.size()) {
                if (section[i] == '"') {
                    std::string dummy;
                    size_t end_i = i + 1;
                    if (!readQuotedStringAt(section, i, dummy, end_i)) return;
                    i = end_i;
                    continue;
                }
                if (section[i] == '{') ++depth;
                else if (section[i] == '}') {
                    --depth;
                    if (depth == 0) {
                        fn(section.substr(start, i - start + 1));
                        ++i;
                        ok = true;
                        break;
                    }
                }
                ++i;
            }
            if (!ok) break;
            continue;
        }
        ++i;
    }
}

} // namespace skel_io
} // namespace detail

inline bool vg_saveSkeletonJson(const std::string& path, const VG_Skeleton& skel) {
    std::ofstream out(path);
    if (!out.is_open()) {
        return false;
    }
    out.imbue(std::locale::classic());

    out << "{\n";
    out << "  \"name\": \"" << detail::skel_io::escapeJson(skel.m_name) << "\",\n";
    out << "  \"visual_mesh\": \"" << detail::skel_io::escapeJson(skel.m_visual_mesh_path) << "\",\n";

    out << "  \"nodes\": [\n";
    for (VG_Size i = 0; i < skel.m_nodes.size(); ++i) {
        const VG_SkeletonNode& n = skel.m_nodes[i];
        out << "    {\"pos\": [" << n.m_pos.x << ", " << n.m_pos.y << ", " << n.m_pos.z
            << "], \"mass\": " << n.m_mass_kg
            << ", \"friction\": " << n.m_friction << "}"
            << (i + 1 < skel.m_nodes.size() ? "," : "") << "\n";
    }
    out << "  ],\n";

    out << "  \"beams\": [\n";
    for (VG_Size i = 0; i < skel.m_beams.size(); ++i) {
        const VG_SkeletonBeam& b = skel.m_beams[i];
        out << "    {\"a\": " << b.m_a
            << ", \"b\": " << b.m_b
            << ", \"compliance\": " << b.m_compliance
            << ", \"yield_strain\": " << b.m_yield_strain
            << ", \"plasticity_rate\": " << b.m_plasticity_rate
            << ", \"max_plastic_strain\": " << b.m_max_plastic_strain
            << ", \"break_strain\": " << b.m_break_strain
            << ", \"group\": \"" << detail::skel_io::escapeJson(b.m_group) << "\"}"
            << (i + 1 < skel.m_beams.size() ? "," : "") << "\n";
    }
    out << "  ],\n";

    out << "  \"triangles\": [\n";
    for (VG_Size i = 0; i < skel.m_triangles.size(); ++i) {
        const VG_SkeletonTriangle& t = skel.m_triangles[i];
        out << "    {\"a\": " << t.m_a
            << ", \"b\": " << t.m_b
            << ", \"c\": " << t.m_c << "}"
            << (i + 1 < skel.m_triangles.size() ? "," : "") << "\n";
    }
    out << "  ]\n";
    out << "}\n";
    return out.good();
}

inline bool vg_loadSkeletonJson(const std::string& path, VG_Skeleton& out_skel) {
    std::ifstream in(path);
    if (!in.is_open()) {
        return false;
    }
    std::ostringstream ss;
    ss << in.rdbuf();
    const std::string content = ss.str();

    VG_Skeleton tmp;
    tmp.m_name = detail::skel_io::extractString(content, "name");
    tmp.m_visual_mesh_path = detail::skel_io::extractString(content, "visual_mesh");

    std::string nodes_sec;
    if (!detail::skel_io::extractArraySection(content, "nodes", nodes_sec)) {
        return false;
    }
    detail::skel_io::forEachObjectInArray(nodes_sec, [&](const std::string& block) {
        VG_SkeletonNode n{};
        n.m_pos = detail::skel_io::extractVec3(block, "pos", VG_Vec3(0.0f));
        n.m_mass_kg = std::max(0.0f, detail::skel_io::extractFloat(block, "mass", 1.0f));
        n.m_friction = std::clamp(detail::skel_io::extractFloat(block, "friction", 0.03f), 0.0f, 1.0f);
        tmp.m_nodes.push_back(n);
    });
    if (tmp.m_nodes.empty()) {
        return false;
    }
    const VG_Size n_count = tmp.m_nodes.size();

    std::string beams_sec;
    if (detail::skel_io::findTopLevelKeyColon(content, "beams") != std::string::npos) {
        if (!detail::skel_io::extractArraySection(content, "beams", beams_sec)) {
            return false; // Sección beams truncada/corrupta
        }
        detail::skel_io::forEachObjectInArray(beams_sec, [&](const std::string& block) {
            VG_SkeletonBeam b{};
            if (!detail::skel_io::extractUint(block, "a", b.m_a) ||
                !detail::skel_io::extractUint(block, "b", b.m_b)) {
                return;
            }
            if (b.m_a >= n_count || b.m_b >= n_count || b.m_a == b.m_b) {
                return;
            }
            b.m_compliance = std::max(0.0f, detail::skel_io::extractFloat(block, "compliance", 0.00004f));
            b.m_yield_strain = std::max(0.0f, detail::skel_io::extractFloat(block, "yield_strain", 0.035f));
            b.m_plasticity_rate = std::clamp(detail::skel_io::extractFloat(block, "plasticity_rate", 0.65f), 0.0f, 1.0f);
            b.m_max_plastic_strain = std::clamp(detail::skel_io::extractFloat(block, "max_plastic_strain", 0.60f), 0.0f, 0.90f);
            b.m_break_strain = std::max(0.0f, detail::skel_io::extractFloat(block, "break_strain", 0.42f));
            b.m_group = detail::skel_io::extractString(block, "group");
            if (b.m_group.empty()) {
                b.m_group = "chassis";
            }
            tmp.m_beams.push_back(b);
        });
    }

    std::string tris_sec;
    if (detail::skel_io::findTopLevelKeyColon(content, "triangles") != std::string::npos) {
        if (!detail::skel_io::extractArraySection(content, "triangles", tris_sec)) {
            return false;
        }
        detail::skel_io::forEachObjectInArray(tris_sec, [&](const std::string& block) {
            VG_SkeletonTriangle t{};
            if (!detail::skel_io::extractUint(block, "a", t.m_a) ||
                !detail::skel_io::extractUint(block, "b", t.m_b) ||
                !detail::skel_io::extractUint(block, "c", t.m_c)) {
                return;
            }
            if (t.m_a >= n_count || t.m_b >= n_count || t.m_c >= n_count) return;
            if (t.m_a == t.m_b || t.m_b == t.m_c || t.m_a == t.m_c) return;
            tmp.m_triangles.push_back(t);
        });
    }

    out_skel = std::move(tmp);
    return true;
}

// Genera automáticamente un esqueleto Node-Beam triangulado ajustado al AABB de cualquier malla .obj.
inline VG_Skeleton vg_generateSkeletonFromObj(
    const VG_ObjMesh& mesh,
    VG_Index nx,
    VG_Index ny,
    VG_Index nz,
    const VG_BodyMaterial& material,
    const std::string& name,
    const std::string& mesh_path = ""
) {
    VG_Skeleton skel;
    skel.m_name = name;
    skel.m_visual_mesh_path = mesh_path;

    if (mesh.m_vertices.empty()) {
        return skel;
    }

    nx = std::clamp<VG_Index>(nx, 2, 16);
    ny = std::clamp<VG_Index>(ny, 2, 16);
    nz = std::clamp<VG_Index>(nz, 2, 16);

    bool has_valid = false;
    VG_Vec3 mn(0.0f), mx(0.0f);
    for (const VG_Vec3& v : mesh.m_vertices) {
        if (!std::isfinite(v.x) || !std::isfinite(v.y) || !std::isfinite(v.z)) continue;
        if (!has_valid) {
            mn = mx = v;
            has_valid = true;
        } else {
            mn = glm::min(mn, v);
            mx = glm::max(mx, v);
        }
    }
    if (!has_valid) {
        return skel;
    }
    const VG_Vec3 center = 0.5f * (mn + mx);
    const VG_Vec3 size = glm::max(mx - mn, VG_Vec3(0.05f));
    const VG_Vec3 origin = center - size * 0.5f;
    const VG_Vec3 step{
        size.x / static_cast<VG_Real>(nx - 1),
        size.y / static_cast<VG_Real>(ny - 1),
        size.z / static_cast<VG_Real>(nz - 1)
    };

    const uint64_t total_u64 = static_cast<uint64_t>(nx) * static_cast<uint64_t>(ny) * static_cast<uint64_t>(nz);
    const VG_Index total_nodes = static_cast<VG_Index>(total_u64);
    const VG_Real node_mass = (material.m_mass_kg > 0.0f)
        ? (material.m_mass_kg / static_cast<VG_Real>(total_nodes))
        : 0.0f;

    auto nodeIdx = [&](VG_Index ix, VG_Index iy, VG_Index iz) -> VG_Index {
        return (iz * ny + iy) * nx + ix;
    };

    skel.m_nodes.reserve(total_nodes);
    for (VG_Index iz = 0; iz < nz; ++iz) {
        for (VG_Index iy = 0; iy < ny; ++iy) {
            for (VG_Index ix = 0; ix < nx; ++ix) {
                VG_SkeletonNode n{};
                n.m_pos = origin + VG_Vec3(
                    static_cast<VG_Real>(ix) * step.x,
                    static_cast<VG_Real>(iy) * step.y,
                    static_cast<VG_Real>(iz) * step.z
                );
                n.m_mass_kg = node_mass;
                n.m_friction = std::clamp(material.m_dynamic_friction * 0.06f, 0.0f, 1.0f);
                skel.m_nodes.push_back(n);
            }
        }
    }

    std::unordered_set<uint64_t> unique_edges;
    unique_edges.reserve(static_cast<VG_Size>(total_nodes) * 16u);
    auto addBeam = [&](VG_Index a, VG_Index b) {
        if (a == b) return;
        const VG_Index lo = std::min(a, b);
        const VG_Index hi = std::max(a, b);
        const uint64_t key = (static_cast<uint64_t>(lo) << 32) | static_cast<uint64_t>(hi);
        if (unique_edges.insert(key).second) {
            VG_SkeletonBeam beam{};
            beam.m_a = lo;
            beam.m_b = hi;
            beam.m_compliance = std::max(0.0f, material.m_distance_compliance);
            beam.m_yield_strain = std::max(0.0f, material.m_yield_strain);
            beam.m_plasticity_rate = std::clamp(material.m_plasticity_rate, 0.0f, 1.0f);
            beam.m_max_plastic_strain = std::clamp(material.m_max_plastic_strain, 0.0f, 0.90f);
            beam.m_break_strain = std::max(0.0f, material.m_break_strain);
            beam.m_group = "chassis";
            skel.m_beams.push_back(beam);
        }
    };

    for (VG_Index cz = 0; cz < nz - 1; ++cz) {
        for (VG_Index cy = 0; cy < ny - 1; ++cy) {
            for (VG_Index cx = 0; cx < nx - 1; ++cx) {
                const VG_Index cell[8] = {
                    nodeIdx(cx,     cy,     cz),
                    nodeIdx(cx + 1, cy,     cz),
                    nodeIdx(cx,     cy + 1, cz),
                    nodeIdx(cx + 1, cy + 1, cz),
                    nodeIdx(cx,     cy,     cz + 1),
                    nodeIdx(cx + 1, cy,     cz + 1),
                    nodeIdx(cx,     cy + 1, cz + 1),
                    nodeIdx(cx + 1, cy + 1, cz + 1)
                };
                for (VG_Index i = 0; i < 8; ++i) {
                    for (VG_Index j = i + 1; j < 8; ++j) {
                        addBeam(cell[i], cell[j]);
                    }
                }
            }
        }
    }

    auto addQuad = [&](VG_Index a, VG_Index b, VG_Index c, VG_Index d) {
        skel.m_triangles.push_back({a, b, c});
        skel.m_triangles.push_back({a, c, d});
    };
    for (VG_Index iy = 0; iy < ny - 1; ++iy) {
        for (VG_Index ix = 0; ix < nx - 1; ++ix) {
            addQuad(nodeIdx(ix, iy, 0), nodeIdx(ix, iy + 1, 0), nodeIdx(ix + 1, iy + 1, 0), nodeIdx(ix + 1, iy, 0));
            addQuad(nodeIdx(ix, iy, nz - 1), nodeIdx(ix + 1, iy, nz - 1), nodeIdx(ix + 1, iy + 1, nz - 1), nodeIdx(ix, iy + 1, nz - 1));
        }
    }
    for (VG_Index iz = 0; iz < nz - 1; ++iz) {
        for (VG_Index ix = 0; ix < nx - 1; ++ix) {
            addQuad(nodeIdx(ix, 0, iz), nodeIdx(ix + 1, 0, iz), nodeIdx(ix + 1, 0, iz + 1), nodeIdx(ix, 0, iz + 1));
            addQuad(nodeIdx(ix, ny - 1, iz), nodeIdx(ix, ny - 1, iz + 1), nodeIdx(ix + 1, ny - 1, iz + 1), nodeIdx(ix + 1, ny - 1, iz));
        }
    }
    for (VG_Index iz = 0; iz < nz - 1; ++iz) {
        for (VG_Index iy = 0; iy < ny - 1; ++iy) {
            addQuad(nodeIdx(0, iy, iz), nodeIdx(0, iy, iz + 1), nodeIdx(0, iy + 1, iz + 1), nodeIdx(0, iy + 1, iz));
            addQuad(nodeIdx(nx - 1, iy, iz), nodeIdx(nx - 1, iy + 1, iz), nodeIdx(nx - 1, iy + 1, iz + 1), nodeIdx(nx - 1, iy, iz + 1));
        }
    }

    return skel;
}

// Extrae una entidad soft-body/frame en ejecución (centrada en su centroide) como VG_Skeleton exportable.
// Omite las vigas rotas (m_broken != 0) para no reconstruir cables gigantes tras un choque.
inline VG_Skeleton vg_extractSkeletonFromEntity(
    const std::string& name,
    const std::string& mesh_path,
    const VG_ParticleSystem& particles,
    const VG_XpbdSolver& solver,
    VG_Index p_begin,
    VG_Index p_count,
    VG_Index d_begin,
    VG_Index d_count,
    VG_Index body_id
) {
    VG_Skeleton skel;
    skel.m_name = name;
    skel.m_visual_mesh_path = mesh_path;

    const VG_Size begin_s = static_cast<VG_Size>(p_begin);
    const VG_Size count_s = static_cast<VG_Size>(p_count);
    if (count_s == 0 || begin_s > particles.size() || count_s > (particles.size() - begin_s)) {
        return skel;
    }

    VG_Vec3 centroid(0.0f);
    for (VG_Size i = 0; i < count_s; ++i) {
        centroid += particles.m_positions[begin_s + i];
    }
    centroid /= static_cast<VG_Real>(count_s);

    skel.m_nodes.reserve(count_s);
    for (VG_Size i = 0; i < count_s; ++i) {
        const VG_Size p_idx = begin_s + i;
        VG_SkeletonNode n{};
        n.m_pos = particles.m_positions[p_idx] - centroid;
        n.m_mass_kg = (particles.m_inv_masses[p_idx] > 0.0f) ? (1.0f / particles.m_inv_masses[p_idx]) : 0.0f;
        n.m_friction = particles.m_frictions[p_idx];
        skel.m_nodes.push_back(n);
    }

    const VG_Size p_end_s = begin_s + count_s;
    const VG_Size d_begin_s = static_cast<VG_Size>(d_begin);
    const VG_Size d_count_s = static_cast<VG_Size>(d_count);
    skel.m_beams.reserve(d_count_s);
    for (VG_Size i = 0; i < d_count_s; ++i) {
        if (d_begin_s + i >= solver.m_distance_constraints.size()) break;
        const VG_DistanceConstraint& dc = solver.m_distance_constraints[d_begin_s + i];
        if (dc.m_broken != 0) continue;
        if (dc.m_idx_a < begin_s || dc.m_idx_a >= p_end_s || dc.m_idx_b < begin_s || dc.m_idx_b >= p_end_s) {
            continue;
        }
        VG_SkeletonBeam b{};
        b.m_a = dc.m_idx_a - p_begin;
        b.m_b = dc.m_idx_b - p_begin;
        b.m_compliance = dc.m_compliance;
        b.m_yield_strain = dc.m_yield_strain;
        b.m_plasticity_rate = dc.m_plasticity_rate;
        b.m_max_plastic_strain = dc.m_max_plastic_strain;
        b.m_break_strain = dc.m_break_strain;
        b.m_group = "chassis";
        skel.m_beams.push_back(b);
    }

    for (const VG_SurfaceTriangle& t : solver.m_surface_triangles) {
        if (t.m_body_id == body_id &&
            t.m_idx_a >= begin_s && t.m_idx_a < p_end_s &&
            t.m_idx_b >= begin_s && t.m_idx_b < p_end_s &&
            t.m_idx_c >= begin_s && t.m_idx_c < p_end_s) {
            skel.m_triangles.push_back({t.m_idx_a - p_begin, t.m_idx_b - p_begin, t.m_idx_c - p_begin});
        }
    }

    return skel;
}

} // namespace vg
