#pragma once

#include "vg/vg_entity.hpp"
#include "vg/vg_obj_loader.hpp"
#include "vg/vg_types.hpp"
#include "vg/vg_xpbd_solver.hpp"

#include <algorithm>
#include <cstdint>
#include <fstream>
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

inline std::string extractString(const std::string& block, const char* key) {
    const std::string pattern = std::string("\"") + key + "\"";
    size_t pos = block.find(pattern);
    if (pos == std::string::npos) return "";
    pos = block.find(':', pos + pattern.size());
    if (pos == std::string::npos) return "";
    const size_t q1 = block.find('"', pos + 1);
    if (q1 == std::string::npos) return "";
    const size_t q2 = block.find('"', q1 + 1);
    if (q2 == std::string::npos) return "";
    return block.substr(q1 + 1, q2 - q1 - 1);
}

inline VG_Real extractFloat(const std::string& block, const char* key, VG_Real fallback) {
    const std::string pattern = std::string("\"") + key + "\"";
    size_t pos = block.find(pattern);
    if (pos == std::string::npos) return fallback;
    pos = block.find(':', pos + pattern.size());
    if (pos == std::string::npos) return fallback;
    try {
        return std::stof(block.substr(pos + 1));
    } catch (...) {
        return fallback;
    }
}

inline VG_Index extractUint(const std::string& block, const char* key, VG_Index fallback) {
    const std::string pattern = std::string("\"") + key + "\"";
    size_t pos = block.find(pattern);
    if (pos == std::string::npos) return fallback;
    pos = block.find(':', pos + pattern.size());
    if (pos == std::string::npos) return fallback;
    try {
        return static_cast<VG_Index>(std::stoul(block.substr(pos + 1)));
    } catch (...) {
        return fallback;
    }
}

inline VG_Vec3 extractVec3(const std::string& block, const char* key, const VG_Vec3& fallback) {
    const std::string pattern = std::string("\"") + key + "\"";
    size_t pos = block.find(pattern);
    if (pos == std::string::npos) return fallback;
    pos = block.find('[', pos + pattern.size());
    if (pos == std::string::npos) return fallback;
    const size_t end = block.find(']', pos + 1);
    if (end == std::string::npos) return fallback;

    std::string inner = block.substr(pos + 1, end - pos - 1);
    for (char& ch : inner) {
        if (ch == ',') ch = ' ';
    }
    std::istringstream iss(inner);
    VG_Vec3 v = fallback;
    iss >> v.x >> v.y >> v.z;
    return v;
}

inline std::string extractArraySection(const std::string& content, const char* key) {
    const std::string pattern = std::string("\"") + key + "\"";
    size_t pos = content.find(pattern);
    if (pos == std::string::npos) return "";
    const size_t arr_start = content.find('[', pos + pattern.size());
    if (arr_start == std::string::npos) return "";

    int depth = 0;
    for (size_t i = arr_start; i < content.size(); ++i) {
        if (content[i] == '[') {
            ++depth;
        } else if (content[i] == ']') {
            --depth;
            if (depth == 0) {
                return content.substr(arr_start + 1, i - arr_start - 1);
            }
        }
    }
    return "";
}

} // namespace skel_io
} // namespace detail

inline bool vg_saveSkeletonJson(const std::string& path, const VG_Skeleton& skel) {
    std::ofstream out(path);
    if (!out.is_open()) {
        return false;
    }

    out << "{\n";
    out << "  \"name\": \"" << skel.m_name << "\",\n";
    out << "  \"visual_mesh\": \"" << skel.m_visual_mesh_path << "\",\n";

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
            << ", \"group\": \"" << b.m_group << "\"}"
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
    return true;
}

inline bool vg_loadSkeletonJson(const std::string& path, VG_Skeleton& out_skel) {
    std::ifstream in(path);
    if (!in.is_open()) {
        return false;
    }

    std::ostringstream ss;
    ss << in.rdbuf();
    const std::string content = ss.str();

    out_skel.clear();
    out_skel.m_name = detail::skel_io::extractString(content, "name");
    out_skel.m_visual_mesh_path = detail::skel_io::extractString(content, "visual_mesh");

    const std::string nodes_sec = detail::skel_io::extractArraySection(content, "nodes");
    size_t cursor = 0;
    while (true) {
        const size_t obj_start = nodes_sec.find('{', cursor);
        if (obj_start == std::string::npos) break;
        const size_t obj_end = nodes_sec.find('}', obj_start);
        if (obj_end == std::string::npos) break;
        const std::string block = nodes_sec.substr(obj_start, obj_end - obj_start + 1);
        cursor = obj_end + 1;

        VG_SkeletonNode n{};
        n.m_pos = detail::skel_io::extractVec3(block, "pos", VG_Vec3(0.0f));
        n.m_mass_kg = detail::skel_io::extractFloat(block, "mass", 1.0f);
        n.m_friction = detail::skel_io::extractFloat(block, "friction", 0.03f);
        out_skel.m_nodes.push_back(n);
    }

    const std::string beams_sec = detail::skel_io::extractArraySection(content, "beams");
    cursor = 0;
    while (true) {
        const size_t obj_start = beams_sec.find('{', cursor);
        if (obj_start == std::string::npos) break;
        const size_t obj_end = beams_sec.find('}', obj_start);
        if (obj_end == std::string::npos) break;
        const std::string block = beams_sec.substr(obj_start, obj_end - obj_start + 1);
        cursor = obj_end + 1;

        VG_SkeletonBeam b{};
        b.m_a = detail::skel_io::extractUint(block, "a", 0);
        b.m_b = detail::skel_io::extractUint(block, "b", 0);
        b.m_compliance = detail::skel_io::extractFloat(block, "compliance", 0.00004f);
        b.m_yield_strain = detail::skel_io::extractFloat(block, "yield_strain", 0.035f);
        b.m_plasticity_rate = detail::skel_io::extractFloat(block, "plasticity_rate", 0.65f);
        b.m_max_plastic_strain = detail::skel_io::extractFloat(block, "max_plastic_strain", 0.60f);
        b.m_break_strain = detail::skel_io::extractFloat(block, "break_strain", 0.42f);
        b.m_group = detail::skel_io::extractString(block, "group");
        if (b.m_group.empty()) {
            b.m_group = "chassis";
        }
        out_skel.m_beams.push_back(b);
    }

    const std::string tris_sec = detail::skel_io::extractArraySection(content, "triangles");
    cursor = 0;
    while (true) {
        const size_t obj_start = tris_sec.find('{', cursor);
        if (obj_start == std::string::npos) break;
        const size_t obj_end = tris_sec.find('}', obj_start);
        if (obj_end == std::string::npos) break;
        const std::string block = tris_sec.substr(obj_start, obj_end - obj_start + 1);
        cursor = obj_end + 1;

        VG_SkeletonTriangle t{};
        t.m_a = detail::skel_io::extractUint(block, "a", 0);
        t.m_b = detail::skel_io::extractUint(block, "b", 0);
        t.m_c = detail::skel_io::extractUint(block, "c", 0);
        out_skel.m_triangles.push_back(t);
    }

    return !out_skel.m_nodes.empty();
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

    nx = std::max<VG_Index>(2, nx);
    ny = std::max<VG_Index>(2, ny);
    nz = std::max<VG_Index>(2, nz);

    VG_Vec3 mn = mesh.m_vertices[0];
    VG_Vec3 mx = mn;
    for (const VG_Vec3& v : mesh.m_vertices) {
        mn = glm::min(mn, v);
        mx = glm::max(mx, v);
    }
    const VG_Vec3 size = glm::max(mx - mn, VG_Vec3(0.05f));
    const VG_Vec3 step{
        size.x / static_cast<VG_Real>(nx - 1),
        size.y / static_cast<VG_Real>(ny - 1),
        size.z / static_cast<VG_Real>(nz - 1)
    };

    const VG_Index total_nodes = nx * ny * nz;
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
                n.m_pos = mn + VG_Vec3(
                    static_cast<VG_Real>(ix) * step.x,
                    static_cast<VG_Real>(iy) * step.y,
                    static_cast<VG_Real>(iz) * step.z
                );
                n.m_mass_kg = node_mass;
                n.m_friction = material.m_dynamic_friction * 0.06f;
                skel.m_nodes.push_back(n);
            }
        }
    }

    std::unordered_set<uint64_t> unique_edges;
    unique_edges.reserve(static_cast<VG_Size>(total_nodes) * 16u);
    auto addBeam = [&](VG_Index a, VG_Index b) {
        const VG_Index lo = std::min(a, b);
        const VG_Index hi = std::max(a, b);
        const uint64_t key = (static_cast<uint64_t>(lo) << 32) | static_cast<uint64_t>(hi);
        if (unique_edges.insert(key).second) {
            VG_SkeletonBeam beam{};
            beam.m_a = lo;
            beam.m_b = hi;
            beam.m_compliance = material.m_distance_compliance;
            beam.m_yield_strain = material.m_yield_strain;
            beam.m_plasticity_rate = material.m_plasticity_rate;
            beam.m_max_plastic_strain = material.m_max_plastic_strain;
            beam.m_break_strain = material.m_break_strain;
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

    if (p_count == 0 || (p_begin + p_count) > particles.size()) {
        return skel;
    }

    VG_Vec3 centroid(0.0f);
    for (VG_Index i = 0; i < p_count; ++i) {
        centroid += particles.m_positions[p_begin + i];
    }
    centroid /= static_cast<VG_Real>(p_count);

    skel.m_nodes.reserve(p_count);
    for (VG_Index i = 0; i < p_count; ++i) {
        const VG_Size p_idx = p_begin + i;
        VG_SkeletonNode n{};
        n.m_pos = particles.m_positions[p_idx] - centroid;
        n.m_mass_kg = (particles.m_inv_masses[p_idx] > 0.0f) ? (1.0f / particles.m_inv_masses[p_idx]) : 0.0f;
        n.m_friction = particles.m_frictions[p_idx];
        skel.m_nodes.push_back(n);
    }

    const VG_Index p_end = p_begin + p_count;
    skel.m_beams.reserve(d_count);
    for (VG_Index i = 0; i < d_count; ++i) {
        if ((d_begin + i) >= solver.m_distance_constraints.size()) break;
        const VG_DistanceConstraint& dc = solver.m_distance_constraints[d_begin + i];
        if (dc.m_idx_a < p_begin || dc.m_idx_a >= p_end || dc.m_idx_b < p_begin || dc.m_idx_b >= p_end) {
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
            t.m_idx_a >= p_begin && t.m_idx_a < p_end &&
            t.m_idx_b >= p_begin && t.m_idx_b < p_end &&
            t.m_idx_c >= p_begin && t.m_idx_c < p_end) {
            skel.m_triangles.push_back({t.m_idx_a - p_begin, t.m_idx_b - p_begin, t.m_idx_c - p_begin});
        }
    }

    return skel;
}

} // namespace vg
