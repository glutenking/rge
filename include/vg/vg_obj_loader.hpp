#pragma once

#include "vg/vg_particle_system.hpp"
#include "vg/vg_types.hpp"
#include "vg/vg_xpbd_solver.hpp"

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <fstream>
#include <locale>
#include <sstream>
#include <string>
#include <unordered_set>
#include <vector>

namespace vg {

struct VG_ObjMesh {
    std::vector<VG_Vec3> m_vertices;
    std::vector<VG_Index> m_indices; // Triángulos (múltiplo de 3)

    void clear() {
        m_vertices.clear();
        m_indices.clear();
    }
};

// Carga robusta de archivos Wavefront .obj (sin excepciones, tolera comentarios en línea y valida índices).
inline bool vg_loadObj(const std::string& path, VG_ObjMesh& out_mesh) {
    std::ifstream file(path);
    if (!file.is_open()) {
        return false;
    }

    VG_ObjMesh tmp;
    std::string line;
    std::vector<VG_Index> face_indices;

    while (std::getline(file, line)) {
        const size_t hash_pos = line.find('#');
        if (hash_pos != std::string::npos) {
            line.resize(hash_pos);
        }
        if (line.empty()) {
            continue;
        }

        std::istringstream iss(line);
        iss.imbue(std::locale::classic());
        std::string prefix;
        if (!(iss >> prefix)) {
            continue;
        }

        if (prefix == "v") {
            VG_Vec3 pos{};
            if ((iss >> pos.x >> pos.y >> pos.z) &&
                std::isfinite(pos.x) && std::isfinite(pos.y) && std::isfinite(pos.z)) {
                tmp.m_vertices.push_back(pos);
            }
        } else if (prefix == "f") {
            face_indices.clear();
            std::string token;
            bool face_valid = true;
            while (iss >> token) {
                const size_t slash = token.find('/');
                const std::string idx_str = (slash == std::string::npos) ? token : token.substr(0, slash);
                if (idx_str.empty()) {
                    face_valid = false;
                    break;
                }
                const char* cptr = idx_str.c_str();
                char* endp = nullptr;
                errno = 0;
                const long long raw_idx = std::strtoll(cptr, &endp, 10);
                if (endp == cptr || *endp != '\0' || errno == ERANGE || raw_idx == 0) {
                    face_valid = false;
                    break;
                }
                if (raw_idx > 0) {
                    if (raw_idx - 1 > static_cast<long long>(UINT32_MAX)) {
                        face_valid = false;
                        break;
                    }
                    face_indices.push_back(static_cast<VG_Index>(raw_idx - 1));
                } else {
                    const long long resolved = static_cast<long long>(tmp.m_vertices.size()) + raw_idx;
                    if (resolved < 0 || resolved > static_cast<long long>(UINT32_MAX)) {
                        face_valid = false;
                        break;
                    }
                    face_indices.push_back(static_cast<VG_Index>(resolved));
                }
            }

            if (face_valid && face_indices.size() >= 3) {
                for (size_t i = 1; i + 1 < face_indices.size(); ++i) {
                    const VG_Index a = face_indices[0];
                    const VG_Index b = face_indices[i];
                    const VG_Index c = face_indices[i + 1];
                    if (a != b && b != c && a != c) {
                        tmp.m_indices.push_back(a);
                        tmp.m_indices.push_back(b);
                        tmp.m_indices.push_back(c);
                    }
                }
            }
        }
    }

    // Filtrar triángulos con índices fuera de rango (protege contra referencias positivas inválidas)
    const VG_Size vcount = tmp.m_vertices.size();
    std::vector<VG_Index> valid_indices;
    valid_indices.reserve(tmp.m_indices.size());
    for (VG_Size i = 0; i + 2 < tmp.m_indices.size(); i += 3) {
        const VG_Index a = tmp.m_indices[i];
        const VG_Index b = tmp.m_indices[i + 1];
        const VG_Index c = tmp.m_indices[i + 2];
        if (a < vcount && b < vcount && c < vcount && a != b && b != c && a != c) {
            valid_indices.push_back(a);
            valid_indices.push_back(b);
            valid_indices.push_back(c);
        }
    }
    tmp.m_indices = std::move(valid_indices);

    if (tmp.m_vertices.empty() || tmp.m_indices.size() < 3) {
        return false;
    }
    out_mesh = std::move(tmp);
    return true;
}

// Convierte una malla VG_ObjMesh en partículas, aristas de distancia (sin duplicados) y triángulos de colisión.
inline void vg_addObjToSolver(
    const VG_ObjMesh& mesh,
    VG_ParticleSystem& particles,
    VG_XpbdSolver& solver,
    const VG_Vec3& offset,
    VG_Real scale = 1.0f,
    VG_Real compliance = 0.0008f,
    VG_Index body_id = 1,
    VG_Real inv_mass = 1.0f,
    VG_Real friction = 0.02f,
    bool add_volume_constraints = true,
    VG_Real volume_compliance = 0.0001f
) {
    const VG_Size vcount = mesh.m_vertices.size();
    if (vcount == 0) {
        return;
    }

    const VG_Index base = static_cast<VG_Index>(particles.size());
    VG_Vec3 centroid(0.0f);
    for (const VG_Vec3& v : mesh.m_vertices) {
        const VG_Vec3 world_pos = offset + v * scale;
        centroid += world_pos;
        const VG_Index idx = particles.addParticle(world_pos, inv_mass, VG_Vec3(0.0f), std::clamp(friction, 0.0f, 1.0f));
        solver.setParticleBodyId(idx, body_id);
    }

    VG_Index center_idx = 0;
    if (add_volume_constraints) {
        centroid /= static_cast<VG_Real>(vcount);
        center_idx = particles.addParticle(centroid, inv_mass, VG_Vec3(0.0f), std::clamp(friction, 0.0f, 1.0f));
        solver.setParticleBodyId(center_idx, body_id);
    }

    std::unordered_set<uint64_t> unique_edges;
    unique_edges.reserve(mesh.m_indices.size());

    auto addEdge = [&](VG_Index a, VG_Index b) {
        if (a == b || a >= vcount || b >= vcount) return;
        const VG_Index lo = std::min(a, b);
        const VG_Index hi = std::max(a, b);
        const uint64_t key = (static_cast<uint64_t>(lo) << 32) | static_cast<uint64_t>(hi);
        if (unique_edges.insert(key).second) {
            solver.addDistanceConstraint(particles, base + lo, base + hi, compliance);
        }
    };

    for (size_t i = 0; i + 2 < mesh.m_indices.size(); i += 3) {
        const VG_Index a = mesh.m_indices[i];
        const VG_Index b = mesh.m_indices[i + 1];
        const VG_Index c = mesh.m_indices[i + 2];
        if (a >= vcount || b >= vcount || c >= vcount || a == b || b == c || a == c) {
            continue;
        }

        addEdge(a, b);
        addEdge(b, c);
        addEdge(c, a);

        solver.addSurfaceTriangle(base + a, base + b, base + c, body_id);

        if (add_volume_constraints) {
            solver.addVolumeConstraint(
                particles,
                center_idx,
                base + a,
                base + b,
                base + c,
                volume_compliance
            );
        }
    }
}

} // namespace vg
