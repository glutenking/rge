#pragma once

#include "vg/vg_particle_system.hpp"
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

struct VG_ObjMesh {
    std::vector<VG_Vec3> m_vertices;
    std::vector<VG_Index> m_indices; // Triángulos (múltiplo de 3)

    void clear() {
        m_vertices.clear();
        m_indices.clear();
    }
};

// Carga mínima de archivos Wavefront .obj (solo posiciones 'v' y caras 'f', triangulando polígonos).
inline bool vg_loadObj(const std::string& path, VG_ObjMesh& out_mesh) {
    std::ifstream file(path);
    if (!file.is_open()) {
        return false;
    }

    out_mesh.clear();
    std::string line;
    std::vector<VG_Index> face_indices;

    while (std::getline(file, line)) {
        if (line.empty() || line[0] == '#') {
            continue;
        }

        std::istringstream iss(line);
        std::string prefix;
        iss >> prefix;

        if (prefix == "v") {
            VG_Vec3 pos{};
            if (iss >> pos.x >> pos.y >> pos.z) {
                out_mesh.m_vertices.push_back(pos);
            }
        } else if (prefix == "f") {
            face_indices.clear();
            std::string token;
            while (iss >> token) {
                const size_t slash = token.find('/');
                const std::string idx_str = (slash == std::string::npos) ? token : token.substr(0, slash);
                if (idx_str.empty()) {
                    continue;
                }
                const int raw_idx = std::stoi(idx_str);
                if (raw_idx > 0) {
                    face_indices.push_back(static_cast<VG_Index>(raw_idx - 1));
                } else if (raw_idx < 0) {
                    const VG_SignedIndex resolved =
                        static_cast<VG_SignedIndex>(out_mesh.m_vertices.size()) + raw_idx;
                    if (resolved >= 0) {
                        face_indices.push_back(static_cast<VG_Index>(resolved));
                    }
                }
            }

            // Triangulación en abanico (fan) para quads o polígonos
            for (size_t i = 1; i + 1 < face_indices.size(); ++i) {
                out_mesh.m_indices.push_back(face_indices[0]);
                out_mesh.m_indices.push_back(face_indices[i]);
                out_mesh.m_indices.push_back(face_indices[i + 1]);
            }
        }
    }

    return !out_mesh.m_vertices.empty() && out_mesh.m_indices.size() >= 3;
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
    const VG_Index base = static_cast<VG_Index>(particles.size());
    VG_Vec3 centroid(0.0f);
    for (const VG_Vec3& v : mesh.m_vertices) {
        const VG_Vec3 world_pos = offset + v * scale;
        centroid += world_pos;
        const VG_Index idx = particles.addParticle(world_pos, inv_mass, VG_Vec3(0.0f), friction);
        solver.setParticleBodyId(idx, body_id);
    }

    VG_Index center_idx = 0;
    if (add_volume_constraints && !mesh.m_vertices.empty()) {
        centroid /= static_cast<VG_Real>(mesh.m_vertices.size());
        center_idx = particles.addParticle(centroid, inv_mass, VG_Vec3(0.0f), friction);
        solver.setParticleBodyId(center_idx, body_id);
    }

    std::unordered_set<uint64_t> unique_edges;
    unique_edges.reserve(mesh.m_indices.size());

    auto addEdge = [&](VG_Index a, VG_Index b) {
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
