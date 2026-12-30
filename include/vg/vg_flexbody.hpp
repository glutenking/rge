#pragma once

#include "vg/vg_obj_loader.hpp"
#include "vg/vg_particle_system.hpp"
#include "vg/vg_types.hpp"

#include <glm/mat3x3.hpp>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <string>
#include <vector>

namespace vg {

// Malla visual deformable (SoA) vinculada a un esqueleto Node-Beam mediante coordenadas afines locales.
struct VG_FlexbodyMesh {
    std::string m_name;
    std::string m_mesh_path;
    VG_Index m_entity_id = UINT32_MAX;

    std::vector<VG_Vec3> m_rest_vertices;
    std::vector<VG_Vec3> m_deformed_vertices;
    std::vector<VG_Index> m_indices;

    // Bindings SoA a nodos globales en VG_ParticleSystem
    std::vector<VG_Index> m_bind_n0;
    std::vector<VG_Index> m_bind_n1;
    std::vector<VG_Index> m_bind_n2;
    std::vector<VG_Index> m_bind_n3;
    std::vector<VG_Vec3> m_bind_coords; // (u, v, w) en marco local (e1, e2, e3), o offset si modo 0
    std::vector<uint8_t> m_bind_mode;   // 1 = tetraedro afín 4 nodos, 0 = fallback desplazamiento desde n0

    void clear() {
        m_rest_vertices.clear();
        m_deformed_vertices.clear();
        m_indices.clear();
        m_bind_n0.clear();
        m_bind_n1.clear();
        m_bind_n2.clear();
        m_bind_n3.clear();
        m_bind_coords.clear();
        m_bind_mode.clear();
    }

    void bindToNodes(
        const VG_ObjMesh& mesh,
        const VG_Vec3& mesh_offset,
        VG_Real mesh_scale,
        const VG_ParticleSystem& particles,
        VG_Index node_begin,
        VG_Index node_count
    ) {
        clear();
        const VG_Size v_count = mesh.m_vertices.size();
        m_indices = mesh.m_indices;
        m_rest_vertices.resize(v_count);
        m_deformed_vertices.resize(v_count);
        m_bind_n0.assign(v_count, 0);
        m_bind_n1.assign(v_count, 0);
        m_bind_n2.assign(v_count, 0);
        m_bind_n3.assign(v_count, 0);
        m_bind_coords.assign(v_count, VG_Vec3(0.0f));
        m_bind_mode.assign(v_count, 0);

        for (VG_Size i = 0; i < v_count; ++i) {
            m_rest_vertices[i] = mesh_offset + mesh.m_vertices[i] * mesh_scale;
            m_deformed_vertices[i] = m_rest_vertices[i];
        }

        if (node_count == 0 || (node_begin + node_count) > particles.size()) {
            return;
        }

        std::vector<VG_Index> sorted_local(node_count);
        std::vector<VG_Real> dists_sq(node_count);

        for (VG_Size vi = 0; vi < v_count; ++vi) {
            const VG_Vec3 v = m_rest_vertices[vi];
            for (VG_Index li = 0; li < node_count; ++li) {
                sorted_local[li] = li;
                const VG_Vec3 d = particles.m_positions[node_begin + li] - v;
                dists_sq[li] = glm::dot(d, d);
            }
            std::sort(sorted_local.begin(), sorted_local.end(), [&](VG_Index a, VG_Index b) {
                return dists_sq[a] < dists_sq[b];
            });

            const VG_Index n0 = node_begin + sorted_local[0];
            const VG_Vec3 p0 = particles.m_positions[n0];

            bool found_n1 = false;
            bool found_n2 = false;
            bool found_n3 = false;
            VG_Index n1 = n0;
            VG_Index n2 = n0;
            VG_Index n3 = n0;
            VG_Vec3 e1(0.0f);
            VG_Vec3 e2(0.0f);
            VG_Vec3 e3(0.0f);
            VG_Vec3 c12(0.0f);
            VG_Real l1 = 0.0f;
            VG_Real l12 = 0.0f;

            for (VG_Index k = 1; k < node_count; ++k) {
                const VG_Index cand = node_begin + sorted_local[k];
                const VG_Vec3 d = particles.m_positions[cand] - p0;
                const VG_Real ld = glm::length(d);
                if (ld <= 1e-4f) {
                    continue;
                }

                if (!found_n1) {
                    n1 = cand;
                    e1 = d;
                    l1 = ld;
                    found_n1 = true;
                } else if (!found_n2) {
                    const VG_Vec3 cr = glm::cross(e1, d);
                    const VG_Real lcr = glm::length(cr);
                    if (lcr > 0.05f * l1 * ld) {
                        n2 = cand;
                        e2 = d;
                        c12 = cr;
                        l12 = lcr;
                        found_n2 = true;
                    }
                } else if (!found_n3) {
                    const VG_Real vol_proj = std::abs(glm::dot(c12, d));
                    if (vol_proj > 0.05f * l12 * ld) {
                        n3 = cand;
                        e3 = d;
                        found_n3 = true;
                        break;
                    }
                }
            }

            if (found_n1 && found_n2 && found_n3) {
                const glm::mat3 basis(e1, e2, e3);
                const VG_Real det = glm::determinant(basis);
                if (std::abs(det) > 1e-6f) {
                    const VG_Vec3 u = glm::inverse(basis) * (v - p0);
                    m_bind_n0[vi] = n0;
                    m_bind_n1[vi] = n1;
                    m_bind_n2[vi] = n2;
                    m_bind_n3[vi] = n3;
                    m_bind_coords[vi] = u;
                    m_bind_mode[vi] = 1;
                    continue;
                }
            }

            m_bind_n0[vi] = n0;
            m_bind_coords[vi] = v - p0;
            m_bind_mode[vi] = 0;
        }
    }

    // Actualiza posiciones deformadas sin ninguna asignación dinámica.
    void updateDeformedVertices(const VG_ParticleSystem& particles) {
        const VG_Size v_count = m_rest_vertices.size();
        const VG_Size p_count = particles.size();
        for (VG_Size i = 0; i < v_count; ++i) {
            const VG_Index n0 = m_bind_n0[i];
            if (n0 >= p_count) {
                continue;
            }
            const VG_Vec3 p0 = particles.m_positions[n0];
            if (m_bind_mode[i] == 1) {
                const VG_Index n1 = m_bind_n1[i];
                const VG_Index n2 = m_bind_n2[i];
                const VG_Index n3 = m_bind_n3[i];
                if (n1 >= p_count || n2 >= p_count || n3 >= p_count) {
                    continue;
                }
                const VG_Vec3 u = m_bind_coords[i];
                m_deformed_vertices[i] =
                    p0 +
                    u.x * (particles.m_positions[n1] - p0) +
                    u.y * (particles.m_positions[n2] - p0) +
                    u.z * (particles.m_positions[n3] - p0);
            } else {
                m_deformed_vertices[i] = p0 + m_bind_coords[i];
            }
        }
    }
};

} // namespace vg
