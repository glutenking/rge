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
    std::vector<VG_Real> m_rest_len1;
    std::vector<VG_Real> m_rest_len2;
    std::vector<VG_Real> m_rest_len3;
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
        m_rest_len1.clear();
        m_rest_len2.clear();
        m_rest_len3.clear();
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
        m_rest_len1.assign(v_count, 0.0f);
        m_rest_len2.assign(v_count, 0.0f);
        m_rest_len3.assign(v_count, 0.0f);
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
                if (std::abs(det) > 1e-4f) {
                    const VG_Vec3 u = glm::inverse(basis) * (v - p0);
                    if (glm::length(u) <= 3.0f) {
                        m_bind_n0[vi] = n0;
                        m_bind_n1[vi] = n1;
                        m_bind_n2[vi] = n2;
                        m_bind_n3[vi] = n3;
                        m_bind_coords[vi] = u;
                        m_rest_len1[vi] = glm::length(e1);
                        m_rest_len2[vi] = glm::length(e2);
                        m_rest_len3[vi] = glm::length(e3);
                        m_bind_mode[vi] = 1;
                        continue;
                    }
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
                const VG_Vec3 p1 = particles.m_positions[n1];
                const VG_Vec3 p2 = particles.m_positions[n2];
                const VG_Vec3 p3 = particles.m_positions[n3];
                const VG_Vec3 u = m_bind_coords[i];
                VG_Vec3 d1 = p1 - p0;
                VG_Vec3 d2 = p2 - p0;
                VG_Vec3 d3 = p3 - p0;

                // Evitar crecimiento visual o picos si un nodo de referencia se estira/rompe
                constexpr VG_Real max_stretch = 1.15f;
                const VG_Real l1_max = m_rest_len1[i] * max_stretch;
                const VG_Real l2_max = m_rest_len2[i] * max_stretch;
                const VG_Real l3_max = m_rest_len3[i] * max_stretch;
                const VG_Real len1 = glm::length(d1);
                const VG_Real len2 = glm::length(d2);
                const VG_Real len3 = glm::length(d3);

                // Si el nodo ancla n0 salió despedido mientras n1, n2, n3 siguen juntos, re-anclar al centro de (n1,n2,n3)
                if (l1_max > 1e-5f && l2_max > 1e-5f && l3_max > 1e-5f &&
                    len1 > l1_max && len2 > l2_max && len3 > l3_max) {
                    const VG_Real span12_max = (m_rest_len1[i] + m_rest_len2[i]) * max_stretch;
                    if (glm::length(p2 - p1) <= span12_max) {
                        m_deformed_vertices[i] = (p1 + p2 + p3) * (1.0f / 3.0f);
                        continue;
                    }
                }

                if (l1_max > 1e-5f && len1 > l1_max) d1 *= (l1_max / len1);
                if (l2_max > 1e-5f && len2 > l2_max) d2 *= (l2_max / len2);
                if (l3_max > 1e-5f && len3 > l3_max) d3 *= (l3_max / len3);

                m_deformed_vertices[i] = p0 + u.x * d1 + u.y * d2 + u.z * d3;
            } else {
                m_deformed_vertices[i] = p0 + m_bind_coords[i];
            }
        }
    }

    // Devuelve true si el triángulo se ha desgarrado (ej. un nodo salió despedido al romperse vigas).
    bool isTriangleTorn(VG_Size tri_base_idx) const {
        if (tri_base_idx + 2 >= m_indices.size()) {
            return true;
        }
        const VG_Index i0 = m_indices[tri_base_idx];
        const VG_Index i1 = m_indices[tri_base_idx + 1];
        const VG_Index i2 = m_indices[tri_base_idx + 2];
        const VG_Size v_count = m_deformed_vertices.size();
        if (i0 >= v_count || i1 >= v_count || i2 >= v_count || v_count != m_rest_vertices.size()) {
            return true;
        }

        auto edgeTorn = [&](VG_Index a, VG_Index b) -> bool {
            const VG_Real rest_len = glm::length(m_rest_vertices[b] - m_rest_vertices[a]);
            const VG_Real def_len = glm::length(m_deformed_vertices[b] - m_deformed_vertices[a]);
            const VG_Real limit = std::max(rest_len * 1.85f, rest_len + 0.40f);
            return def_len > limit;
        };
        return edgeTorn(i0, i1) || edgeTorn(i1, i2) || edgeTorn(i2, i0);
    }
};

} // namespace vg
