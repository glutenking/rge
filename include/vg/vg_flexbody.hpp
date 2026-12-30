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
    static constexpr uint8_t VG_FLEX_UNBOUND = 255;

    std::string m_name;
    std::string m_mesh_path;
    VG_Index m_entity_id = UINT32_MAX;
    VG_Real m_mesh_scale = 1.0f;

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
    // 1 = tetraedro afín 4 nodos, 2 = marco planar 3 nodos (rotación completa 2D), 0 = traslación n0, 255 = sin vincular
    std::vector<uint8_t> m_bind_mode;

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
        m_mesh_scale = mesh_scale;
        const VG_Size v_count = mesh.m_vertices.size();
        m_indices = mesh.m_indices;
        m_rest_vertices.resize(v_count);
        m_deformed_vertices.resize(v_count);
        m_bind_n0.assign(v_count, UINT32_MAX);
        m_bind_n1.assign(v_count, UINT32_MAX);
        m_bind_n2.assign(v_count, UINT32_MAX);
        m_bind_n3.assign(v_count, UINT32_MAX);
        m_bind_coords.assign(v_count, VG_Vec3(0.0f));
        m_rest_len1.assign(v_count, 0.0f);
        m_rest_len2.assign(v_count, 0.0f);
        m_rest_len3.assign(v_count, 0.0f);
        m_bind_mode.assign(v_count, VG_FLEX_UNBOUND);

        for (VG_Size i = 0; i < v_count; ++i) {
            m_rest_vertices[i] = mesh_offset + mesh.m_vertices[i] * mesh_scale;
            m_deformed_vertices[i] = m_rest_vertices[i];
        }

        const VG_Size begin_s = static_cast<VG_Size>(node_begin);
        const VG_Size count_s = static_cast<VG_Size>(node_count);
        if (count_s == 0 || begin_s > particles.size() || count_s > (particles.size() - begin_s)) {
            return;
        }

        std::vector<VG_Index> sorted_local(count_s);
        std::vector<VG_Real> dists_sq(count_s);

        for (VG_Size vi = 0; vi < v_count; ++vi) {
            const VG_Vec3 v = m_rest_vertices[vi];
            for (VG_Size li = 0; li < count_s; ++li) {
                sorted_local[li] = static_cast<VG_Index>(li);
                const VG_Vec3 d = particles.m_positions[begin_s + li] - v;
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

            for (VG_Size k = 1; k < count_s; ++k) {
                const VG_Index cand = node_begin + sorted_local[k];
                const VG_Vec3 d = particles.m_positions[cand] - p0;
                const VG_Real ld = glm::length(d);
                if (ld <= 1e-5f) {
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
                const VG_Real l2 = glm::length(e2);
                const VG_Real l3 = glm::length(e3);
                const glm::mat3 basis(e1, e2, e3);
                const VG_Real det = glm::determinant(basis);
                // Comprobación invariante de escala (funciona igual en jaulas de 4 cm o 4 m)
                const VG_Real min_det = 1e-6f * l1 * l2 * l3;
                if (std::abs(det) > min_det) {
                    const VG_Vec3 u = glm::inverse(basis) * (v - p0);
                    if (std::isfinite(u.x) && std::isfinite(u.y) && std::isfinite(u.z) && glm::length(u) <= 3.5f) {
                        m_bind_n0[vi] = n0;
                        m_bind_n1[vi] = n1;
                        m_bind_n2[vi] = n2;
                        m_bind_n3[vi] = n3;
                        m_bind_coords[vi] = u;
                        m_rest_len1[vi] = l1;
                        m_rest_len2[vi] = l2;
                        m_rest_len3[vi] = l3;
                        m_bind_mode[vi] = 1;
                        continue;
                    }
                }
            }

            // Modo planar 2D (3 nodos): permite rotación completa en hojas/telas coplanares
            if (found_n1 && found_n2 && l12 > 1e-8f) {
                const VG_Vec3 nrm = c12 / l12;
                const VG_Real l2 = glm::length(e2);
                const glm::mat3 basis(e1, e2, nrm);
                const VG_Vec3 u = glm::inverse(basis) * (v - p0);
                if (std::isfinite(u.x) && std::isfinite(u.y) && std::isfinite(u.z) && glm::length(u) <= 5.0f) {
                    m_bind_n0[vi] = n0;
                    m_bind_n1[vi] = n1;
                    m_bind_n2[vi] = n2;
                    m_bind_coords[vi] = u;
                    m_rest_len1[vi] = l1;
                    m_rest_len2[vi] = l2;
                    m_bind_mode[vi] = 2;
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
        if (m_bind_mode.size() != v_count || m_bind_n0.size() != v_count ||
            m_bind_n1.size() != v_count || m_bind_n2.size() != v_count ||
            m_bind_n3.size() != v_count || m_bind_coords.size() != v_count) {
            return;
        }

        auto isFiniteVec = [](const VG_Vec3& v) {
            return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
        };

        for (VG_Size i = 0; i < v_count; ++i) {
            const uint8_t mode = m_bind_mode[i];
            if (mode == VG_FLEX_UNBOUND) {
                continue;
            }
            const VG_Index n0 = m_bind_n0[i];
            if (n0 >= p_count) {
                continue;
            }
            const VG_Vec3 p0 = particles.m_positions[n0];
            if (!isFiniteVec(p0)) {
                continue;
            }

            if (mode == 1) {
                const VG_Index n1 = m_bind_n1[i];
                const VG_Index n2 = m_bind_n2[i];
                const VG_Index n3 = m_bind_n3[i];
                if (n1 >= p_count || n2 >= p_count || n3 >= p_count) {
                    continue;
                }
                const VG_Vec3 p1 = particles.m_positions[n1];
                const VG_Vec3 p2 = particles.m_positions[n2];
                const VG_Vec3 p3 = particles.m_positions[n3];
                if (!isFiniteVec(p1) || !isFiniteVec(p2) || !isFiniteVec(p3)) {
                    continue;
                }

                const VG_Vec3 u = m_bind_coords[i];
                VG_Vec3 d1 = p1 - p0;
                VG_Vec3 d2 = p2 - p0;
                VG_Vec3 d3 = p3 - p0;

                const VG_Real r1 = m_rest_len1[i];
                const VG_Real r2 = m_rest_len2[i];
                const VG_Real r3 = m_rest_len3[i];
                const VG_Real len1 = glm::length(d1);
                const VG_Real len2 = glm::length(d2);
                const VG_Real len3 = glm::length(d3);

                // Umbral de desprendimiento (2.2x) muy por encima de estiramiento elástico normal (1.15-1.35x)
                constexpr VG_Real detach_mult = 2.2f;
                const bool det1 = (r1 > 1e-5f && len1 > r1 * detach_mult);
                const bool det2 = (r2 > 1e-5f && len2 > r2 * detach_mult);
                const bool det3 = (r3 > 1e-5f && len3 > r3 * detach_mult);

                // Solo re-anclar a (n1,n2,n3) si TODOS los pares de (n1,n2,n3) siguen intactos
                if (det1 && det2 && det3) {
                    const VG_Real span12 = (r1 + r2) * detach_mult;
                    const VG_Real span23 = (r2 + r3) * detach_mult;
                    const VG_Real span31 = (r3 + r1) * detach_mult;
                    if (glm::length(p2 - p1) <= span12 &&
                        glm::length(p3 - p2) <= span23 &&
                        glm::length(p1 - p3) <= span31) {
                        m_deformed_vertices[i] = (p1 + p2 + p3) * (1.0f / 3.0f);
                        continue;
                    }
                }

                // Reconstruir ejes individuales desprendidos desde los ejes intactos (sin torcer hacia escombros lejanos)
                if (det1 && !det2 && !det3) {
                    const VG_Vec3 cr = glm::cross(d2, d3);
                    const VG_Real cl = glm::length(cr);
                    if (cl > 1e-5f) d1 = (cr / cl) * r1;
                } else if (det2 && !det1 && !det3) {
                    const VG_Vec3 cr = glm::cross(d3, d1);
                    const VG_Real cl = glm::length(cr);
                    if (cl > 1e-5f) d2 = (cr / cl) * r2;
                } else if (det3 && !det1 && !det2) {
                    const VG_Vec3 cr = glm::cross(d1, d2);
                    const VG_Real cl = glm::length(cr);
                    if (cl > 1e-5f) d3 = (cr / cl) * r3;
                }

                constexpr VG_Real max_stretch = 1.45f;
                if (r1 > 1e-5f && glm::length(d1) > r1 * max_stretch) d1 *= (r1 * max_stretch / glm::length(d1));
                if (r2 > 1e-5f && glm::length(d2) > r2 * max_stretch) d2 *= (r2 * max_stretch / glm::length(d2));
                if (r3 > 1e-5f && glm::length(d3) > r3 * max_stretch) d3 *= (r3 * max_stretch / glm::length(d3));

                m_deformed_vertices[i] = p0 + u.x * d1 + u.y * d2 + u.z * d3;
            } else if (mode == 2) {
                const VG_Index n1 = m_bind_n1[i];
                const VG_Index n2 = m_bind_n2[i];
                if (n1 >= p_count || n2 >= p_count) continue;
                const VG_Vec3 p1 = particles.m_positions[n1];
                const VG_Vec3 p2 = particles.m_positions[n2];
                if (!isFiniteVec(p1) || !isFiniteVec(p2)) continue;
                const VG_Vec3 d1 = p1 - p0;
                const VG_Vec3 d2 = p2 - p0;
                const VG_Vec3 cr = glm::cross(d1, d2);
                const VG_Real cl = glm::length(cr);
                const VG_Vec3 nrm = (cl > 1e-6f) ? (cr / cl) : VG_Vec3(0.0f, 1.0f, 0.0f);
                const VG_Vec3 u = m_bind_coords[i];
                m_deformed_vertices[i] = p0 + u.x * d1 + u.y * d2 + u.z * nrm;
            } else {
                m_deformed_vertices[i] = p0 + m_bind_coords[i];
            }
        }
    }

    // Devuelve true si el triángulo se ha desgarrado o contiene vértices no finitos (NaN/Inf).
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
            if (!std::isfinite(rest_len) || !std::isfinite(def_len)) {
                return true;
            }
            const VG_Real limit = std::max(rest_len * 1.85f, rest_len + 0.40f);
            return def_len > limit;
        };
        return edgeTorn(i0, i1) || edgeTorn(i1, i2) || edgeTorn(i2, i0);
    }
};

} // namespace vg
