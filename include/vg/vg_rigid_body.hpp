#pragma once

#include "vg/vg_particle_system.hpp"
#include "vg/vg_types.hpp"

#include <glm/gtc/quaternion.hpp>

#include <algorithm>
#include <cmath>
#include <vector>

namespace vg {

// Contenedor SoA para cuerpos rígidos XPBD (cajas orientadas con cuaternión).
struct VG_RigidBodySystem {
    std::vector<VG_Vec3> m_positions;
    std::vector<VG_Vec3> m_prev_positions;
    std::vector<VG_Quat> m_orientations;
    std::vector<VG_Quat> m_prev_orientations;
    std::vector<VG_Vec3> m_linear_velocities;
    std::vector<VG_Vec3> m_angular_velocities;
    std::vector<VG_Real> m_inv_masses;
    std::vector<VG_Vec3> m_inv_inertias;
    std::vector<VG_Vec3> m_half_extents;
    std::vector<VG_Real> m_sleep_timers;
    std::vector<uint8_t> m_is_sleeping;
    std::vector<VG_SignedIndex> m_no_collide_group; // >= 0: evita auto-colisión entre huesos del mismo personaje

    // Buffers scratch pre-alocados (cero asignaciones dentro de step(), sin límite fijo de 256 cuerpos)
    std::vector<VG_Real> m_pre_vys;
    std::vector<uint8_t> m_hit_ground;
    std::vector<uint8_t> m_had_support;
    std::vector<uint8_t> m_wake_visited;
    std::vector<VG_Index> m_wake_queue;

    void reserve(VG_Size capacity) {
        m_positions.reserve(capacity);
        m_prev_positions.reserve(capacity);
        m_orientations.reserve(capacity);
        m_prev_orientations.reserve(capacity);
        m_linear_velocities.reserve(capacity);
        m_angular_velocities.reserve(capacity);
        m_inv_masses.reserve(capacity);
        m_inv_inertias.reserve(capacity);
        m_half_extents.reserve(capacity);
        m_sleep_timers.reserve(capacity);
        m_is_sleeping.reserve(capacity);
        m_no_collide_group.reserve(capacity);
        m_pre_vys.reserve(capacity);
        m_hit_ground.reserve(capacity);
        m_had_support.reserve(capacity);
        m_wake_visited.reserve(capacity);
        m_wake_queue.reserve(capacity);
    }

    void clear() {
        m_positions.clear();
        m_prev_positions.clear();
        m_orientations.clear();
        m_prev_orientations.clear();
        m_linear_velocities.clear();
        m_angular_velocities.clear();
        m_inv_masses.clear();
        m_inv_inertias.clear();
        m_half_extents.clear();
        m_sleep_timers.clear();
        m_is_sleeping.clear();
        m_no_collide_group.clear();
        m_pre_vys.clear();
        m_hit_ground.clear();
        m_had_support.clear();
        m_wake_visited.clear();
        m_wake_queue.clear();
    }

    bool empty() const {
        return m_positions.empty();
    }

    void wakeBody(VG_Index index) {
        if (index < m_is_sleeping.size()) {
            m_is_sleeping[index] = 0;
            m_sleep_timers[index] = 0.0f;
        }
    }

    void wakeAll() {
        for (VG_Size i = 0; i < m_is_sleeping.size(); ++i) {
            m_is_sleeping[i] = 0;
            m_sleep_timers[i] = 0.0f;
        }
    }

    // Despierta únicamente la isla de contacto conectada al cuerpo start_idx (BFS por proximidad AABB rotada).
    // Usa buffers pre-alocados m_wake_visited/m_wake_queue (cero heap allocs dentro de step()).
    void wakeIsland(VG_Index start_idx, VG_Real margin_m = 0.06f) {
        const VG_Size count = m_positions.size();
        if (start_idx >= count) {
            return;
        }

        if (m_wake_visited.size() < count) {
            m_wake_visited.resize(count, 0);
        }
        std::fill(m_wake_visited.begin(), m_wake_visited.begin() + static_cast<std::ptrdiff_t>(count), static_cast<uint8_t>(0));
        m_wake_queue.clear();
        if (m_wake_queue.capacity() < count) {
            m_wake_queue.reserve(count);
        }

        auto worldHalfExtents = [&](VG_Size i) -> VG_Vec3 {
            const glm::mat3 rot = glm::mat3_cast(m_orientations[i]);
            const VG_Vec3 he = m_half_extents[i];
            return VG_Vec3(
                std::abs(rot[0].x) * he.x + std::abs(rot[1].x) * he.y + std::abs(rot[2].x) * he.z,
                std::abs(rot[0].y) * he.x + std::abs(rot[1].y) * he.y + std::abs(rot[2].y) * he.z,
                std::abs(rot[0].z) * he.x + std::abs(rot[1].z) * he.y + std::abs(rot[2].z) * he.z
            );
        };

        m_wake_visited[start_idx] = 1;
        wakeBody(start_idx);
        m_wake_queue.push_back(start_idx);

        VG_Size head = 0;
        while (head < m_wake_queue.size()) {
            const VG_Size a = m_wake_queue[head++];
            const VG_Vec3 pos_a = m_positions[a];
            const VG_Vec3 whe_a = worldHalfExtents(a) + VG_Vec3(margin_m);

            for (VG_Size b = 0; b < count; ++b) {
                if (m_wake_visited[b] != 0 || m_inv_masses[b] <= 0.0f) {
                    continue;
                }
                const VG_Vec3 whe_b = worldHalfExtents(b) + VG_Vec3(margin_m);
                const VG_Vec3 d = glm::abs(m_positions[b] - pos_a);
                if (d.x <= (whe_a.x + whe_b.x) &&
                    d.y <= (whe_a.y + whe_b.y) &&
                    d.z <= (whe_a.z + whe_b.z)) {
                    m_wake_visited[b] = 1;
                    wakeBody(static_cast<VG_Index>(b));
                    m_wake_queue.push_back(static_cast<VG_Index>(b));
                }
            }
        }
    }

    static VG_Vec3 computeBoxInvInertia(VG_Real mass_kg, const VG_Vec3& half_extents) {
        if (!(mass_kg > 0.0f)) {
            return VG_Vec3(0.0f);
        }
        const VG_Vec3 sz = glm::max(glm::abs(half_extents), VG_Vec3(1e-4f)) * 2.0f;
        const VG_Real factor = mass_kg / 12.0f;
        const VG_Real ix = factor * (sz.y * sz.y + sz.z * sz.z);
        const VG_Real iy = factor * (sz.x * sz.x + sz.z * sz.z);
        const VG_Real iz = factor * (sz.x * sz.x + sz.y * sz.y);
        return VG_Vec3(
            (ix > 1e-12f) ? (1.0f / ix) : 0.0f,
            (iy > 1e-12f) ? (1.0f / iy) : 0.0f,
            (iz > 1e-12f) ? (1.0f / iz) : 0.0f
        );
    }

    VG_Index addBox(
        const VG_Vec3& position,
        const VG_Vec3& half_extents,
        VG_Real mass_kg,
        const VG_Quat& orientation = VG_Quat(1.0f, 0.0f, 0.0f, 0.0f),
        const VG_Vec3& angular_velocity = VG_Vec3(0.0f)
    ) {
        const VG_Index index = static_cast<VG_Index>(m_positions.size());
        const VG_Vec3 safe_he = glm::max(glm::abs(half_extents), VG_Vec3(1e-4f));
        const VG_Real safe_mass = std::isfinite(mass_kg) ? mass_kg : 0.0f;
        const VG_Real inv_mass = (safe_mass > 0.0f) ? (1.0f / safe_mass) : 0.0f;
        const VG_Vec3 inv_inertia = computeBoxInvInertia(safe_mass, safe_he);

        const VG_Real q_len_sq = glm::dot(orientation, orientation);
        const VG_Quat q = (std::isfinite(q_len_sq) && q_len_sq > 1e-12f)
            ? (orientation / std::sqrt(q_len_sq))
            : VG_Quat(1.0f, 0.0f, 0.0f, 0.0f);

        m_positions.push_back(position);
        m_prev_positions.push_back(position);
        m_orientations.push_back(q);
        m_prev_orientations.push_back(q);
        m_linear_velocities.push_back(VG_Vec3(0.0f));
        m_angular_velocities.push_back(angular_velocity);
        m_inv_masses.push_back(inv_mass);
        m_inv_inertias.push_back(inv_inertia);
        m_half_extents.push_back(safe_he);
        m_sleep_timers.push_back(0.0f);
        m_is_sleeping.push_back(0);
        m_no_collide_group.push_back(-1);

        m_pre_vys.push_back(0.0f);
        m_hit_ground.push_back(0);
        m_had_support.push_back(0);
        m_wake_visited.push_back(0);
        return index;
    }

    VG_Size size() const {
        return m_positions.size();
    }

    // Elimina un cuerpo rígido por índice desplazando los buffers SoA (preserva el orden relativo).
    bool removeBody(VG_Index idx) {
        if (idx >= m_positions.size()) return false;
        const auto off = static_cast<std::ptrdiff_t>(idx);
        m_positions.erase(m_positions.begin() + off);
        m_prev_positions.erase(m_prev_positions.begin() + off);
        m_orientations.erase(m_orientations.begin() + off);
        m_prev_orientations.erase(m_prev_orientations.begin() + off);
        m_linear_velocities.erase(m_linear_velocities.begin() + off);
        m_angular_velocities.erase(m_angular_velocities.begin() + off);
        m_inv_masses.erase(m_inv_masses.begin() + off);
        m_inv_inertias.erase(m_inv_inertias.begin() + off);
        m_half_extents.erase(m_half_extents.begin() + off);
        m_sleep_timers.erase(m_sleep_timers.begin() + off);
        m_is_sleeping.erase(m_is_sleeping.begin() + off);
        m_no_collide_group.erase(m_no_collide_group.begin() + off);
        m_pre_vys.erase(m_pre_vys.begin() + off);
        m_hit_ground.erase(m_hit_ground.begin() + off);
        m_had_support.erase(m_had_support.begin() + off);
        m_wake_visited.erase(m_wake_visited.begin() + off);
        return true;
    }
};

namespace detail {

struct VG_RigidContactManifold {
    VG_Vec3 m_normal{0.0f, 1.0f, 0.0f}; // Apunta de A hacia B
    VG_Vec3 m_points[8]{};
    VG_Real m_penetrations[8]{};
    VG_Index m_count = 0;
    VG_Real m_max_penetration = 0.0f;
};

inline VG_Quat vg_safeNormalizeQuat(const VG_Quat& q) {
    const VG_Real len_sq = glm::dot(q, q);
    if (!std::isfinite(len_sq) || len_sq <= 1e-12f) {
        return VG_Quat(1.0f, 0.0f, 0.0f, 0.0f);
    }
    return q / std::sqrt(len_sq);
}

inline VG_Index vg_clipPolygonAgainstPlane(
    const VG_Vec3* in_verts,
    VG_Index in_count,
    const VG_Vec3& plane_origin,
    const VG_Vec3& plane_normal,
    VG_Real plane_limit,
    VG_Vec3* out_verts
) {
    if (in_count == 0) {
        return 0;
    }
    VG_Index out_count = 0;
    VG_Vec3 prev = in_verts[in_count - 1];
    VG_Real prev_dist = glm::dot(prev - plane_origin, plane_normal) - plane_limit;

    for (VG_Index i = 0; i < in_count; ++i) {
        const VG_Vec3 curr = in_verts[i];
        const VG_Real curr_dist = glm::dot(curr - plane_origin, plane_normal) - plane_limit;

        const bool prev_inside = (prev_dist <= 0.0f);
        const bool curr_inside = (curr_dist <= 0.0f);

        if (prev_inside != curr_inside) {
            const VG_Real denom = prev_dist - curr_dist;
            const VG_Real t = (std::abs(denom) > 1e-8f) ? (prev_dist / denom) : 0.0f;
            if (out_count < 8) {
                out_verts[out_count++] = prev + t * (curr - prev);
            }
        }
        if (curr_inside && out_count < 8) {
            out_verts[out_count++] = curr;
        }

        prev = curr;
        prev_dist = curr_dist;
    }
    return out_count;
}

// SAT de 15 ejes + generación de manifold (Sutherland-Hodgman cara-cara / segmento-segmento arista-arista).
inline bool vg_computeObbManifold(
    const VG_Vec3& pos_a,
    const VG_Quat& q_a,
    const VG_Vec3& he_a,
    const VG_Vec3& pos_b,
    const VG_Quat& q_b,
    const VG_Vec3& he_b,
    VG_RigidContactManifold& out_manifold
) {
    const VG_Vec3 d = pos_b - pos_a;
    const VG_Real bound_r = glm::length(he_a) + glm::length(he_b);
    if (glm::dot(d, d) > bound_r * bound_r) {
        return false;
    }

    const glm::mat3 rot_a = glm::mat3_cast(q_a);
    const glm::mat3 rot_b = glm::mat3_cast(q_b);
    const VG_Vec3 u_a[3] = {rot_a[0], rot_a[1], rot_a[2]};
    const VG_Vec3 u_b[3] = {rot_b[0], rot_b[1], rot_b[2]};

    VG_Real min_overlap = 1e30f;
    VG_Vec3 best_axis(0.0f, 1.0f, 0.0f);
    int best_type = -1; // 0..2 = cara A, 3..5 = cara B, 6..14 = arista x arista

    auto testAxis = [&](VG_Vec3 axis, int type_id, bool is_edge_axis) -> bool {
        const VG_Real len_sq = glm::dot(axis, axis);
        if (len_sq < 1e-6f) {
            return true; // Ejes casi paralelos en producto cruz: ignorar
        }
        axis /= std::sqrt(len_sq);
        if (glm::dot(d, axis) < 0.0f) {
            axis = -axis;
        }

        const VG_Real r_a =
            he_a[0] * std::abs(glm::dot(u_a[0], axis)) +
            he_a[1] * std::abs(glm::dot(u_a[1], axis)) +
            he_a[2] * std::abs(glm::dot(u_a[2], axis));
        const VG_Real r_b =
            he_b[0] * std::abs(glm::dot(u_b[0], axis)) +
            he_b[1] * std::abs(glm::dot(u_b[1], axis)) +
            he_b[2] * std::abs(glm::dot(u_b[2], axis));

        const VG_Real dist = glm::dot(d, axis);
        const VG_Real overlap = (r_a + r_b) - dist;
        if (overlap <= 0.0f) {
            return false;
        }

        // Leve preferencia por ejes de cara frente a arista-arista para estabilizar apilamiento
        const VG_Real biased_overlap = is_edge_axis ? (overlap * 1.02f + 1e-4f) : overlap;
        const VG_Real best_biased = (best_type >= 6) ? (min_overlap * 1.02f + 1e-4f) : min_overlap;
        if (biased_overlap < best_biased) {
            min_overlap = overlap;
            best_axis = axis;
            best_type = type_id;
        }
        return true;
    };

    for (int a = 0; a < 3; ++a) {
        if (!testAxis(u_a[a], a, false)) return false;
    }
    for (int b = 0; b < 3; ++b) {
        if (!testAxis(u_b[b], 3 + b, false)) return false;
    }
    for (int a = 0; a < 3; ++a) {
        for (int b = 0; b < 3; ++b) {
            if (!testAxis(glm::cross(u_a[a], u_b[b]), 6 + a * 3 + b, true)) return false;
        }
    }

    if (best_type < 0) {
        return false;
    }

    out_manifold.m_normal = best_axis;
    out_manifold.m_count = 0;
    out_manifold.m_max_penetration = 0.0f;

    // Caso 1: Contacto arista-arista (puntos más cercanos entre los dos segmentos de soporte)
    if (best_type >= 6) {
        const int edge_idx = best_type - 6;
        const int ea = edge_idx / 3;
        const int eb = edge_idx % 3;

        VG_Vec3 mid_a = pos_a;
        for (int k = 0; k < 3; ++k) {
            if (k != ea) {
                const VG_Real s = (glm::dot(u_a[k], best_axis) >= 0.0f) ? 1.0f : -1.0f;
                mid_a += u_a[k] * (s * he_a[k]);
            }
        }

        VG_Vec3 mid_b = pos_b;
        for (int k = 0; k < 3; ++k) {
            if (k != eb) {
                const VG_Real s = (glm::dot(u_b[k], -best_axis) >= 0.0f) ? 1.0f : -1.0f;
                mid_b += u_b[k] * (s * he_b[k]);
            }
        }

        const VG_Vec3 d1 = u_a[ea];
        const VG_Vec3 d2 = u_b[eb];
        const VG_Real l1 = he_a[ea];
        const VG_Real l2 = he_b[eb];

        const VG_Vec3 r = mid_a - mid_b;
        const VG_Real b_dot = glm::dot(d1, d2);
        const VG_Real c_dot = glm::dot(d1, r);
        const VG_Real f_dot = glm::dot(d2, r);
        const VG_Real denom = std::max(1.0f - b_dot * b_dot, 1e-6f);

        VG_Real s1 = std::clamp((b_dot * f_dot - c_dot) / denom, -l1, l1);
        const VG_Real t2 = std::clamp(b_dot * s1 + f_dot, -l2, l2);
        s1 = std::clamp(b_dot * t2 - c_dot, -l1, l1);

        const VG_Vec3 pt_a = mid_a + d1 * s1;
        const VG_Vec3 pt_b = mid_b + d2 * t2;

        out_manifold.m_points[0] = 0.5f * (pt_a + pt_b);
        out_manifold.m_penetrations[0] = min_overlap;
        out_manifold.m_max_penetration = min_overlap;
        out_manifold.m_count = 1;
        return true;
    }

    // Caso 2: Contacto cara-cara / cara-vértice (recorte Sutherland-Hodgman)
    const bool ref_is_a = (best_type < 3);
    const int ref_axis = ref_is_a ? best_type : (best_type - 3);
    const VG_Vec3& ref_pos = ref_is_a ? pos_a : pos_b;
    const VG_Vec3* ref_u = ref_is_a ? u_a : u_b;
    const VG_Vec3& ref_he = ref_is_a ? he_a : he_b;

    const VG_Vec3& inc_pos = ref_is_a ? pos_b : pos_a;
    const VG_Vec3* inc_u = ref_is_a ? u_b : u_a;
    const VG_Vec3& inc_he = ref_is_a ? he_b : he_a;

    const VG_Vec3 ref_n = ref_is_a ? best_axis : -best_axis; // Apunta de Ref hacia Inc
    const VG_Real s_ref = (glm::dot(ref_u[ref_axis], ref_n) >= 0.0f) ? 1.0f : -1.0f;
    const VG_Vec3 ref_center = ref_pos + ref_u[ref_axis] * (s_ref * ref_he[ref_axis]);
    const int ref_ax1 = (ref_axis + 1) % 3;
    const int ref_ax2 = (ref_axis + 2) % 3;

    // Buscar cara incidente más antiparalela a ref_n
    int inc_axis = 0;
    VG_Real best_abs_dot = std::abs(glm::dot(inc_u[0], ref_n));
    for (int k = 1; k < 3; ++k) {
        const VG_Real ad = std::abs(glm::dot(inc_u[k], ref_n));
        if (ad > best_abs_dot) {
            best_abs_dot = ad;
            inc_axis = k;
        }
    }
    const VG_Real s_inc = (glm::dot(inc_u[inc_axis], ref_n) > 0.0f) ? -1.0f : 1.0f;
    const VG_Vec3 inc_center = inc_pos + inc_u[inc_axis] * (s_inc * inc_he[inc_axis]);
    const int inc_ax1 = (inc_axis + 1) % 3;
    const int inc_ax2 = (inc_axis + 2) % 3;

    const VG_Vec3 du1 = inc_u[inc_ax1] * inc_he[inc_ax1];
    const VG_Vec3 du2 = inc_u[inc_ax2] * inc_he[inc_ax2];

    VG_Vec3 poly_a[8];
    VG_Vec3 poly_b[8];
    poly_a[0] = inc_center - du1 - du2;
    poly_a[1] = inc_center + du1 - du2;
    poly_a[2] = inc_center + du1 + du2;
    poly_a[3] = inc_center - du1 + du2;

    VG_Index count = 4;
    count = vg_clipPolygonAgainstPlane(poly_a, count, ref_center,  ref_u[ref_ax1], ref_he[ref_ax1], poly_b);
    count = vg_clipPolygonAgainstPlane(poly_b, count, ref_center, -ref_u[ref_ax1], ref_he[ref_ax1], poly_a);
    count = vg_clipPolygonAgainstPlane(poly_a, count, ref_center,  ref_u[ref_ax2], ref_he[ref_ax2], poly_b);
    count = vg_clipPolygonAgainstPlane(poly_b, count, ref_center, -ref_u[ref_ax2], ref_he[ref_ax2], poly_a);

    VG_Real deepest_pen = -1e30f;
    VG_Vec3 deepest_pt = inc_center;

    for (VG_Index k = 0; k < count; ++k) {
        const VG_Real pen = -glm::dot(poly_a[k] - ref_center, ref_n);
        if (pen > deepest_pen) {
            deepest_pen = pen;
            deepest_pt = poly_a[k];
        }
        if (pen > 0.0f && out_manifold.m_count < 8) {
            out_manifold.m_points[out_manifold.m_count] = poly_a[k] + ref_n * (0.5f * pen);
            out_manifold.m_penetrations[out_manifold.m_count] = pen;
            out_manifold.m_max_penetration = std::max(out_manifold.m_max_penetration, pen);
            ++out_manifold.m_count;
        }
    }

    if (out_manifold.m_count == 0) {
        // Fallback seguro: proyectar/recortar el punto de contacto sobre los límites de la cara de referencia
        const VG_Vec3 rel = deepest_pt - ref_center;
        const VG_Real c1 = std::clamp(glm::dot(rel, ref_u[ref_ax1]), -ref_he[ref_ax1], ref_he[ref_ax1]);
        const VG_Real c2 = std::clamp(glm::dot(rel, ref_u[ref_ax2]), -ref_he[ref_ax2], ref_he[ref_ax2]);
        const VG_Vec3 clamped_ref = ref_center + ref_u[ref_ax1] * c1 + ref_u[ref_ax2] * c2;
        out_manifold.m_points[0] = clamped_ref - ref_n * (0.5f * min_overlap);
        out_manifold.m_penetrations[0] = min_overlap;
        out_manifold.m_max_penetration = min_overlap;
        out_manifold.m_count = 1;
    }

    return true;
}

} // namespace detail

template <typename ConstraintFn>
inline void vg_stepRigidBodiesWithConstraints(
    VG_RigidBodySystem& bodies,
    const VG_Vec3& gravity,
    VG_Real ground_y_m,
    VG_Real dt_sec,
    VG_Index substeps,
    ConstraintFn&& solve_constraints
) {
    if (!std::isfinite(dt_sec) || !(dt_sec > 1e-7f) || substeps == 0 || bodies.empty()) {
        return;
    }

    constexpr VG_Real static_mu = 0.70f;
    constexpr VG_Real dynamic_mu = 0.50f;
    constexpr VG_Real sleep_lin_sq = 0.025f * 0.025f;
    constexpr VG_Real sleep_ang_sq = 0.060f * 0.060f;
    constexpr VG_Real sleep_time_sec = 0.25f;

    const VG_Real h = dt_sec / static_cast<VG_Real>(substeps);
    const VG_Real inv_h = 1.0f / h;
    const VG_Size count = bodies.size();

    // Garantizar tamaño suficiente en buffers scratch (solo asigna si se redimensionó desde fuera de addBox)
    if (bodies.m_pre_vys.size() < count) bodies.m_pre_vys.resize(count, 0.0f);
    if (bodies.m_hit_ground.size() < count) bodies.m_hit_ground.resize(count, 0);
    if (bodies.m_had_support.size() < count) bodies.m_had_support.resize(count, 0);

    const VG_Real g_len = glm::length(gravity);
    const VG_Vec3 up_dir = (g_len > 1e-4f) ? (-gravity / g_len) : VG_Vec3(0.0f, 1.0f, 0.0f);

    // Factores de amortiguamiento invariantes al número de substeps (calibrados a substeps=8 @ 60 Hz)
    const VG_Real lin_damp_art = std::exp(-1.92f * h);
    const VG_Real lin_damp_rig = std::exp(-0.24f * h);
    const VG_Real ground_damp_art = std::exp(-60.0f * h);
    const VG_Real ang_damp_sup_art = std::exp(-29.7f * h);
    const VG_Real ang_damp_sup_rig = std::exp(-7.25f * h);
    const VG_Real ang_damp_air_art = std::exp(-3.85f * h);
    const VG_Real ang_damp_air_rig = std::exp(-0.96f * h);

    for (VG_Index s = 0; s < substeps; ++s) {
        std::fill(bodies.m_had_support.begin(), bodies.m_had_support.begin() + static_cast<std::ptrdiff_t>(count), static_cast<uint8_t>(0));
        std::fill(bodies.m_hit_ground.begin(), bodies.m_hit_ground.begin() + static_cast<std::ptrdiff_t>(count), static_cast<uint8_t>(0));
        std::fill(bodies.m_pre_vys.begin(), bodies.m_pre_vys.begin() + static_cast<std::ptrdiff_t>(count), 0.0f);

        // 1. Predicción lineal y angular (cuaternión)
        for (VG_Size i = 0; i < count; ++i) {
            const VG_Real w = bodies.m_inv_masses[i];
            bodies.m_prev_positions[i] = bodies.m_positions[i];
            bodies.m_prev_orientations[i] = bodies.m_orientations[i];

            if (w <= 0.0f || bodies.m_is_sleeping[i] != 0) {
                continue;
            }

            bodies.m_linear_velocities[i] += h * gravity;
            bodies.m_positions[i] += h * bodies.m_linear_velocities[i];

            const VG_Vec3 omega = bodies.m_angular_velocities[i];
            const VG_Quat omega_q(0.0f, omega.x, omega.y, omega.z);
            const VG_Quat q = bodies.m_orientations[i] + (0.5f * h) * (omega_q * bodies.m_orientations[i]);
            bodies.m_orientations[i] = detail::vg_safeNormalizeQuat(q);
        }

        // 2. Colisión caja-caja (OBB vs OBB con SAT 15 ejes + manifold simétrico Jacobi + Coulomb exacto)
        for (VG_Size i = 0; i < count; ++i) {
            for (VG_Size j = i + 1; j < count; ++j) {
                if (i < bodies.m_no_collide_group.size() && j < bodies.m_no_collide_group.size() &&
                    bodies.m_no_collide_group[i] >= 0 &&
                    bodies.m_no_collide_group[i] == bodies.m_no_collide_group[j]) {
                    continue;
                }
                const bool sleep_a = (bodies.m_is_sleeping[i] != 0) || (bodies.m_inv_masses[i] <= 0.0f);
                const bool sleep_b = (bodies.m_is_sleeping[j] != 0) || (bodies.m_inv_masses[j] <= 0.0f);
                if (sleep_a && sleep_b) {
                    continue;
                }

                detail::VG_RigidContactManifold manifold;
                if (!detail::vg_computeObbManifold(
                        bodies.m_positions[i], bodies.m_orientations[i], bodies.m_half_extents[i],
                        bodies.m_positions[j], bodies.m_orientations[j], bodies.m_half_extents[j],
                        manifold
                    )) {
                    continue;
                }

                // Evaluar velocidad relativa en el punto de contacto incluyendo velocidad angular (omega x r)
                const VG_Vec3 mid_pt = manifold.m_points[0];
                const VG_Vec3 vp_a = bodies.m_linear_velocities[i] + glm::cross(bodies.m_angular_velocities[i], mid_pt - bodies.m_positions[i]);
                const VG_Vec3 vp_b = bodies.m_linear_velocities[j] + glm::cross(bodies.m_angular_velocities[j], mid_pt - bodies.m_positions[j]);
                const VG_Real rel_vn = glm::dot(vp_b - vp_a, manifold.m_normal);

                // Despertar la isla completa para que bloques superiores dormidos nunca queden flotando en el aire
                if (rel_vn < -0.22f || manifold.m_max_penetration > 0.006f) {
                    if (bodies.m_inv_masses[i] > 0.0f && bodies.m_is_sleeping[i] != 0) {
                        bodies.wakeIsland(static_cast<VG_Index>(i));
                    }
                    if (bodies.m_inv_masses[j] > 0.0f && bodies.m_is_sleeping[j] != 0) {
                        bodies.wakeIsland(static_cast<VG_Index>(j));
                    }
                }

                const bool active_a = (bodies.m_inv_masses[i] > 0.0f) && (bodies.m_is_sleeping[i] == 0);
                const bool active_b = (bodies.m_inv_masses[j] > 0.0f) && (bodies.m_is_sleeping[j] == 0);
                const VG_Real w_a = active_a ? bodies.m_inv_masses[i] : 0.0f;
                const VG_Real w_b = active_b ? bodies.m_inv_masses[j] : 0.0f;
                const VG_Vec3 inv_I_a = active_a ? bodies.m_inv_inertias[i] : VG_Vec3(0.0f);
                const VG_Vec3 inv_I_b = active_b ? bodies.m_inv_inertias[j] : VG_Vec3(0.0f);

                if (w_a <= 0.0f && w_b <= 0.0f) {
                    continue;
                }

                const VG_Real n_dot_up = glm::dot(manifold.m_normal, up_dir);
                if (n_dot_up < -0.35f) bodies.m_had_support[i] = 1;
                if (n_dot_up >  0.35f) bodies.m_had_support[j] = 1;

                const VG_Vec3 n = manifold.m_normal;
                const VG_Quat q_a = bodies.m_orientations[i];
                const VG_Quat q_b = bodies.m_orientations[j];
                const VG_Quat q_a_conj = glm::conjugate(q_a);
                const VG_Quat q_b_conj = glm::conjugate(q_b);

                VG_Real normal_lambdas[8] = {0.0f};
                VG_Vec3 acc_pos_a(0.0f), acc_theta_a(0.0f);
                VG_Vec3 acc_pos_b(0.0f), acc_theta_b(0.0f);

                for (VG_Index k = 0; k < manifold.m_count; ++k) {
                    const VG_Vec3 r_a = manifold.m_points[k] - bodies.m_positions[i];
                    const VG_Vec3 r_b = manifold.m_points[k] - bodies.m_positions[j];
                    const VG_Vec3 local_ra_n = q_a_conj * glm::cross(r_a, n);
                    const VG_Vec3 local_rb_n = q_b_conj * glm::cross(r_b, n);

                    const VG_Real w_n =
                        w_a + w_b +
                        glm::dot(local_ra_n, inv_I_a * local_ra_n) +
                        glm::dot(local_rb_n, inv_I_b * local_rb_n);
                    if (w_n <= 1e-8f) {
                        continue;
                    }

                    const VG_Real lambda_n = manifold.m_penetrations[k] / w_n;
                    normal_lambdas[k] = lambda_n;

                    acc_pos_a -= (w_a * lambda_n) * n;
                    acc_pos_b += (w_b * lambda_n) * n;
                    acc_theta_a -= q_a * (inv_I_a * (local_ra_n * lambda_n));
                    acc_theta_b += q_b * (inv_I_b * (local_rb_n * lambda_n));
                }

                const VG_Real lin_sep = glm::dot(acc_pos_b - acc_pos_a, n);
                VG_Real normal_scale = 1.0f;
                if (lin_sep > manifold.m_max_penetration && lin_sep > 1e-8f) {
                    normal_scale = manifold.m_max_penetration / lin_sep;
                }

                // Split-impulse: evitar velocidades explosivas artificiales ante solapamiento profundo
                const VG_Real dynamic_budget = std::max(0.0f, -rel_vn) * h + (1.5f * h);
                VG_Real split_ratio = 0.0f;
                if (manifold.m_max_penetration > dynamic_budget && manifold.m_max_penetration > 1e-6f) {
                    split_ratio = (manifold.m_max_penetration - dynamic_budget) / manifold.m_max_penetration;
                }

                if (active_a) {
                    const VG_Vec3 dp_a = acc_pos_a * normal_scale;
                    const VG_Vec3 dt_a = acc_theta_a * normal_scale;
                    bodies.m_positions[i] += dp_a;
                    bodies.m_orientations[i] = detail::vg_safeNormalizeQuat(
                        bodies.m_orientations[i] + 0.5f * (VG_Quat(0.0f, dt_a.x, dt_a.y, dt_a.z) * bodies.m_orientations[i])
                    );
                    if (split_ratio > 0.0f) {
                        bodies.m_prev_positions[i] += dp_a * split_ratio;
                        const VG_Vec3 sdt_a = dt_a * split_ratio;
                        bodies.m_prev_orientations[i] = detail::vg_safeNormalizeQuat(
                            bodies.m_prev_orientations[i] + 0.5f * (VG_Quat(0.0f, sdt_a.x, sdt_a.y, sdt_a.z) * bodies.m_prev_orientations[i])
                        );
                    }
                }
                if (active_b) {
                    const VG_Vec3 dp_b = acc_pos_b * normal_scale;
                    const VG_Vec3 dt_b = acc_theta_b * normal_scale;
                    bodies.m_positions[j] += dp_b;
                    bodies.m_orientations[j] = detail::vg_safeNormalizeQuat(
                        bodies.m_orientations[j] + 0.5f * (VG_Quat(0.0f, dt_b.x, dt_b.y, dt_b.z) * bodies.m_orientations[j])
                    );
                    if (split_ratio > 0.0f) {
                        bodies.m_prev_positions[j] += dp_b * split_ratio;
                        const VG_Vec3 sdt_b = dt_b * split_ratio;
                        bodies.m_prev_orientations[j] = detail::vg_safeNormalizeQuat(
                            bodies.m_prev_orientations[j] + 0.5f * (VG_Quat(0.0f, sdt_b.x, sdt_b.y, sdt_b.z) * bodies.m_prev_orientations[j])
                        );
                    }
                }

                // Fricción de Coulomb caja-caja (normalizada correctamente sin doble división por inv_contacts)
                const VG_Quat qf_a = bodies.m_orientations[i];
                const VG_Quat qf_b = bodies.m_orientations[j];
                const VG_Quat qf_a_conj = glm::conjugate(qf_a);
                const VG_Quat qf_b_conj = glm::conjugate(qf_b);
                VG_Vec3 f_pos_a(0.0f), f_theta_a(0.0f);
                VG_Vec3 f_pos_b(0.0f), f_theta_b(0.0f);
                VG_Real max_tang_len = 0.0f;

                for (VG_Index k = 0; k < manifold.m_count; ++k) {
                    if (normal_lambdas[k] <= 0.0f) {
                        continue;
                    }
                    const VG_Vec3 r_a = manifold.m_points[k] - bodies.m_positions[i];
                    const VG_Vec3 r_b = manifold.m_points[k] - bodies.m_positions[j];

                    const VG_Vec3 local_pt_a = qf_a_conj * r_a;
                    const VG_Vec3 local_pt_b = qf_b_conj * r_b;
                    const VG_Vec3 prev_pt_a = bodies.m_prev_positions[i] + bodies.m_prev_orientations[i] * local_pt_a;
                    const VG_Vec3 prev_pt_b = bodies.m_prev_positions[j] + bodies.m_prev_orientations[j] * local_pt_b;

                    const VG_Vec3 disp_a = (bodies.m_positions[i] + r_a) - prev_pt_a;
                    const VG_Vec3 disp_b = (bodies.m_positions[j] + r_b) - prev_pt_b;
                    const VG_Vec3 rel_disp = disp_b - disp_a;
                    const VG_Vec3 tang_disp = rel_disp - glm::dot(rel_disp, n) * n;
                    const VG_Real tang_len = glm::length(tang_disp);
                    if (tang_len <= 1e-7f) {
                        continue;
                    }
                    max_tang_len = std::max(max_tang_len, tang_len);

                    const VG_Vec3 t_dir = tang_disp / tang_len;
                    const VG_Vec3 local_ra_t = qf_a_conj * glm::cross(r_a, t_dir);
                    const VG_Vec3 local_rb_t = qf_b_conj * glm::cross(r_b, t_dir);
                    const VG_Real w_t =
                        w_a + w_b +
                        glm::dot(local_ra_t, inv_I_a * local_ra_t) +
                        glm::dot(local_rb_t, inv_I_b * local_rb_t);
                    if (w_t <= 1e-8f) {
                        continue;
                    }

                    VG_Real lambda_t = tang_len / w_t;
                    const VG_Real eff_ln = normal_lambdas[k] * normal_scale;
                    if (lambda_t > static_mu * eff_ln) {
                        lambda_t = dynamic_mu * eff_ln;
                    }

                    f_pos_a += (w_a * lambda_t) * t_dir;
                    f_pos_b -= (w_b * lambda_t) * t_dir;
                    f_theta_a += qf_a * (inv_I_a * (local_ra_t * lambda_t));
                    f_theta_b -= qf_b * (inv_I_b * (local_rb_t * lambda_t));
                }

                // Escalar únicamente si la suma excedería el desplazamiento tangencial (evita inversión/oscilación)
                VG_Real fric_scale = 1.0f;
                const VG_Real f_rel_len = glm::length(f_pos_a - f_pos_b);
                if (f_rel_len > max_tang_len && f_rel_len > 1e-8f) {
                    fric_scale = max_tang_len / f_rel_len;
                }
                if (active_a) {
                    bodies.m_positions[i] += f_pos_a * fric_scale;
                    const VG_Vec3 dt_a = f_theta_a * fric_scale;
                    bodies.m_orientations[i] = detail::vg_safeNormalizeQuat(
                        bodies.m_orientations[i] + 0.5f * (VG_Quat(0.0f, dt_a.x, dt_a.y, dt_a.z) * bodies.m_orientations[i])
                    );
                }
                if (active_b) {
                    bodies.m_positions[j] += f_pos_b * fric_scale;
                    const VG_Vec3 dt_b = f_theta_b * fric_scale;
                    bodies.m_orientations[j] = detail::vg_safeNormalizeQuat(
                        bodies.m_orientations[j] + 0.5f * (VG_Quat(0.0f, dt_b.x, dt_b.y, dt_b.z) * bodies.m_orientations[j])
                    );
                }
            }
        }

        // 2b. Restricciones XPBD de articulaciones / ligamentos / músculos (2 pases antes del contacto con el suelo)
        solve_constraints(bodies, h);
        solve_constraints(bodies, h);

        // 3. Contacto contra el suelo (y = ground_y_m)
        for (VG_Size i = 0; i < count; ++i) {
            const VG_Real w = bodies.m_inv_masses[i];
            if (w <= 0.0f || bodies.m_is_sleeping[i] != 0) {
                continue;
            }

            const VG_Real pre_vy = bodies.m_linear_velocities[i].y;
            bodies.m_pre_vys[i] = pre_vy;

            const VG_Vec3 he = bodies.m_half_extents[i];
            const VG_Vec3 corners[8] = {
                {-he.x, -he.y, -he.z}, { he.x, -he.y, -he.z},
                {-he.x,  he.y, -he.z}, { he.x,  he.y, -he.z},
                {-he.x, -he.y,  he.z}, { he.x, -he.y,  he.z},
                {-he.x,  he.y,  he.z}, { he.x,  he.y,  he.z}
            };

            const VG_Vec3 inv_I = bodies.m_inv_inertias[i];
            const VG_Vec3 n(0.0f, 1.0f, 0.0f);
            const VG_Quat q_norm = bodies.m_orientations[i];
            const VG_Quat q_norm_conj = glm::conjugate(q_norm);

            VG_Real normal_lambdas[8] = {0.0f};
            VG_Vec3 acc_normal_pos(0.0f);
            VG_Vec3 acc_normal_theta(0.0f);
            VG_Real max_penetration = 0.0f;
            VG_Index hit_count = 0;

            for (VG_Index c = 0; c < 8; ++c) {
                const VG_Vec3 r = q_norm * corners[c];
                const VG_Vec3 world_c = bodies.m_positions[i] + r;
                if (world_c.y < ground_y_m) {
                    const VG_Real penetration = ground_y_m - world_c.y;
                    max_penetration = std::max(max_penetration, penetration);

                    const VG_Vec3 r_cross_n = glm::cross(r, n);
                    const VG_Vec3 local_rn = q_norm_conj * r_cross_n;
                    const VG_Real w_n = w + glm::dot(local_rn, inv_I * local_rn);
                    if (w_n <= 1e-8f) {
                        continue;
                    }

                    const VG_Real lambda_n = penetration / w_n;
                    normal_lambdas[c] = lambda_n;
                    acc_normal_pos += (w * lambda_n) * n;
                    acc_normal_theta += q_norm * (inv_I * (local_rn * lambda_n));
                    ++hit_count;
                }
            }

            if (hit_count > 0) {
                VG_Real normal_scale = 1.0f;
                if (acc_normal_pos.y > max_penetration && acc_normal_pos.y > 1e-8f) {
                    normal_scale = max_penetration / acc_normal_pos.y;
                }

                // Split-impulse también contra el suelo para evitar lanzamientos ante penetración profunda
                const VG_Real ground_budget = std::max(0.0f, -pre_vy) * h + (1.5f * h);
                VG_Real ground_split = 0.0f;
                if (max_penetration > ground_budget && max_penetration > 1e-6f) {
                    ground_split = (max_penetration - ground_budget) / max_penetration;
                }

                const VG_Vec3 dp_g = acc_normal_pos * normal_scale;
                const VG_Vec3 dtheta = acc_normal_theta * normal_scale;
                bodies.m_positions[i] += dp_g;
                const VG_Quat dq_n(0.0f, dtheta.x, dtheta.y, dtheta.z);
                bodies.m_orientations[i] = detail::vg_safeNormalizeQuat(
                    bodies.m_orientations[i] + 0.5f * (dq_n * bodies.m_orientations[i])
                );
                if (ground_split > 0.0f) {
                    bodies.m_prev_positions[i] += dp_g * ground_split;
                    const VG_Vec3 sdt_g = dtheta * ground_split;
                    const VG_Quat sdq_n(0.0f, sdt_g.x, sdt_g.y, sdt_g.z);
                    bodies.m_prev_orientations[i] = detail::vg_safeNormalizeQuat(
                        bodies.m_prev_orientations[i] + 0.5f * (sdq_n * bodies.m_prev_orientations[i])
                    );
                }

                // Fricción de Coulomb contra el suelo (sin doble división por hit_count)
                const VG_Quat q_fric = bodies.m_orientations[i];
                const VG_Quat q_fric_conj = glm::conjugate(q_fric);
                VG_Vec3 acc_fric_pos(0.0f);
                VG_Vec3 acc_fric_theta(0.0f);
                VG_Real max_tang_len = 0.0f;

                for (VG_Index c = 0; c < 8; ++c) {
                    if (normal_lambdas[c] <= 0.0f) {
                        continue;
                    }
                    const VG_Vec3 r = q_fric * corners[c];
                    const VG_Vec3 world_c = bodies.m_positions[i] + r;
                    const VG_Vec3 prev_r = bodies.m_prev_orientations[i] * corners[c];
                    const VG_Vec3 prev_world_c = bodies.m_prev_positions[i] + prev_r;

                    const VG_Vec3 tang_disp(
                        world_c.x - prev_world_c.x,
                        0.0f,
                        world_c.z - prev_world_c.z
                    );
                    const VG_Real tang_len = glm::length(tang_disp);
                    if (tang_len <= 1e-7f) {
                        continue;
                    }
                    max_tang_len = std::max(max_tang_len, tang_len);

                    const VG_Vec3 t_dir = tang_disp / tang_len;
                    const VG_Vec3 r_cross_t = glm::cross(r, t_dir);
                    const VG_Vec3 local_rt = q_fric_conj * r_cross_t;
                    const VG_Real w_t = w + glm::dot(local_rt, inv_I * local_rt);
                    if (w_t <= 1e-8f) {
                        continue;
                    }

                    VG_Real lambda_t = tang_len / w_t;
                    const VG_Real effective_lambda_n = normal_lambdas[c] * normal_scale;
                    if (lambda_t > static_mu * effective_lambda_n) {
                        lambda_t = dynamic_mu * effective_lambda_n;
                    }

                    acc_fric_pos -= (w * lambda_t) * t_dir;
                    acc_fric_theta -= q_fric * (inv_I * (local_rt * lambda_t));
                }

                VG_Real fric_scale = 1.0f;
                const VG_Real acc_f_len = glm::length(acc_fric_pos);
                if (acc_f_len > max_tang_len && acc_f_len > 1e-8f) {
                    fric_scale = max_tang_len / acc_f_len;
                }
                bodies.m_positions[i] += acc_fric_pos * fric_scale;
                const VG_Vec3 dtheta_f = acc_fric_theta * fric_scale;
                const VG_Quat dq_f(0.0f, dtheta_f.x, dtheta_f.y, dtheta_f.z);
                bodies.m_orientations[i] = detail::vg_safeNormalizeQuat(
                    bodies.m_orientations[i] + 0.5f * (dq_f * bodies.m_orientations[i])
                );
                bodies.m_hit_ground[i] = 1;
            }
        }

        // 4. Actualización de velocidades XPBD (con amortiguamiento invariante al substep), fricción de reposo y Sleep
        for (VG_Size i = 0; i < count; ++i) {
            const VG_Real w = bodies.m_inv_masses[i];
            if (w <= 0.0f || bodies.m_is_sleeping[i] != 0) {
                continue;
            }

            const bool hit_g = (bodies.m_hit_ground[i] != 0);
            const bool supported = hit_g || (bodies.m_had_support[i] != 0);
            const bool is_articulated = (i < bodies.m_no_collide_group.size() && bodies.m_no_collide_group[i] >= 0);

            const VG_Vec3 v = (bodies.m_positions[i] - bodies.m_prev_positions[i]) * inv_h * (is_articulated ? lin_damp_art : lin_damp_rig);
            bodies.m_linear_velocities[i] = (std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z)) ? v : VG_Vec3(0.0f);

            if (hit_g && bodies.m_pre_vys[i] < -0.5f) {
                // Los huesos/cuerpos articulados absorben el impacto (bajo rebote) frente a cajas rígidas
                bodies.m_linear_velocities[i].y = -bodies.m_pre_vys[i] * (is_articulated ? 0.04f : 0.35f);
            }

            if (hit_g && is_articulated) {
                // Fricción tangencial realista en contacto con el suelo para frenar deslizamiento residual
                bodies.m_linear_velocities[i].x *= ground_damp_art;
                bodies.m_linear_velocities[i].z *= ground_damp_art;
                const VG_Real horiz_sq =
                    bodies.m_linear_velocities[i].x * bodies.m_linear_velocities[i].x +
                    bodies.m_linear_velocities[i].z * bodies.m_linear_velocities[i].z;
                if (horiz_sq < 0.05f * 0.05f) {
                    bodies.m_linear_velocities[i].x = 0.0f;
                    bodies.m_linear_velocities[i].z = 0.0f;
                }
            }

            const VG_Quat dq = bodies.m_orientations[i] * glm::conjugate(bodies.m_prev_orientations[i]);
            const VG_Real sign = (dq.w < 0.0f) ? -1.0f : 1.0f;
            const VG_Real ang_damp = supported
                ? (is_articulated ? ang_damp_sup_art : ang_damp_sup_rig)
                : (is_articulated ? ang_damp_air_art : ang_damp_air_rig);
            const VG_Vec3 omg = VG_Vec3(dq.x, dq.y, dq.z) * (2.0f * sign * inv_h * ang_damp);
            bodies.m_angular_velocities[i] = (std::isfinite(omg.x) && std::isfinite(omg.y) && std::isfinite(omg.z)) ? omg : VG_Vec3(0.0f);

            if (supported) {
                const VG_Real lin_sq = glm::dot(bodies.m_linear_velocities[i], bodies.m_linear_velocities[i]);
                const VG_Real ang_sq = glm::dot(bodies.m_angular_velocities[i], bodies.m_angular_velocities[i]);
                const VG_Real eff_lin_sq = is_articulated ? (0.065f * 0.065f) : sleep_lin_sq;
                const VG_Real eff_ang_sq = is_articulated ? (0.140f * 0.140f) : sleep_ang_sq;
                if (lin_sq < eff_lin_sq && ang_sq < eff_ang_sq) {
                    bodies.m_sleep_timers[i] += h;
                    if (bodies.m_sleep_timers[i] >= sleep_time_sec) {
                        bodies.m_is_sleeping[i] = 1;
                        bodies.m_linear_velocities[i] = VG_Vec3(0.0f);
                        bodies.m_angular_velocities[i] = VG_Vec3(0.0f);
                    }
                } else {
                    bodies.m_sleep_timers[i] = 0.0f;
                }
            } else {
                bodies.m_sleep_timers[i] = 0.0f;
            }
        }
    }
}

inline void vg_stepRigidBodies(
    VG_RigidBodySystem& bodies,
    const VG_Vec3& gravity,
    VG_Real ground_y_m,
    VG_Real dt_sec,
    VG_Index substeps = VG_DEFAULT_SUBSTEPS
) {
    vg_stepRigidBodiesWithConstraints(
        bodies,
        gravity,
        ground_y_m,
        dt_sec,
        substeps,
        [](VG_RigidBodySystem&, VG_Real) {}
    );
}

// Acoplamiento bidireccional entre cajas rígidas (OBB) y partículas / soft-bodies XPBD.
inline void vg_solveRigidParticleCollisions(
    VG_RigidBodySystem& bodies,
    VG_ParticleSystem& particles,
    VG_Real particle_radius_m,
    VG_Real relaxation = 0.45f,
    VG_Real h_sec = 0.0f
) {
    const VG_Size body_count = bodies.size();
    const VG_Size part_count = particles.size();
    if (body_count == 0 || part_count == 0 || particle_radius_m <= 0.0f) {
        return;
    }

    const VG_Real eff_h = (h_sec > 1e-6f) ? h_sec : (VG_DEFAULT_FIXED_DT_SEC / static_cast<VG_Real>(VG_DEFAULT_SUBSTEPS));
    const VG_Real inv_h = 1.0f / eff_h;
    const VG_Real r_sq = particle_radius_m * particle_radius_m;

    for (VG_Size b = 0; b < body_count; ++b) {
        const VG_Vec3 he = bodies.m_half_extents[b];
        const VG_Real bound_r = glm::length(he) + particle_radius_m;
        const VG_Real bound_r_sq = bound_r * bound_r;
        const VG_Vec3 prev_b_pos = bodies.m_prev_positions[b];
        const VG_Quat prev_q_inv = glm::conjugate(bodies.m_prev_orientations[b]);

        for (VG_Size p_idx = 0; p_idx < part_count; ++p_idx) {
            // Refrescar transform de la caja en cada partícula para evitar sobre-corrección N-veces
            const VG_Vec3 b_pos = bodies.m_positions[b];
            const VG_Quat q = bodies.m_orientations[b];
            const VG_Quat q_inv = glm::conjugate(q);

            const VG_Vec3 p_pos = particles.m_positions[p_idx];
            const VG_Vec3 d_world = p_pos - b_pos;
            if (glm::dot(d_world, d_world) > bound_r_sq) {
                continue;
            }

            const VG_Vec3 local_p = q_inv * d_world;
            const VG_Vec3 clamped = glm::clamp(local_p, -he, he);
            const VG_Vec3 diff_local = local_p - clamped;
            const VG_Real dist_sq = glm::dot(diff_local, diff_local);

            VG_Vec3 local_n(0.0f, 1.0f, 0.0f);
            VG_Real penetration = 0.0f;
            VG_Vec3 local_contact = clamped;
            bool born_inside = false;

            if (dist_sq > 1e-10f) {
                if (dist_sq >= r_sq) {
                    continue;
                }
                const VG_Real dist = std::sqrt(dist_sq);
                local_n = diff_local / dist;
                penetration = particle_radius_m - dist;
            } else {
                // La partícula está dentro de la OBB: usar prev_positions de AMBOS cuerpos para detectar cara de entrada
                const VG_Vec3 prev_local = prev_q_inv * (particles.m_prev_positions[p_idx] - prev_b_pos);
                const VG_Vec3 prev_clamped = glm::clamp(prev_local, -he, he);
                const VG_Vec3 prev_diff = prev_local - prev_clamped;
                const VG_Real prev_dist_sq = glm::dot(prev_diff, prev_diff);

                if (prev_dist_sq > 1e-10f) {
                    const VG_Vec3 entry_dir = prev_diff / std::sqrt(prev_dist_sq);
                    const VG_Real ax = std::abs(entry_dir.x);
                    const VG_Real ay = std::abs(entry_dir.y);
                    const VG_Real az = std::abs(entry_dir.z);
                    if (ax >= ay && ax >= az) {
                        local_n = VG_Vec3(entry_dir.x >= 0.0f ? 1.0f : -1.0f, 0.0f, 0.0f);
                        local_contact.x = local_n.x * he.x;
                        penetration = (he.x - local_n.x * local_p.x) + particle_radius_m;
                    } else if (ay >= az) {
                        local_n = VG_Vec3(0.0f, entry_dir.y >= 0.0f ? 1.0f : -1.0f, 0.0f);
                        local_contact.y = local_n.y * he.y;
                        penetration = (he.y - local_n.y * local_p.y) + particle_radius_m;
                    } else {
                        local_n = VG_Vec3(0.0f, 0.0f, entry_dir.z >= 0.0f ? 1.0f : -1.0f);
                        local_contact.z = local_n.z * he.z;
                        penetration = (he.z - local_n.z * local_p.z) + particle_radius_m;
                    }
                } else {
                    born_inside = true;
                    const VG_Real dx = he.x - std::abs(local_p.x);
                    const VG_Real dy = he.y - std::abs(local_p.y);
                    const VG_Real dz = he.z - std::abs(local_p.z);
                    if (dx <= dy && dx <= dz) {
                        local_n = VG_Vec3(local_p.x >= 0.0f ? 1.0f : -1.0f, 0.0f, 0.0f);
                        local_contact.x = local_n.x * he.x;
                        penetration = dx + particle_radius_m;
                    } else if (dy <= dz) {
                        local_n = VG_Vec3(0.0f, local_p.y >= 0.0f ? 1.0f : -1.0f, 0.0f);
                        local_contact.y = local_n.y * he.y;
                        penetration = dy + particle_radius_m;
                    } else {
                        local_n = VG_Vec3(0.0f, 0.0f, local_p.z >= 0.0f ? 1.0f : -1.0f);
                        local_contact.z = local_n.z * he.z;
                        penetration = dz + particle_radius_m;
                    }
                }
            }

            const VG_Real w_p = particles.m_inv_masses[p_idx];
            if (bodies.m_is_sleeping[b] != 0 && bodies.m_inv_masses[b] > 0.0f && penetration > 0.002f) {
                bodies.wakeIsland(static_cast<VG_Index>(b));
            }
            const bool active_b = (bodies.m_inv_masses[b] > 0.0f) && (bodies.m_is_sleeping[b] == 0);
            const VG_Real w_b = active_b ? bodies.m_inv_masses[b] : 0.0f;
            const VG_Vec3 inv_I = active_b ? bodies.m_inv_inertias[b] : VG_Vec3(0.0f);

            const VG_Vec3 world_n = q * local_n;
            const VG_Vec3 r_local = local_contact;
            const VG_Vec3 local_rn = glm::cross(r_local, local_n);
            const VG_Real w_ang = glm::dot(local_rn, inv_I * local_rn);
            const VG_Real w_sum = w_p + w_b + w_ang;
            if (w_sum <= 1e-8f) {
                continue;
            }

            const VG_Real eff_relax = (w_p <= 0.0f || w_b <= 0.0f) ? 1.0f : relaxation;
            const VG_Real lambda = (penetration * eff_relax) / w_sum;
            const VG_Vec3 pre_v_p = particles.m_velocities[p_idx];

            if (w_p > 0.0f) {
                const VG_Vec3 dp_p = (w_p * lambda) * world_n;
                particles.m_positions[p_idx] += dp_p;
                if (born_inside) {
                    particles.m_prev_positions[p_idx] += dp_p;
                }
                const VG_Real vn = glm::dot(pre_v_p, world_n);
                if (vn < 0.0f) {
                    const VG_Vec3 v_normal = vn * world_n;
                    const VG_Vec3 v_tang = pre_v_p - v_normal;
                    if (w_b <= 0.0f) {
                        if (world_n.y >= 0.5f) {
                            particles.m_velocities[p_idx] = v_tang * 0.995f;
                        } else {
                            particles.m_velocities[p_idx] = v_tang * 0.75f;
                        }
                    } else {
                        particles.m_velocities[p_idx] = v_tang * 0.85f - 0.15f * v_normal;
                    }
                }
            }
            if (active_b) {
                const VG_Vec3 dp_b = (w_b * lambda) * world_n;
                bodies.m_positions[b] -= dp_b;
                if (w_p > 0.0f) {
                    bodies.m_prev_positions[b] -= dp_b * 0.65f;
                }
                const VG_Vec3 world_dtheta = q * (inv_I * (local_rn * lambda));
                const VG_Quat dq(0.0f, world_dtheta.x, world_dtheta.y, world_dtheta.z);
                bodies.m_orientations[b] = detail::vg_safeNormalizeQuat(
                    bodies.m_orientations[b] - 0.5f * (dq * bodies.m_orientations[b])
                );

                // Transferir impulso lineal y angular real al cuerpo rígido para que los golpes de coches/soft-bodies se sientan
                const VG_Vec3 r_world = q * r_local;
                const VG_Vec3 v_b_pt = bodies.m_linear_velocities[b] + glm::cross(bodies.m_angular_velocities[b], r_world);
                const VG_Real vn_rel = glm::dot(pre_v_p - v_b_pt, world_n);
                if (vn_rel < 0.0f && !born_inside) {
                    constexpr VG_Real restitution = 0.25f;
                    const VG_Real j_imp = (-(1.0f + restitution) * vn_rel) / w_sum;
                    const VG_Vec3 impulse = world_n * std::min(j_imp, 25.0f / std::max(w_b, 1e-4f));
                    bodies.m_linear_velocities[b] -= impulse * w_b;
                    const VG_Vec3 local_ang_imp = q_inv * glm::cross(r_world, impulse);
                    bodies.m_angular_velocities[b] -= q * (inv_I * local_ang_imp);
                } else if (w_p <= 0.0f) {
                    // Vértice arrastrado manualmente (cinemático) empujando la caja
                    const VG_Vec3 v_push = (-dp_b) * inv_h * 0.25f;
                    bodies.m_linear_velocities[b] += glm::clamp(v_push, VG_Vec3(-8.0f), VG_Vec3(8.0f));
                }
            }
        }
    }
}

} // namespace vg
