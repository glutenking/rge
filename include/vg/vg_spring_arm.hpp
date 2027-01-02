#pragma once

#include "vg/vg_rigid_body.hpp"
#include "vg/vg_triangle_bvh.hpp"
#include "vg/vg_types.hpp"

#include <glm/gtc/quaternion.hpp>

#include <algorithm>
#include <cmath>

namespace vg {

// Raycast against static oriented rigid boxes (inv_mass <= 0) in VG_RigidBodySystem.
// Ignores hits with t <= 1e-4f (e.g. when origin starts inside the box).
inline bool vg_raycastStaticRigidBoxes(
    const VG_RigidBodySystem& bodies,
    const VG_Vec3& origin,
    const VG_Vec3& dir_unit,
    VG_Real max_dist_m,
    VG_Real& out_hit_dist_m
) noexcept {
    out_hit_dist_m = 0.0f;
    if (!(max_dist_m > 0.0f) || bodies.size() == 0) {
        return false;
    }

    constexpr VG_Real kMinHitT = 1e-4f;
    constexpr VG_Real kParallelEps = 1e-8f;
    VG_Real best_t = max_dist_m;
    bool any_hit = false;

    const VG_Size count = bodies.size();
    for (VG_Size i = 0; i < count; ++i) {
        if (bodies.m_inv_masses[i] > 0.0f) {
            continue;
        }

        const VG_Quat inv_q = glm::conjugate(bodies.m_orientations[i]);
        const VG_Vec3 local_origin = inv_q * (origin - bodies.m_positions[i]);
        const VG_Vec3 local_dir = inv_q * dir_unit;
        const VG_Vec3 half_ext = bodies.m_half_extents[i];

        VG_Real t_min = 0.0f;
        VG_Real t_max = best_t;
        bool hit_box = true;

        for (int axis = 0; axis < 3; ++axis) {
            const VG_Real d = local_dir[axis];
            const VG_Real o = local_origin[axis];
            const VG_Real h = half_ext[axis];
            if (std::abs(d) < kParallelEps) {
                if (o < -h || o > h) {
                    hit_box = false;
                    break;
                }
            } else {
                const VG_Real inv_d = 1.0f / d;
                VG_Real t0 = (-h - o) * inv_d;
                VG_Real t1 = (h - o) * inv_d;
                if (t0 > t1) {
                    std::swap(t0, t1);
                }
                t_min = std::max(t_min, t0);
                t_max = std::min(t_max, t1);
                if (t_min > t_max) {
                    hit_box = false;
                    break;
                }
            }
        }

        if (hit_box && t_min > kMinHitT && t_min < best_t) {
            best_t = t_min;
            any_hit = true;
        }
    }

    if (any_hit) {
        out_hit_dist_m = best_t;
    }
    return any_hit;
}

// Spring-arm third-person camera with 5-probe BVH/OBB occlusion and asymmetric smoothing.
// Zero dynamic allocations in evaluate().
struct VG_SpringArmCamera {
    // Configurable parameters
    VG_Real m_min_dist_m = 0.85f;
    VG_Real m_probe_radius_m = 0.28f;
    VG_Real m_ground_clearance_m = 0.35f;
    VG_Real m_zoom_in_speed = 24.0f;
    VG_Real m_zoom_out_speed = 6.0f;
    VG_Real m_target_lag_speed = 12.0f;

    // Internal state
    bool m_initialized = false;
    VG_Real m_current_dist_m = 4.5f;
    VG_Vec3 m_smoothed_target{0.0f};
    bool m_is_occluded = false;

    void reset(const VG_Vec3& target = VG_Vec3(0.0f), VG_Real dist_m = 4.5f) noexcept {
        m_initialized = false;
        m_current_dist_m = dist_m;
        m_smoothed_target = target;
        m_is_occluded = false;
    }

    void evaluate(
        const VG_Vec3& desired_target,
        VG_Real yaw_rad,
        VG_Real pitch_rad,
        VG_Real desired_dist_m,
        VG_Real dt_sec,
        VG_Real ground_y_m,
        const VG_TriangleBvh* static_bvh,
        const VG_RigidBodySystem* rigid_bodies,
        VG_Vec3& out_cam_pos,
        VG_Vec3& out_cam_target
    ) noexcept {
        const VG_Real safe_dt = (std::isfinite(dt_sec) && dt_sec > 0.0f) ? std::min(dt_sec, 0.25f) : 0.0f;
        const VG_Real safe_min_dist = (std::isfinite(m_min_dist_m) && m_min_dist_m > 0.05f) ? m_min_dist_m : 0.05f;
        const VG_Real safe_desired_dist = std::isfinite(desired_dist_m)
            ? std::max(safe_min_dist, desired_dist_m)
            : safe_min_dist;
        const VG_Real safe_probe_radius = (std::isfinite(m_probe_radius_m) && m_probe_radius_m >= 0.0f)
            ? m_probe_radius_m
            : 0.0f;
        const VG_Real safe_ground_clearance = (std::isfinite(m_ground_clearance_m) && m_ground_clearance_m >= 0.0f)
            ? m_ground_clearance_m
            : 0.0f;
        const VG_Real safe_yaw = std::isfinite(yaw_rad) ? yaw_rad : 0.0f;
        const VG_Real safe_pitch = std::isfinite(pitch_rad) ? pitch_rad : 0.0f;
        const VG_Vec3 safe_target = (std::isfinite(desired_target.x) &&
                                     std::isfinite(desired_target.y) &&
                                     std::isfinite(desired_target.z))
            ? desired_target
            : VG_Vec3(0.0f);

        if (!m_initialized) {
            m_smoothed_target = safe_target;
        } else {
            const VG_Real lag_speed = (std::isfinite(m_target_lag_speed) && m_target_lag_speed > 0.0f)
                ? m_target_lag_speed
                : 0.0f;
            const VG_Real target_alpha = (lag_speed > 0.0f && safe_dt > 0.0f)
                ? (1.0f - std::exp(-lag_speed * safe_dt))
                : 1.0f;
            m_smoothed_target += (safe_target - m_smoothed_target) * target_alpha;
        }

        const VG_Real cp = std::cos(safe_pitch);
        const VG_Real sp = std::sin(safe_pitch);
        const VG_Real cy = std::cos(safe_yaw);
        const VG_Real sy = std::sin(safe_yaw);
        VG_Vec3 orbit_dir{cp * sy, sp, cp * cy};
        const VG_Real dir_len = glm::length(orbit_dir);
        orbit_dir = (dir_len > 1e-6f) ? (orbit_dir / dir_len) : VG_Vec3(0.0f, 0.0f, 1.0f);

        const VG_Vec3 world_up = (std::abs(orbit_dir.y) < 0.99f)
            ? VG_Vec3(0.0f, 1.0f, 0.0f)
            : VG_Vec3(0.0f, 0.0f, 1.0f);
        const VG_Vec3 right = glm::normalize(glm::cross(world_up, orbit_dir));
        const VG_Vec3 up = glm::cross(orbit_dir, right);

        const VG_Real probe_offset = safe_probe_radius * 0.75f;
        const VG_Real ray_len = safe_desired_dist + safe_probe_radius;
        const VG_Vec3 probe_offsets[5] = {
            VG_Vec3(0.0f),
            right * probe_offset,
            -right * probe_offset,
            up * probe_offset,
            -up * probe_offset
        };

        const bool has_bvh = (static_bvh != nullptr && !static_bvh->empty());
        const bool has_rigids = (rigid_bodies != nullptr && rigid_bodies->size() > 0);

        VG_Real min_hit_dist = ray_len;
        bool any_hit = false;

        if (has_bvh || has_rigids) {
            for (int k = 0; k < 5; ++k) {
                const VG_Vec3 probe_origin = m_smoothed_target + probe_offsets[k];
                if (has_bvh) {
                    VG_RaycastHit hit{};
                    if (static_bvh->raycast(probe_origin, orbit_dir, min_hit_dist, hit) &&
                        hit.m_distance_m > 1e-4f && hit.m_distance_m < min_hit_dist) {
                        min_hit_dist = hit.m_distance_m;
                        any_hit = true;
                    }
                }
                if (has_rigids) {
                    VG_Real rb_dist = min_hit_dist;
                    if (vg_raycastStaticRigidBoxes(*rigid_bodies, probe_origin, orbit_dir, min_hit_dist, rb_dist) &&
                        rb_dist < min_hit_dist) {
                        min_hit_dist = rb_dist;
                        any_hit = true;
                    }
                }
            }
        }

        VG_Real target_dist = safe_desired_dist;
        if (any_hit) {
            target_dist = std::clamp(min_hit_dist - safe_probe_radius, safe_min_dist, safe_desired_dist);
            m_is_occluded = true;
        } else {
            m_is_occluded = false;
        }

        if (!m_initialized) {
            m_current_dist_m = target_dist;
            m_initialized = true;
        } else {
            const VG_Real zoom_speed = (target_dist < m_current_dist_m) ? m_zoom_in_speed : m_zoom_out_speed;
            const VG_Real safe_speed = (std::isfinite(zoom_speed) && zoom_speed > 0.0f) ? zoom_speed : 0.0f;
            const VG_Real dist_alpha = (safe_speed > 0.0f && safe_dt > 0.0f)
                ? (1.0f - std::exp(-safe_speed * safe_dt))
                : 1.0f;
            m_current_dist_m += (target_dist - m_current_dist_m) * dist_alpha;
            m_current_dist_m = std::clamp(m_current_dist_m, safe_min_dist, safe_desired_dist);
        }

        out_cam_pos = m_smoothed_target + orbit_dir * m_current_dist_m;
        const VG_Real safe_ground_y = std::isfinite(ground_y_m) ? ground_y_m : 0.0f;
        out_cam_pos.y = std::max(out_cam_pos.y, safe_ground_y + safe_ground_clearance);
        out_cam_target = m_smoothed_target;
    }
};

} // namespace vg
