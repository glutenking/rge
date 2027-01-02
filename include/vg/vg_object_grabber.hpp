#pragma once

#include "vg/vg_entity.hpp"
#include "vg/vg_particle_system.hpp"
#include "vg/vg_rigid_body.hpp"
#include "vg/vg_scene.hpp"
#include "vg/vg_types.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace vg {

// Physical object grabber for [POSSESS] OnFoot gameplay (pure C++20 + GLM).
// Zero heap allocations inside stepHold(), tryGrabNearest(), or release().
struct VG_ObjectGrabber {
    // Active grab state
    VG_Index m_held_entity_id = VG_INVALID_ENTITY_ID;
    VG_SignedIndex m_held_rigid_index = -1;
    VG_SignedIndex m_saved_no_collide_group = -1;
    bool m_is_soft = false;

    // Configurable parameters
    VG_Real m_max_grab_dist_m = 2.6f;
    VG_Real m_hold_distance_m = 1.15f;
    VG_Real m_hold_height_offset_m = 0.25f;
    VG_Real m_hold_stiffness = 14.0f;
    VG_Real m_hold_damping = 0.78f;
    VG_Real m_max_hold_speed_mps = 12.0f;
    VG_Real m_throw_speed_mps = 9.5f;
    VG_Real m_throw_up_boost_mps = 2.4f;

    bool isHolding() const noexcept {
        return m_held_entity_id != VG_INVALID_ENTITY_ID;
    }

    void reset() noexcept {
        m_held_entity_id = VG_INVALID_ENTITY_ID;
        m_held_rigid_index = -1;
        m_saved_no_collide_group = -1;
        m_is_soft = false;
    }

    VG_Vec3 computeHoldPoint(const VG_Vec3& origin, const VG_Vec3& forward_xz) const noexcept {
        const VG_Vec3 fwd_unit = safeForwardXZ(forward_xz);
        return origin + fwd_unit * m_hold_distance_m + VG_Vec3(0.0f, m_hold_height_offset_m, 0.0f);
    }

    bool getHeldWorldPosition(
        const VG_Scene& scene,
        const VG_ParticleSystem& particles,
        const VG_RigidBodySystem& rigid_bodies,
        VG_Vec3& out_pos
    ) const noexcept {
        if (!isHolding()) {
            return false;
        }
        const VG_Entity* ent = findEntityConst(scene, m_held_entity_id);
        if (!ent || !ent->m_active) {
            return false;
        }
        if (!m_is_soft) {
            if (ent->m_rigid_index < 0 || static_cast<VG_Size>(ent->m_rigid_index) >= rigid_bodies.size()) {
                return false;
            }
            out_pos = rigid_bodies.m_positions[static_cast<VG_Size>(ent->m_rigid_index)];
            return true;
        }
        if (ent->m_particle_count == 0 || (ent->m_particle_begin + ent->m_particle_count) > particles.size()) {
            return false;
        }
        VG_Vec3 sum(0.0f);
        for (VG_Index i = 0; i < ent->m_particle_count; ++i) {
            sum += particles.m_positions[ent->m_particle_begin + i];
        }
        out_pos = sum / static_cast<VG_Real>(ent->m_particle_count);
        return true;
    }

    bool tryGrabNearest(
        const VG_Vec3& origin,
        const VG_Vec3& forward_xz,
        const VG_Scene& scene,
        VG_ParticleSystem& particles,
        VG_RigidBodySystem& rigid_bodies,
        VG_SignedIndex holder_no_collide_group = -1
    ) noexcept {
        if (isHolding()) {
            return false;
        }

        const VG_Vec3 fwd_unit = safeForwardXZ(forward_xz);
        VG_Real best_score = std::numeric_limits<VG_Real>::max();
        VG_Index best_entity_id = VG_INVALID_ENTITY_ID;
        VG_SignedIndex best_rigid_index = -1;
        bool best_is_soft = false;

        for (const VG_Entity& e : scene.m_entities) {
            if (!e.m_active || !e.m_descriptor.hasFlag(VG_BODY_FLAG_PICKABLE)) {
                continue;
            }

            VG_Vec3 candidate_pos(0.0f);
            VG_SignedIndex candidate_rigid = -1;
            bool candidate_soft = false;

            if (e.m_rigid_index >= 0 && static_cast<VG_Size>(e.m_rigid_index) < rigid_bodies.size()) {
                const VG_Size r_idx = static_cast<VG_Size>(e.m_rigid_index);
                if (rigid_bodies.m_inv_masses[r_idx] <= 0.0f) {
                    continue;
                }
                if (holder_no_collide_group >= 0 &&
                    r_idx < rigid_bodies.m_no_collide_group.size() &&
                    rigid_bodies.m_no_collide_group[r_idx] == holder_no_collide_group) {
                    continue;
                }
                candidate_pos = rigid_bodies.m_positions[r_idx];
                candidate_rigid = e.m_rigid_index;
                candidate_soft = false;
            } else if (e.m_particle_count > 0 && (e.m_particle_begin + e.m_particle_count) <= particles.size()) {
                VG_Vec3 sum(0.0f);
                bool has_dynamic = false;
                for (VG_Index i = 0; i < e.m_particle_count; ++i) {
                    const VG_Size p_idx = e.m_particle_begin + i;
                    sum += particles.m_positions[p_idx];
                    if (particles.m_inv_masses[p_idx] > 0.0f) {
                        has_dynamic = true;
                    }
                }
                if (!has_dynamic) {
                    continue;
                }
                candidate_pos = sum / static_cast<VG_Real>(e.m_particle_count);
                candidate_rigid = -1;
                candidate_soft = true;
            } else {
                continue;
            }

            const VG_Vec3 delta = candidate_pos - origin;
            const VG_Real dist = glm::length(delta);
            if (!std::isfinite(dist) || dist > m_max_grab_dist_m) {
                continue;
            }

            const VG_Vec3 dir = (dist > 1e-5f) ? (delta / dist) : fwd_unit;
            const VG_Real score = dist - 0.35f * glm::dot(dir, fwd_unit);
            if (score < best_score) {
                best_score = score;
                best_entity_id = e.m_id;
                best_rigid_index = candidate_rigid;
                best_is_soft = candidate_soft;
            }
        }

        if (best_entity_id == VG_INVALID_ENTITY_ID) {
            return false;
        }

        m_held_entity_id = best_entity_id;
        m_held_rigid_index = best_rigid_index;
        m_is_soft = best_is_soft;
        m_saved_no_collide_group = -1;

        if (!m_is_soft && m_held_rigid_index >= 0) {
            const VG_Size r_idx = static_cast<VG_Size>(m_held_rigid_index);
            if (r_idx < rigid_bodies.m_no_collide_group.size()) {
                m_saved_no_collide_group = rigid_bodies.m_no_collide_group[r_idx];
                if (holder_no_collide_group >= 0) {
                    rigid_bodies.m_no_collide_group[r_idx] = holder_no_collide_group;
                }
            }
            rigid_bodies.wakeBody(static_cast<VG_Index>(r_idx));
        }

        return true;
    }

    void stepHold(
        const VG_Vec3& hold_point,
        VG_Real dt_sec,
        const VG_Scene& scene,
        VG_ParticleSystem& particles,
        VG_RigidBodySystem& rigid_bodies
    ) noexcept {
        if (!isHolding()) {
            return;
        }
        const VG_Entity* ent = findEntityConst(scene, m_held_entity_id);
        if (!ent || !ent->m_active) {
            reset();
            return;
        }

        const VG_Real damp = std::clamp(m_hold_damping, 0.0f, 0.99f);
        const VG_Real safe_dt = std::clamp(dt_sec, 0.0f, 0.1f);

        if (!m_is_soft) {
            if (ent->m_rigid_index < 0 || static_cast<VG_Size>(ent->m_rigid_index) >= rigid_bodies.size()) {
                reset();
                return;
            }
            m_held_rigid_index = ent->m_rigid_index;
            const VG_Size r_idx = static_cast<VG_Size>(m_held_rigid_index);
            if (rigid_bodies.m_inv_masses[r_idx] <= 0.0f) {
                reset();
                return;
            }

            rigid_bodies.wakeBody(static_cast<VG_Index>(r_idx));
            const VG_Vec3 err = hold_point - rigid_bodies.m_positions[r_idx];
            const VG_Vec3 desired_vel = clampSpeed(err * m_hold_stiffness, m_max_hold_speed_mps);
            rigid_bodies.m_linear_velocities[r_idx] =
                rigid_bodies.m_linear_velocities[r_idx] * (1.0f - damp) + desired_vel * damp;

            const VG_Real ang_decay = (safe_dt > 0.0f) ? std::max(0.0f, 1.0f - 8.0f * safe_dt) : 0.85f;
            rigid_bodies.m_angular_velocities[r_idx] *= ang_decay;
        } else {
            if (ent->m_particle_count == 0 || (ent->m_particle_begin + ent->m_particle_count) > particles.size()) {
                reset();
                return;
            }
            VG_Vec3 sum(0.0f);
            for (VG_Index i = 0; i < ent->m_particle_count; ++i) {
                sum += particles.m_positions[ent->m_particle_begin + i];
            }
            const VG_Vec3 centroid = sum / static_cast<VG_Real>(ent->m_particle_count);
            const VG_Vec3 err = hold_point - centroid;
            const VG_Vec3 desired_vel = clampSpeed(err * m_hold_stiffness, m_max_hold_speed_mps);

            for (VG_Index i = 0; i < ent->m_particle_count; ++i) {
                const VG_Size p_idx = ent->m_particle_begin + i;
                if (particles.m_inv_masses[p_idx] > 0.0f) {
                    particles.m_velocities[p_idx] =
                        particles.m_velocities[p_idx] * (1.0f - damp) + desired_vel * damp;
                }
            }
        }
    }

    bool release(
        const VG_Vec3& throw_dir_unit,
        bool apply_throw,
        const VG_Scene& scene,
        VG_ParticleSystem& particles,
        VG_RigidBodySystem& rigid_bodies
    ) noexcept {
        if (!isHolding()) {
            return false;
        }

        const VG_Vec3 dir = safeUnit3D(throw_dir_unit);
        const VG_Vec3 throw_impulse = dir * m_throw_speed_mps + VG_Vec3(0.0f, m_throw_up_boost_mps, 0.0f);
        const VG_Entity* ent = findEntityConst(scene, m_held_entity_id);

        if (!m_is_soft) {
            const VG_SignedIndex r_signed = (ent && ent->m_rigid_index >= 0) ? ent->m_rigid_index : m_held_rigid_index;
            if (r_signed >= 0 && static_cast<VG_Size>(r_signed) < rigid_bodies.size()) {
                const VG_Size r_idx = static_cast<VG_Size>(r_signed);
                if (r_idx < rigid_bodies.m_no_collide_group.size()) {
                    rigid_bodies.m_no_collide_group[r_idx] = m_saved_no_collide_group;
                }
                rigid_bodies.wakeBody(static_cast<VG_Index>(r_idx));
                if (apply_throw && rigid_bodies.m_inv_masses[r_idx] > 0.0f) {
                    rigid_bodies.m_linear_velocities[r_idx] += throw_impulse;
                }
            }
        } else if (apply_throw && ent && ent->m_particle_count > 0 &&
                   (ent->m_particle_begin + ent->m_particle_count) <= particles.size()) {
            for (VG_Index i = 0; i < ent->m_particle_count; ++i) {
                const VG_Size p_idx = ent->m_particle_begin + i;
                if (particles.m_inv_masses[p_idx] > 0.0f) {
                    particles.m_velocities[p_idx] += throw_impulse;
                }
            }
        }

        reset();
        return true;
    }

private:
    static const VG_Entity* findEntityConst(const VG_Scene& scene, VG_Index id) noexcept {
        for (const VG_Entity& e : scene.m_entities) {
            if (e.m_id == id) {
                return &e;
            }
        }
        return nullptr;
    }

    static VG_Vec3 safeForwardXZ(const VG_Vec3& v) noexcept {
        const VG_Vec3 xz(v.x, 0.0f, v.z);
        const VG_Real len = glm::length(xz);
        if (!std::isfinite(len) || len <= 1e-5f) {
            return VG_Vec3(0.0f, 0.0f, 1.0f);
        }
        return xz / len;
    }

    static VG_Vec3 safeUnit3D(const VG_Vec3& v) noexcept {
        const VG_Real len = glm::length(v);
        if (!std::isfinite(len) || len <= 1e-5f) {
            return VG_Vec3(0.0f, 0.0f, 1.0f);
        }
        return v / len;
    }

    static VG_Vec3 clampSpeed(const VG_Vec3& v, VG_Real max_speed) noexcept {
        const VG_Real len = glm::length(v);
        if (!std::isfinite(len)) {
            return VG_Vec3(0.0f);
        }
        if (len > max_speed && max_speed > 0.0f) {
            return v * (max_speed / len);
        }
        return v;
    }
};

} // namespace vg
