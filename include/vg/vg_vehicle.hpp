#pragma once

#include "vg/vg_particle_system.hpp"
#include "vg/vg_types.hpp"

#include <algorithm>
#include <cmath>
#include <vector>

namespace vg {

struct VG_VehicleInput {
    VG_Real m_throttle = 0.0f; // [-1 = marcha atrás, +1 = acelerar]
    VG_Real m_steer = 0.0f;    // [-1 = izquierda, +1 = derecha]
    bool m_handbrake = false;
};

struct VG_VehicleDriveState {
    VG_Index m_entity_id = UINT32_MAX;
    VG_Index m_particle_begin = 0;
    VG_Index m_particle_count = 0;
    std::vector<VG_Index> m_front_nodes;
    std::vector<VG_Index> m_rear_nodes;

    VG_Real m_drive_accel_mps2 = 28.0f;
    VG_Real m_max_speed_mps = 28.0f;
    VG_Real m_steer_torque = 26.0f;
    VG_Real m_lateral_grip = 0.10f;

    VG_Real m_last_speed_kmh = 0.0f;
    VG_Vec3 m_last_forward{1.0f, 0.0f, 0.0f};
};

// Clasifica los nodos del esqueleto en eje delantero y trasero (eje +X = frente).
inline void vg_initVehicleDrive(
    VG_VehicleDriveState& state,
    VG_Index entity_id,
    VG_Index p_begin,
    VG_Index p_count,
    const VG_ParticleSystem& particles
) {
    state.m_entity_id = entity_id;
    state.m_particle_begin = p_begin;
    state.m_particle_count = p_count;
    state.m_front_nodes.clear();
    state.m_rear_nodes.clear();
    state.m_last_speed_kmh = 0.0f;
    state.m_last_forward = VG_Vec3(1.0f, 0.0f, 0.0f);

    if (p_count == 0 || (p_begin + p_count) > particles.size()) {
        return;
    }

    VG_Real sum_x = 0.0f;
    for (VG_Index i = 0; i < p_count; ++i) {
        sum_x += particles.m_positions[p_begin + i].x;
    }
    const VG_Real center_x = sum_x / static_cast<VG_Real>(p_count);

    state.m_front_nodes.reserve(p_count);
    state.m_rear_nodes.reserve(p_count);
    for (VG_Index i = 0; i < p_count; ++i) {
        const VG_Index p_idx = p_begin + i;
        if (particles.m_positions[p_idx].x > center_x) {
            state.m_front_nodes.push_back(p_idx);
        } else {
            state.m_rear_nodes.push_back(p_idx);
        }
    }
}

// Aplica tracción, dirección y agarre lateral a un vehículo Node-Beam (cero asignaciones en step).
inline void vg_stepVehicleDrive(
    VG_VehicleDriveState& state,
    VG_ParticleSystem& particles,
    const VG_VehicleInput& input,
    VG_Real ground_y_m,
    VG_Real dt_sec
) {
    const VG_Size p_total = particles.size();
    if (state.m_particle_count == 0 ||
        (state.m_particle_begin + state.m_particle_count) > p_total ||
        dt_sec <= 0.0f) {
        return;
    }

    VG_Vec3 front_c(0.0f);
    VG_Size front_n = 0;
    for (VG_Index idx : state.m_front_nodes) {
        if (idx < p_total && particles.m_inv_masses[idx] > 0.0f) {
            front_c += particles.m_positions[idx];
            ++front_n;
        }
    }
    VG_Vec3 rear_c(0.0f);
    VG_Size rear_n = 0;
    for (VG_Index idx : state.m_rear_nodes) {
        if (idx < p_total && particles.m_inv_masses[idx] > 0.0f) {
            rear_c += particles.m_positions[idx];
            ++rear_n;
        }
    }

    if (front_n > 0 && rear_n > 0) {
        front_c /= static_cast<VG_Real>(front_n);
        rear_c /= static_cast<VG_Real>(rear_n);
        VG_Vec3 fwd_xz = front_c - rear_c;
        fwd_xz.y = 0.0f;
        const VG_Real fl = glm::length(fwd_xz);
        if (fl > 1e-4f) {
            state.m_last_forward = fwd_xz / fl;
        }
    }

    const VG_Vec3 fwd = state.m_last_forward;
    const VG_Vec3 right = glm::normalize(glm::cross(fwd, VG_Vec3(0.0f, 1.0f, 0.0f)));

    VG_Vec3 avg_v(0.0f);
    VG_Size dyn_count = 0;
    for (VG_Index i = 0; i < state.m_particle_count; ++i) {
        const VG_Index idx = state.m_particle_begin + i;
        if (particles.m_inv_masses[idx] > 0.0f) {
            avg_v += particles.m_velocities[idx];
            ++dyn_count;
        }
    }
    if (dyn_count == 0) {
        state.m_last_speed_kmh = 0.0f;
        return;
    }
    avg_v /= static_cast<VG_Real>(dyn_count);
    const VG_Vec3 avg_v_xz(avg_v.x, 0.0f, avg_v.z);
    const VG_Real fwd_speed = glm::dot(avg_v_xz, fwd);
    state.m_last_speed_kmh = glm::length(avg_v_xz) * 3.6f;

    const VG_Real steer_scale = std::clamp(std::abs(fwd_speed) / 4.0f, 0.25f, 1.0f) *
                                (fwd_speed < -0.5f ? -1.0f : 1.0f);
    const VG_Real steer_dv = input.m_steer * state.m_steer_torque * steer_scale * dt_sec;

    auto applyNodeDrive = [&](VG_Index idx, bool is_front) {
        if (idx >= p_total || particles.m_inv_masses[idx] <= 0.0f) {
            return;
        }
        const VG_Vec3& pos = particles.m_positions[idx];
        VG_Vec3& vel = particles.m_velocities[idx];

        const bool grounded = (pos.y <= ground_y_m + 0.45f) || (std::abs(vel.y) < 1.5f);
        if (!grounded) {
            return;
        }

        // Aceleración longitudinal respetando velocidad máxima
        const VG_Real local_fwd_v = glm::dot(vel, fwd);
        if (std::abs(input.m_throttle) > 1e-3f) {
            const bool below_max = (input.m_throttle > 0.0f && local_fwd_v < state.m_max_speed_mps) ||
                                   (input.m_throttle < 0.0f && local_fwd_v > -state.m_max_speed_mps * 0.6f);
            if (below_max) {
                vel += fwd * (input.m_throttle * state.m_drive_accel_mps2 * dt_sec);
            }
        }

        // Freno de mano: reduce velocidad longitudinal y suelta agarre trasero para derrapar
        if (input.m_handbrake) {
            const VG_Real brake_factor = std::max(0.0f, 1.0f - 3.5f * dt_sec);
            vel -= fwd * (glm::dot(vel, fwd) * (1.0f - brake_factor));
        }

        // Agarre lateral
        const VG_Real grip = (!is_front && input.m_handbrake) ? (state.m_lateral_grip * 0.2f) : state.m_lateral_grip;
        const VG_Real lat_v = glm::dot(vel, right);
        vel -= right * (lat_v * std::clamp(grip * dt_sec * 60.0f, 0.0f, 0.85f));

        // Dirección por par lateral en eje delantero / trasero
        if (std::abs(steer_dv) > 1e-5f) {
            vel += right * (is_front ? steer_dv : (-steer_dv * 0.6f));
        }
    };

    for (VG_Index idx : state.m_front_nodes) {
        applyNodeDrive(idx, true);
    }
    for (VG_Index idx : state.m_rear_nodes) {
        applyNodeDrive(idx, false);
    }
}

} // namespace vg
