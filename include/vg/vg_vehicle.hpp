#pragma once

#include "vg/vg_input.hpp"
#include "vg/vg_particle_system.hpp"
#include "vg/vg_triangle_bvh.hpp"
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

// Construye la entrada de vehículo desde VG_InputMap (sin dependencias gráficas).
inline VG_VehicleInput vg_vehicleInputFromMap(const VG_InputMap& input_map) noexcept {
    VG_VehicleInput out{};
    const VG_Real analog_throttle =
        input_map.getGamepadAxis(VG_GamepadAxis::RightTrigger) - input_map.getGamepadAxis(VG_GamepadAxis::LeftTrigger);
    out.m_throttle = std::clamp(
        input_map.getAxis(VG_InputAction::BrakeReverse, VG_InputAction::Throttle) + analog_throttle, -1.0f, 1.0f);
    out.m_steer = std::clamp(
        input_map.getAxis(VG_InputAction::SteerLeft, VG_InputAction::SteerRight) +
            input_map.getGamepadAxis(VG_GamepadAxis::LeftX),
        -1.0f, 1.0f);
    out.m_handbrake = input_map.isDown(VG_InputAction::Handbrake);
    return out;
}

struct VG_VehicleDriveState {
    VG_Index m_entity_id = UINT32_MAX;
    VG_Index m_particle_begin = 0;
    VG_Index m_particle_count = 0;
    std::vector<VG_Index> m_front_nodes;
    std::vector<VG_Index> m_rear_nodes;
    std::vector<VG_Index> m_bottom_nodes;
    std::vector<VG_Index> m_top_nodes;

    VG_Real m_drive_accel_mps2 = 28.0f;
    VG_Real m_max_speed_mps = 28.0f;
    VG_Real m_steer_torque = 26.0f;
    VG_Real m_lateral_grip = 0.10f;

    VG_Real m_last_speed_kmh = 0.0f;
    VG_Vec3 m_last_forward{1.0f, 0.0f, 0.0f};
};

// Clasifica los nodos del esqueleto en delantero/trasero y abajo/arriba.
inline void vg_initVehicleDrive(
    VG_VehicleDriveState& state,
    VG_Index entity_id,
    VG_Index p_begin,
    VG_Index p_count,
    const VG_ParticleSystem& particles,
    const VG_Vec3& forward_axis = VG_Vec3(1.0f, 0.0f, 0.0f)
) {
    state.m_entity_id = entity_id;
    state.m_particle_begin = p_begin;
    state.m_particle_count = p_count;
    state.m_front_nodes.clear();
    state.m_rear_nodes.clear();
    state.m_bottom_nodes.clear();
    state.m_top_nodes.clear();
    state.m_last_speed_kmh = 0.0f;

    const VG_Real flen = glm::length(forward_axis);
    const VG_Vec3 fwd_init = (std::isfinite(flen) && flen > 1e-4f) ? (forward_axis / flen) : VG_Vec3(1.0f, 0.0f, 0.0f);
    state.m_last_forward = fwd_init;

    const VG_Size begin_s = static_cast<VG_Size>(p_begin);
    const VG_Size count_s = static_cast<VG_Size>(p_count);
    if (count_s == 0 || begin_s > particles.size() || count_s > (particles.size() - begin_s)) {
        return;
    }

    VG_Vec3 center(0.0f);
    for (VG_Size i = 0; i < count_s; ++i) {
        center += particles.m_positions[begin_s + i];
    }
    center /= static_cast<VG_Real>(count_s);

    state.m_front_nodes.reserve(count_s);
    state.m_rear_nodes.reserve(count_s);
    state.m_bottom_nodes.reserve(count_s);
    state.m_top_nodes.reserve(count_s);

    for (VG_Size i = 0; i < count_s; ++i) {
        const VG_Index p_idx = static_cast<VG_Index>(begin_s + i);
        const VG_Vec3 rel = particles.m_positions[p_idx] - center;
        if (glm::dot(rel, fwd_init) > 0.0f) {
            state.m_front_nodes.push_back(p_idx);
        } else {
            state.m_rear_nodes.push_back(p_idx);
        }
        if (rel.y <= 0.02f) {
            state.m_bottom_nodes.push_back(p_idx);
        } else {
            state.m_top_nodes.push_back(p_idx);
        }
    }
    if (state.m_bottom_nodes.empty()) {
        state.m_bottom_nodes.push_back(static_cast<VG_Index>(begin_s));
    }
}

// Aplica tracción, dirección y agarre lateral a un vehículo Node-Beam (cero asignaciones en step).
// Impide conducir en el aire o boca abajo, evita giro en parado/cangrejo y sanitiza entradas NaN.
inline void vg_stepVehicleDrive(
    VG_VehicleDriveState& state,
    VG_ParticleSystem& particles,
    const VG_VehicleInput& input,
    VG_Real ground_y_m,
    VG_Real dt_sec,
    const VG_TriangleBvh* static_bvh = nullptr
) {
    const VG_Size p_total = particles.size();
    const VG_Size begin_s = static_cast<VG_Size>(state.m_particle_begin);
    const VG_Size count_s = static_cast<VG_Size>(state.m_particle_count);
    if (count_s == 0 || begin_s > p_total || count_s > (p_total - begin_s) ||
        !std::isfinite(dt_sec) || dt_sec <= 0.0f) {
        return;
    }

    const VG_Real throttle = std::isfinite(input.m_throttle) ? std::clamp(input.m_throttle, -1.0f, 1.0f) : 0.0f;
    const VG_Real steer = std::isfinite(input.m_steer) ? std::clamp(input.m_steer, -1.0f, 1.0f) : 0.0f;

    // 1. Calcular centroide del chasis ignorando escombros desprendidos
    VG_Vec3 center(0.0f);
    VG_Size dyn_all = 0;
    for (VG_Size i = 0; i < count_s; ++i) {
        const VG_Size idx = begin_s + i;
        if (particles.m_inv_masses[idx] > 0.0f) {
            center += particles.m_positions[idx];
            ++dyn_all;
        }
    }
    if (dyn_all == 0) {
        state.m_last_speed_kmh = 0.0f;
        return;
    }
    center /= static_cast<VG_Real>(dyn_all);
    constexpr VG_Real max_chassis_radius_sq = 3.5f * 3.5f;

    auto isAttached = [&](VG_Index idx) -> bool {
        if (idx >= p_total || particles.m_inv_masses[idx] <= 0.0f) return false;
        const VG_Vec3 d = particles.m_positions[idx] - center;
        return glm::dot(d, d) <= max_chassis_radius_sq;
    };

    // 2. Comprobar que el vehículo no esté boca abajo
    VG_Vec3 bot_c(0.0f), top_c(0.0f);
    VG_Size bot_n = 0, top_n = 0;
    for (VG_Index idx : state.m_bottom_nodes) {
        if (isAttached(idx)) { bot_c += particles.m_positions[idx]; ++bot_n; }
    }
    for (VG_Index idx : state.m_top_nodes) {
        if (isAttached(idx)) { top_c += particles.m_positions[idx]; ++top_n; }
    }
    bool upright = true;
    if (bot_n > 0 && top_n > 0) {
        bot_c /= static_cast<VG_Real>(bot_n);
        top_c /= static_cast<VG_Real>(top_n);
        const VG_Vec3 up_vec = top_c - bot_c;
        const VG_Real ulen = glm::length(up_vec);
        if (ulen > 1e-4f) {
            upright = ((up_vec.y / ulen) > 0.35f);
        }
    }

    // 3. Estimar orientación frontal usando solo nodos unidos al chasis
    VG_Vec3 front_c(0.0f), rear_c(0.0f);
    VG_Size front_n = 0, rear_n = 0;
    for (VG_Index idx : state.m_front_nodes) {
        if (isAttached(idx)) { front_c += particles.m_positions[idx]; ++front_n; }
    }
    for (VG_Index idx : state.m_rear_nodes) {
        if (isAttached(idx)) { rear_c += particles.m_positions[idx]; ++rear_n; }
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

    VG_Vec3 fwd = state.m_last_forward;
    const VG_Vec3 cross_r = glm::cross(fwd, VG_Vec3(0.0f, 1.0f, 0.0f));
    const VG_Real rlen = glm::length(cross_r);
    if (!std::isfinite(rlen) || rlen <= 1e-5f) {
        fwd = VG_Vec3(1.0f, 0.0f, 0.0f);
        state.m_last_forward = fwd;
    }
    const VG_Vec3 right = (rlen > 1e-5f) ? (cross_r / rlen) : VG_Vec3(0.0f, 0.0f, 1.0f);

    VG_Vec3 avg_v(0.0f);
    VG_Size dyn_count = 0;
    for (VG_Size i = 0; i < count_s; ++i) {
        const VG_Index idx = static_cast<VG_Index>(begin_s + i);
        if (isAttached(idx)) {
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

    // Sin tracción ni dirección si está volcado boca abajo
    if (!upright) {
        return;
    }

    // Dirección suave: cero en reposo (sin giro en el sitio) e inversión continua marcha atrás
    const VG_Real steer_scale = std::clamp(fwd_speed / 4.0f, -1.0f, 1.0f);
    const VG_Real steer_dv = steer * state.m_steer_torque * steer_scale * dt_sec;

    // Balancear impulso lateral frontal/trasero por número de nodos para no desplazar de lado ("crab walk")
    const VG_Real front_steer_dv = steer_dv;
    const VG_Real rear_steer_dv = (front_n > 0 && rear_n > 0)
        ? (-steer_dv * (static_cast<VG_Real>(front_n) / static_cast<VG_Real>(rear_n)))
        : 0.0f;

    const VG_Real brake_keep = std::exp(-6.0f * dt_sec);
    const VG_Real grip_base_damp = 1.0f - std::exp(-std::max(0.0f, state.m_lateral_grip) * 60.0f * dt_sec);
    const VG_Real grip_drift_damp = 1.0f - std::exp(-std::max(0.0f, state.m_lateral_grip * 0.2f) * 60.0f * dt_sec);

    auto isNodeGrounded = [&](VG_Index idx, VG_Vec3& out_normal) -> bool {
        const VG_Vec3& pos = particles.m_positions[idx];
        out_normal = VG_Vec3(0.0f, 1.0f, 0.0f);
        if (pos.y <= ground_y_m + 0.45f) {
            return true;
        }
        if (static_bvh != nullptr && !static_bvh->empty()) {
            VG_RaycastHit hit{};
            if (static_bvh->raycast(pos + VG_Vec3(0.0f, 0.15f, 0.0f), VG_Vec3(0.0f, -1.0f, 0.0f), 0.65f, hit)) {
                if (hit.m_normal.y > 0.35f) {
                    out_normal = hit.m_normal;
                    return true;
                }
            }
        }
        return false;
    };

    // Contar nodos inferiores apoyados para escalar la fuerza de neumático respecto a la masa total del vehículo
    VG_Size grounded_bottom = 0;
    for (VG_Index idx : state.m_bottom_nodes) {
        if (!isAttached(idx)) continue;
        VG_Vec3 dummy_n(0.0f, 1.0f, 0.0f);
        if (isNodeGrounded(idx, dummy_n)) {
            ++grounded_bottom;
        }
    }
    const VG_Real drive_mass_scale = (grounded_bottom > 0)
        ? std::clamp(static_cast<VG_Real>(dyn_count) / static_cast<VG_Real>(grounded_bottom), 1.0f, 3.0f)
        : 1.0f;

    auto applyNodeDrive = [&](VG_Index idx, bool is_front) {
        if (!isAttached(idx)) {
            return;
        }
        // Solo los nodos inferiores/ruedas reciben tracción de neumático (evita traccionar con el techo)
        const bool is_bottom = std::find(state.m_bottom_nodes.begin(), state.m_bottom_nodes.end(), idx) != state.m_bottom_nodes.end();
        if (!is_bottom && !state.m_bottom_nodes.empty()) {
            return;
        }

        VG_Vec3 g_normal(0.0f, 1.0f, 0.0f);
        if (!isNodeGrounded(idx, g_normal)) {
            return;
        }

        VG_Vec3 drive_dir = fwd - glm::dot(fwd, g_normal) * g_normal;
        const VG_Real dlen = glm::length(drive_dir);
        drive_dir = (dlen > 1e-4f) ? (drive_dir / dlen) : fwd;

        VG_Vec3& vel = particles.m_velocities[idx];
        const VG_Real local_fwd_v = glm::dot(vel, drive_dir);

        if (input.m_handbrake) {
            // El freno de mano tiene prioridad sobre el acelerador
            vel -= drive_dir * (local_fwd_v * (1.0f - brake_keep));
        } else if (std::abs(throttle) > 1e-3f) {
            const bool below_max = (throttle > 0.0f && local_fwd_v < state.m_max_speed_mps) ||
                                   (throttle < 0.0f && local_fwd_v > -state.m_max_speed_mps * 0.6f);
            if (below_max) {
                vel += drive_dir * (throttle * state.m_drive_accel_mps2 * drive_mass_scale * dt_sec);
            }
        }

        // Agarre lateral invariante al substep
        const VG_Real lat_damp = (!is_front && input.m_handbrake) ? grip_drift_damp : grip_base_damp;
        const VG_Real lat_v = glm::dot(vel, right);
        vel -= right * (lat_v * std::clamp(lat_damp, 0.0f, 0.85f));

        // Dirección por par puro equilibrado
        if (std::abs(steer_dv) > 1e-5f) {
            vel += right * ((is_front ? front_steer_dv : rear_steer_dv) * drive_mass_scale);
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
