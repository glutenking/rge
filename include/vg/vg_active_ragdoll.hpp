#pragma once

#include "vg/vg_biomechanics.hpp"
#include "vg/vg_rigid_body.hpp"
#include "vg/vg_triangle_bvh.hpp"
#include "vg/vg_types.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <string>
#include <vector>

#include <glm/gtc/quaternion.hpp>

namespace vg {

enum class VG_RagdollBehavior : uint8_t {
    Passive      = 0, // Ragdoll pasivo sin control motor
    StandBalance = 1, // Equilibrio activo de pie con respiración y reflejo anti-caída
    WalkCycle    = 2, // Marcha física bípeda con balanceo de brazos y zancada
    ImpactBrace  = 3  // Postura defensiva de protección ante impactos/caída
};

enum class VG_BoneRole : uint8_t {
    Other = 0,
    Pelvis,
    Spine,
    Chest,
    Neck,
    Head,
    UpperArmL,
    ForearmL,
    HandL,
    UpperArmR,
    ForearmR,
    HandR,
    ThighL,
    ShinL,
    FootL,
    ThighR,
    ShinR,
    FootR
};

// Controlador biomecánico Active Ragdoll estilo Euphoria / RAGE (puro C++20 + GLM).
// Cero asignaciones dinámicas dentro de step().
class VG_ActiveRagdollController {
public:
    bool m_active = false;
    VG_RagdollBehavior m_behavior = VG_RagdollBehavior::StandBalance;
    VG_Real m_motor_strength = 1.0f;       // Escala global de fuerza muscular/PD [0..2]
    VG_Real m_walk_speed_mps = 1.25f;      // Velocidad objetivo de marcha (m/s)
    VG_Real m_facing_yaw_rad = 0.0f;       // Dirección de orientación en el plano XZ (+Z = 0 rad)
    VG_Real m_gait_phase_rad = 0.0f;       // Fase actual del ciclo de marcha / respiración
    VG_Real m_balance_health = 1.0f;       // [0..1] integridad del equilibrio (cae ante impactos fuertes)
    bool m_auto_recover = true;            // Recuperación gradual del equilibrio si vuelve a estar erguido

    VG_Real m_target_pelvis_y_m = 0.96f;
    VG_SignedIndex m_pelvis_bone = -1;
    VG_SignedIndex m_chest_bone = -1;
    VG_SignedIndex m_head_bone = -1;
    VG_SignedIndex m_foot_l_bone = -1;
    VG_SignedIndex m_foot_r_bone = -1;

    std::vector<VG_BoneRole> m_roles;
    std::vector<VG_Quat> m_rest_orientations;

    void clear() {
        m_active = false;
        m_roles.clear();
        m_rest_orientations.clear();
        m_pelvis_bone = m_chest_bone = m_head_bone = m_foot_l_bone = m_foot_r_bone = -1;
        m_balance_health = 1.0f;
        m_gait_phase_rad = 0.0f;
    }

    bool init(const VG_RigidBodySystem& bodies, const VG_BiomechRigBinding& binding) {
        clear();
        if (!binding.m_active || binding.m_bone_to_rigid.empty()) return false;

        const VG_Size n = binding.m_bone_to_rigid.size();
        m_roles.assign(n, VG_BoneRole::Other);
        m_rest_orientations.assign(n, VG_Quat(1.0f, 0.0f, 0.0f, 0.0f));

        for (VG_Size i = 0; i < n; ++i) {
            const VG_Index rb = binding.m_bone_to_rigid[i];
            if (rb < bodies.size()) {
                m_rest_orientations[i] = bodies.m_orientations[rb];
            }
            const std::string lname = (i < binding.m_bone_names.size())
                ? detail::toLowerCopy(binding.m_bone_names[i]) : "";
            const bool is_l = (lname.find("_l") != std::string::npos);
            const bool is_r = (lname.find("_r") != std::string::npos);

            if (lname.find("pelvis") != std::string::npos) {
                m_roles[i] = VG_BoneRole::Pelvis;
                m_pelvis_bone = static_cast<VG_SignedIndex>(i);
                if (rb < bodies.size()) m_target_pelvis_y_m = bodies.m_positions[rb].y;
            } else if (lname.find("spine") != std::string::npos) {
                m_roles[i] = VG_BoneRole::Spine;
            } else if (lname.find("chest") != std::string::npos) {
                m_roles[i] = VG_BoneRole::Chest;
                m_chest_bone = static_cast<VG_SignedIndex>(i);
            } else if (lname.find("neck") != std::string::npos) {
                m_roles[i] = VG_BoneRole::Neck;
            } else if (lname.find("head") != std::string::npos) {
                m_roles[i] = VG_BoneRole::Head;
                m_head_bone = static_cast<VG_SignedIndex>(i);
            } else if (lname.find("upperarm") != std::string::npos) {
                m_roles[i] = is_l ? VG_BoneRole::UpperArmL : (is_r ? VG_BoneRole::UpperArmR : VG_BoneRole::Other);
            } else if (lname.find("forearm") != std::string::npos) {
                m_roles[i] = is_l ? VG_BoneRole::ForearmL : (is_r ? VG_BoneRole::ForearmR : VG_BoneRole::Other);
            } else if (lname.find("hand") != std::string::npos) {
                m_roles[i] = is_l ? VG_BoneRole::HandL : (is_r ? VG_BoneRole::HandR : VG_BoneRole::Other);
            } else if (lname.find("thigh") != std::string::npos) {
                m_roles[i] = is_l ? VG_BoneRole::ThighL : (is_r ? VG_BoneRole::ThighR : VG_BoneRole::Other);
            } else if (lname.find("shin") != std::string::npos) {
                m_roles[i] = is_l ? VG_BoneRole::ShinL : (is_r ? VG_BoneRole::ShinR : VG_BoneRole::Other);
            } else if (lname.find("foot") != std::string::npos) {
                if (is_l) { m_roles[i] = VG_BoneRole::FootL; m_foot_l_bone = static_cast<VG_SignedIndex>(i); }
                else if (is_r) { m_roles[i] = VG_BoneRole::FootR; m_foot_r_bone = static_cast<VG_SignedIndex>(i); }
            }
        }

        m_balance_health = 1.0f;
        m_gait_phase_rad = 0.0f;
        m_active = (m_pelvis_bone >= 0);
        return m_active;
    }

    // Avanza el controlador biomecánico en cada substep h_sec (cero asignaciones dinámicas).
    void step(
        VG_RigidBodySystem& bodies,
        VG_BiomechSystem& biomech,
        const VG_BiomechRigBinding& binding,
        VG_Real ground_y_m,
        const VG_TriangleBvh* static_bvh,
        VG_Real h_sec
    ) {
        if (!m_active || !binding.m_active || m_behavior == VG_RagdollBehavior::Passive || m_motor_strength <= 0.001f) {
            return;
        }
        const VG_Size n = std::min(binding.m_bone_to_rigid.size(), m_roles.size());
        if (n == 0 || m_pelvis_bone < 0) return;

        const VG_Index pelvis_rb = binding.m_bone_to_rigid[static_cast<VG_Size>(m_pelvis_bone)];
        if (pelvis_rb >= bodies.size()) return;

        // Despertar los huesos del personaje cuando el controlador activo está en marcha
        for (VG_Size i = 0; i < n; ++i) {
            const VG_Index rb = binding.m_bone_to_rigid[i];
            if (rb < bodies.size() && bodies.m_inv_masses[rb] > 0.0f) {
                bodies.wakeBody(rb);
            }
        }

        // 1. Medir altura real del suelo bajo la pelvis (suelo plano o nivel BVH)
        VG_Real floor_y = ground_y_m;
        const VG_Vec3 pelvis_pos = bodies.m_positions[pelvis_rb];
        if (static_bvh != nullptr && !static_bvh->empty()) {
            VG_RaycastHit hit{};
            if (static_bvh->raycast(pelvis_pos + VG_Vec3(0.0f, 0.25f, 0.0f), VG_Vec3(0.0f, -1.0f, 0.0f), 3.0f, hit)) {
                floor_y = std::max(floor_y, hit.m_point.y);
            }
        }

        // 2. Evaluar verticalidad del tronco y salud del equilibrio (estilo Euphoria)
        const VG_Vec3 pelvis_up = bodies.m_orientations[pelvis_rb] * VG_Vec3(0.0f, 1.0f, 0.0f);
        VG_Real chest_up_y = pelvis_up.y;
        VG_Real chest_speed_xz = 0.0f;
        if (m_chest_bone >= 0 && static_cast<VG_Size>(m_chest_bone) < n) {
            const VG_Index chest_rb = binding.m_bone_to_rigid[static_cast<VG_Size>(m_chest_bone)];
            if (chest_rb < bodies.size()) {
                chest_up_y = (bodies.m_orientations[chest_rb] * VG_Vec3(0.0f, 1.0f, 0.0f)).y;
                const VG_Vec3 cv = bodies.m_linear_velocities[chest_rb];
                chest_speed_xz = std::hypot(cv.x, cv.z);
            }
        }
        const VG_Real upright = std::clamp(0.5f * (pelvis_up.y + chest_up_y), -1.0f, 1.0f);
        const VG_Real rel_pelvis_y = pelvis_pos.y - floor_y;

        if (m_behavior == VG_RagdollBehavior::ImpactBrace) {
            m_balance_health = std::max(0.0f, m_balance_health - 2.5f * h_sec);
        } else {
            // Un golpe fuerte (> 3.2 m/s) o inclinación excesiva (> 50 deg) degrada el equilibrio a reflejo de caída
            if (upright < 0.58f || rel_pelvis_y < m_target_pelvis_y_m * 0.52f) {
                m_balance_health = std::max(0.0f, m_balance_health - 2.2f * h_sec);
            } else if (chest_speed_xz > 3.2f) {
                m_balance_health = std::max(0.15f, m_balance_health - 1.6f * h_sec);
            } else if (m_auto_recover && upright > 0.72f) {
                m_balance_health = std::min(1.0f, m_balance_health + 0.65f * h_sec);
            }
        }

        // 3. Avanzar fase de marcha o respiración
        const bool walking = (m_behavior == VG_RagdollBehavior::WalkCycle) && (m_balance_health > 0.35f);
        const VG_Real phase_rate = walking ? (4.4f * std::clamp(m_walk_speed_mps, 0.3f, 2.5f)) : 1.75f;
        m_gait_phase_rad += phase_rate * h_sec;
        if (m_gait_phase_rad > 62.831853f) m_gait_phase_rad -= 62.831853f;

        const VG_Real s_gait = std::sin(m_gait_phase_rad);
        const VG_Real c_gait = std::cos(m_gait_phase_rad);
        const VG_Real breath = std::sin(m_gait_phase_rad) * 0.035f;
        const bool bracing = (m_behavior == VG_RagdollBehavior::ImpactBrace) || (m_balance_health < 0.42f);

        // 4. Soporte vertical/horizontal realista transmitido por las piernas cuando hay apoyo en suelo
        VG_Vec3 support_xz(pelvis_pos.x, 0.0f, pelvis_pos.z);
        bool feet_near_ground = (rel_pelvis_y < m_target_pelvis_y_m + 0.35f);
        if (m_foot_l_bone >= 0 && m_foot_r_bone >= 0) {
            const VG_Index fl = binding.m_bone_to_rigid[static_cast<VG_Size>(m_foot_l_bone)];
            const VG_Index fr = binding.m_bone_to_rigid[static_cast<VG_Size>(m_foot_r_bone)];
            if (fl < bodies.size() && fr < bodies.size()) {
                const VG_Real min_foot_y = std::min(bodies.m_positions[fl].y, bodies.m_positions[fr].y);
                feet_near_ground = (min_foot_y <= floor_y + 0.28f);
                support_xz = 0.5f * (bodies.m_positions[fl] + bodies.m_positions[fr]);
            }
        }

        const VG_Vec3 fwd_dir(std::sin(m_facing_yaw_rad), 0.0f, std::cos(m_facing_yaw_rad));
        const VG_Vec3 right_dir(std::cos(m_facing_yaw_rad), 0.0f, -std::sin(m_facing_yaw_rad));

        if (!bracing && feet_near_ground && m_balance_health > 0.20f) {
            const VG_Real eff_str = m_motor_strength * m_balance_health;
            const VG_Real bob = walking ? (0.022f * std::abs(c_gait)) : (0.006f * std::sin(m_gait_phase_rad));
            const VG_Real desired_y = floor_y + m_target_pelvis_y_m + bob;
            const VG_Real err_y = desired_y - pelvis_pos.y;
            const VG_Real vy = bodies.m_linear_velocities[pelvis_rb].y;

            // Soporte vertical distribuido por la cadena axial (pelvis + tronco + cabeza)
            // para sostener los ~74 kg del cuerpo humano sin hundirse en bipedestación/marcha.
            const VG_Real ay_pelvis = std::clamp(9.81f * 2.2f + (185.0f * err_y - 24.0f * vy) * eff_str, -25.0f, 55.0f);
            bodies.m_linear_velocities[pelvis_rb].y += ay_pelvis * h_sec;

            if (walking) {
                const VG_Vec3 cur_v = bodies.m_linear_velocities[pelvis_rb];
                const VG_Real cur_fwd = glm::dot(cur_v, fwd_dir);
                const VG_Real cur_lat = glm::dot(cur_v, right_dir);
                const VG_Real target_fwd = m_walk_speed_mps * eff_str;
                const VG_Real target_lat = 0.10f * c_gait * eff_str;
                const VG_Vec3 acc_xz =
                    fwd_dir * std::clamp((target_fwd - cur_fwd) * 14.0f, -20.0f, 20.0f) +
                    right_dir * std::clamp((target_lat - cur_lat) * 10.0f, -14.0f, 14.0f);
                bodies.m_linear_velocities[pelvis_rb].x += acc_xz.x * h_sec;
                bodies.m_linear_velocities[pelvis_rb].z += acc_xz.z * h_sec;
            } else {
                const VG_Vec3 err_xz(support_xz.x - pelvis_pos.x, 0.0f, support_xz.z - pelvis_pos.z);
                const VG_Vec3 vel_xz(bodies.m_linear_velocities[pelvis_rb].x, 0.0f, bodies.m_linear_velocities[pelvis_rb].z);
                VG_Vec3 acc_xz = (err_xz * 26.0f - vel_xz * 9.0f) * eff_str;
                const VG_Real alen = glm::length(acc_xz);
                if (alen > 16.0f) acc_xz *= (16.0f / alen);
                bodies.m_linear_velocities[pelvis_rb].x += acc_xz.x * h_sec;
                bodies.m_linear_velocities[pelvis_rb].z += acc_xz.z * h_sec;
            }

            // Soporte postural en columna, pecho y cabeza alineados sobre la pelvis
            for (VG_Size i = 0; i < n; ++i) {
                const VG_BoneRole role = m_roles[i];
                if (role != VG_BoneRole::Spine && role != VG_BoneRole::Chest &&
                    role != VG_BoneRole::Neck && role != VG_BoneRole::Head) {
                    continue;
                }
                const VG_Index rb = binding.m_bone_to_rigid[i];
                if (rb >= bodies.size() || bodies.m_inv_masses[rb] <= 0.0f) continue;

                const VG_Real anti_g = (role == VG_BoneRole::Chest) ? 1.15f : 0.95f;
                bodies.m_linear_velocities[rb].y += (9.81f * anti_g * eff_str) * h_sec;

                // Mantener tronco y cabeza verticalmente centrados sobre la pelvis
                const VG_Vec3 c_err(pelvis_pos.x - bodies.m_positions[rb].x, 0.0f, pelvis_pos.z - bodies.m_positions[rb].z);
                const VG_Vec3 rel_v(
                    bodies.m_linear_velocities[rb].x - bodies.m_linear_velocities[pelvis_rb].x,
                    0.0f,
                    bodies.m_linear_velocities[rb].z - bodies.m_linear_velocities[pelvis_rb].z
                );
                VG_Vec3 c_acc = (c_err * 38.0f - rel_v * 8.5f) * eff_str;
                const VG_Real clen = glm::length(c_acc);
                if (clen > 22.0f) c_acc *= (22.0f / clen);
                bodies.m_linear_velocities[rb].x += c_acc.x * h_sec;
                bodies.m_linear_velocities[rb].z += c_acc.z * h_sec;
            }
        }

        // 5. Motores PD angulares por hueso hacia la pose objetivo (Stand / Walk / ImpactBrace)
        const VG_Quat q_yaw = glm::angleAxis(m_facing_yaw_rad, VG_Vec3(0.0f, 1.0f, 0.0f));
        const VG_Vec3 ax_x(1.0f, 0.0f, 0.0f);
        const VG_Vec3 ax_y(0.0f, 1.0f, 0.0f);
        const VG_Vec3 ax_z(0.0f, 0.0f, 1.0f);

        for (VG_Size i = 0; i < n; ++i) {
            const VG_Index rb = binding.m_bone_to_rigid[i];
            if (rb >= bodies.size() || bodies.m_inv_masses[rb] <= 0.0f) continue;

            VG_Quat q_anim(1.0f, 0.0f, 0.0f, 0.0f);
            VG_Real kp = 140.0f;
            VG_Real kd = 14.0f;

            switch (m_roles[i]) {
                case VG_BoneRole::Pelvis:
                    kp = bracing ? 40.0f : 280.0f; kd = 24.0f;
                    if (walking) q_anim = glm::angleAxis(0.08f * s_gait, ax_y) * glm::angleAxis(0.03f * c_gait, ax_z);
                    break;
                case VG_BoneRole::Spine:
                    kp = bracing ? 80.0f : 260.0f; kd = 22.0f;
                    if (bracing) q_anim = glm::angleAxis(0.32f, ax_x);
                    else if (walking) q_anim = glm::angleAxis(-0.06f * s_gait, ax_y) * glm::angleAxis(0.04f, ax_x);
                    break;
                case VG_BoneRole::Chest:
                    kp = bracing ? 85.0f : 280.0f; kd = 24.0f;
                    if (bracing) q_anim = glm::angleAxis(0.36f, ax_x);
                    else if (walking) q_anim = glm::angleAxis(-0.10f * s_gait, ax_y) * glm::angleAxis(0.04f, ax_x);
                    else q_anim = glm::angleAxis(breath, ax_x);
                    break;
                case VG_BoneRole::Neck:
                case VG_BoneRole::Head:
                    kp = 180.0f; kd = 16.0f;
                    if (bracing) q_anim = glm::angleAxis(0.45f, ax_x);
                    else q_anim = glm::angleAxis(-breath * 0.5f, ax_x);
                    break;
                case VG_BoneRole::UpperArmL:
                    kp = 85.0f; kd = 9.0f;
                    if (bracing) q_anim = glm::angleAxis(-1.05f, ax_x) * glm::angleAxis(0.35f, ax_z);
                    else if (walking) q_anim = glm::angleAxis(0.42f * s_gait, ax_x);
                    else q_anim = glm::angleAxis(0.04f, ax_z);
                    break;
                case VG_BoneRole::UpperArmR:
                    kp = 85.0f; kd = 9.0f;
                    if (bracing) q_anim = glm::angleAxis(-1.05f, ax_x) * glm::angleAxis(-0.35f, ax_z);
                    else if (walking) q_anim = glm::angleAxis(-0.42f * s_gait, ax_x);
                    else q_anim = glm::angleAxis(-0.04f, ax_z);
                    break;
                case VG_BoneRole::ForearmL:
                    kp = 75.0f; kd = 8.0f;
                    if (bracing) q_anim = glm::angleAxis(-1.45f, ax_x) * glm::angleAxis(0.45f, ax_z);
                    else if (walking) q_anim = glm::angleAxis(-0.35f + 0.25f * std::max(0.0f, -s_gait), ax_x);
                    else q_anim = glm::angleAxis(-0.18f, ax_x);
                    break;
                case VG_BoneRole::ForearmR:
                    kp = 75.0f; kd = 8.0f;
                    if (bracing) q_anim = glm::angleAxis(-1.45f, ax_x) * glm::angleAxis(-0.45f, ax_z);
                    else if (walking) q_anim = glm::angleAxis(-0.35f + 0.25f * std::max(0.0f, s_gait), ax_x);
                    else q_anim = glm::angleAxis(-0.18f, ax_x);
                    break;
                case VG_BoneRole::ThighL:
                    kp = bracing ? 45.0f : 125.0f; kd = 12.0f;
                    if (bracing) q_anim = glm::angleAxis(-0.55f, ax_x);
                    else if (walking) q_anim = glm::angleAxis(-0.48f * s_gait, ax_x);
                    break;
                case VG_BoneRole::ThighR:
                    kp = bracing ? 45.0f : 125.0f; kd = 12.0f;
                    if (bracing) q_anim = glm::angleAxis(-0.55f, ax_x);
                    else if (walking) q_anim = glm::angleAxis(0.48f * s_gait, ax_x);
                    break;
                case VG_BoneRole::ShinL:
                    kp = bracing ? 45.0f : 110.0f; kd = 11.0f;
                    if (bracing) q_anim = glm::angleAxis(0.85f, ax_x);
                    else if (walking) {
                        const VG_Real knee_bend = std::max(0.0f, c_gait) * 0.72f + 0.08f;
                        q_anim = glm::angleAxis(-0.48f * s_gait + knee_bend, ax_x);
                    }
                    break;
                case VG_BoneRole::ShinR:
                    kp = bracing ? 45.0f : 110.0f; kd = 11.0f;
                    if (bracing) q_anim = glm::angleAxis(0.85f, ax_x);
                    else if (walking) {
                        const VG_Real knee_bend = std::max(0.0f, -c_gait) * 0.72f + 0.08f;
                        q_anim = glm::angleAxis(0.48f * s_gait + knee_bend, ax_x);
                    }
                    break;
                case VG_BoneRole::FootL:
                case VG_BoneRole::FootR:
                    kp = bracing ? 25.0f : 80.0f; kd = 9.0f;
                    break;
                default:
                    kp = 50.0f; kd = 6.0f;
                    break;
            }

            const VG_Quat q_target = glm::normalize(q_yaw * q_anim * m_rest_orientations[i]);
            VG_Quat q_err = q_target * glm::conjugate(bodies.m_orientations[rb]);
            if (q_err.w < 0.0f) q_err = -q_err;
            const VG_Vec3 rot_err = 2.0f * VG_Vec3(q_err.x, q_err.y, q_err.z);

            const VG_Real scale_gain = m_motor_strength * (bracing ? 0.85f : (0.35f + 0.65f * m_balance_health));
            VG_Vec3 ang_acc = (rot_err * kp - bodies.m_angular_velocities[rb] * kd) * scale_gain;
            const VG_Real max_ang_acc = 180.0f;
            const VG_Real alen = glm::length(ang_acc);
            if (alen > max_ang_acc) ang_acc *= (max_ang_acc / alen);

            bodies.m_angular_velocities[rb] += ang_acc * h_sec;
        }

        // 6. Sincronizar activación muscular visual y física con la marcha / postura / protección
        if (!biomech.m_muscles.empty()) {
            const VG_Real base_core = bracing ? 0.85f : (0.45f * m_balance_health);
            biomech.setMuscleActivationByKeyword("abdominals", base_core);
            biomech.setMuscleActivationByKeyword("erector", base_core);
            if (bracing) {
                biomech.setMuscleActivationByKeyword("biceps", 0.90f);
                biomech.setMuscleActivationByKeyword("deltoid", 0.75f);
                biomech.setMuscleActivationByKeyword("hamstring", 0.60f);
            } else if (walking) {
                const VG_Real l_push = std::clamp(0.5f + 0.5f * s_gait, 0.0f, 1.0f);
                const VG_Real r_push = 1.0f - l_push;
                biomech.setMuscleActivationByKeyword("quadriceps_l", 0.25f + 0.65f * l_push);
                biomech.setMuscleActivationByKeyword("hamstring_l",  0.20f + 0.55f * r_push);
                biomech.setMuscleActivationByKeyword("gastrocnemius_l", 0.25f + 0.65f * r_push);
                biomech.setMuscleActivationByKeyword("quadriceps_r", 0.25f + 0.65f * r_push);
                biomech.setMuscleActivationByKeyword("hamstring_r",  0.20f + 0.55f * l_push);
                biomech.setMuscleActivationByKeyword("gastrocnemius_r", 0.25f + 0.65f * l_push);
                biomech.setMuscleActivationByKeyword("biceps_l", 0.15f + 0.45f * r_push);
                biomech.setMuscleActivationByKeyword("biceps_r", 0.15f + 0.45f * l_push);
            } else {
                biomech.setMuscleActivationByKeyword("quadriceps", 0.35f * m_balance_health);
                biomech.setMuscleActivationByKeyword("gastrocnemius", 0.30f * m_balance_health);
                biomech.setMuscleActivationByKeyword("biceps", 0.12f);
            }
        }
    }
};

// ==============================================================================
// EVENTOS DE COREOGRAFÍA EN EL TIMELINE (Hito 10.4 + Hito 18.1)
// Permite programar impulsos, cambios de comportamiento del Active Ragdoll o gravedad
// en instantes exactos para animaciones reproducibles.
// ==============================================================================
enum class VG_TimelineEventType : uint8_t {
    RagdollChestImpulse = 0,
    RagdollBehavior     = 1,
    GravityChange       = 2
};

struct VG_TimelineEvent {
    VG_Real m_time_sec = 1.0f;
    VG_TimelineEventType m_type = VG_TimelineEventType::RagdollChestImpulse;
    VG_Vec3 m_vector{3.5f, 0.4f, 1.2f};
    VG_RagdollBehavior m_target_behavior = VG_RagdollBehavior::WalkCycle;
    uint8_t m_fired = 0;
};

struct VG_TimelineEventTrack {
    std::vector<VG_TimelineEvent> m_events;

    void clear() { m_events.clear(); }

    void addEvent(const VG_TimelineEvent& ev) {
        m_events.push_back(ev);
        std::sort(m_events.begin(), m_events.end(), [](const VG_TimelineEvent& a, const VG_TimelineEvent& b) {
            return a.m_time_sec < b.m_time_sec;
        });
    }

    void resetFiredFlags() {
        for (VG_TimelineEvent& ev : m_events) {
            ev.m_fired = 0;
        }
    }

    // Evalúa y dispara los eventos pendientes hasta sim_time_sec (cero asignaciones dinámicas).
    void evaluate(
        VG_Real sim_time_sec,
        VG_RigidBodySystem& bodies,
        const VG_BiomechRigBinding& binding,
        VG_ActiveRagdollController& controller,
        VG_Vec3& gravity_inout
    ) {
        for (VG_TimelineEvent& ev : m_events) {
            if (ev.m_fired != 0 || sim_time_sec < ev.m_time_sec) continue;
            ev.m_fired = 1;
            if (ev.m_type == VG_TimelineEventType::RagdollChestImpulse) {
                if (binding.m_active && !binding.m_bone_to_rigid.empty()) {
                    const VG_Size idx = (controller.m_chest_bone >= 0 && static_cast<VG_Size>(controller.m_chest_bone) < binding.m_bone_to_rigid.size())
                        ? static_cast<VG_Size>(controller.m_chest_bone)
                        : std::min<VG_Size>(2, binding.m_bone_to_rigid.size() - 1);
                    const VG_Index rb = binding.m_bone_to_rigid[idx];
                    if (rb < bodies.size()) {
                        bodies.wakeAll();
                        bodies.m_linear_velocities[rb] += ev.m_vector;
                        if (controller.m_pelvis_bone >= 0 && static_cast<VG_Size>(controller.m_pelvis_bone) < binding.m_bone_to_rigid.size()) {
                            const VG_Index prb = binding.m_bone_to_rigid[static_cast<VG_Size>(controller.m_pelvis_bone)];
                            if (prb < bodies.size()) {
                                bodies.m_linear_velocities[prb] += ev.m_vector * 0.45f;
                            }
                        }
                        const VG_Real imp_spd = glm::length(ev.m_vector);
                        if (imp_spd > 2.8f) {
                            controller.m_balance_health = std::max(0.10f, controller.m_balance_health - std::clamp((imp_spd - 2.5f) * 0.35f, 0.2f, 0.85f));
                        }
                    }
                }
            } else if (ev.m_type == VG_TimelineEventType::RagdollBehavior) {
                controller.m_behavior = ev.m_target_behavior;
                if (ev.m_target_behavior != VG_RagdollBehavior::Passive) {
                    bodies.wakeAll();
                }
            } else if (ev.m_type == VG_TimelineEventType::GravityChange) {
                gravity_inout = ev.m_vector;
                bodies.wakeAll();
            }
        }
    }
};

} // namespace vg
