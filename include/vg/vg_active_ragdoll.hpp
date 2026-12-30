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
    std::vector<VG_Quat> m_target_orientations; // Pre-alocado: objetivos XPBD por hueso sin asignaciones en step()
    std::vector<VG_Real> m_target_compliances;  // Compliance XPBD del motor angular por hueso

    void clear() {
        m_active = false;
        m_roles.clear();
        m_rest_orientations.clear();
        m_target_orientations.clear();
        m_target_compliances.clear();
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
        m_target_orientations.assign(n, VG_Quat(1.0f, 0.0f, 0.0f, 0.0f));
        m_target_compliances.assign(n, 0.004f);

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

    // Curvas biomecánicas reales de marcha humana (Winter):
    // u in [0, 1): 0.00=HeelStrike, 0.30=MidStance, 0.62=ToeOff, 0.78=MidSwing (máxima elevación de pie)
    static void evalHumanLegGait(
        VG_Real u_in,
        VG_Real& out_hip_flex,
        VG_Real& out_knee_bend,
        VG_Real& out_ankle_pitch
    ) {
        VG_Real u = std::fmod(u_in, 1.0f);
        if (u < 0.0f) u += 1.0f;

        struct GaitKey { VG_Real u, hip, knee, ankle; };
        constexpr GaitKey keys[8] = {
            {0.00f,  0.42f, 0.08f, -0.14f}, // Heel strike (pierna extendida adelante, punta arriba)
            {0.12f,  0.30f, 0.24f,  0.04f}, // Loading response (absorción de impacto en rodilla)
            {0.30f,  0.00f, 0.08f, -0.04f}, // Mid-stance (vertical bajo la pelvis)
            {0.50f, -0.32f, 0.16f,  0.16f}, // Terminal stance (extensión atrás)
            {0.62f, -0.22f, 0.65f,  0.30f}, // Toe-off (impulso plantar del gemelo)
            {0.78f,  0.28f, 1.15f, -0.24f}, // Mid-swing (66 deg flexión de rodilla -> pie 14 cm sobre el suelo!)
            {0.92f,  0.46f, 0.22f, -0.16f}, // Terminal swing (extensión preparando apoyo de talón)
            {1.00f,  0.42f, 0.08f, -0.14f}  // Cierre cíclico
        };

        int idx = 0;
        for (int k = 0; k < 7; ++k) {
            if (u >= keys[k].u && u <= keys[k + 1].u) {
                idx = k;
                break;
            }
        }
        const VG_Real span = std::max(1e-5f, keys[idx + 1].u - keys[idx].u);
        const VG_Real t = std::clamp((u - keys[idx].u) / span, 0.0f, 1.0f);
        const VG_Real s = t * t * (3.0f - 2.0f * t);

        out_hip_flex = keys[idx].hip + (keys[idx + 1].hip - keys[idx].hip) * s;
        out_knee_bend = keys[idx].knee + (keys[idx + 1].knee - keys[idx].knee) * s;
        out_ankle_pitch = keys[idx].ankle + (keys[idx + 1].ankle - keys[idx].ankle) * s;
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

        // 3. Avanzar fase de marcha o respiración (cadencia humana realista ~0.95 ciclos/s a 1.25 m/s)
        const bool walking = (m_behavior == VG_RagdollBehavior::WalkCycle) && (m_balance_health > 0.35f);
        const VG_Real phase_rate = walking ? (4.8f * std::clamp(m_walk_speed_mps, 0.35f, 2.4f)) : 1.75f;
        m_gait_phase_rad += phase_rate * h_sec;
        if (m_gait_phase_rad > 62.831853f) m_gait_phase_rad -= 62.831853f;

        const VG_Real u_left = std::fmod(m_gait_phase_rad / 6.2831853f, 1.0f);
        const VG_Real u_right = std::fmod(u_left + 0.5f, 1.0f);
        VG_Real hip_l = 0.0f, knee_l = 0.0f, ankle_l = 0.0f;
        VG_Real hip_r = 0.0f, knee_r = 0.0f, ankle_r = 0.0f;
        if (walking) {
            evalHumanLegGait(u_left, hip_l, knee_l, ankle_l);
            evalHumanLegGait(u_right, hip_r, knee_r, ankle_r);
        }

        const VG_Real s_gait = std::sin(m_gait_phase_rad);
        const VG_Real c_gait = std::cos(m_gait_phase_rad);
        const VG_Real breath = std::sin(m_gait_phase_rad) * 0.030f;
        const bool bracing = (m_behavior == VG_RagdollBehavior::ImpactBrace) || (m_balance_health < 0.42f);

        // 4. Soporte vertical/horizontal realista transmitido por las piernas cuando hay apoyo en suelo
        VG_Vec3 support_xz(pelvis_pos.x, 0.0f, pelvis_pos.z);
        bool feet_near_ground = (rel_pelvis_y < m_target_pelvis_y_m + 0.35f);
        if (m_foot_l_bone >= 0 && m_foot_r_bone >= 0) {
            const VG_Index fl = binding.m_bone_to_rigid[static_cast<VG_Size>(m_foot_l_bone)];
            const VG_Index fr = binding.m_bone_to_rigid[static_cast<VG_Size>(m_foot_r_bone)];
            if (fl < bodies.size() && fr < bodies.size()) {
                const VG_Real min_foot_y = std::min(bodies.m_positions[fl].y, bodies.m_positions[fr].y);
                feet_near_ground = (min_foot_y <= floor_y + 0.30f);
                support_xz = 0.5f * (bodies.m_positions[fl] + bodies.m_positions[fr]);
            }
        }

        const VG_Vec3 fwd_dir(std::sin(m_facing_yaw_rad), 0.0f, std::cos(m_facing_yaw_rad));
        const VG_Vec3 right_dir(std::cos(m_facing_yaw_rad), 0.0f, -std::sin(m_facing_yaw_rad));

        if (!bracing && feet_near_ground && m_balance_health > 0.20f) {
            const VG_Real eff_str = m_motor_strength * m_balance_health;
            // Péndulo invertido real: más alto en mid-stance (u=0.25, 0.75) y más bajo en doble apoyo (u=0, 0.5)
            const VG_Real walk_bob = 0.015f - 0.024f * std::cos(2.0f * m_gait_phase_rad);
            const VG_Real bob = walking ? walk_bob : (0.006f * std::sin(m_gait_phase_rad));
            const VG_Real desired_y = floor_y + m_target_pelvis_y_m + bob;
            const VG_Real err_y = desired_y - pelvis_pos.y;
            const VG_Real vy = bodies.m_linear_velocities[pelvis_rb].y;

            const VG_Real ay_pelvis = std::clamp(9.81f * 2.2f + (195.0f * err_y - 25.0f * vy) * eff_str, -25.0f, 55.0f);
            bodies.m_linear_velocities[pelvis_rb].y += ay_pelvis * h_sec;

            if (walking) {
                const VG_Vec3 cur_v = bodies.m_linear_velocities[pelvis_rb];
                const VG_Real cur_fwd = glm::dot(cur_v, fwd_dir);
                const VG_Real cur_lat = glm::dot(cur_v, right_dir);
                const VG_Real target_fwd = m_walk_speed_mps * eff_str;
                // Suave transferencia lateral de peso hacia la pierna de apoyo
                const VG_Real target_lat = -0.07f * s_gait * eff_str;
                const VG_Vec3 acc_xz =
                    fwd_dir * std::clamp((target_fwd - cur_fwd) * 26.0f, -28.0f, 28.0f) +
                    right_dir * std::clamp((target_lat - cur_lat) * 14.0f, -16.0f, 16.0f);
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

        // 5. Calcular objetivos angulares por hueso y aplicar motores XPBD (sin retraso por arrastre de cadera!)
        const VG_Quat q_yaw = glm::angleAxis(m_facing_yaw_rad, VG_Vec3(0.0f, 1.0f, 0.0f));
        const VG_Vec3 ax_x(1.0f, 0.0f, 0.0f);
        const VG_Vec3 ax_y(0.0f, 1.0f, 0.0f);
        const VG_Vec3 ax_z(0.0f, 0.0f, 1.0f);

        // Oscilación natural de brazos (en contrafase exacta con las piernas!)
        const VG_Real arm_l_fwd = 0.04f - 0.36f * c_gait;
        const VG_Real arm_r_fwd = 0.04f + 0.36f * c_gait;

        const VG_Real strength_scale = std::max(0.05f, m_motor_strength * (bracing ? 0.75f : (0.25f + 0.75f * m_balance_health)));

        for (VG_Size i = 0; i < n; ++i) {
            const VG_Index rb = binding.m_bone_to_rigid[i];
            if (rb >= bodies.size() || bodies.m_inv_masses[rb] <= 0.0f) continue;

            VG_Quat q_anim(1.0f, 0.0f, 0.0f, 0.0f);
            VG_Real base_comp = 0.00045f; // Compliance XPBD del motor (menor = más firme y fiel a la marcha)

            switch (m_roles[i]) {
                case VG_BoneRole::Pelvis:
                    base_comp = bracing ? 0.0040f : 0.00018f;
                    if (walking) q_anim = glm::angleAxis(0.09f * c_gait, ax_y) * glm::angleAxis(0.03f * s_gait, ax_z);
                    break;
                case VG_BoneRole::Spine:
                    base_comp = bracing ? 0.0018f : 0.00022f;
                    if (bracing) q_anim = glm::angleAxis(0.32f, ax_x);
                    else if (walking) q_anim = glm::angleAxis(-0.06f * c_gait, ax_y) * glm::angleAxis(0.05f, ax_x);
                    break;
                case VG_BoneRole::Chest:
                    base_comp = bracing ? 0.0016f : 0.00020f;
                    if (bracing) q_anim = glm::angleAxis(0.36f, ax_x);
                    else if (walking) q_anim = glm::angleAxis(-0.11f * c_gait, ax_y) * glm::angleAxis(0.04f, ax_x);
                    else q_anim = glm::angleAxis(breath, ax_x);
                    break;
                case VG_BoneRole::Neck:
                case VG_BoneRole::Head:
                    base_comp = 0.00035f;
                    if (bracing) q_anim = glm::angleAxis(0.45f, ax_x);
                    else if (walking) q_anim = glm::angleAxis(0.03f * c_gait, ax_y);
                    else q_anim = glm::angleAxis(-breath * 0.5f, ax_x);
                    break;
                case VG_BoneRole::UpperArmL:
                    base_comp = 0.00055f;
                    if (bracing) q_anim = glm::angleAxis(-1.05f, ax_x) * glm::angleAxis(0.35f, ax_z);
                    else if (walking) q_anim = glm::angleAxis(-arm_l_fwd, ax_x) * glm::angleAxis(0.06f, ax_z);
                    else q_anim = glm::angleAxis(0.04f, ax_z);
                    break;
                case VG_BoneRole::UpperArmR:
                    base_comp = 0.00055f;
                    if (bracing) q_anim = glm::angleAxis(-1.05f, ax_x) * glm::angleAxis(-0.35f, ax_z);
                    else if (walking) q_anim = glm::angleAxis(-arm_r_fwd, ax_x) * glm::angleAxis(-0.06f, ax_z);
                    else q_anim = glm::angleAxis(-0.04f, ax_z);
                    break;
                case VG_BoneRole::ForearmL:
                    base_comp = 0.00060f;
                    if (bracing) q_anim = glm::angleAxis(-1.65f, ax_x) * glm::angleAxis(0.35f, ax_z);
                    else if (walking) {
                        const VG_Real elbow_flex = 0.24f + 0.36f * std::max(0.0f, arm_l_fwd / 0.40f);
                        q_anim = glm::angleAxis(-(arm_l_fwd + elbow_flex), ax_x) * glm::angleAxis(0.06f, ax_z);
                    } else q_anim = glm::angleAxis(-0.16f, ax_x);
                    break;
                case VG_BoneRole::ForearmR:
                    base_comp = 0.00060f;
                    if (bracing) q_anim = glm::angleAxis(-1.65f, ax_x) * glm::angleAxis(-0.35f, ax_z);
                    else if (walking) {
                        const VG_Real elbow_flex = 0.24f + 0.36f * std::max(0.0f, arm_r_fwd / 0.40f);
                        q_anim = glm::angleAxis(-(arm_r_fwd + elbow_flex), ax_x) * glm::angleAxis(-0.06f, ax_z);
                    } else q_anim = glm::angleAxis(-0.16f, ax_x);
                    break;
                case VG_BoneRole::ThighL:
                    base_comp = bracing ? 0.0025f : 0.00018f;
                    if (bracing) q_anim = glm::angleAxis(-0.55f, ax_x);
                    else if (walking) q_anim = glm::angleAxis(-hip_l, ax_x);
                    break;
                case VG_BoneRole::ThighR:
                    base_comp = bracing ? 0.0025f : 0.00018f;
                    if (bracing) q_anim = glm::angleAxis(-0.55f, ax_x);
                    else if (walking) q_anim = glm::angleAxis(-hip_r, ax_x);
                    break;
                case VG_BoneRole::ShinL:
                    base_comp = bracing ? 0.0025f : 0.00022f;
                    if (bracing) q_anim = glm::angleAxis(0.85f, ax_x);
                    else if (walking) q_anim = glm::angleAxis(-hip_l + knee_l, ax_x);
                    break;
                case VG_BoneRole::ShinR:
                    base_comp = bracing ? 0.0025f : 0.00022f;
                    if (bracing) q_anim = glm::angleAxis(0.85f, ax_x);
                    else if (walking) q_anim = glm::angleAxis(-hip_r + knee_r, ax_x);
                    break;
                case VG_BoneRole::FootL:
                    base_comp = bracing ? 0.0035f : 0.00050f;
                    if (walking) q_anim = glm::angleAxis(ankle_l, ax_x);
                    break;
                case VG_BoneRole::FootR:
                    base_comp = bracing ? 0.0035f : 0.00050f;
                    if (walking) q_anim = glm::angleAxis(ankle_r, ax_x);
                    break;
                default:
                    base_comp = 0.0012f;
                    break;
            }

            m_target_orientations[i] = glm::normalize(q_yaw * q_anim * m_rest_orientations[i]);
            m_target_compliances[i] = base_comp / strength_scale;

            // Acompañar la velocidad lineal de las extremidades oscilantes con la velocidad base de la pelvis
            // para que la cadera no las arrastre hacia atrás durante el avance.
            if (walking && !bracing && (m_roles[i] == VG_BoneRole::ThighL || m_roles[i] == VG_BoneRole::ThighR ||
                                        m_roles[i] == VG_BoneRole::UpperArmL || m_roles[i] == VG_BoneRole::UpperArmR)) {
                const VG_Real v_pelvis_fwd = glm::dot(bodies.m_linear_velocities[pelvis_rb], fwd_dir);
                const VG_Real v_bone_fwd = glm::dot(bodies.m_linear_velocities[rb], fwd_dir);
                const VG_Real dv = std::clamp((v_pelvis_fwd - v_bone_fwd) * 8.0f, -12.0f, 12.0f);
                bodies.m_linear_velocities[rb].x += fwd_dir.x * dv * h_sec;
                bodies.m_linear_velocities[rb].z += fwd_dir.z * dv * h_sec;
            }
        }

        // 6. Sincronizar tono muscular suave (asistivo y visual, sin bloquear los motores XPBD de la marcha)
        if (!biomech.m_muscles.empty()) {
            if (bracing) {
                biomech.setMuscleActivationByKeyword("abdominals", 0.65f);
                biomech.setMuscleActivationByKeyword("erector", 0.65f);
                biomech.setMuscleActivationByKeyword("biceps", 0.75f);
                biomech.setMuscleActivationByKeyword("deltoid", 0.60f);
            } else if (walking) {
                biomech.relaxAllMuscles();
                const VG_Real l_swing = std::clamp(knee_l / 1.15f, 0.0f, 1.0f);
                const VG_Real r_swing = std::clamp(knee_r / 1.15f, 0.0f, 1.0f);
                const VG_Real l_push  = std::clamp(ankle_l / 0.30f, 0.0f, 1.0f);
                const VG_Real r_push  = std::clamp(ankle_r / 0.30f, 0.0f, 1.0f);
                for (VG_MuscleFiberConstraint& m : biomech.m_muscles) {
                    if (detail::containsIgnoreCase(m.m_name, "hamstring_l")) m.m_current_tension = 0.15f + 0.85f * l_swing;
                    else if (detail::containsIgnoreCase(m.m_name, "hamstring_r")) m.m_current_tension = 0.15f + 0.85f * r_swing;
                    else if (detail::containsIgnoreCase(m.m_name, "quadriceps_l")) m.m_current_tension = 0.20f + 0.75f * (1.0f - l_swing);
                    else if (detail::containsIgnoreCase(m.m_name, "quadriceps_r")) m.m_current_tension = 0.20f + 0.75f * (1.0f - r_swing);
                    else if (detail::containsIgnoreCase(m.m_name, "gastrocnemius_l")) m.m_current_tension = 0.15f + 0.85f * l_push;
                    else if (detail::containsIgnoreCase(m.m_name, "gastrocnemius_r")) m.m_current_tension = 0.15f + 0.85f * r_push;
                    else if (detail::containsIgnoreCase(m.m_name, "abdominals") || detail::containsIgnoreCase(m.m_name, "erector")) m.m_current_tension = 0.35f;
                }
            } else {
                biomech.relaxAllMuscles();
                biomech.setMuscleActivationByKeyword("abdominals", 0.12f * m_balance_health);
                biomech.setMuscleActivationByKeyword("erector", 0.12f * m_balance_health);
            }
        }
    }

    // Motor angular XPBD por hueso (llamar dentro del callback de vg_stepRigidBodiesWithConstraints).
    // Cero asignaciones dinámicas; incondicionalmente estable y físicamente cedente ante impactos.
    void solvePoseMotorsXPBD(
        VG_RigidBodySystem& bodies,
        const VG_BiomechRigBinding& binding,
        VG_Real h_sec
    ) const {
        if (!m_active || !binding.m_active || m_behavior == VG_RagdollBehavior::Passive || m_motor_strength <= 0.001f) {
            return;
        }
        const VG_Size n = std::min(binding.m_bone_to_rigid.size(), m_target_orientations.size());
        const VG_Real inv_h2 = 1.0f / std::max(h_sec * h_sec, 1e-10f);

        for (VG_Size i = 0; i < n; ++i) {
            const VG_Index rb = binding.m_bone_to_rigid[i];
            if (rb >= bodies.size() || bodies.m_inv_masses[rb] <= 0.0f || bodies.m_is_sleeping[rb] != 0) {
                continue;
            }
            const VG_Quat q = bodies.m_orientations[rb];
            VG_Quat q_err = m_target_orientations[i] * glm::conjugate(q);
            if (q_err.w < 0.0f) q_err = -q_err;
            const VG_Vec3 err_vec = 2.0f * VG_Vec3(q_err.x, q_err.y, q_err.z);
            const VG_Real theta = glm::length(err_vec);
            if (theta < 1e-5f) continue;

            const VG_Vec3 axis_w = err_vec / theta;
            const VG_Vec3 axis_loc = glm::conjugate(q) * axis_w;
            const VG_Vec3 inv_I = bodies.m_inv_inertias[rb];
            const VG_Real w_rot = glm::dot(axis_loc, inv_I * axis_loc);
            const VG_Real alpha_tilde = m_target_compliances[i] * inv_h2;
            const VG_Real denom = w_rot + alpha_tilde;
            if (denom <= 1e-9f) continue;

            const VG_Real lambda = theta / denom;
            VG_Vec3 dtheta = q * (inv_I * (axis_loc * lambda));
            const VG_Real dt_len = glm::length(dtheta);
            if (dt_len > 0.16f) {
                dtheta *= (0.16f / dt_len);
            }
            const VG_Quat dq(0.0f, dtheta.x, dtheta.y, dtheta.z);
            bodies.m_orientations[rb] = glm::normalize(q + 0.5f * (dq * q));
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
