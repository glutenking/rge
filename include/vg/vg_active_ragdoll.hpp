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

// Modificadores de postura y composición por capas para derivar nuevos movimientos (sigilo, trote, guardia, saludo, sentarse, tumbarse, saltar...)
struct VG_RagdollPoseModifiers {
    VG_Real m_crouch_m = 0.0f;            // [0..0.55 m] descenso de pelvis + flexión rodilla/cadera
    VG_Real m_pelvis_y_offset_m = 0.0f;   // [-0.85..0.35 m] desplazamiento extra de altura (sentarse/tumbarse)
    VG_Real m_stride_scale = 1.0f;        // [0.3..1.6] escala de amplitud de zancada
    VG_Real m_cadence_scale = 1.0f;       // [0.4..1.8] escala de cadencia del ciclo
    VG_Real m_torso_pitch_rad = 0.0f;     // [-1.6..1.5 rad] inclinación adelante/atrás del tronco (tumbarse)
    VG_Real m_torso_roll_rad = 0.0f;      // [-0.8..0.8 rad] inclinación lateral del tronco
    VG_Real m_head_yaw_rad = 0.0f;        // [-0.9..0.9 rad] giro de cabeza
    VG_Real m_arm_l_pitch_rad = 0.0f;     // [-2.9..1.4 rad] ángulo hombro izq (- = adelante/arriba)
    VG_Real m_arm_r_pitch_rad = 0.0f;     // [-2.9..1.4 rad] ángulo hombro der
    VG_Real m_arm_l_spread_rad = 0.0f;    // [-0.5..1.5 rad] apertura lateral brazo izq
    VG_Real m_arm_r_spread_rad = 0.0f;    // [-0.5..1.5 rad] apertura lateral brazo der
    VG_Real m_elbow_l_flex_rad = 0.0f;    // [0..2.2 rad] flexión codo izq
    VG_Real m_elbow_r_flex_rad = 0.0f;    // [0..2.2 rad] flexión codo der
    VG_Real m_hip_l_flex_rad = 0.0f;      // [-1.0..1.9 rad] flexión cadera izq (+ = pierna adelante)
    VG_Real m_hip_r_flex_rad = 0.0f;      // [-1.0..1.9 rad] flexión cadera der
    VG_Real m_knee_l_flex_rad = 0.0f;     // [0..2.1 rad] flexión rodilla izq
    VG_Real m_knee_r_flex_rad = 0.0f;     // [0..2.1 rad] flexión rodilla der
    VG_Real m_wave_amp_rad = 0.0f;        // [0..0.9 rad] oscilación rítmica de antebrazo/mano derecha (Saludar)
    VG_Real m_upper_body_override = 0.0f; // [0..1] 0=brazos siguen marcha, 1=pose superior personalizada
};

// Procedural arm-reach / object-holding overlay state (zero heap allocations).
struct VG_ArmReachState {
    bool m_active = false;
    VG_Vec3 m_world_target{0.0f};
    VG_Real m_weight = 0.0f;
    VG_Real m_blend_in_speed = 8.0f;
    VG_Real m_blend_out_speed = 6.0f;
    VG_Real m_hand_separation_m = 0.24f;
    VG_Real m_elbow_flex_min_rad = 0.22f;
    VG_Real m_elbow_flex_max_rad = 1.20f;
};

// Directional hit-reaction state (zero heap allocations).
struct VG_HitReactionState {
    VG_Vec3 m_local_dir{0.0f, 0.0f, 1.0f}; // Unit push direction in character local frame (+Z front, -Z back, +-X side)
    VG_Real m_intensity = 0.0f;            // [0..1], decays exponentially in step()
    VG_Real m_decay_rate = 2.6f;
    VG_Real m_shock_threshold_mps = 1.4f;
    VG_Vec3 m_prev_chest_vel{0.0f};
    bool m_prev_vel_valid = false;
};

// Procedural reach-for-ground reflex state while falling (zero heap allocations).
struct VG_FallReachState {
    bool m_active = false;
    VG_Real m_weight = 0.0f;               // [0..1], fast blend-in (10.0), smooth blend-out (5.0)
    VG_Vec3 m_ground_target_l{0.0f};
    VG_Vec3 m_ground_target_r{0.0f};
};

// Controlador biomecánico Active Ragdoll estilo Euphoria / RAGE (puro C++20 + GLM).
// Cero asignaciones dinámicas dentro de step() y solvePoseMotorsXPBD().
class VG_ActiveRagdollController {
public:
    bool m_active = false;
    VG_RagdollBehavior m_behavior = VG_RagdollBehavior::StandBalance;
    VG_Real m_motor_strength = 1.0f;       // Escala global de fuerza muscular/PD [0..2]
    VG_Real m_walk_speed_mps = 1.25f;      // Velocidad objetivo de marcha (m/s)
    VG_Real m_facing_yaw_rad = 0.0f;       // Dirección deseada de orientación en el plano XZ (+Z = 0 rad)
    VG_Real m_current_yaw_rad = 0.0f;      // Orientación suavizada actual para evitar torsión violenta al girar
    VG_Real m_gait_phase_rad = 0.0f;       // Fase actual del ciclo de marcha / respiración
    VG_Real m_balance_health = 1.0f;       // [0..1] integridad del equilibrio (cae ante impactos fuertes)
    bool m_auto_recover = true;            // Recuperación gradual del equilibrio
    bool m_was_motor_active = false;       // Detecta transición a Passive / fuerza 0 para relajar músculos
    bool m_arms_are_tpose = false;         // Detectado en init() para rigs T-pose (ej. humanoid_rig.glb)
    VG_Real m_tpose_drop_sign_l = 1.0f;    // Signo de rotación Z para bajar el brazo izquierdo desde T-pose
    VG_Real m_tpose_drop_sign_r = -1.0f;   // Signo de rotación Z para bajar el brazo derecho desde T-pose
    VG_Real m_downed_timer_sec = 0.0f;     // Tiempo quieto en el suelo para iniciar recuperación

    VG_Real m_target_pelvis_y_m = 0.96f;   // Altura RELATIVA de la pelvis sobre la planta de los pies
    VG_SignedIndex m_pelvis_bone = -1;
    VG_SignedIndex m_chest_bone = -1;
    VG_SignedIndex m_head_bone = -1;
    VG_SignedIndex m_foot_l_bone = -1;
    VG_SignedIndex m_foot_r_bone = -1;
    VG_SignedIndex m_upper_arm_l_bone = -1;
    VG_SignedIndex m_upper_arm_r_bone = -1;
    VG_SignedIndex m_forearm_l_bone = -1;
    VG_SignedIndex m_forearm_r_bone = -1;
    VG_SignedIndex m_hand_l_bone = -1;
    VG_SignedIndex m_hand_r_bone = -1;
    bool m_foot_l_planted = false;
    bool m_foot_r_planted = false;
    VG_Vec3 m_foot_l_anchor{0.0f};
    VG_Vec3 m_foot_r_anchor{0.0f};
    VG_RagdollPoseModifiers m_pose_mods;
    VG_ArmReachState m_arm_reach;
    VG_HitReactionState m_hit_reaction;
    VG_FallReachState m_fall_reach;

    std::vector<VG_BoneRole> m_roles;
    std::vector<VG_Quat> m_rest_orientations;
    std::vector<VG_Quat> m_target_orientations; // Pre-alocado: objetivos XPBD por hueso
    std::vector<VG_Real> m_target_compliances;  // < 0 indica saltar motor (ej. huesos Other o caído)

    void notifyImpact(const VG_Vec3& world_impulse_dir, VG_Real strength_01) noexcept {
        if (!std::isfinite(world_impulse_dir.x) || !std::isfinite(world_impulse_dir.y) ||
            !std::isfinite(world_impulse_dir.z) || !std::isfinite(strength_01)) {
            return;
        }
        const VG_Real safe_str = std::clamp(strength_01, 0.0f, 1.0f);
        if (safe_str <= 1e-5f) {
            return;
        }
        const VG_Real dir_len = glm::length(world_impulse_dir);
        if (!std::isfinite(dir_len) || dir_len <= 1e-5f) {
            return;
        }
        const VG_Quat q_yaw_inv = glm::conjugate(glm::angleAxis(m_current_yaw_rad, VG_Vec3(0.0f, 1.0f, 0.0f)));
        const VG_Vec3 local_n = detail::safeNormalizeVec(q_yaw_inv * (world_impulse_dir / dir_len), VG_Vec3(0.0f, 0.0f, 1.0f));
        if (safe_str >= m_hit_reaction.m_intensity * 0.5f) {
            const VG_Real prev_w = m_hit_reaction.m_intensity * 0.35f;
            const VG_Vec3 blended = m_hit_reaction.m_local_dir * prev_w + local_n * safe_str;
            m_hit_reaction.m_local_dir = detail::safeNormalizeVec(blended, local_n);
        }
        m_hit_reaction.m_intensity = std::clamp(std::max(m_hit_reaction.m_intensity, safe_str), 0.0f, 1.0f);
    }

    void setReachTarget(const VG_Vec3& world_pos, VG_Real hand_sep_m = 0.24f) noexcept {
        if (!std::isfinite(world_pos.x) || !std::isfinite(world_pos.y) || !std::isfinite(world_pos.z)) {
            return;
        }
        const VG_Real safe_sep = std::isfinite(hand_sep_m) ? hand_sep_m : 0.24f;
        m_arm_reach.m_world_target = world_pos;
        m_arm_reach.m_hand_separation_m = std::clamp(safe_sep, 0.12f, 0.55f);
        m_arm_reach.m_active = true;
    }

    void clearReachTarget() noexcept {
        m_arm_reach.m_active = false;
    }

    void clear() {
        m_active = false;
        m_roles.clear();
        m_rest_orientations.clear();
        m_target_orientations.clear();
        m_target_compliances.clear();
        m_pelvis_bone = m_chest_bone = m_head_bone = m_foot_l_bone = m_foot_r_bone = -1;
        m_upper_arm_l_bone = m_upper_arm_r_bone = m_forearm_l_bone = m_forearm_r_bone = m_hand_l_bone = m_hand_r_bone = -1;
        m_foot_l_planted = false;
        m_foot_r_planted = false;
        m_foot_l_anchor = VG_Vec3(0.0f);
        m_foot_r_anchor = VG_Vec3(0.0f);
        m_pose_mods = VG_RagdollPoseModifiers{};
        m_arm_reach = VG_ArmReachState{};
        m_hit_reaction = VG_HitReactionState{};
        m_fall_reach = VG_FallReachState{};
        m_balance_health = 1.0f;
        m_gait_phase_rad = 0.0f;
        m_current_yaw_rad = m_facing_yaw_rad;
        m_was_motor_active = false;
        m_arms_are_tpose = false;
        m_tpose_drop_sign_l = 1.0f;
        m_tpose_drop_sign_r = -1.0f;
        m_downed_timer_sec = 0.0f;
    }

    static bool isLeftBoneName(const std::string& name) {
        return vg_normalizeBoneName(name).m_side == VG_BoneSide::Left;
    }

    static bool isRightBoneName(const std::string& name) {
        return vg_normalizeBoneName(name).m_side == VG_BoneSide::Right;
    }

    bool init(const VG_RigidBodySystem& bodies, const VG_BiomechRigBinding& binding) {
        clear();
        if (!binding.m_active || binding.m_bone_to_rigid.empty()) return false;

        const VG_Size n = binding.m_bone_to_rigid.size();
        m_roles.assign(n, VG_BoneRole::Other);
        m_rest_orientations.assign(n, VG_Quat(1.0f, 0.0f, 0.0f, 0.0f));
        m_target_orientations.assign(n, VG_Quat(1.0f, 0.0f, 0.0f, 0.0f));
        m_target_compliances.assign(n, -1.0f);

        VG_Real min_bottom_y = 1e30f;
        VG_Real pelvis_world_y = 0.0f;
        VG_Size tpose_arm_votes = 0;
        VG_SignedIndex fallback_root_bone = -1;
        VG_SignedIndex fallback_spine_bone = -1;

        for (VG_Size i = 0; i < n; ++i) {
            const VG_Index rb = binding.m_bone_to_rigid[i];
            if (rb < bodies.size()) {
                m_rest_orientations[i] = bodies.m_orientations[rb];
                const glm::mat3 rot = glm::mat3_cast(bodies.m_orientations[rb]);
                const VG_Vec3 he = bodies.m_half_extents[rb];
                const VG_Real whe_y =
                    std::abs(rot[0].y) * he.x +
                    std::abs(rot[1].y) * he.y +
                    std::abs(rot[2].y) * he.z;
                min_bottom_y = std::min(min_bottom_y, bodies.m_positions[rb].y - whe_y);
            }

            const std::string_view bname = (i < binding.m_bone_names.size())
                ? std::string_view(binding.m_bone_names[i]) : std::string_view{};
            const VG_BoneRole role = vg_classifyBoneName(bname);
            m_roles[i] = role;

            if (fallback_root_bone < 0 && vg_normalizeBoneName(bname).m_base_name == "root") {
                fallback_root_bone = static_cast<VG_SignedIndex>(i);
            }

            switch (role) {
                case VG_BoneRole::Pelvis:
                    m_pelvis_bone = static_cast<VG_SignedIndex>(i);
                    if (rb < bodies.size()) pelvis_world_y = bodies.m_positions[rb].y;
                    break;
                case VG_BoneRole::Spine:
                    if (fallback_spine_bone < 0) fallback_spine_bone = static_cast<VG_SignedIndex>(i);
                    break;
                case VG_BoneRole::Chest:
                    m_chest_bone = static_cast<VG_SignedIndex>(i);
                    break;
                case VG_BoneRole::Head:
                    m_head_bone = static_cast<VG_SignedIndex>(i);
                    break;
                case VG_BoneRole::UpperArmL:
                case VG_BoneRole::UpperArmR:
                    if (role == VG_BoneRole::UpperArmL && m_upper_arm_l_bone < 0) {
                        m_upper_arm_l_bone = static_cast<VG_SignedIndex>(i);
                    } else if (role == VG_BoneRole::UpperArmR && m_upper_arm_r_bone < 0) {
                        m_upper_arm_r_bone = static_cast<VG_SignedIndex>(i);
                    }
                    if (rb < bodies.size()) {
                        const VG_Vec3 arm_dir = bodies.m_orientations[rb] * VG_Vec3(0.0f, 1.0f, 0.0f);
                        if (std::abs(arm_dir.y) < 0.5f) {
                            ++tpose_arm_votes;
                            if (std::abs(arm_dir.x) > 0.3f) {
                                if (role == VG_BoneRole::UpperArmL) {
                                    m_tpose_drop_sign_l = (arm_dir.x < 0.0f) ? 1.0f : -1.0f;
                                } else {
                                    m_tpose_drop_sign_r = (arm_dir.x < 0.0f) ? 1.0f : -1.0f;
                                }
                            }
                        }
                    }
                    break;
                case VG_BoneRole::ForearmL:
                    if (m_forearm_l_bone < 0) m_forearm_l_bone = static_cast<VG_SignedIndex>(i);
                    break;
                case VG_BoneRole::ForearmR:
                    if (m_forearm_r_bone < 0) m_forearm_r_bone = static_cast<VG_SignedIndex>(i);
                    break;
                case VG_BoneRole::HandL:
                    if (m_hand_l_bone < 0) m_hand_l_bone = static_cast<VG_SignedIndex>(i);
                    break;
                case VG_BoneRole::HandR:
                    if (m_hand_r_bone < 0) m_hand_r_bone = static_cast<VG_SignedIndex>(i);
                    break;
                case VG_BoneRole::FootL:
                    m_foot_l_bone = static_cast<VG_SignedIndex>(i);
                    break;
                case VG_BoneRole::FootR:
                    m_foot_r_bone = static_cast<VG_SignedIndex>(i);
                    break;
                default:
                    break;
            }
        }

        // Fallback for rigs without explicit Pelvis/Hips (e.g. root-only or Rigify DEF-spine root)
        if (m_pelvis_bone < 0) {
            const VG_SignedIndex fb = (fallback_spine_bone >= 0) ? fallback_spine_bone : fallback_root_bone;
            if (fb >= 0 && static_cast<VG_Size>(fb) < n) {
                m_pelvis_bone = fb;
                m_roles[static_cast<VG_Size>(fb)] = VG_BoneRole::Pelvis;
                const VG_Index rb = binding.m_bone_to_rigid[static_cast<VG_Size>(fb)];
                if (rb < bodies.size()) pelvis_world_y = bodies.m_positions[rb].y;
            }
        }

        // Inicializar objetivos en la pose de reposo real (no en identidad)
        m_target_orientations = m_rest_orientations;
        m_arms_are_tpose = (tpose_arm_votes > 0);
        m_current_yaw_rad = m_facing_yaw_rad;

        // Altura de la pelvis RELATIVA a la parte inferior más baja del cuerpo (evita levitación con spawn offset o plataformas BVH)
        if (m_pelvis_bone >= 0 && min_bottom_y < 1e20f) {
            m_target_pelvis_y_m = std::clamp(pelvis_world_y - min_bottom_y, 0.35f, 2.2f);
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
        if (!std::isfinite(u_in)) {
            out_hip_flex = out_knee_bend = out_ankle_pitch = 0.0f;
            return;
        }
        VG_Real u = std::fmod(u_in, 1.0f);
        if (u < 0.0f) u += 1.0f;

        struct GaitKey { VG_Real u, hip, knee, ankle; };
        constexpr GaitKey keys[8] = {
            {0.00f,  0.42f, 0.08f, -0.14f}, // Heel strike (pierna extendida adelante, punta arriba)
            {0.12f,  0.30f, 0.24f,  0.04f}, // Loading response (absorción de impacto en rodilla)
            {0.30f,  0.00f, 0.08f, -0.04f}, // Mid-stance (vertical bajo la pelvis)
            {0.50f, -0.32f, 0.16f,  0.16f}, // Terminal stance (extensión atrás)
            {0.62f, -0.22f, 0.65f,  0.30f}, // Toe-off (impulso plantar del gemelo)
            {0.78f,  0.28f, 1.15f, -0.24f}, // Mid-swing (66 deg flexión de rodilla -> pie 14+ cm sobre el suelo)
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
        VG_Real h_sec,
        const VG_Vec3& gravity = VG_Vec3(0.0f, -9.81f, 0.0f)
    ) {
        if (!m_active || !binding.m_active) {
            return;
        }
        const bool motor_on = (m_behavior != VG_RagdollBehavior::Passive) && (m_motor_strength > 0.001f);
        if (!motor_on) {
            m_foot_l_planted = false;
            m_foot_r_planted = false;
            m_hit_reaction.m_prev_vel_valid = false;
            if (m_was_motor_active) {
                biomech.relaxAllMuscles();
                m_was_motor_active = false;
            }
            return;
        }
        m_was_motor_active = true;

        const VG_Size n = std::min({
            binding.m_bone_to_rigid.size(),
            m_roles.size(),
            m_rest_orientations.size(),
            m_target_orientations.size(),
            m_target_compliances.size()
        });
        if (n == 0 || m_pelvis_bone < 0 || static_cast<VG_Size>(m_pelvis_bone) >= n) return;

        const VG_Index pelvis_rb = binding.m_bone_to_rigid[static_cast<VG_Size>(m_pelvis_bone)];
        if (pelvis_rb >= bodies.size()) return;

        const VG_Real safe_h = std::max(h_sec, 1e-5f);
        const VG_Real g_mag = std::isfinite(gravity.y) ? std::max(0.0f, -gravity.y) : 9.81f;

        // Despertar los huesos del personaje cuando el controlador activo está en marcha
        for (VG_Size i = 0; i < n; ++i) {
            const VG_Index rb = binding.m_bone_to_rigid[i];
            if (rb < bodies.size() && bodies.m_inv_masses[rb] > 0.0f) {
                bodies.wakeBody(rb);
            }
        }

        // 1. Medir altura y normal real del suelo bajo la pelvis (suelo plano o nivel BVH con pendientes)
        VG_Real floor_y = ground_y_m;
        VG_Vec3 floor_normal(0.0f, 1.0f, 0.0f);
        const VG_Vec3 pelvis_pos = bodies.m_positions[pelvis_rb];
        if (static_bvh != nullptr && !static_bvh->empty()) {
            VG_RaycastHit hit{};
            if (static_bvh->raycast(pelvis_pos + VG_Vec3(0.0f, 0.25f, 0.0f), VG_Vec3(0.0f, -1.0f, 0.0f), 3.0f, hit)) {
                if (hit.m_point.y >= floor_y) {
                    floor_y = hit.m_point.y;
                    if (hit.m_normal.y > 0.35f) {
                        floor_normal = hit.m_normal;
                    }
                }
            }
        }

        // Suavizar giro yaw hacia m_facing_yaw_rad (evita retorcer rodillas en giros bruscos 0 -> 180 deg)
        const VG_Real yaw_err = std::remainder(m_facing_yaw_rad - m_current_yaw_rad, 6.28318530718f);
        const VG_Real max_yaw_step = 3.2f * safe_h;
        m_current_yaw_rad += std::clamp(yaw_err, -max_yaw_step, max_yaw_step);

        const VG_Vec3 fwd_dir(std::sin(m_current_yaw_rad), 0.0f, std::cos(m_current_yaw_rad));
        const VG_Vec3 right_dir(std::cos(m_current_yaw_rad), 0.0f, -std::sin(m_current_yaw_rad));
        VG_Vec3 fwd_slope = fwd_dir - glm::dot(fwd_dir, floor_normal) * floor_normal;
        fwd_slope = detail::safeNormalizeVec(fwd_slope, fwd_dir);
        const VG_Real uphill_grade = std::max(0.0f, fwd_slope.y);

        // 2. Evaluar verticalidad del tronco y salud del equilibrio (estilo Euphoria)
        const VG_Vec3 pelvis_up = bodies.m_orientations[pelvis_rb] * VG_Vec3(0.0f, 1.0f, 0.0f);
        const VG_Vec3 pelvis_vel = bodies.m_linear_velocities[pelvis_rb];
        VG_Real chest_up_y = pelvis_up.y;
        VG_Vec3 chest_pos = pelvis_pos + VG_Vec3(0.0f, 0.35f, 0.0f);
        VG_Vec3 chest_vel = pelvis_vel;
        VG_Vec3 chest_vel_xz(0.0f);
        if (m_chest_bone >= 0 && static_cast<VG_Size>(m_chest_bone) < n) {
            const VG_Index chest_rb = binding.m_bone_to_rigid[static_cast<VG_Size>(m_chest_bone)];
            if (chest_rb < bodies.size()) {
                chest_up_y = (bodies.m_orientations[chest_rb] * VG_Vec3(0.0f, 1.0f, 0.0f)).y;
                chest_pos = bodies.m_positions[chest_rb];
                chest_vel = bodies.m_linear_velocities[chest_rb];
                chest_vel_xz = VG_Vec3(chest_vel.x, 0.0f, chest_vel.z);
            }
        }
        // Automatic impact detection from sudden chest/pelvis velocity delta (zero allocations)
        if (m_hit_reaction.m_prev_vel_valid) {
            const VG_Vec3 dv = chest_vel - m_hit_reaction.m_prev_chest_vel - gravity * safe_h;
            const VG_Real dv_len = glm::length(dv);
            if (std::isfinite(dv_len) && dv_len > m_hit_reaction.m_shock_threshold_mps &&
                glm::dot(dv, chest_vel) > 0.0f) {
                const VG_Real auto_str = std::clamp(
                    (dv_len - m_hit_reaction.m_shock_threshold_mps) / 4.0f, 0.15f, 1.0f
                );
                notifyImpact(dv, auto_str);
            }
        }
        m_hit_reaction.m_prev_chest_vel = chest_vel;
        m_hit_reaction.m_prev_vel_valid = true;
        m_hit_reaction.m_intensity *= std::exp(-m_hit_reaction.m_decay_rate * safe_h);
        if (!std::isfinite(m_hit_reaction.m_intensity) || m_hit_reaction.m_intensity < 1e-4f) {
            m_hit_reaction.m_intensity = 0.0f;
        }

        const VG_Real upright = std::clamp(0.5f * (pelvis_up.y + chest_up_y), -1.0f, 1.0f);
        const VG_Real rel_pelvis_y = pelvis_pos.y - floor_y;
        const VG_Real pelvis_spd = glm::length(pelvis_vel);

        const bool want_walk = (m_behavior == VG_RagdollBehavior::WalkCycle) && (std::abs(m_walk_speed_mps) >= 0.05f);
        const VG_Real intended_speed = want_walk ? std::clamp(m_walk_speed_mps, -2.4f, 2.4f) : 0.0f;
        const VG_Vec3 excess_vel_xz = chest_vel_xz - fwd_dir * (intended_speed * m_balance_health);
        const VG_Real shock_speed = glm::length(excess_vel_xz);

        if (m_behavior == VG_RagdollBehavior::ImpactBrace) {
            m_balance_health = std::max(0.0f, m_balance_health - 2.5f * safe_h);
            m_downed_timer_sec = 0.0f;
        } else {
            if (shock_speed > 3.2f) {
                m_balance_health = std::max(0.10f, m_balance_health - 1.8f * safe_h);
                m_downed_timer_sec = 0.0f;
            } else if (upright < 0.58f || rel_pelvis_y < m_target_pelvis_y_m * 0.52f) {
                if (m_auto_recover && m_balance_health < 0.42f && pelvis_spd < 0.35f) {
                    m_downed_timer_sec += safe_h;
                    if (m_downed_timer_sec > 1.0f) {
                        m_balance_health = std::min(1.0f, m_balance_health + 0.80f * safe_h);
                    }
                } else {
                    m_balance_health = std::max(0.0f, m_balance_health - 2.2f * safe_h);
                    m_downed_timer_sec = 0.0f;
                }
            } else if (m_auto_recover && upright > 0.70f) {
                m_balance_health = std::min(1.0f, m_balance_health + 0.65f * safe_h);
                m_downed_timer_sec = 0.0f;
            }
        }

        // 3. Avanzar fase de marcha o respiración (cadencia sincronizada con la longitud real de zancada ~1.14 m)
        const bool walking = want_walk && (m_balance_health > 0.35f);
        const VG_Real walk_sign = (intended_speed < 0.0f) ? -1.0f : 1.0f;
        const VG_Real walk_mag = std::abs(intended_speed);
        const VG_Real mod_cadence = std::clamp(m_pose_mods.m_cadence_scale, 0.4f, 1.8f);
        const VG_Real mod_stride = std::clamp(m_pose_mods.m_stride_scale, 0.3f, 1.6f);
        const VG_Real mod_crouch = std::clamp(m_pose_mods.m_crouch_m, 0.0f, 0.55f);
        const VG_Real mod_pelvis_y_off = std::clamp(m_pose_mods.m_pelvis_y_offset_m, -0.85f, 0.35f);
        const VG_Real phase_rate = walking ? (4.95f * std::max(0.35f, walk_mag) * mod_cadence * walk_sign)
            : ((m_pose_mods.m_wave_amp_rad > 0.01f) ? 6.5f : 1.75f);
        m_gait_phase_rad += phase_rate * safe_h;
        if (m_gait_phase_rad > 62.831853f) m_gait_phase_rad -= 62.831853f;
        if (m_gait_phase_rad < -62.831853f) m_gait_phase_rad += 62.831853f;

        VG_Real u_left = std::fmod(m_gait_phase_rad / 6.2831853f, 1.0f);
        if (u_left < 0.0f) u_left += 1.0f;
        const VG_Real u_right = std::fmod(u_left + 0.5f, 1.0f);
        VG_Real hip_l = 0.0f, knee_l = 0.0f, ankle_l = 0.0f;
        VG_Real hip_r = 0.0f, knee_r = 0.0f, ankle_r = 0.0f;
        if (walking) {
            evalHumanLegGait(u_left, hip_l, knee_l, ankle_l);
            evalHumanLegGait(u_right, hip_r, knee_r, ankle_r);
            const VG_Real stride_scale = std::clamp((walk_mag / 1.25f) * mod_stride, 0.25f, 1.6f);
            hip_l *= stride_scale;
            hip_r *= stride_scale;
            // Elevación extra de rodilla en pendientes ascendentes
            const VG_Real slope_lift = uphill_grade * 0.65f;
            knee_l = std::min(1.65f, knee_l + slope_lift);
            knee_r = std::min(1.65f, knee_r + slope_lift);
        }
        if (mod_crouch > 0.005f) {
            hip_l += mod_crouch * 1.85f;
            hip_r += mod_crouch * 1.85f;
            knee_l = std::min(1.95f, knee_l + mod_crouch * 3.25f);
            knee_r = std::min(1.95f, knee_r + mod_crouch * 3.25f);
        }
        hip_l = std::clamp(hip_l + m_pose_mods.m_hip_l_flex_rad, -1.0f, 1.95f);
        hip_r = std::clamp(hip_r + m_pose_mods.m_hip_r_flex_rad, -1.0f, 1.95f);
        knee_l = std::clamp(knee_l + m_pose_mods.m_knee_l_flex_rad, 0.0f, 2.15f);
        knee_r = std::clamp(knee_r + m_pose_mods.m_knee_r_flex_rad, 0.0f, 2.15f);
        const bool custom_legs =
            (mod_crouch > 0.005f) ||
            (std::abs(m_pose_mods.m_hip_l_flex_rad) > 0.02f) ||
            (std::abs(m_pose_mods.m_hip_r_flex_rad) > 0.02f) ||
            (std::abs(m_pose_mods.m_knee_l_flex_rad) > 0.02f) ||
            (std::abs(m_pose_mods.m_knee_r_flex_rad) > 0.02f);

        const VG_Real s_gait = std::sin(m_gait_phase_rad);
        const VG_Real c_gait = std::cos(m_gait_phase_rad);
        const VG_Real breath = std::sin(m_gait_phase_rad) * 0.030f;
        const bool bracing = (m_behavior == VG_RagdollBehavior::ImpactBrace) || (m_balance_health < 0.42f);

        // 4. Comprobar apoyo real de los pies y actualizar anclaje de planta (anti-deslizamiento)
        VG_Vec3 support_xz(pelvis_pos.x, 0.0f, pelvis_pos.z);
        bool feet_near_ground = (rel_pelvis_y < m_target_pelvis_y_m + 0.35f);
        const bool has_fl = (m_foot_l_bone >= 0 && static_cast<VG_Size>(m_foot_l_bone) < n && binding.m_bone_to_rigid[static_cast<VG_Size>(m_foot_l_bone)] < bodies.size());
        const bool has_fr = (m_foot_r_bone >= 0 && static_cast<VG_Size>(m_foot_r_bone) < n && binding.m_bone_to_rigid[static_cast<VG_Size>(m_foot_r_bone)] < bodies.size());
        auto footGroundClearance = [&](VG_Index frb) -> VG_Real {
            const VG_Vec3 fp = bodies.m_positions[frb];
            VG_Real fy = ground_y_m;
            if (static_bvh != nullptr && !static_bvh->empty()) {
                VG_RaycastHit hit{};
                if (static_bvh->raycast(fp + VG_Vec3(0.0f, 0.35f, 0.0f), VG_Vec3(0.0f, -1.0f, 0.0f), 1.5f, hit)) {
                    fy = std::max(fy, hit.m_point.y);
                }
            }
            return fp.y - fy;
        };
        auto updateFootPlant = [&](bool has_foot, VG_SignedIndex foot_bone, VG_Real u_foot, bool& planted, VG_Vec3& anchor) {
            if (!has_foot || bracing || m_balance_health < 0.65f || shock_speed > 1.8f) {
                planted = false;
                return;
            }
            const VG_Index frb = binding.m_bone_to_rigid[static_cast<VG_Size>(foot_bone)];
            const VG_Real clr = footGroundClearance(frb);
            const bool in_stance = !walking || (u_foot < 0.56f);
            if (!in_stance || clr > 0.115f) {
                planted = false;
                return;
            }
            if (!planted) {
                if (clr <= 0.090f) {
                    anchor = bodies.m_positions[frb];
                    planted = true;
                }
            } else {
                const VG_Vec3 fp = bodies.m_positions[frb];
                const VG_Vec3 diff_xz(fp.x - anchor.x, 0.0f, fp.z - anchor.z);
                // Liberación física (breakaway) si una fuerza externa arrastra el pie más allá del límite de agarre
                if (glm::dot(diff_xz, diff_xz) > 0.18f * 0.18f) {
                    planted = false;
                }
            }
            if (planted) {
                // Fricción estática de peso completo sobre el pie de apoyo
                const VG_Real plant_damp = std::exp(-45.0f * safe_h);
                bodies.m_linear_velocities[frb].x *= plant_damp;
                bodies.m_linear_velocities[frb].z *= plant_damp;
            }
        };
        updateFootPlant(has_fl, m_foot_l_bone, u_left, m_foot_l_planted, m_foot_l_anchor);
        updateFootPlant(has_fr, m_foot_r_bone, u_right, m_foot_r_planted, m_foot_r_anchor);
        if (has_fl && has_fr) {
            const VG_Index fl = binding.m_bone_to_rigid[static_cast<VG_Size>(m_foot_l_bone)];
            const VG_Index fr = binding.m_bone_to_rigid[static_cast<VG_Size>(m_foot_r_bone)];
            feet_near_ground = (std::min(footGroundClearance(fl), footGroundClearance(fr)) <= 0.30f);
            support_xz = 0.5f * (bodies.m_positions[fl] + bodies.m_positions[fr]);
        } else if (has_fl || has_fr) {
            const VG_Index fb = binding.m_bone_to_rigid[static_cast<VG_Size>(has_fl ? m_foot_l_bone : m_foot_r_bone)];
            feet_near_ground = (footGroundClearance(fb) <= 0.30f);
            support_xz = bodies.m_positions[fb];
        }

        if (!bracing && feet_near_ground && m_balance_health > 0.20f) {
            const VG_Real eff_str = m_motor_strength * m_balance_health;
            const VG_Real anti_g_scale = std::clamp(eff_str, 0.0f, 1.0f);
            // Péndulo invertido real: más alto en mid-stance y más bajo en doble apoyo
            const VG_Real walk_bob = 0.015f - 0.024f * std::cos(2.0f * m_gait_phase_rad);
            const VG_Real bob = walking ? walk_bob : (0.006f * s_gait);
            const VG_Real desired_y = floor_y + std::max(0.16f, m_target_pelvis_y_m - mod_crouch + mod_pelvis_y_off) + bob;
            const VG_Real err_y = desired_y - pelvis_pos.y;
            const VG_Real vy = bodies.m_linear_velocities[pelvis_rb].y;

            const VG_Real crouch_lift_scale = ((mod_crouch > 0.005f || mod_pelvis_y_off < -0.05f) && err_y < -0.02f) ? 0.45f : 1.0f;
            const VG_Real ay_pelvis = std::clamp(
                g_mag * 2.2f * anti_g_scale * crouch_lift_scale + (195.0f * err_y - 25.0f * vy) * eff_str,
                -35.0f, 55.0f
            );
            bodies.m_linear_velocities[pelvis_rb].y += ay_pelvis * safe_h;

            if (walking) {
                const VG_Vec3 cur_v = bodies.m_linear_velocities[pelvis_rb];
                const VG_Real cur_fwd = glm::dot(cur_v, fwd_slope);
                const VG_Real cur_lat = glm::dot(cur_v, right_dir);
                // Velocidad objetivo independiente de motor_strength (no se duplica a strength=2.0)
                const VG_Real target_fwd = intended_speed * std::clamp(m_balance_health, 0.0f, 1.0f);
                // Transferencia lateral de peso en fase exacta (-cos alcanza máximo sobre el pie de apoyo en mid-stance)
                const VG_Real target_lat = -0.06f * c_gait * std::clamp(m_balance_health, 0.0f, 1.0f);
                const VG_Real gain_fwd = 26.0f * std::clamp(m_motor_strength, 0.1f, 2.0f);
                const VG_Vec3 acc =
                    fwd_slope * std::clamp((target_fwd - cur_fwd) * gain_fwd, -28.0f, 28.0f) +
                    right_dir * std::clamp((target_lat - cur_lat) * 14.0f, -16.0f, 16.0f);
                bodies.m_linear_velocities[pelvis_rb] += acc * safe_h;
            } else {
                const VG_Vec3 err_xz(support_xz.x - pelvis_pos.x, 0.0f, support_xz.z - pelvis_pos.z);
                const VG_Vec3 vel_xz(bodies.m_linear_velocities[pelvis_rb].x, 0.0f, bodies.m_linear_velocities[pelvis_rb].z);
                VG_Vec3 acc_xz = (err_xz * 26.0f - vel_xz * 9.0f) * eff_str;
                const VG_Real alen = glm::length(acc_xz);
                if (alen > 16.0f) acc_xz *= (16.0f / alen);
                bodies.m_linear_velocities[pelvis_rb].x += acc_xz.x * safe_h;
                bodies.m_linear_velocities[pelvis_rb].z += acc_xz.z * safe_h;
            }

            // Soporte postural en columna, pecho y cabeza (capado a <= 1.15G real)
            for (VG_Size i = 0; i < n; ++i) {
                const VG_BoneRole role = m_roles[i];
                if (role != VG_BoneRole::Spine && role != VG_BoneRole::Chest &&
                    role != VG_BoneRole::Neck && role != VG_BoneRole::Head) {
                    continue;
                }
                const VG_Index rb = binding.m_bone_to_rigid[i];
                if (rb >= bodies.size() || bodies.m_inv_masses[rb] <= 0.0f) continue;

                const VG_Real anti_g = (role == VG_BoneRole::Chest) ? 1.15f : 0.95f;
                bodies.m_linear_velocities[rb].y += (g_mag * anti_g * anti_g_scale) * safe_h;

                const VG_Vec3 c_err(pelvis_pos.x - bodies.m_positions[rb].x, 0.0f, pelvis_pos.z - bodies.m_positions[rb].z);
                const VG_Vec3 rel_v(
                    bodies.m_linear_velocities[rb].x - bodies.m_linear_velocities[pelvis_rb].x,
                    0.0f,
                    bodies.m_linear_velocities[rb].z - bodies.m_linear_velocities[pelvis_rb].z
                );
                VG_Vec3 c_acc = (c_err * 38.0f - rel_v * 8.5f) * eff_str;
                const VG_Real clen = glm::length(c_acc);
                if (clen > 22.0f) c_acc *= (22.0f / clen);
                bodies.m_linear_velocities[rb].x += c_acc.x * safe_h;
                bodies.m_linear_velocities[rb].z += c_acc.z * safe_h;
            }
        }

        // 5. Calcular objetivos angulares por hueso y compliances XPBD
        const VG_Quat q_yaw = glm::angleAxis(m_current_yaw_rad, VG_Vec3(0.0f, 1.0f, 0.0f));
        const VG_Quat q_pelvis_rel = bodies.m_orientations[pelvis_rb] * glm::conjugate(m_rest_orientations[static_cast<VG_Size>(m_pelvis_bone)]);
        const VG_Vec3 ax_x(1.0f, 0.0f, 0.0f);
        const VG_Vec3 ax_y(0.0f, 1.0f, 0.0f);
        const VG_Vec3 ax_z(0.0f, 0.0f, 1.0f);

        const VG_Real ub_ov = std::clamp(m_pose_mods.m_upper_body_override, 0.0f, 1.0f);
        const VG_Real wave_osc = std::clamp(m_pose_mods.m_wave_amp_rad, 0.0f, 0.9f) * s_gait;
        const VG_Real base_arm_l = walking ? (0.04f - 0.36f * c_gait) : 0.0f;
        const VG_Real base_arm_r = walking ? (0.04f + 0.36f * c_gait) : 0.0f;
        VG_Real arm_l_pitch = (-base_arm_l) * (1.0f - ub_ov) + m_pose_mods.m_arm_l_pitch_rad;
        VG_Real arm_r_pitch = (-base_arm_r) * (1.0f - ub_ov) + m_pose_mods.m_arm_r_pitch_rad;
        VG_Real arm_l_spread = (walking ? 0.06f : 0.04f) * (1.0f - ub_ov) + m_pose_mods.m_arm_l_spread_rad;
        VG_Real arm_r_spread = -(walking ? 0.06f : 0.04f) * (1.0f - ub_ov) - m_pose_mods.m_arm_r_spread_rad + wave_osc;

        // Cuando se desploma (bracing con balance bajo), relajar fuerza mundial para no girar como giroscopio en el suelo
        const VG_Real fall_fade = std::clamp(m_balance_health / 0.45f, 0.0f, 1.0f);
        const VG_Real airborne_fade = feet_near_ground ? 1.0f : 0.25f;
        const VG_Real strength_scale = std::max(0.05f, m_motor_strength * (bracing ? (0.15f + 0.50f * fall_fade) : (0.25f + 0.75f * m_balance_health)) * airborne_fade);

        const VG_Real shin_l_pitch = (walking || custom_legs) ? (-hip_l + knee_l) : (bracing ? 0.85f : 0.0f);
        const VG_Real shin_r_pitch = (walking || custom_legs) ? (-hip_r + knee_r) : (bracing ? 0.85f : 0.0f);
        const VG_Real base_forearm_l = walking ? -(base_arm_l + 0.24f + 0.36f * std::max(0.0f, base_arm_l / 0.40f)) : -0.16f;
        const VG_Real base_forearm_r = walking ? -(base_arm_r + 0.24f + 0.36f * std::max(0.0f, base_arm_r / 0.40f)) : -0.16f;
        if (bracing) {
            arm_l_pitch = -1.05f;
            arm_r_pitch = -1.05f;
            arm_l_spread = 0.35f;
            arm_r_spread = -0.35f;
        }
        VG_Real forearm_l_pitch = bracing ? -1.65f : (base_forearm_l * (1.0f - ub_ov) + (arm_l_pitch - m_pose_mods.m_elbow_l_flex_rad) * ub_ov - m_pose_mods.m_elbow_l_flex_rad * (1.0f - ub_ov));
        VG_Real forearm_r_pitch = bracing ? -1.65f : (base_forearm_r * (1.0f - ub_ov) + (arm_r_pitch - m_pose_mods.m_elbow_r_flex_rad) * ub_ov - m_pose_mods.m_elbow_r_flex_rad * (1.0f - ub_ov));
        VG_Real torso_pitch = std::clamp(m_pose_mods.m_torso_pitch_rad, -1.6f, 1.5f);
        VG_Real torso_roll = std::clamp(m_pose_mods.m_torso_roll_rad, -0.8f, 0.8f);
        VG_Real head_yaw = std::clamp(m_pose_mods.m_head_yaw_rad, -0.9f, 0.9f);

        // Reach-for-Ground reflex activation and weight blend
        const bool actually_falling =
            (!feet_near_ground && pelvis_vel.y < -1.8f && rel_pelvis_y > 0.35f) ||
            (!feet_near_ground && upright < 0.55f && pelvis_vel.y < -1.2f) ||
            (rel_pelvis_y < m_target_pelvis_y_m * 0.55f);
        const bool want_fall_reach =
            (bracing || m_balance_health < 0.52f) &&
            actually_falling &&
            (m_downed_timer_sec < 1.2f);
        m_fall_reach.m_active = want_fall_reach;
        const VG_Real target_frw = want_fall_reach ? 1.0f : 0.0f;
        const VG_Real frw_speed = want_fall_reach ? 10.0f : 5.0f;
        const VG_Real frw_alpha = 1.0f - std::exp(-frw_speed * safe_h);
        m_fall_reach.m_weight = std::clamp(m_fall_reach.m_weight + (target_frw - m_fall_reach.m_weight) * frw_alpha, 0.0f, 1.0f);
        if (!want_fall_reach && m_fall_reach.m_weight < 1e-4f) {
            m_fall_reach.m_weight = 0.0f;
        }
        const VG_Real frw = m_fall_reach.m_weight;

        // Procedural arm reach overlay (smooth blend, yields on ImpactBrace, low balance, or fall reach)
        const bool want_reach = m_arm_reach.m_active && !bracing && (m_balance_health >= 0.35f) && !want_fall_reach;
        const VG_Real target_rw = want_reach ? 1.0f : 0.0f;
        const VG_Real rw_speed = std::max(0.1f, (target_rw > m_arm_reach.m_weight) ? m_arm_reach.m_blend_in_speed : m_arm_reach.m_blend_out_speed);
        const VG_Real rw_alpha = 1.0f - std::exp(-rw_speed * safe_h);
        m_arm_reach.m_weight = std::clamp(m_arm_reach.m_weight + (target_rw - m_arm_reach.m_weight) * rw_alpha, 0.0f, 1.0f);
        if (!want_reach && m_arm_reach.m_weight < 1e-4f) {
            m_arm_reach.m_weight = 0.0f;
        }
        const VG_Real rw = m_arm_reach.m_weight;

        // Directional hit reaction on upper-body posture
        const VG_Real hit_w = m_hit_reaction.m_intensity;
        if (hit_w > 1e-3f && !bracing) {
            const VG_Vec3& hdir = m_hit_reaction.m_local_dir;
            torso_pitch = std::clamp(torso_pitch + std::clamp(hdir.z * 0.55f * hit_w, -0.55f, 0.55f), -1.6f, 1.5f);
            torso_roll = std::clamp(torso_roll + std::clamp(-hdir.x * 0.45f * hit_w, -0.45f, 0.45f), -0.8f, 0.8f);
            head_yaw = std::clamp(head_yaw + std::clamp(-hdir.x * 0.40f * hit_w, -0.45f, 0.45f), -0.9f, 0.9f);
            const VG_Real arm_react = hit_w * (1.0f - rw * 0.65f);
            arm_l_pitch = std::clamp(arm_l_pitch - 0.55f * arm_react, -2.9f, 1.4f);
            arm_r_pitch = std::clamp(arm_r_pitch - 0.55f * arm_react, -2.9f, 1.4f);
            arm_l_spread = std::clamp(arm_l_spread + 0.40f * arm_react, -0.5f, 1.5f);
            arm_r_spread = std::clamp(arm_r_spread - 0.40f * arm_react, -1.5f, 0.5f);
            forearm_l_pitch = std::clamp(forearm_l_pitch - 0.45f * arm_react, -2.9f, 1.4f);
            forearm_r_pitch = std::clamp(forearm_r_pitch - 0.45f * arm_react, -2.9f, 1.4f);
        }

        const VG_Quat q_yaw_inv = glm::conjugate(q_yaw);
        const VG_Index invalid_rb = static_cast<VG_Index>(bodies.size());
        const VG_Index ul_rb = (m_upper_arm_l_bone >= 0 && static_cast<VG_Size>(m_upper_arm_l_bone) < n)
            ? binding.m_bone_to_rigid[static_cast<VG_Size>(m_upper_arm_l_bone)] : invalid_rb;
        const VG_Index ur_rb = (m_upper_arm_r_bone >= 0 && static_cast<VG_Size>(m_upper_arm_r_bone) < n)
            ? binding.m_bone_to_rigid[static_cast<VG_Size>(m_upper_arm_r_bone)] : invalid_rb;
        VG_Real side_sign_l = 1.0f;
        VG_Real side_sign_r = -1.0f;
        if (rw > 1e-3f || frw > 1e-3f) {
            if (ul_rb < bodies.size()) {
                const VG_Real lx = (q_yaw_inv * (bodies.m_positions[ul_rb] - chest_pos)).x;
                if (std::abs(lx) > 0.02f) side_sign_l = (lx >= 0.0f) ? 1.0f : -1.0f;
            }
            if (ur_rb < bodies.size()) {
                const VG_Real rx = (q_yaw_inv * (bodies.m_positions[ur_rb] - chest_pos)).x;
                if (std::abs(rx) > 0.02f) side_sign_r = (rx >= 0.0f) ? 1.0f : -1.0f;
            }
        }

        if (rw > 1e-3f) {
            auto computeArmReachAngles = [&](VG_Index upper_rb, VG_Real side_sign,
                                             VG_Real& out_arm_pitch, VG_Real& out_arm_spread, VG_Real& out_forearm_pitch) {
                const VG_Vec3 shoulder_pos = (upper_rb < bodies.size())
                    ? bodies.m_positions[upper_rb]
                    : (chest_pos + q_yaw * VG_Vec3(side_sign * 0.18f, 0.12f, 0.0f));
                const VG_Vec3 hand_target = m_arm_reach.m_world_target
                    + q_yaw * VG_Vec3(side_sign * 0.5f * m_arm_reach.m_hand_separation_m, 0.0f, 0.0f);
                const VG_Vec3 lv = q_yaw_inv * (hand_target - shoulder_pos);
                const VG_Real d = glm::length(lv);
                const VG_Real reach_pitch = std::clamp(std::atan2(-lv.z, -lv.y), -2.35f, 0.45f);
                const VG_Real reach_spread = std::clamp(std::atan2(lv.x, std::max(0.20f, std::hypot(lv.y, lv.z))), -0.65f, 0.65f);
                const VG_Real t_close = std::clamp((0.68f - d) / 0.45f, 0.0f, 1.0f);
                const VG_Real elbow_flex = m_arm_reach.m_elbow_flex_min_rad
                    + (m_arm_reach.m_elbow_flex_max_rad - m_arm_reach.m_elbow_flex_min_rad) * t_close;
                out_arm_pitch = std::clamp(reach_pitch + 0.30f * elbow_flex, -2.25f, 0.45f);
                out_arm_spread = reach_spread;
                out_forearm_pitch = std::clamp(reach_pitch - 0.70f * elbow_flex, -2.55f, 0.25f);
            };

            VG_Real reach_arm_l_pitch = arm_l_pitch, reach_arm_l_spread = arm_l_spread, reach_forearm_l_pitch = forearm_l_pitch;
            VG_Real reach_arm_r_pitch = arm_r_pitch, reach_arm_r_spread = arm_r_spread, reach_forearm_r_pitch = forearm_r_pitch;
            computeArmReachAngles(ul_rb, side_sign_l, reach_arm_l_pitch, reach_arm_l_spread, reach_forearm_l_pitch);
            computeArmReachAngles(ur_rb, side_sign_r, reach_arm_r_pitch, reach_arm_r_spread, reach_forearm_r_pitch);

            arm_l_pitch += (reach_arm_l_pitch - arm_l_pitch) * rw;
            arm_r_pitch += (reach_arm_r_pitch - arm_r_pitch) * rw;
            arm_l_spread += (reach_arm_l_spread - arm_l_spread) * rw;
            arm_r_spread += (reach_arm_r_spread - arm_r_spread) * rw;
            forearm_l_pitch += (reach_forearm_l_pitch - forearm_l_pitch) * rw;
            forearm_r_pitch += (reach_forearm_r_pitch - forearm_r_pitch) * rw;

            const VG_Vec3 to_target_local = q_yaw_inv * (m_arm_reach.m_world_target - chest_pos);
            if (std::hypot(to_target_local.x, to_target_local.z) > 0.05f) {
                const VG_Real gaze_yaw = std::clamp(std::atan2(to_target_local.x, std::max(0.05f, to_target_local.z)), -0.45f, 0.45f);
                head_yaw = std::clamp(head_yaw + gaze_yaw * rw * 0.45f, -0.9f, 0.9f);
            }
        }

        // Reach-for-Ground arm targets (prioritized over m_arm_reach when falling)
        if (frw > 1e-3f) {
            VG_Real fall_floor_y = ground_y_m;
            if (static_bvh != nullptr && !static_bvh->empty()) {
                VG_RaycastHit hit{};
                if (static_bvh->raycast(chest_pos + VG_Vec3(0.0f, 0.25f, 0.0f), VG_Vec3(0.0f, -1.0f, 0.0f), 4.0f, hit)) {
                    if (hit.m_point.y >= fall_floor_y) {
                        fall_floor_y = hit.m_point.y;
                    }
                }
            }
            const VG_Quat q_arm_frame = bracing ? q_pelvis_rel : q_yaw;
            const VG_Quat q_arm_frame_inv = glm::conjugate(q_arm_frame);
            VG_Vec3 lat_dir = q_arm_frame * VG_Vec3(1.0f, 0.0f, 0.0f);
            lat_dir.y = 0.0f;
            lat_dir = detail::safeNormalizeVec(lat_dir, right_dir);
            const VG_Vec3 fall_center(
                chest_pos.x + chest_vel.x * 0.18f,
                fall_floor_y + 0.06f,
                chest_pos.z + chest_vel.z * 0.18f
            );
            m_fall_reach.m_ground_target_l = fall_center + lat_dir * (side_sign_l * 0.26f);
            m_fall_reach.m_ground_target_r = fall_center + lat_dir * (side_sign_r * 0.26f);

            auto computeFallArmAngles = [&](VG_Index upper_rb, VG_Real side_sign, const VG_Vec3& ground_target,
                                            VG_Real& out_arm_pitch, VG_Real& out_arm_spread, VG_Real& out_forearm_pitch) {
                const VG_Vec3 shoulder_pos = (upper_rb < bodies.size())
                    ? bodies.m_positions[upper_rb]
                    : (chest_pos + q_arm_frame * VG_Vec3(side_sign * 0.18f, 0.12f, 0.0f));
                const VG_Vec3 lv = q_arm_frame_inv * (ground_target - shoulder_pos);
                const VG_Real reach_pitch = std::clamp(std::atan2(-lv.z, -lv.y), -2.55f, 1.35f);
                const VG_Real reach_spread = std::clamp(std::atan2(lv.x, std::max(0.25f, std::hypot(lv.y, lv.z))), -0.45f, 0.45f);
                const VG_Real elbow_flex = 0.30f;
                out_arm_pitch = std::clamp(reach_pitch + 0.25f * elbow_flex, -2.45f, 1.25f);
                out_arm_spread = reach_spread;
                out_forearm_pitch = std::clamp(reach_pitch - 0.75f * elbow_flex, -2.65f, 1.15f);
            };

            VG_Real fall_arm_l_pitch = arm_l_pitch, fall_arm_l_spread = arm_l_spread, fall_forearm_l_pitch = forearm_l_pitch;
            VG_Real fall_arm_r_pitch = arm_r_pitch, fall_arm_r_spread = arm_r_spread, fall_forearm_r_pitch = forearm_r_pitch;
            computeFallArmAngles(ul_rb, side_sign_l, m_fall_reach.m_ground_target_l, fall_arm_l_pitch, fall_arm_l_spread, fall_forearm_l_pitch);
            computeFallArmAngles(ur_rb, side_sign_r, m_fall_reach.m_ground_target_r, fall_arm_r_pitch, fall_arm_r_spread, fall_forearm_r_pitch);

            arm_l_pitch += (fall_arm_l_pitch - arm_l_pitch) * frw;
            arm_r_pitch += (fall_arm_r_pitch - arm_r_pitch) * frw;
            arm_l_spread += (fall_arm_l_spread - arm_l_spread) * frw;
            arm_r_spread += (fall_arm_r_spread - arm_r_spread) * frw;
            forearm_l_pitch += (fall_forearm_l_pitch - forearm_l_pitch) * frw;
            forearm_r_pitch += (fall_forearm_r_pitch - forearm_r_pitch) * frw;
        }

        // Para rigs T-pose (humanoid_rig.glb), bajar los brazos hacia una A-pose natural (~70 deg) antes de oscilar
        const VG_Quat q_tpose_drop_l = m_arms_are_tpose ? glm::angleAxis(m_tpose_drop_sign_l * 1.22f, ax_z) : VG_Quat(1.0f, 0.0f, 0.0f, 0.0f);
        const VG_Quat q_tpose_drop_r = m_arms_are_tpose ? glm::angleAxis(m_tpose_drop_sign_r * 1.22f, ax_z) : VG_Quat(1.0f, 0.0f, 0.0f, 0.0f);

        for (VG_Size i = 0; i < n; ++i) {
            const VG_Index rb = binding.m_bone_to_rigid[i];
            if (rb >= bodies.size() || bodies.m_inv_masses[rb] <= 0.0f) {
                m_target_compliances[i] = -1.0f;
                continue;
            }

            VG_Quat q_anim(1.0f, 0.0f, 0.0f, 0.0f);
            VG_Real base_comp = -1.0f; // -1 = sin motor (ej. VG_BoneRole::Other)
            bool use_pelvis_frame = bracing;

            switch (m_roles[i]) {
                case VG_BoneRole::Pelvis:
                    base_comp = bracing ? -1.0f : 0.00018f;
                    use_pelvis_frame = false;
                    if (walking) q_anim = glm::angleAxis(0.09f * c_gait, ax_y) * glm::angleAxis(0.03f * s_gait, ax_z);
                    break;
                case VG_BoneRole::Spine:
                    base_comp = bracing ? 0.0032f : 0.00022f;
                    if (!bracing && hit_w > 1e-3f) base_comp *= (1.0f + 1.4f * hit_w);
                    if (bracing) q_anim = glm::angleAxis(0.32f, ax_x);
                    else if (walking) q_anim = glm::angleAxis(-0.06f * c_gait, ax_y) * glm::angleAxis(0.05f + torso_pitch * 0.45f, ax_x) * glm::angleAxis(torso_roll * 0.45f, ax_z);
                    else q_anim = glm::angleAxis(torso_pitch * 0.45f, ax_x) * glm::angleAxis(torso_roll * 0.45f, ax_z);
                    break;
                case VG_BoneRole::Chest:
                    base_comp = bracing ? 0.0028f : 0.00020f;
                    if (!bracing && hit_w > 1e-3f) base_comp *= (1.0f + 1.4f * hit_w);
                    if (bracing) q_anim = glm::angleAxis(0.36f, ax_x);
                    else if (walking) q_anim = glm::angleAxis(-0.11f * c_gait, ax_y) * glm::angleAxis(0.04f + torso_pitch * 0.55f, ax_x) * glm::angleAxis(torso_roll * 0.55f, ax_z);
                    else q_anim = glm::angleAxis(breath + torso_pitch * 0.55f, ax_x) * glm::angleAxis(torso_roll * 0.55f, ax_z);
                    break;
                case VG_BoneRole::Neck:
                case VG_BoneRole::Head:
                    base_comp = (bracing && m_balance_health < 0.20f) ? -1.0f : (bracing ? 0.0024f : 0.00035f);
                    if (bracing) q_anim = glm::angleAxis(0.42f, ax_x);
                    else if (walking) q_anim = glm::angleAxis(0.03f * c_gait + (m_roles[i] == VG_BoneRole::Head ? head_yaw : head_yaw * 0.35f), ax_y);
                    else q_anim = glm::angleAxis(m_roles[i] == VG_BoneRole::Head ? head_yaw : head_yaw * 0.35f, ax_y) * glm::angleAxis(-breath * 0.5f, ax_x);
                    break;
                case VG_BoneRole::UpperArmL:
                    base_comp = bracing ? 0.0022f : 0.00055f;
                    if (!bracing && rw > 0.1f) base_comp += (0.00038f - base_comp) * rw;
                    if (frw > 0.1f) base_comp += (0.0022f - base_comp) * frw;
                    q_anim = glm::angleAxis(arm_l_pitch, ax_x) * glm::angleAxis(arm_l_spread, ax_z) * q_tpose_drop_l;
                    break;
                case VG_BoneRole::UpperArmR:
                    base_comp = bracing ? 0.0022f : 0.00055f;
                    if (!bracing && rw > 0.1f) base_comp += (0.00038f - base_comp) * rw;
                    if (frw > 0.1f) base_comp += (0.0022f - base_comp) * frw;
                    q_anim = glm::angleAxis(arm_r_pitch, ax_x) * glm::angleAxis(arm_r_spread, ax_z) * q_tpose_drop_r;
                    break;
                case VG_BoneRole::ForearmL:
                    base_comp = bracing ? 0.0024f : 0.00060f;
                    if (!bracing && rw > 0.1f) base_comp += (0.00042f - base_comp) * rw;
                    if (frw > 0.1f) base_comp += (0.0024f - base_comp) * frw;
                    q_anim = glm::angleAxis(forearm_l_pitch, ax_x) * glm::angleAxis(arm_l_spread, ax_z) * q_tpose_drop_l;
                    break;
                case VG_BoneRole::ForearmR:
                    base_comp = bracing ? 0.0024f : 0.00060f;
                    if (!bracing && rw > 0.1f) base_comp += (0.00042f - base_comp) * rw;
                    if (frw > 0.1f) base_comp += (0.0024f - base_comp) * frw;
                    q_anim = glm::angleAxis(forearm_r_pitch, ax_x) * glm::angleAxis(arm_r_spread, ax_z) * q_tpose_drop_r;
                    break;
                case VG_BoneRole::HandL:
                    base_comp = 0.0020f;
                    if (!bracing && rw > 0.1f) base_comp += (0.0012f - base_comp) * rw;
                    q_anim = glm::angleAxis(forearm_l_pitch, ax_x) * glm::angleAxis(arm_l_spread, ax_z) * q_tpose_drop_l;
                    break;
                case VG_BoneRole::HandR:
                    base_comp = 0.0020f;
                    if (!bracing && rw > 0.1f) base_comp += (0.0012f - base_comp) * rw;
                    q_anim = glm::angleAxis(forearm_r_pitch, ax_x) * glm::angleAxis(arm_r_spread, ax_z) * q_tpose_drop_r;
                    break;
                case VG_BoneRole::ThighL:
                    base_comp = bracing ? 0.0030f : 0.00018f;
                    if (bracing) q_anim = glm::angleAxis(-0.55f, ax_x);
                    else if (walking || custom_legs) q_anim = glm::angleAxis(-hip_l, ax_x);
                    break;
                case VG_BoneRole::ThighR:
                    base_comp = bracing ? 0.0030f : 0.00018f;
                    if (bracing) q_anim = glm::angleAxis(-0.55f, ax_x);
                    else if (walking || custom_legs) q_anim = glm::angleAxis(-hip_r, ax_x);
                    break;
                case VG_BoneRole::ShinL:
                    base_comp = bracing ? 0.0030f : 0.00022f;
                    if (bracing || walking || custom_legs) q_anim = glm::angleAxis(shin_l_pitch, ax_x);
                    break;
                case VG_BoneRole::ShinR:
                    base_comp = bracing ? 0.0030f : 0.00022f;
                    if (bracing || walking || custom_legs) q_anim = glm::angleAxis(shin_r_pitch, ax_x);
                    break;
                case VG_BoneRole::FootL: {
                    base_comp = bracing ? 0.0040f : 0.00050f;
                    // Acotar ángulo relativo respecto a la tibia dentro del rango anatómico del tobillo [-0.50, +0.70]
                    const VG_Real rel_ankle = std::clamp(ankle_l - shin_l_pitch, -0.50f, 0.70f);
                    if (walking) q_anim = glm::angleAxis(shin_l_pitch + rel_ankle, ax_x);
                    else if (bracing) q_anim = glm::angleAxis(shin_l_pitch - 0.35f, ax_x);
                    break;
                }
                case VG_BoneRole::FootR: {
                    base_comp = bracing ? 0.0040f : 0.00050f;
                    const VG_Real rel_ankle = std::clamp(ankle_r - shin_r_pitch, -0.50f, 0.70f);
                    if (walking) q_anim = glm::angleAxis(shin_r_pitch + rel_ankle, ax_x);
                    else if (bracing) q_anim = glm::angleAxis(shin_r_pitch - 0.35f, ax_x);
                    break;
                }
                default:
                    base_comp = -1.0f;
                    break;
            }

            if (base_comp < 0.0f) {
                m_target_compliances[i] = -1.0f;
                continue;
            }

            const VG_Quat q_frame = use_pelvis_frame ? q_pelvis_rel : q_yaw;
            m_target_orientations[i] = detail::vg_safeNormalizeQuat(q_frame * q_anim * m_rest_orientations[i]);
            m_target_compliances[i] = base_comp / strength_scale;

            // Acompañar la velocidad lineal solo en extremidades en fase de balanceo (nunca arrastrar la pierna de apoyo plantada)
            const bool is_swing_limb =
                (m_roles[i] == VG_BoneRole::ThighL && !m_foot_l_planted) ||
                (m_roles[i] == VG_BoneRole::ThighR && !m_foot_r_planted) ||
                m_roles[i] == VG_BoneRole::UpperArmL ||
                m_roles[i] == VG_BoneRole::UpperArmR;
            if (walking && !bracing && feet_near_ground && is_swing_limb) {
                const VG_Real v_pelvis_fwd = glm::dot(bodies.m_linear_velocities[pelvis_rb], fwd_slope);
                const VG_Real v_bone_fwd = glm::dot(bodies.m_linear_velocities[rb], fwd_slope);
                const VG_Real dv = std::clamp((v_pelvis_fwd - v_bone_fwd) * 8.0f, -12.0f, 12.0f);
                bodies.m_linear_velocities[rb] += fwd_slope * (dv * safe_h);
            }
        }

        // 6. Sincronizar tono muscular (sin bloquear los motores XPBD durante la marcha)
        if (!biomech.m_muscles.empty()) {
            if (bracing) {
                biomech.relaxAllMuscles();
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
        const VG_Size n = std::min({
            binding.m_bone_to_rigid.size(),
            m_target_orientations.size(),
            m_target_compliances.size()
        });
        const VG_Real inv_h2 = 1.0f / std::max(h_sec * h_sec, 1e-10f);

        for (VG_Size i = 0; i < n; ++i) {
            const VG_Real comp = m_target_compliances[i];
            if (comp < 0.0f) continue; // Saltar huesos Other o desactivados en caída

            const VG_Index rb = binding.m_bone_to_rigid[i];
            if (rb >= bodies.size() || bodies.m_inv_masses[rb] <= 0.0f || bodies.m_is_sleeping[rb] != 0) {
                continue;
            }
            const VG_Quat q = bodies.m_orientations[rb];
            VG_Quat q_err = m_target_orientations[i] * glm::conjugate(q);
            if (q_err.w < 0.0f) q_err = -q_err;
            const VG_Vec3 err_vec = 2.0f * VG_Vec3(q_err.x, q_err.y, q_err.z);
            const VG_Real theta = glm::length(err_vec);
            if (!std::isfinite(theta) || theta < 1e-5f) continue;

            const VG_Vec3 axis_w = err_vec / theta;
            const VG_Vec3 axis_loc = glm::conjugate(q) * axis_w;
            const VG_Vec3 inv_I = bodies.m_inv_inertias[rb];
            const VG_Real w_rot = glm::dot(axis_loc, inv_I * axis_loc);
            const VG_Real alpha_tilde = comp * inv_h2;
            const VG_Real denom = w_rot + alpha_tilde;
            if (!std::isfinite(denom) || denom <= 1e-9f) continue;

            const VG_Real lambda = theta / denom;
            VG_Vec3 dtheta = q * (inv_I * (axis_loc * lambda));
            const VG_Real dt_len = glm::length(dtheta);
            if (!std::isfinite(dt_len)) continue;
            if (dt_len > 0.16f) {
                dtheta *= (0.16f / dt_len);
            }
            const VG_Quat dq(0.0f, dtheta.x, dtheta.y, dtheta.z);
            bodies.m_orientations[rb] = detail::vg_safeNormalizeQuat(q + 0.5f * (dq * q));
        }

        // Restricción XPBD de anclaje del pie de apoyo (elimina deslizamiento en plano XZ durante stance)
        auto solveFootPlant = [&](bool planted, VG_SignedIndex foot_bone, const VG_Vec3& anchor) {
            if (!planted || foot_bone < 0 || static_cast<VG_Size>(foot_bone) >= binding.m_bone_to_rigid.size()) {
                return;
            }
            const VG_Index rb = binding.m_bone_to_rigid[static_cast<VG_Size>(foot_bone)];
            if (rb >= bodies.size() || bodies.m_inv_masses[rb] <= 0.0f || bodies.m_is_sleeping[rb] != 0) {
                return;
            }
            const VG_Vec3 err_xz(anchor.x - bodies.m_positions[rb].x, 0.0f, anchor.z - bodies.m_positions[rb].z);
            const VG_Real err_len = glm::length(err_xz);
            if (!std::isfinite(err_len) || err_len <= 1e-5f) {
                return;
            }
            const VG_Real w = bodies.m_inv_masses[rb];
            const VG_Real plant_comp = 0.000012f / std::clamp(m_motor_strength * m_balance_health, 0.25f, 2.0f);
            const VG_Real denom = w + plant_comp * inv_h2;
            if (!std::isfinite(denom) || denom <= 1e-9f) {
                return;
            }
            const VG_Real corr_mag = std::min((w / denom) * err_len, 0.004f);
            const VG_Vec3 dp = (err_xz / err_len) * corr_mag;
            bodies.m_positions[rb].x += dp.x;
            bodies.m_positions[rb].z += dp.z;
        };
        solveFootPlant(m_foot_l_planted, m_foot_l_bone, m_foot_l_anchor);
        solveFootPlant(m_foot_r_planted, m_foot_r_bone, m_foot_r_anchor);
    }

    // Extrae automáticamente modificadores de postura desde la pose física actual (tras mover extremidades con gizmo o ratón).
    VG_RagdollPoseModifiers capturePoseModifiersFromBodies(
        const VG_RigidBodySystem& bodies,
        const VG_BiomechRigBinding& binding
    ) const {
        VG_RagdollPoseModifiers out{};
        out.m_upper_body_override = 1.0f;
        if (!m_active || !binding.m_active) return out;

        const VG_Size n = std::min({binding.m_bone_to_rigid.size(), m_roles.size(), m_rest_orientations.size()});
        VG_Real shin_l_p = 0.0f, shin_r_p = 0.0f;
        VG_Real forearm_l_p = 0.0f, forearm_r_p = 0.0f;

        auto boneDeltaEuler = [&](VG_Size i) -> VG_Vec3 {
            const VG_Index rb = binding.m_bone_to_rigid[i];
            if (rb >= bodies.size()) return VG_Vec3(0.0f);
            VG_Quat q_rel = bodies.m_orientations[rb] * glm::conjugate(m_rest_orientations[i]);
            if (q_rel.w < 0.0f) q_rel = -q_rel;
            return glm::eulerAngles(q_rel);
        };

        for (VG_Size i = 0; i < n; ++i) {
            const VG_Vec3 e = boneDeltaEuler(i);
            switch (m_roles[i]) {
                case VG_BoneRole::Pelvis: {
                    const VG_Index rb = binding.m_bone_to_rigid[i];
                    if (rb < bodies.size()) {
                        out.m_pelvis_y_offset_m = std::clamp(bodies.m_positions[rb].y - m_target_pelvis_y_m, -0.85f, 0.35f);
                    }
                    break;
                }
                case VG_BoneRole::Chest:
                    out.m_torso_pitch_rad = std::clamp(e.x, -1.6f, 1.5f);
                    out.m_torso_roll_rad = std::clamp(e.z, -0.8f, 0.8f);
                    break;
                case VG_BoneRole::Head:
                    out.m_head_yaw_rad = std::clamp(e.y, -0.9f, 0.9f);
                    break;
                case VG_BoneRole::UpperArmL:
                    out.m_arm_l_pitch_rad = std::clamp(e.x, -2.9f, 1.4f);
                    out.m_arm_l_spread_rad = std::clamp(e.z, -0.5f, 1.5f);
                    break;
                case VG_BoneRole::UpperArmR:
                    out.m_arm_r_pitch_rad = std::clamp(e.x, -2.9f, 1.4f);
                    out.m_arm_r_spread_rad = std::clamp(-e.z, -0.5f, 1.5f);
                    break;
                case VG_BoneRole::ForearmL:
                    forearm_l_p = e.x;
                    break;
                case VG_BoneRole::ForearmR:
                    forearm_r_p = e.x;
                    break;
                case VG_BoneRole::ThighL:
                    out.m_hip_l_flex_rad = std::clamp(-e.x, -1.0f, 1.95f);
                    break;
                case VG_BoneRole::ThighR:
                    out.m_hip_r_flex_rad = std::clamp(-e.x, -1.0f, 1.95f);
                    break;
                case VG_BoneRole::ShinL:
                    shin_l_p = e.x;
                    break;
                case VG_BoneRole::ShinR:
                    shin_r_p = e.x;
                    break;
                default:
                    break;
            }
        }
        out.m_elbow_l_flex_rad = std::clamp(out.m_arm_l_pitch_rad - forearm_l_p, 0.0f, 2.2f);
        out.m_elbow_r_flex_rad = std::clamp(out.m_arm_r_pitch_rad - forearm_r_p, 0.0f, 2.2f);
        out.m_knee_l_flex_rad = std::clamp(shin_l_p + out.m_hip_l_flex_rad, 0.0f, 2.15f);
        out.m_knee_r_flex_rad = std::clamp(shin_r_p + out.m_hip_r_flex_rad, 0.0f, 2.15f);
        return out;
    }
};

// ==============================================================================
// EVENTOS DE COREOGRAFÍA EN EL TIMELINE (Hito 10.4 + Hito 18.1)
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
                    if (rb < bodies.size() && bodies.m_inv_masses[rb] > 0.0f) {
                        bodies.wakeAll();
                        bodies.m_linear_velocities[rb] += ev.m_vector;
                        if (controller.m_pelvis_bone >= 0 && static_cast<VG_Size>(controller.m_pelvis_bone) < binding.m_bone_to_rigid.size()) {
                            const VG_Index prb = binding.m_bone_to_rigid[static_cast<VG_Size>(controller.m_pelvis_bone)];
                            if (prb < bodies.size() && bodies.m_inv_masses[prb] > 0.0f) {
                                bodies.m_linear_velocities[prb] += ev.m_vector * 0.45f;
                            }
                        }
                        const VG_Real imp_spd = glm::length(ev.m_vector);
                        controller.notifyImpact(ev.m_vector, std::clamp(imp_spd / 4.5f, 0.25f, 1.0f));
                        if (imp_spd > 2.8f) {
                            const VG_Real drop = std::clamp((imp_spd - 2.5f) * 0.35f, 0.2f, 0.85f);
                            controller.m_balance_health = std::max(0.0f, controller.m_balance_health - drop);
                        }
                    }
                }
            } else if (ev.m_type == VG_TimelineEventType::RagdollBehavior) {
                controller.m_behavior = ev.m_target_behavior;
                if (ev.m_target_behavior != VG_RagdollBehavior::Passive) {
                    bodies.wakeAll();
                }
            } else if (ev.m_type == VG_TimelineEventType::GravityChange) {
                if (std::isfinite(ev.m_vector.x) && std::isfinite(ev.m_vector.y) && std::isfinite(ev.m_vector.z)) {
                    gravity_inout = ev.m_vector;
                    bodies.wakeAll();
                }
            }
        }
    }
};

} // namespace vg
