#pragma once

#include "vg/vg_active_ragdoll.hpp"
#include "vg/vg_skeleton.hpp"
#include "vg/vg_types.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <locale>
#include <sstream>
#include <string>
#include <vector>

namespace vg {

enum class VG_MotionCondition : uint8_t {
    AfterDuration = 0, // Transiciona automáticamente al completar m_duration_sec (si !m_loop)
    OnBalanceLost = 1, // Transiciona si ctrl.m_balance_health < m_threshold
    OnImpact      = 2, // Transiciona si la velocidad del pecho supera m_threshold
    Manual        = 3  // Transiciona solo cuando se dispara triggerManual()
};

struct VG_MotionState {
    VG_Index m_id = 0;
    std::string m_name = "State";
    VG_RagdollBehavior m_behavior = VG_RagdollBehavior::StandBalance;
    VG_Real m_duration_sec = 2.0f;
    bool m_loop = false;
    VG_Real m_walk_speed_mps = 1.25f;
    VG_Real m_facing_yaw_deg = 0.0f;
    VG_Real m_motor_strength = 1.0f;
    VG_Vec3 m_entry_impulse{0.0f};
    bool m_use_gravity_override = false;
    VG_Vec3 m_gravity_override{0.0f, -9.81f, 0.0f};
    VG_RagdollPoseModifiers m_pose_mods;
    VG_Vec2 m_editor_pos{80.0f, 80.0f};
};

struct VG_MotionTransition {
    VG_Index m_from_id = 0;
    VG_Index m_to_id = 0;
    VG_MotionCondition m_condition = VG_MotionCondition::AfterDuration;
    VG_Real m_blend_sec = 0.30f;
    VG_Real m_threshold = 0.45f;
};

namespace detail {
inline VG_Real lerpScalar(VG_Real a, VG_Real b, VG_Real t) {
    return a + (b - a) * t;
}

inline VG_Real lerpAngleDeg(VG_Real a_deg, VG_Real b_deg, VG_Real t) {
    const VG_Real diff = std::remainder(b_deg - a_deg, 360.0f);
    return a_deg + diff * t;
}

inline VG_RagdollPoseModifiers lerpPoseModifiers(
    const VG_RagdollPoseModifiers& a,
    const VG_RagdollPoseModifiers& b,
    VG_Real t
) {
    VG_RagdollPoseModifiers out{};
    out.m_crouch_m = lerpScalar(a.m_crouch_m, b.m_crouch_m, t);
    out.m_pelvis_y_offset_m = lerpScalar(a.m_pelvis_y_offset_m, b.m_pelvis_y_offset_m, t);
    out.m_stride_scale = lerpScalar(a.m_stride_scale, b.m_stride_scale, t);
    out.m_cadence_scale = lerpScalar(a.m_cadence_scale, b.m_cadence_scale, t);
    out.m_torso_pitch_rad = lerpScalar(a.m_torso_pitch_rad, b.m_torso_pitch_rad, t);
    out.m_torso_roll_rad = lerpScalar(a.m_torso_roll_rad, b.m_torso_roll_rad, t);
    out.m_head_yaw_rad = lerpScalar(a.m_head_yaw_rad, b.m_head_yaw_rad, t);
    out.m_arm_l_pitch_rad = lerpScalar(a.m_arm_l_pitch_rad, b.m_arm_l_pitch_rad, t);
    out.m_arm_r_pitch_rad = lerpScalar(a.m_arm_r_pitch_rad, b.m_arm_r_pitch_rad, t);
    out.m_arm_l_spread_rad = lerpScalar(a.m_arm_l_spread_rad, b.m_arm_l_spread_rad, t);
    out.m_arm_r_spread_rad = lerpScalar(a.m_arm_r_spread_rad, b.m_arm_r_spread_rad, t);
    out.m_elbow_l_flex_rad = lerpScalar(a.m_elbow_l_flex_rad, b.m_elbow_l_flex_rad, t);
    out.m_elbow_r_flex_rad = lerpScalar(a.m_elbow_r_flex_rad, b.m_elbow_r_flex_rad, t);
    out.m_hip_l_flex_rad = lerpScalar(a.m_hip_l_flex_rad, b.m_hip_l_flex_rad, t);
    out.m_hip_r_flex_rad = lerpScalar(a.m_hip_r_flex_rad, b.m_hip_r_flex_rad, t);
    out.m_knee_l_flex_rad = lerpScalar(a.m_knee_l_flex_rad, b.m_knee_l_flex_rad, t);
    out.m_knee_r_flex_rad = lerpScalar(a.m_knee_r_flex_rad, b.m_knee_r_flex_rad, t);
    out.m_wave_amp_rad = lerpScalar(a.m_wave_amp_rad, b.m_wave_amp_rad, t);
    out.m_upper_body_override = lerpScalar(a.m_upper_body_override, b.m_upper_body_override, t);
    return out;
}
} // namespace detail

// Presets listos para componer o derivar nuevos movimientos en el Motion Graph.
inline VG_MotionState vg_makeMotionPreset(int preset_idx, const VG_Vec2& pos = VG_Vec2(80.0f, 80.0f)) {
    VG_MotionState st{};
    st.m_editor_pos = pos;
    switch (preset_idx) {
        case 0: // Stand
            st.m_name = "Stand";
            st.m_behavior = VG_RagdollBehavior::StandBalance;
            st.m_duration_sec = 1.2f;
            st.m_walk_speed_mps = 0.0f;
            break;
        case 1: // Walk
            st.m_name = "Walk";
            st.m_behavior = VG_RagdollBehavior::WalkCycle;
            st.m_duration_sec = 2.4f;
            st.m_walk_speed_mps = 1.25f;
            break;
        case 2: // Jog / Fast Walk
            st.m_name = "Jog";
            st.m_behavior = VG_RagdollBehavior::WalkCycle;
            st.m_duration_sec = 2.0f;
            st.m_walk_speed_mps = 1.85f;
            st.m_pose_mods.m_stride_scale = 1.20f;
            st.m_pose_mods.m_cadence_scale = 1.15f;
            st.m_pose_mods.m_torso_pitch_rad = 0.14f;
            st.m_pose_mods.m_elbow_l_flex_rad = 0.95f;
            st.m_pose_mods.m_elbow_r_flex_rad = 0.95f;
            break;
        case 3: // Sneak (Crouch Walk)
            st.m_name = "Sneak";
            st.m_behavior = VG_RagdollBehavior::WalkCycle;
            st.m_duration_sec = 2.4f;
            st.m_walk_speed_mps = 0.72f;
            st.m_pose_mods.m_crouch_m = 0.18f;
            st.m_pose_mods.m_stride_scale = 0.78f;
            st.m_pose_mods.m_cadence_scale = 0.90f;
            st.m_pose_mods.m_torso_pitch_rad = 0.24f;
            break;
        case 4: // Guard Walk (Brazos en guardia + marcha)
            st.m_name = "Guard Walk";
            st.m_behavior = VG_RagdollBehavior::WalkCycle;
            st.m_duration_sec = 2.0f;
            st.m_walk_speed_mps = 1.05f;
            st.m_pose_mods.m_torso_pitch_rad = 0.10f;
            st.m_pose_mods.m_upper_body_override = 0.90f;
            st.m_pose_mods.m_arm_l_pitch_rad = -0.85f;
            st.m_pose_mods.m_arm_r_pitch_rad = -0.75f;
            st.m_pose_mods.m_arm_l_spread_rad = 0.18f;
            st.m_pose_mods.m_arm_r_spread_rad = 0.18f;
            st.m_pose_mods.m_elbow_l_flex_rad = 1.45f;
            st.m_pose_mods.m_elbow_r_flex_rad = 1.55f;
            break;
        case 5: // Wave / Salute (con oscilación animada)
            st.m_name = "Wave";
            st.m_behavior = VG_RagdollBehavior::StandBalance;
            st.m_duration_sec = 2.0f;
            st.m_walk_speed_mps = 0.0f;
            st.m_pose_mods.m_upper_body_override = 1.0f;
            st.m_pose_mods.m_arm_r_pitch_rad = -2.25f;
            st.m_pose_mods.m_arm_r_spread_rad = 0.55f;
            st.m_pose_mods.m_elbow_r_flex_rad = 0.72f;
            st.m_pose_mods.m_wave_amp_rad = 0.42f;
            st.m_pose_mods.m_head_yaw_rad = -0.18f;
            break;
        case 6: // Turn 90 deg Walk
            st.m_name = "Turn 90";
            st.m_behavior = VG_RagdollBehavior::WalkCycle;
            st.m_duration_sec = 2.0f;
            st.m_walk_speed_mps = 1.15f;
            st.m_facing_yaw_deg = 90.0f;
            break;
        case 7: // Shove / Hit Reaction
            st.m_name = "Shove Hit";
            st.m_behavior = VG_RagdollBehavior::ImpactBrace;
            st.m_duration_sec = 1.6f;
            st.m_walk_speed_mps = 0.0f;
            st.m_entry_impulse = VG_Vec3(4.0f, 0.25f, 0.8f);
            break;
        case 8: // Limp Ragdoll
            st.m_name = "Limp Ragdoll";
            st.m_behavior = VG_RagdollBehavior::Passive;
            st.m_duration_sec = 1.8f;
            st.m_walk_speed_mps = 0.0f;
            break;
        case 9: // Sit (Sentarse)
            st.m_name = "Sit";
            st.m_behavior = VG_RagdollBehavior::StandBalance;
            st.m_duration_sec = 2.5f;
            st.m_walk_speed_mps = 0.0f;
            st.m_pose_mods.m_pelvis_y_offset_m = -0.44f;
            st.m_pose_mods.m_hip_l_flex_rad = 1.48f;
            st.m_pose_mods.m_hip_r_flex_rad = 1.48f;
            st.m_pose_mods.m_knee_l_flex_rad = 1.52f;
            st.m_pose_mods.m_knee_r_flex_rad = 1.52f;
            st.m_pose_mods.m_torso_pitch_rad = 0.12f;
            st.m_pose_mods.m_upper_body_override = 0.85f;
            st.m_pose_mods.m_arm_l_pitch_rad = -0.55f;
            st.m_pose_mods.m_arm_r_pitch_rad = -0.55f;
            st.m_pose_mods.m_elbow_l_flex_rad = 0.70f;
            st.m_pose_mods.m_elbow_r_flex_rad = 0.70f;
            break;
        case 10: // Lie Down (Tumbarse)
            st.m_name = "Lie Down";
            st.m_behavior = VG_RagdollBehavior::StandBalance;
            st.m_duration_sec = 2.5f;
            st.m_walk_speed_mps = 0.0f;
            st.m_pose_mods.m_pelvis_y_offset_m = -0.78f;
            st.m_pose_mods.m_torso_pitch_rad = -1.42f;
            st.m_pose_mods.m_hip_l_flex_rad = 0.08f;
            st.m_pose_mods.m_hip_r_flex_rad = 0.08f;
            st.m_pose_mods.m_knee_l_flex_rad = 0.12f;
            st.m_pose_mods.m_knee_r_flex_rad = 0.12f;
            st.m_pose_mods.m_upper_body_override = 0.90f;
            st.m_pose_mods.m_arm_l_spread_rad = 0.35f;
            st.m_pose_mods.m_arm_r_spread_rad = 0.35f;
            break;
        case 11: // Jump (Saltar)
            st.m_name = "Jump";
            st.m_behavior = VG_RagdollBehavior::StandBalance;
            st.m_duration_sec = 1.1f;
            st.m_walk_speed_mps = 0.0f;
            st.m_entry_impulse = VG_Vec3(0.0f, 4.4f, 0.35f);
            st.m_pose_mods.m_hip_l_flex_rad = 0.55f;
            st.m_pose_mods.m_hip_r_flex_rad = 0.55f;
            st.m_pose_mods.m_knee_l_flex_rad = 0.85f;
            st.m_pose_mods.m_knee_r_flex_rad = 0.85f;
            st.m_pose_mods.m_upper_body_override = 1.0f;
            st.m_pose_mods.m_arm_l_pitch_rad = -1.75f;
            st.m_pose_mods.m_arm_r_pitch_rad = -1.75f;
            st.m_pose_mods.m_elbow_l_flex_rad = 0.45f;
            st.m_pose_mods.m_elbow_r_flex_rad = 0.45f;
            break;
        case 12: // Crouch Idle (Agachado en reposo)
            st.m_name = "Crouch Idle";
            st.m_behavior = VG_RagdollBehavior::StandBalance;
            st.m_duration_sec = 2.0f;
            st.m_walk_speed_mps = 0.0f;
            st.m_pose_mods.m_crouch_m = 0.24f;
            st.m_pose_mods.m_torso_pitch_rad = 0.25f;
            st.m_pose_mods.m_upper_body_override = 0.55f;
            st.m_pose_mods.m_elbow_l_flex_rad = 0.55f;
            st.m_pose_mods.m_elbow_r_flex_rad = 0.55f;
            break;
        default: // Cheer (Brazos arriba / Celebrar)
            st.m_name = "Cheer";
            st.m_behavior = VG_RagdollBehavior::StandBalance;
            st.m_duration_sec = 1.8f;
            st.m_walk_speed_mps = 0.0f;
            st.m_pose_mods.m_upper_body_override = 1.0f;
            st.m_pose_mods.m_arm_l_pitch_rad = -2.45f;
            st.m_pose_mods.m_arm_r_pitch_rad = -2.45f;
            st.m_pose_mods.m_arm_l_spread_rad = 0.42f;
            st.m_pose_mods.m_arm_r_spread_rad = 0.42f;
            st.m_pose_mods.m_elbow_l_flex_rad = 0.25f;
            st.m_pose_mods.m_elbow_r_flex_rad = 0.25f;
            break;
    }
    return st;
}

// Grafo de estados físicos (Motion Graph) puro C++20 para coreografiar, mezclar y derivar animaciones.
// Cero asignaciones dinámicas dentro de evaluate().
class VG_MotionGraph {
public:
    std::vector<VG_MotionState> m_states;
    std::vector<VG_MotionTransition> m_transitions;
    VG_Index m_entry_state_id = 0;
    VG_Index m_next_id = 1;

    // Estado de ejecución en tiempo real
    bool m_enabled = false;
    bool m_finished = false;
    VG_Index m_current_state_id = 0;
    VG_Index m_prev_state_id = 0;
    VG_Real m_state_time_sec = 0.0f;
    VG_Real m_total_time_sec = 0.0f;
    VG_Real m_blend_elapsed_sec = 0.0f;
    VG_Real m_blend_duration_sec = 0.0f;
    bool m_entry_applied = false;
    VG_Index m_pending_manual_to_id = 0;

    void clear() {
        m_states.clear();
        m_transitions.clear();
        m_entry_state_id = 0;
        m_next_id = 1;
        resetRuntime();
    }

    bool empty() const { return m_states.empty(); }

    VG_MotionState* findState(VG_Index id) {
        for (VG_MotionState& st : m_states) {
            if (st.m_id == id) return &st;
        }
        return nullptr;
    }

    const VG_MotionState* findState(VG_Index id) const {
        for (const VG_MotionState& st : m_states) {
            if (st.m_id == id) return &st;
        }
        return nullptr;
    }

    VG_Index addState(VG_MotionState st) {
        st.m_id = m_next_id++;
        if (m_states.empty() || m_entry_state_id == 0) {
            m_entry_state_id = st.m_id;
        }
        m_states.push_back(std::move(st));
        return m_states.back().m_id;
    }

    bool removeState(VG_Index id) {
        const auto it = std::find_if(m_states.begin(), m_states.end(), [id](const VG_MotionState& s) {
            return s.m_id == id;
        });
        if (it == m_states.end()) return false;
        m_states.erase(it);
        m_transitions.erase(
            std::remove_if(m_transitions.begin(), m_transitions.end(), [id](const VG_MotionTransition& tr) {
                return tr.m_from_id == id || tr.m_to_id == id;
            }),
            m_transitions.end()
        );
        if (m_entry_state_id == id) {
            m_entry_state_id = m_states.empty() ? 0 : m_states.front().m_id;
        }
        if (m_current_state_id == id) {
            m_current_state_id = m_entry_state_id;
            m_state_time_sec = 0.0f;
        }
        if (m_prev_state_id == id) {
            m_prev_state_id = 0;
            m_blend_duration_sec = 0.0f;
        }
        return true;
    }

    VG_Index duplicateState(VG_Index src_id, const std::string& new_name = "") {
        const VG_MotionState* src = findState(src_id);
        if (src == nullptr) return 0;
        VG_MotionState copy = *src;
        copy.m_name = new_name.empty() ? (src->m_name + " Copy") : new_name;
        copy.m_editor_pos += VG_Vec2(36.0f, 96.0f);
        return addState(std::move(copy));
    }

    // Crea un nuevo movimiento componiendo tren inferior (locomoción) de lower_id + tren superior (postura/brazos) de upper_id.
    VG_Index createDerivedBlendedState(
        VG_Index lower_id,
        VG_Index upper_id,
        VG_Real upper_weight,
        const std::string& new_name = ""
    ) {
        const VG_MotionState* low = findState(lower_id);
        const VG_MotionState* up = findState(upper_id);
        if (low == nullptr || up == nullptr) return 0;

        const VG_Real w = std::clamp(upper_weight, 0.0f, 1.0f);
        VG_MotionState out = *low;
        out.m_name = new_name.empty() ? (low->m_name + " + " + up->m_name) : new_name;
        out.m_editor_pos = 0.5f * (low->m_editor_pos + up->m_editor_pos) + VG_Vec2(0.0f, 105.0f);

        // Conservar locomoción inferior de low y mezclar tronco/cabeza/brazos desde up
        out.m_pose_mods.m_torso_pitch_rad = detail::lerpScalar(low->m_pose_mods.m_torso_pitch_rad, up->m_pose_mods.m_torso_pitch_rad, w);
        out.m_pose_mods.m_torso_roll_rad = detail::lerpScalar(low->m_pose_mods.m_torso_roll_rad, up->m_pose_mods.m_torso_roll_rad, w);
        out.m_pose_mods.m_head_yaw_rad = detail::lerpScalar(low->m_pose_mods.m_head_yaw_rad, up->m_pose_mods.m_head_yaw_rad, w);
        out.m_pose_mods.m_arm_l_pitch_rad = detail::lerpScalar(low->m_pose_mods.m_arm_l_pitch_rad, up->m_pose_mods.m_arm_l_pitch_rad, w);
        out.m_pose_mods.m_arm_r_pitch_rad = detail::lerpScalar(low->m_pose_mods.m_arm_r_pitch_rad, up->m_pose_mods.m_arm_r_pitch_rad, w);
        out.m_pose_mods.m_arm_l_spread_rad = detail::lerpScalar(low->m_pose_mods.m_arm_l_spread_rad, up->m_pose_mods.m_arm_l_spread_rad, w);
        out.m_pose_mods.m_arm_r_spread_rad = detail::lerpScalar(low->m_pose_mods.m_arm_r_spread_rad, up->m_pose_mods.m_arm_r_spread_rad, w);
        out.m_pose_mods.m_elbow_l_flex_rad = detail::lerpScalar(low->m_pose_mods.m_elbow_l_flex_rad, up->m_pose_mods.m_elbow_l_flex_rad, w);
        out.m_pose_mods.m_elbow_r_flex_rad = detail::lerpScalar(low->m_pose_mods.m_elbow_r_flex_rad, up->m_pose_mods.m_elbow_r_flex_rad, w);
        out.m_pose_mods.m_upper_body_override = std::max(
            low->m_pose_mods.m_upper_body_override,
            std::clamp(up->m_pose_mods.m_upper_body_override * w, 0.0f, 1.0f)
        );
        return addState(std::move(out));
    }

    bool addTransition(
        VG_Index from_id,
        VG_Index to_id,
        VG_MotionCondition condition = VG_MotionCondition::AfterDuration,
        VG_Real blend_sec = 0.30f,
        VG_Real threshold = 0.45f
    ) {
        if (from_id == 0 || to_id == 0 || from_id == to_id) return false;
        if (findState(from_id) == nullptr || findState(to_id) == nullptr) return false;
        for (VG_MotionTransition& tr : m_transitions) {
            if (tr.m_from_id == from_id && tr.m_to_id == to_id && tr.m_condition == condition) {
                tr.m_blend_sec = std::clamp(blend_sec, 0.0f, 5.0f);
                tr.m_threshold = threshold;
                return true;
            }
        }
        VG_MotionTransition tr{};
        tr.m_from_id = from_id;
        tr.m_to_id = to_id;
        tr.m_condition = condition;
        tr.m_blend_sec = std::clamp(blend_sec, 0.0f, 5.0f);
        tr.m_threshold = threshold;
        m_transitions.push_back(tr);
        return true;
    }

    bool removeTransition(VG_Size idx) {
        if (idx >= m_transitions.size()) return false;
        m_transitions.erase(m_transitions.begin() + static_cast<std::ptrdiff_t>(idx));
        return true;
    }

    void triggerManual(VG_Index to_state_id) {
        m_pending_manual_to_id = to_state_id;
    }

    void resetRuntime() {
        m_finished = false;
        m_current_state_id = m_entry_state_id;
        m_prev_state_id = 0;
        m_state_time_sec = 0.0f;
        m_total_time_sec = 0.0f;
        m_blend_elapsed_sec = 0.0f;
        m_blend_duration_sec = 0.0f;
        m_entry_applied = false;
        m_pending_manual_to_id = 0;
    }

    VG_Real totalSequenceDurationSec() const {
        if (m_states.empty() || m_entry_state_id == 0) return 0.0f;
        VG_Real total = 0.0f;
        VG_Index cur = m_entry_state_id;
        for (VG_Size guard = 0; guard < m_states.size(); ++guard) {
            const VG_MotionState* st = findState(cur);
            if (st == nullptr) break;
            total += std::max(0.1f, st->m_duration_sec);
            if (st->m_loop) break;
            VG_Index next_id = 0;
            for (const VG_MotionTransition& tr : m_transitions) {
                if (tr.m_from_id == cur && tr.m_condition == VG_MotionCondition::AfterDuration) {
                    next_id = tr.m_to_id;
                    break;
                }
            }
            if (next_id == 0 || next_id == cur) break;
            cur = next_id;
        }
        return total;
    }

    void buildDefaultShowcaseGraph() {
        clear();
        const VG_Index s_stand = addState(vg_makeMotionPreset(0, {50.0f, 90.0f}));
        const VG_Index s_walk  = addState(vg_makeMotionPreset(1, {270.0f, 90.0f}));
        const VG_Index s_guard = addState(vg_makeMotionPreset(4, {490.0f, 90.0f}));
        const VG_Index s_shove = addState(vg_makeMotionPreset(7, {710.0f, 90.0f}));
        m_entry_state_id = s_stand;
        addTransition(s_stand, s_walk,  VG_MotionCondition::AfterDuration, 0.30f);
        addTransition(s_walk,  s_guard, VG_MotionCondition::AfterDuration, 0.35f);
        addTransition(s_guard, s_shove, VG_MotionCondition::AfterDuration, 0.15f);
        resetRuntime();
    }

    // Demo de patrulla en cuadrado: 4x (caminar 3s + giro 90 deg izquierda), parar, agacharse y caminar agachado 3s.
    void buildSquarePatrolDemoGraph() {
        clear();
        auto makeWalkLeg = [](const char* name, VG_Real yaw_deg, const VG_Vec2& pos) {
            VG_MotionState st = vg_makeMotionPreset(1, pos);
            st.m_name = name;
            st.m_duration_sec = 3.0f;
            st.m_walk_speed_mps = 1.20f;
            st.m_facing_yaw_deg = yaw_deg;
            return st;
        };

        const VG_Index s_w1 = addState(makeWalkLeg("Walk 1 (Fwd)",    0.0f,   {40.0f,  55.0f}));
        const VG_Index s_w2 = addState(makeWalkLeg("Walk 2 (L 90)",   90.0f,  {250.0f, 55.0f}));
        const VG_Index s_w3 = addState(makeWalkLeg("Walk 3 (L 180)",  180.0f, {460.0f, 55.0f}));
        const VG_Index s_w4 = addState(makeWalkLeg("Walk 4 (L 270)", -90.0f,  {670.0f, 55.0f}));

        VG_MotionState st_stop = vg_makeMotionPreset(0, {140.0f, 185.0f});
        st_stop.m_name = "Stop";
        st_stop.m_duration_sec = 1.0f;
        st_stop.m_facing_yaw_deg = -90.0f;
        const VG_Index s_stop = addState(std::move(st_stop));

        VG_MotionState st_crouch = vg_makeMotionPreset(0, {360.0f, 185.0f});
        st_crouch.m_name = "Crouch";
        st_crouch.m_duration_sec = 1.0f;
        st_crouch.m_facing_yaw_deg = -90.0f;
        st_crouch.m_pose_mods.m_crouch_m = 0.20f;
        st_crouch.m_pose_mods.m_torso_pitch_rad = 0.22f;
        const VG_Index s_crouch = addState(std::move(st_crouch));

        VG_MotionState st_sneak = vg_makeMotionPreset(3, {580.0f, 185.0f});
        st_sneak.m_name = "Crouch Walk";
        st_sneak.m_duration_sec = 3.0f;
        st_sneak.m_walk_speed_mps = 0.78f;
        st_sneak.m_facing_yaw_deg = -90.0f;
        st_sneak.m_pose_mods.m_crouch_m = 0.18f;
        const VG_Index s_sneak = addState(std::move(st_sneak));

        m_entry_state_id = s_w1;
        addTransition(s_w1,     s_w2,     VG_MotionCondition::AfterDuration, 0.45f);
        addTransition(s_w2,     s_w3,     VG_MotionCondition::AfterDuration, 0.45f);
        addTransition(s_w3,     s_w4,     VG_MotionCondition::AfterDuration, 0.45f);
        addTransition(s_w4,     s_stop,   VG_MotionCondition::AfterDuration, 0.35f);
        addTransition(s_stop,   s_crouch, VG_MotionCondition::AfterDuration, 0.40f);
        addTransition(s_crouch, s_sneak,  VG_MotionCondition::AfterDuration, 0.30f);
        resetRuntime();
    }

    // Evalúa el grafo un paso dt_sec sin asignaciones dinámicas y aplica parámetros/blending a ctrl.
    void evaluate(
        VG_Real dt_sec,
        VG_RigidBodySystem& bodies,
        const VG_BiomechRigBinding& binding,
        VG_ActiveRagdollController& ctrl,
        VG_Vec3& gravity_inout
    ) {
        if (!m_enabled || m_states.empty()) return;

        if (m_current_state_id == 0) {
            m_current_state_id = m_entry_state_id;
        }
        const VG_MotionState* curr = findState(m_current_state_id);
        if (curr == nullptr) {
            m_current_state_id = m_states.front().m_id;
            curr = &m_states.front();
        }

        auto applyStateEntryEffects = [&](const VG_MotionState& st) {
            if (st.m_use_gravity_override &&
                std::isfinite(st.m_gravity_override.x) &&
                std::isfinite(st.m_gravity_override.y) &&
                std::isfinite(st.m_gravity_override.z)) {
                gravity_inout = st.m_gravity_override;
                bodies.wakeAll();
            }
            const VG_Real imp_len = glm::length(st.m_entry_impulse);
            if (std::isfinite(imp_len) && imp_len > 1e-4f && binding.m_active && !binding.m_bone_to_rigid.empty()) {
                const VG_Size idx = (ctrl.m_chest_bone >= 0 && static_cast<VG_Size>(ctrl.m_chest_bone) < binding.m_bone_to_rigid.size())
                    ? static_cast<VG_Size>(ctrl.m_chest_bone)
                    : std::min<VG_Size>(2, binding.m_bone_to_rigid.size() - 1);
                const VG_Index rb = binding.m_bone_to_rigid[idx];
                if (rb < bodies.size() && bodies.m_inv_masses[rb] > 0.0f) {
                    bodies.wakeAll();
                    bodies.m_linear_velocities[rb] += st.m_entry_impulse;
                    if (ctrl.m_pelvis_bone >= 0 && static_cast<VG_Size>(ctrl.m_pelvis_bone) < binding.m_bone_to_rigid.size()) {
                        const VG_Index prb = binding.m_bone_to_rigid[static_cast<VG_Size>(ctrl.m_pelvis_bone)];
                        if (prb < bodies.size() && bodies.m_inv_masses[prb] > 0.0f) {
                            bodies.m_linear_velocities[prb] += st.m_entry_impulse * 0.45f;
                        }
                    }
                    ctrl.notifyImpact(st.m_entry_impulse, std::clamp(imp_len / 4.5f, 0.25f, 1.0f));
                    if (imp_len > 2.8f) {
                        const VG_Real drop = std::clamp((imp_len - 2.5f) * 0.35f, 0.2f, 0.85f);
                        ctrl.m_balance_health = std::max(0.0f, ctrl.m_balance_health - drop);
                    }
                }
            }
        };

        if (!m_entry_applied) {
            m_entry_applied = true;
            applyStateEntryEffects(*curr);
        }

        const VG_Real safe_dt = (std::isfinite(dt_sec) && dt_sec > 0.0f) ? dt_sec : 0.0f;
        m_state_time_sec += safe_dt;
        m_total_time_sec += safe_dt;
        if (m_blend_duration_sec > 1e-5f) {
            m_blend_elapsed_sec = std::min(m_blend_duration_sec, m_blend_elapsed_sec + safe_dt);
        }

        // Medir velocidad de pecho para transiciones OnImpact
        VG_Real chest_speed = 0.0f;
        if (binding.m_active && ctrl.m_chest_bone >= 0 &&
            static_cast<VG_Size>(ctrl.m_chest_bone) < binding.m_bone_to_rigid.size()) {
            const VG_Index crb = binding.m_bone_to_rigid[static_cast<VG_Size>(ctrl.m_chest_bone)];
            if (crb < bodies.size()) {
                chest_speed = glm::length(bodies.m_linear_velocities[crb]);
            }
        }

        // Evaluar transiciones salientes del estado actual
        const VG_MotionTransition* fired_tr = nullptr;
        bool has_after_duration = false;
        for (const VG_MotionTransition& tr : m_transitions) {
            if (tr.m_from_id != curr->m_id) continue;
            if (tr.m_condition == VG_MotionCondition::AfterDuration) {
                has_after_duration = true;
                if (!curr->m_loop && m_state_time_sec >= std::max(0.05f, curr->m_duration_sec)) {
                    fired_tr = &tr;
                    break;
                }
            } else if (tr.m_condition == VG_MotionCondition::OnBalanceLost) {
                if (ctrl.m_balance_health < tr.m_threshold) {
                    fired_tr = &tr;
                    break;
                }
            } else if (tr.m_condition == VG_MotionCondition::OnImpact) {
                if (chest_speed > tr.m_threshold) {
                    fired_tr = &tr;
                    break;
                }
            } else if (tr.m_condition == VG_MotionCondition::Manual) {
                if (m_pending_manual_to_id == tr.m_to_id) {
                    fired_tr = &tr;
                    m_pending_manual_to_id = 0;
                    break;
                }
            }
        }

        if (fired_tr != nullptr) {
            const VG_MotionState* next_st = findState(fired_tr->m_to_id);
            if (next_st != nullptr) {
                m_prev_state_id = curr->m_id;
                m_current_state_id = next_st->m_id;
                m_state_time_sec = 0.0f;
                m_blend_elapsed_sec = 0.0f;
                m_blend_duration_sec = std::max(0.0f, fired_tr->m_blend_sec);
                curr = next_st;
                applyStateEntryEffects(*curr);
                if (curr->m_behavior != VG_RagdollBehavior::Passive) {
                    bodies.wakeAll();
                }
            }
        } else if (!curr->m_loop && !has_after_duration && m_state_time_sec >= std::max(0.05f, curr->m_duration_sec)) {
            m_finished = true;
        }

        // Aplicar estado actual (con cross-fade smoothstep si hay transición activa)
        const VG_MotionState* prev = (m_prev_state_id != 0) ? findState(m_prev_state_id) : nullptr;
        VG_Real alpha = 1.0f;
        if (prev != nullptr && m_blend_duration_sec > 1e-5f && m_blend_elapsed_sec < m_blend_duration_sec) {
            const VG_Real u = std::clamp(m_blend_elapsed_sec / m_blend_duration_sec, 0.0f, 1.0f);
            alpha = u * u * (3.0f - 2.0f * u);
        }

        ctrl.m_behavior = curr->m_behavior;
        if (prev != nullptr && alpha < 0.999f) {
            ctrl.m_walk_speed_mps = detail::lerpScalar(prev->m_walk_speed_mps, curr->m_walk_speed_mps, alpha);
            ctrl.m_facing_yaw_rad = glm::radians(detail::lerpAngleDeg(prev->m_facing_yaw_deg, curr->m_facing_yaw_deg, alpha));
            ctrl.m_motor_strength = detail::lerpScalar(prev->m_motor_strength, curr->m_motor_strength, alpha);
            ctrl.m_pose_mods = detail::lerpPoseModifiers(prev->m_pose_mods, curr->m_pose_mods, alpha);
        } else {
            ctrl.m_walk_speed_mps = curr->m_walk_speed_mps;
            ctrl.m_facing_yaw_rad = glm::radians(curr->m_facing_yaw_deg);
            ctrl.m_motor_strength = curr->m_motor_strength;
            ctrl.m_pose_mods = curr->m_pose_mods;
        }
    }
};

// Serialización JSON (.vggraph) locale-independent
inline bool vg_saveMotionGraphJson(const std::string& path, const VG_MotionGraph& graph) {
    std::ofstream out(path);
    if (!out.is_open()) return false;
    out.imbue(std::locale::classic());
    out << std::setprecision(7);
    auto sF = [](VG_Real v) -> VG_Real { return std::isfinite(v) ? v : 0.0f; };

    out << "{\n  \"format\": \"vg_motion_graph\",\n  \"version\": 1,\n";
    out << "  \"entry_state_id\": " << graph.m_entry_state_id << ",\n";
    out << "  \"states\": [\n";
    for (VG_Size i = 0; i < graph.m_states.size(); ++i) {
        const VG_MotionState& s = graph.m_states[i];
        const VG_RagdollPoseModifiers& p = s.m_pose_mods;
        out << "    {\"id\": " << s.m_id
            << ", \"name\": \"" << detail::skel_io::escapeJson(s.m_name) << "\""
            << ", \"behavior\": " << static_cast<unsigned int>(s.m_behavior)
            << ", \"duration\": " << sF(s.m_duration_sec)
            << ", \"loop\": " << (s.m_loop ? 1 : 0)
            << ", \"walk_speed\": " << sF(s.m_walk_speed_mps)
            << ", \"yaw_deg\": " << sF(s.m_facing_yaw_deg)
            << ", \"strength\": " << sF(s.m_motor_strength)
            << ", \"impulse\": [" << sF(s.m_entry_impulse.x) << ", " << sF(s.m_entry_impulse.y) << ", " << sF(s.m_entry_impulse.z) << "]"
            << ", \"use_grav\": " << (s.m_use_gravity_override ? 1 : 0)
            << ", \"grav\": [" << sF(s.m_gravity_override.x) << ", " << sF(s.m_gravity_override.y) << ", " << sF(s.m_gravity_override.z) << "]"
            << ", \"crouch\": " << sF(p.m_crouch_m)
            << ", \"pel_y\": " << sF(p.m_pelvis_y_offset_m)
            << ", \"stride\": " << sF(p.m_stride_scale)
            << ", \"cadence\": " << sF(p.m_cadence_scale)
            << ", \"torso_p\": " << sF(p.m_torso_pitch_rad)
            << ", \"torso_r\": " << sF(p.m_torso_roll_rad)
            << ", \"head_y\": " << sF(p.m_head_yaw_rad)
            << ", \"arm_lp\": " << sF(p.m_arm_l_pitch_rad)
            << ", \"arm_rp\": " << sF(p.m_arm_r_pitch_rad)
            << ", \"arm_ls\": " << sF(p.m_arm_l_spread_rad)
            << ", \"arm_rs\": " << sF(p.m_arm_r_spread_rad)
            << ", \"elb_l\": " << sF(p.m_elbow_l_flex_rad)
            << ", \"elb_r\": " << sF(p.m_elbow_r_flex_rad)
            << ", \"hip_l\": " << sF(p.m_hip_l_flex_rad)
            << ", \"hip_r\": " << sF(p.m_hip_r_flex_rad)
            << ", \"knee_l\": " << sF(p.m_knee_l_flex_rad)
            << ", \"knee_r\": " << sF(p.m_knee_r_flex_rad)
            << ", \"wave\": " << sF(p.m_wave_amp_rad)
            << ", \"ub_ov\": " << sF(p.m_upper_body_override)
            << ", \"pos\": [" << sF(s.m_editor_pos.x) << ", " << sF(s.m_editor_pos.y) << ", 0]}"
            << ((i + 1 < graph.m_states.size()) ? "," : "") << "\n";
    }
    out << "  ],\n  \"transitions\": [\n";
    for (VG_Size i = 0; i < graph.m_transitions.size(); ++i) {
        const VG_MotionTransition& tr = graph.m_transitions[i];
        out << "    {\"from\": " << tr.m_from_id
            << ", \"to\": " << tr.m_to_id
            << ", \"cond\": " << static_cast<unsigned int>(tr.m_condition)
            << ", \"blend\": " << sF(tr.m_blend_sec)
            << ", \"thresh\": " << sF(tr.m_threshold) << "}"
            << ((i + 1 < graph.m_transitions.size()) ? "," : "") << "\n";
    }
    out << "  ]\n}\n";
    return out.good();
}

inline bool vg_loadMotionGraphJson(const std::string& path, VG_MotionGraph& out_graph) {
    std::ifstream in(path);
    if (!in.is_open()) return false;
    std::ostringstream ss;
    ss << in.rdbuf();
    const std::string text = ss.str();

    std::string states_sec;
    if (!detail::skel_io::extractArraySection(text, "states", states_sec)) {
        return false;
    }

    VG_MotionGraph tmp;
    VG_Index entry_id = 0;
    detail::skel_io::extractUint(text, "entry_state_id", entry_id);

    VG_Index max_id = 0;
    detail::skel_io::forEachObjectInArray(states_sec, [&](const std::string& obj) {
        VG_MotionState st{};
        if (!detail::skel_io::extractUint(obj, "id", st.m_id) || st.m_id == 0) return;
        st.m_name = detail::skel_io::extractString(obj, "name");
        if (st.m_name.empty()) st.m_name = "State_" + std::to_string(st.m_id);
        VG_Index beh = 1;
        detail::skel_io::extractUint(obj, "behavior", beh);
        st.m_behavior = static_cast<VG_RagdollBehavior>(std::min<VG_Index>(beh, 3));
        st.m_duration_sec = std::clamp(detail::skel_io::extractFloat(obj, "duration", 2.0f), 0.05f, 120.0f);
        VG_Index lp = 0;
        detail::skel_io::extractUint(obj, "loop", lp);
        st.m_loop = (lp != 0);
        st.m_walk_speed_mps = std::clamp(detail::skel_io::extractFloat(obj, "walk_speed", 1.25f), -2.4f, 2.4f);
        st.m_facing_yaw_deg = detail::skel_io::extractFloat(obj, "yaw_deg", 0.0f);
        st.m_motor_strength = std::clamp(detail::skel_io::extractFloat(obj, "strength", 1.0f), 0.0f, 2.0f);
        st.m_entry_impulse = detail::skel_io::extractVec3(obj, "impulse", VG_Vec3(0.0f));
        VG_Index ug = 0;
        detail::skel_io::extractUint(obj, "use_grav", ug);
        st.m_use_gravity_override = (ug != 0);
        st.m_gravity_override = detail::skel_io::extractVec3(obj, "grav", VG_Vec3(0.0f, -9.81f, 0.0f));

        VG_RagdollPoseModifiers& p = st.m_pose_mods;
        p.m_crouch_m = detail::skel_io::extractFloat(obj, "crouch", 0.0f);
        p.m_pelvis_y_offset_m = detail::skel_io::extractFloat(obj, "pel_y", 0.0f);
        p.m_stride_scale = detail::skel_io::extractFloat(obj, "stride", 1.0f);
        p.m_cadence_scale = detail::skel_io::extractFloat(obj, "cadence", 1.0f);
        p.m_torso_pitch_rad = detail::skel_io::extractFloat(obj, "torso_p", 0.0f);
        p.m_torso_roll_rad = detail::skel_io::extractFloat(obj, "torso_r", 0.0f);
        p.m_head_yaw_rad = detail::skel_io::extractFloat(obj, "head_y", 0.0f);
        p.m_arm_l_pitch_rad = detail::skel_io::extractFloat(obj, "arm_lp", 0.0f);
        p.m_arm_r_pitch_rad = detail::skel_io::extractFloat(obj, "arm_rp", 0.0f);
        p.m_arm_l_spread_rad = detail::skel_io::extractFloat(obj, "arm_ls", 0.0f);
        p.m_arm_r_spread_rad = detail::skel_io::extractFloat(obj, "arm_rs", 0.0f);
        p.m_elbow_l_flex_rad = detail::skel_io::extractFloat(obj, "elb_l", 0.0f);
        p.m_elbow_r_flex_rad = detail::skel_io::extractFloat(obj, "elb_r", 0.0f);
        p.m_hip_l_flex_rad = detail::skel_io::extractFloat(obj, "hip_l", 0.0f);
        p.m_hip_r_flex_rad = detail::skel_io::extractFloat(obj, "hip_r", 0.0f);
        p.m_knee_l_flex_rad = detail::skel_io::extractFloat(obj, "knee_l", 0.0f);
        p.m_knee_r_flex_rad = detail::skel_io::extractFloat(obj, "knee_r", 0.0f);
        p.m_wave_amp_rad = detail::skel_io::extractFloat(obj, "wave", 0.0f);
        p.m_upper_body_override = detail::skel_io::extractFloat(obj, "ub_ov", 0.0f);

        const VG_Vec3 pos3 = detail::skel_io::extractVec3(obj, "pos", VG_Vec3(80.0f, 80.0f, 0.0f));
        st.m_editor_pos = VG_Vec2(pos3.x, pos3.y);

        max_id = std::max(max_id, st.m_id);
        tmp.m_states.push_back(std::move(st));
    });

    if (tmp.m_states.empty()) return false;
    tmp.m_next_id = max_id + 1;
    tmp.m_entry_state_id = (tmp.findState(entry_id) != nullptr) ? entry_id : tmp.m_states.front().m_id;

    std::string tr_sec;
    if (detail::skel_io::extractArraySection(text, "transitions", tr_sec)) {
        detail::skel_io::forEachObjectInArray(tr_sec, [&](const std::string& obj) {
            VG_Index from_id = 0, to_id = 0, cond = 0;
            if (!detail::skel_io::extractUint(obj, "from", from_id) ||
                !detail::skel_io::extractUint(obj, "to", to_id)) {
                return;
            }
            detail::skel_io::extractUint(obj, "cond", cond);
            const VG_Real blend = detail::skel_io::extractFloat(obj, "blend", 0.30f);
            const VG_Real thresh = detail::skel_io::extractFloat(obj, "thresh", 0.45f);
            tmp.addTransition(
                from_id, to_id,
                static_cast<VG_MotionCondition>(std::min<VG_Index>(cond, 3)),
                blend, thresh
            );
        });
    }

    tmp.resetRuntime();
    out_graph = std::move(tmp);
    return true;
}

} // namespace vg
