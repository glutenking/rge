#pragma once

#include "vg/vg_biomechanics.hpp"
#include "vg/vg_motion_graph.hpp"
#include "vg/vg_particle_system.hpp"
#include "vg/vg_rigid_body.hpp"
#include "vg/vg_scene.hpp"
#include "vg/vg_types.hpp"

#include <glm/gtc/quaternion.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <string>
#include <vector>

namespace vg {

enum class VG_TriggerShape : uint8_t {
    Box    = 0,
    Sphere = 1
};

enum class VG_TriggerEventType : uint8_t {
    OnEnter = 0,
    OnStay  = 1,
    OnExit  = 2
};

enum class VG_TriggerAction : uint8_t {
    None                  = 0,
    Impulse               = 1,
    GravityChange         = 2,
    MotionGraphTransition = 3
};

struct VG_TriggerEvent {
    VG_Index m_trigger_id = 0;
    VG_TriggerEventType m_type = VG_TriggerEventType::OnEnter;
    int32_t m_subject_id = -1;
};

struct VG_TriggerVolume {
    static constexpr VG_Size VG_MAX_TRIGGER_SUBJECTS = 64;

    VG_Index m_id = 0;
    std::string m_name = "Trigger";
    bool m_enabled = true;
    bool m_one_shot = false;
    VG_TriggerShape m_shape = VG_TriggerShape::Box;

    VG_Vec3 m_position{0.0f, 1.0f, 0.0f};
    VG_Quat m_orientation{1.0f, 0.0f, 0.0f, 0.0f};
    VG_Vec3 m_half_extents{1.0f, 1.0f, 1.0f};
    VG_Real m_radius_m = 1.2f;

    VG_TriggerEventType m_fire_on = VG_TriggerEventType::OnEnter;
    VG_TriggerAction m_action = VG_TriggerAction::Impulse;
    VG_Vec3 m_vector{0.0f, 8.0f, 0.0f};
    VG_Index m_target_state_id = 0;

    // Fixed-capacity runtime tracking (zero dynamic allocations in evaluate())
    std::array<int32_t, VG_MAX_TRIGGER_SUBJECTS> m_prev_inside{};
    std::array<int32_t, VG_MAX_TRIGGER_SUBJECTS> m_curr_inside{};
    VG_Size m_prev_count = 0;
    VG_Size m_curr_count = 0;
    bool m_any_inside = false;
    bool m_triggered_once = false;

    void resetRuntime() noexcept {
        m_prev_count = 0;
        m_curr_count = 0;
        m_any_inside = false;
        m_triggered_once = false;
    }

    bool overlapsSphere(const VG_Vec3& center, VG_Real radius) const noexcept {
        const VG_Real q_len = glm::length(m_orientation);
        const VG_Quat q = (q_len > 1e-6f) ? (m_orientation / q_len) : VG_Quat{1.0f, 0.0f, 0.0f, 0.0f};
        const VG_Vec3 local = glm::conjugate(q) * (center - m_position);
        const VG_Real r = std::max(0.0f, radius);

        if (m_shape == VG_TriggerShape::Sphere) {
            const VG_Real sum_r = std::max(0.0f, m_radius_m) + r;
            return glm::dot(local, local) <= (sum_r * sum_r);
        }

        const VG_Vec3 he = glm::max(m_half_extents, VG_Vec3(0.0f));
        const VG_Vec3 clamped = glm::clamp(local, -he, he);
        const VG_Vec3 diff = local - clamped;
        return glm::dot(diff, diff) <= (r * r);
    }
};

class VG_TriggerSystem {
public:
    static constexpr int32_t VG_RAGDOLL_SUBJECT_ID = -2;
    static constexpr VG_Size VG_MIN_EVENT_CAPACITY = 256;

    std::vector<VG_TriggerVolume> m_triggers;
    std::vector<VG_TriggerEvent> m_last_events;
    VG_Index m_next_id = 1;

    VG_TriggerSystem() {
        m_last_events.reserve(VG_MIN_EVENT_CAPACITY);
    }

    VG_TriggerSystem(const VG_TriggerSystem& other)
        : m_triggers(other.m_triggers)
        , m_last_events(other.m_last_events)
        , m_next_id(other.m_next_id) {
        ensureEventCapacity();
    }

    VG_TriggerSystem& operator=(const VG_TriggerSystem& other) {
        if (this != &other) {
            m_triggers = other.m_triggers;
            m_last_events = other.m_last_events;
            m_next_id = other.m_next_id;
            ensureEventCapacity();
        }
        return *this;
    }

    VG_TriggerSystem(VG_TriggerSystem&&) noexcept = default;
    VG_TriggerSystem& operator=(VG_TriggerSystem&&) noexcept = default;

    VG_Index addTrigger(const VG_TriggerVolume& volume) {
        VG_TriggerVolume copy = volume;
        copy.m_id = m_next_id++;
        copy.resetRuntime();
        m_triggers.push_back(std::move(copy));
        ensureEventCapacity();
        return m_triggers.back().m_id;
    }

    VG_Index addTrigger(
        const std::string& name,
        const VG_Vec3& position = VG_Vec3(0.0f, 1.0f, 0.0f),
        VG_TriggerShape shape = VG_TriggerShape::Box,
        VG_TriggerAction action = VG_TriggerAction::Impulse
    ) {
        VG_TriggerVolume vol{};
        vol.m_name = name;
        vol.m_position = position;
        vol.m_shape = shape;
        vol.m_action = action;
        return addTrigger(vol);
    }

    bool removeTrigger(VG_Index id) {
        for (VG_Size i = 0; i < m_triggers.size(); ++i) {
            if (m_triggers[i].m_id == id) {
                m_triggers.erase(m_triggers.begin() + static_cast<std::ptrdiff_t>(i));
                return true;
            }
        }
        return false;
    }

    VG_TriggerVolume* findTrigger(VG_Index id) noexcept {
        for (VG_TriggerVolume& t : m_triggers) {
            if (t.m_id == id) {
                return &t;
            }
        }
        return nullptr;
    }

    const VG_TriggerVolume* findTrigger(VG_Index id) const noexcept {
        for (const VG_TriggerVolume& t : m_triggers) {
            if (t.m_id == id) {
                return &t;
            }
        }
        return nullptr;
    }

    void clear() {
        m_triggers.clear();
        m_last_events.clear();
        m_next_id = 1;
    }

    void resetRuntime() {
        for (VG_TriggerVolume& t : m_triggers) {
            t.resetRuntime();
        }
        m_last_events.clear();
        ensureEventCapacity();
    }

    // Evaluates all triggers without any dynamic heap allocations.
    void evaluate(
        VG_RigidBodySystem& bodies,
        const VG_BiomechRigBinding* biomech_binding,
        VG_MotionGraph* motion_graph,
        VG_Vec3& gravity_inout,
        VG_ParticleSystem* particles = nullptr,
        const VG_Scene* scene = nullptr
    ) {
        m_last_events.clear();
        if (m_triggers.empty()) {
            return;
        }

        const VG_Size body_count = bodies.size();
        const bool has_ragdoll =
            (biomech_binding != nullptr) &&
            biomech_binding->m_active &&
            !biomech_binding->m_bone_to_rigid.empty();

        VG_Index pelvis_rb = UINT32_MAX;
        VG_Index chest_rb = UINT32_MAX;
        if (has_ragdoll) {
            const VG_Size bone_count = biomech_binding->m_bone_to_rigid.size();
            const VG_Size name_count = biomech_binding->m_bone_names.size();
            for (VG_Size i = 0; i < bone_count; ++i) {
                const VG_Index rb = biomech_binding->m_bone_to_rigid[i];
                if (rb >= body_count) {
                    continue;
                }
                if (i < name_count) {
                    const std::string_view bname = biomech_binding->m_bone_names[i];
                    if (pelvis_rb == UINT32_MAX &&
                        (detail::containsIgnoreCase(bname, "pelvis") || detail::containsIgnoreCase(bname, "hips"))) {
                        pelvis_rb = rb;
                    }
                    if (chest_rb == UINT32_MAX &&
                        (detail::containsIgnoreCase(bname, "chest") ||
                         detail::containsIgnoreCase(bname, "torso") ||
                         detail::containsIgnoreCase(bname, "spine2"))) {
                        chest_rb = rb;
                    }
                }
            }
            if (pelvis_rb == UINT32_MAX) {
                pelvis_rb = biomech_binding->m_bone_to_rigid[0];
            }
            if (chest_rb == UINT32_MAX) {
                chest_rb = biomech_binding->m_bone_to_rigid[std::min<VG_Size>(2, bone_count - 1)];
            }
        }

        auto isRagdollBoneRigid = [&](VG_Index rb_idx) -> bool {
            if (!has_ragdoll) {
                return false;
            }
            for (VG_Index bone_rb : biomech_binding->m_bone_to_rigid) {
                if (bone_rb == rb_idx) {
                    return true;
                }
            }
            return false;
        };

        auto containsSubject = [](const std::array<int32_t, VG_TriggerVolume::VG_MAX_TRIGGER_SUBJECTS>& arr,
                                  VG_Size count, int32_t id) -> bool {
            for (VG_Size i = 0; i < count; ++i) {
                if (arr[i] == id) {
                    return true;
                }
            }
            return false;
        };

        auto addCurrentSubject = [&](VG_TriggerVolume& trig, int32_t id) {
            if (trig.m_curr_count >= VG_TriggerVolume::VG_MAX_TRIGGER_SUBJECTS) {
                return;
            }
            if (!containsSubject(trig.m_curr_inside, trig.m_curr_count, id)) {
                trig.m_curr_inside[trig.m_curr_count++] = id;
            }
        };

        auto recordAndExecute = [&](VG_TriggerVolume& trig, VG_TriggerEventType ev_type, int32_t subj_id) {
            if (m_last_events.size() < m_last_events.capacity()) {
                m_last_events.push_back(VG_TriggerEvent{trig.m_id, ev_type, subj_id});
            }
            if (ev_type != trig.m_fire_on) {
                return;
            }
            if (trig.m_one_shot && trig.m_triggered_once) {
                return;
            }

            switch (trig.m_action) {
                case VG_TriggerAction::None:
                    break;
                case VG_TriggerAction::Impulse: {
                    if (subj_id >= 0) {
                        const VG_Index rb = static_cast<VG_Index>(subj_id);
                        if (rb < bodies.size() && bodies.m_inv_masses[rb] > 0.0f) {
                            bodies.wakeIsland(rb);
                            bodies.m_linear_velocities[rb] += trig.m_vector;
                        }
                    } else if (subj_id == VG_RAGDOLL_SUBJECT_ID) {
                        if (has_ragdoll) {
                            bodies.wakeAll();
                            if (pelvis_rb < bodies.size() && bodies.m_inv_masses[pelvis_rb] > 0.0f) {
                                bodies.m_linear_velocities[pelvis_rb] += trig.m_vector;
                            }
                            if (chest_rb < bodies.size() && chest_rb != pelvis_rb && bodies.m_inv_masses[chest_rb] > 0.0f) {
                                bodies.m_linear_velocities[chest_rb] += trig.m_vector * 0.65f;
                            }
                        }
                    } else if (subj_id <= -10 && particles != nullptr && scene != nullptr) {
                        const VG_Index target_ent_id = static_cast<VG_Index>(-(subj_id + 10));
                        for (const VG_Entity& ent : scene->m_entities) {
                            if (ent.m_id != target_ent_id || ent.m_particle_count == 0) {
                                continue;
                            }
                            const VG_Size p_end = std::min<VG_Size>(
                                static_cast<VG_Size>(ent.m_particle_begin) + static_cast<VG_Size>(ent.m_particle_count),
                                particles->size()
                            );
                            for (VG_Size p = ent.m_particle_begin; p < p_end; ++p) {
                                if (particles->m_inv_masses[p] > 0.0f) {
                                    particles->m_velocities[p] += trig.m_vector;
                                }
                            }
                            break;
                        }
                    }
                    break;
                }
                case VG_TriggerAction::GravityChange: {
                    if (std::isfinite(trig.m_vector.x) &&
                        std::isfinite(trig.m_vector.y) &&
                        std::isfinite(trig.m_vector.z)) {
                        gravity_inout = trig.m_vector;
                        bodies.wakeAll();
                    }
                    break;
                }
                case VG_TriggerAction::MotionGraphTransition: {
                    if (motion_graph != nullptr && trig.m_target_state_id != 0) {
                        motion_graph->triggerManual(trig.m_target_state_id);
                    }
                    break;
                }
            }
            trig.m_triggered_once = true;
        };

        for (VG_TriggerVolume& trig : m_triggers) {
            if (!trig.m_enabled) {
                trig.m_curr_count = 0;
                trig.m_prev_count = 0;
                trig.m_any_inside = false;
                continue;
            }

            trig.m_curr_count = 0;

            // (a) Dynamic rigid bodies excluding active ragdoll bones
            for (VG_Size rb = 0; rb < body_count; ++rb) {
                if (bodies.m_inv_masses[rb] <= 0.0f) {
                    continue;
                }
                const VG_Index rb_idx = static_cast<VG_Index>(rb);
                if (isRagdollBoneRigid(rb_idx)) {
                    continue;
                }
                const VG_Vec3 he = bodies.m_half_extents[rb];
                const VG_Real r = std::max({he.x, he.y, he.z});
                if (trig.overlapsSphere(bodies.m_positions[rb], r)) {
                    addCurrentSubject(trig, static_cast<int32_t>(rb));
                }
            }

            // (b) Active biomechanical ragdoll as a single subject via pelvis
            if (has_ragdoll && pelvis_rb < body_count && bodies.m_inv_masses[pelvis_rb] > 0.0f) {
                const VG_Vec3 he = bodies.m_half_extents[pelvis_rb];
                const VG_Real r = std::max({he.x, he.y, he.z, 0.25f});
                if (trig.overlapsSphere(bodies.m_positions[pelvis_rb], r)) {
                    addCurrentSubject(trig, VG_RAGDOLL_SUBJECT_ID);
                }
            }

            // (c) Soft-body / skeleton entities via particle centroid
            if (particles != nullptr && scene != nullptr && particles->size() > 0) {
                const VG_Size p_total = particles->size();
                for (const VG_Entity& ent : scene->m_entities) {
                    if (!ent.m_active || ent.m_particle_count == 0 || ent.m_particle_begin >= p_total) {
                        continue;
                    }
                    const VG_Size p_end = std::min<VG_Size>(
                        static_cast<VG_Size>(ent.m_particle_begin) + static_cast<VG_Size>(ent.m_particle_count),
                        p_total
                    );
                    VG_Vec3 centroid{0.0f};
                    VG_Size count = 0;
                    for (VG_Size p = ent.m_particle_begin; p < p_end; ++p) {
                        centroid += particles->m_positions[p];
                        ++count;
                    }
                    if (count == 0) {
                        continue;
                    }
                    centroid /= static_cast<VG_Real>(count);
                    VG_Real max_dist_sq = 0.0f;
                    for (VG_Size p = ent.m_particle_begin; p < p_end; ++p) {
                        const VG_Vec3 d = particles->m_positions[p] - centroid;
                        max_dist_sq = std::max(max_dist_sq, glm::dot(d, d));
                    }
                    const VG_Real radius = std::sqrt(max_dist_sq);
                    if (trig.overlapsSphere(centroid, radius)) {
                        const int32_t subj_id = -static_cast<int32_t>(ent.m_id) - 10;
                        addCurrentSubject(trig, subj_id);
                    }
                }
            }

            // Emit OnEnter / OnStay for current subjects
            for (VG_Size i = 0; i < trig.m_curr_count; ++i) {
                const int32_t subj = trig.m_curr_inside[i];
                const bool was_inside = containsSubject(trig.m_prev_inside, trig.m_prev_count, subj);
                recordAndExecute(
                    trig,
                    was_inside ? VG_TriggerEventType::OnStay : VG_TriggerEventType::OnEnter,
                    subj
                );
            }

            // Emit OnExit for subjects that left
            for (VG_Size i = 0; i < trig.m_prev_count; ++i) {
                const int32_t subj = trig.m_prev_inside[i];
                if (!containsSubject(trig.m_curr_inside, trig.m_curr_count, subj)) {
                    recordAndExecute(trig, VG_TriggerEventType::OnExit, subj);
                }
            }

            for (VG_Size i = 0; i < trig.m_curr_count; ++i) {
                trig.m_prev_inside[i] = trig.m_curr_inside[i];
            }
            trig.m_prev_count = trig.m_curr_count;
            trig.m_any_inside = (trig.m_curr_count > 0);
        }
    }

private:
    void ensureEventCapacity() {
        const VG_Size desired = std::max<VG_Size>(VG_MIN_EVENT_CAPACITY, m_triggers.size() * 16);
        if (m_last_events.capacity() < desired) {
            m_last_events.reserve(desired);
        }
    }
};

} // namespace vg
