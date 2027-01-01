#pragma once

#include "vg/vg_active_ragdoll.hpp"
#include "vg/vg_asset_types.hpp"
#include "vg/vg_biomechanics.hpp"
#include "vg/vg_scene.hpp"
#include "vg/vg_skeleton.hpp"
#include "vg/vg_types.hpp"

#include <algorithm>
#include <cctype>
#include <cerrno>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <locale>
#include <sstream>
#include <string>
#include <vector>

#include <glm/gtc/matrix_transform.hpp>

namespace vg {

// Descompone una matriz 4x4 afín en traslación, rotación (cuaternión unitario) y escala.
// Sanitiza valores no finitos y evita divisiones por cero en columnas degeneradas.
inline void vg_decomposeTrs(
    const VG_Mat4& m,
    VG_Vec3& out_t,
    VG_Quat& out_r,
    VG_Vec3& out_s
) {
    out_t = VG_Vec3(m[3]);
    if (!std::isfinite(out_t.x)) out_t.x = 0.0f;
    if (!std::isfinite(out_t.y)) out_t.y = 0.0f;
    if (!std::isfinite(out_t.z)) out_t.z = 0.0f;

    VG_Vec3 c0 = VG_Vec3(m[0]);
    VG_Vec3 c1 = VG_Vec3(m[1]);
    VG_Vec3 c2 = VG_Vec3(m[2]);

    VG_Real sx = glm::length(c0);
    VG_Real sy = glm::length(c1);
    VG_Real sz = glm::length(c2);
    if (!std::isfinite(sx)) sx = 1.0f;
    if (!std::isfinite(sy)) sy = 1.0f;
    if (!std::isfinite(sz)) sz = 1.0f;

    const glm::mat3 upper(c0, c1, c2);
    const VG_Real det = glm::determinant(upper);
    if (std::isfinite(det) && det < 0.0f) {
        sx = -sx;
    }

    const VG_Vec3 r0 = (std::abs(sx) > 1e-6f) ? (c0 / sx) : VG_Vec3(1.0f, 0.0f, 0.0f);
    const VG_Vec3 r1 = (std::abs(sy) > 1e-6f) ? (c1 / sy) : VG_Vec3(0.0f, 1.0f, 0.0f);
    const VG_Vec3 r2 = (std::abs(sz) > 1e-6f) ? (c2 / sz) : VG_Vec3(0.0f, 0.0f, 1.0f);

    const glm::mat3 rot_m(r0, r1, r2);
    out_r = detail::vg_safeNormalizeQuat(glm::quat_cast(rot_m));
    out_s = VG_Vec3(sx, sy, sz);
}

struct VG_EntityKeyframe {
    VG_Index m_entity_id = VG_INVALID_ENTITY_ID;
    VG_Vec3 m_position{0.0f};
    VG_Quat m_orientation{1.0f, 0.0f, 0.0f, 0.0f};
    // Si es SoftBody, guarda también las posiciones de sus vértices (caché de deformación para Clysm)
    std::vector<VG_Vec3> m_vertices;
};

struct VG_BonePoseKey {
    VG_Vec3 m_local_translation{0.0f};
    VG_Quat m_local_rotation{1.0f, 0.0f, 0.0f, 0.0f};
    VG_Vec3 m_local_scale{1.0f};
    VG_Vec3 m_body_position{0.0f};
    VG_Quat m_body_orientation{1.0f, 0.0f, 0.0f, 0.0f};
};

struct VG_BiomechFrame {
    std::vector<VG_BonePoseKey> m_bones;
    std::vector<VG_Real> m_muscle_activations;
    std::vector<VG_Real> m_muscle_tensions;
    std::vector<VG_Real> m_ligament_strains;
    std::vector<uint8_t> m_ligament_torn;
    std::vector<VG_Real> m_tendon_strains;
    std::vector<uint8_t> m_tendon_ruptured;
    std::vector<VG_Vec3> m_flesh_deltas;
    VG_Real m_balance_health = 1.0f;
    uint8_t m_ragdoll_behavior = 0;
};

struct VG_BiomechClipMeta {
    bool m_has_biomech = false;
    std::string m_armature_name;
    std::vector<std::string> m_bone_names;
    std::vector<VG_SignedIndex> m_bone_parents;
    std::vector<std::string> m_muscle_names;
    std::vector<std::string> m_tendon_names;
    VG_Size m_ligament_count = 0;
    VG_Size m_flesh_vertex_count = 0;
};

struct VG_AnimationFrame {
    VG_Real m_time_sec = 0.0f;
    uint64_t m_step = 0;
    std::vector<VG_EntityKeyframe> m_entities;
    VG_BiomechFrame m_biomech;
};

// Clip de animación física y biomecánica grabado en RAM para scrubbing, playback y exportación a Clysm (.jton v2 / .glb / CSV).
class VG_AnimationClip {
public:
    std::vector<std::string> m_entity_names;
    std::vector<VG_Index> m_entity_ids;
    std::vector<VG_AnimationFrame> m_frames;
    VG_BiomechClipMeta m_biomech_meta;

    void clear() {
        m_entity_names.clear();
        m_entity_ids.clear();
        m_frames.clear();
        m_biomech_meta = VG_BiomechClipMeta{};
    }

    // Conserva solo [start_frame, end_frame_inclusive] y renormaliza el tiempo para que empiece en 0.
    // Devuelve false sin mutar el clip si el rango es inválido.
    bool trim(VG_Size start_frame, VG_Size end_frame_inclusive) {
        if (m_frames.empty() || start_frame > end_frame_inclusive || end_frame_inclusive >= m_frames.size()) {
            return false;
        }
        if (end_frame_inclusive + 1 < m_frames.size()) {
            m_frames.erase(m_frames.begin() + static_cast<std::ptrdiff_t>(end_frame_inclusive + 1), m_frames.end());
        }
        if (start_frame > 0) {
            m_frames.erase(m_frames.begin(), m_frames.begin() + static_cast<std::ptrdiff_t>(start_frame));
        }
        const VG_Real t0 = m_frames.front().m_time_sec;
        for (VG_AnimationFrame& f : m_frames) {
            f.m_time_sec -= t0;
        }
        m_frames.front().m_time_sec = 0.0f;
        return true;
    }

    VG_Size frameCount() const {
        return m_frames.size();
    }

    VG_Real durationSec() const {
        if (m_frames.size() < 2) return 0.0f;
        const VG_Real d = m_frames.back().m_time_sec - m_frames.front().m_time_sec;
        return (std::isfinite(d) && d > 0.0f) ? d : 0.0f;
    }

    bool hasBiomechFrames() const {
        if (!m_biomech_meta.m_has_biomech) return false;
        for (const VG_AnimationFrame& f : m_frames) {
            if (!f.m_biomech.m_bones.empty()) return true;
        }
        return false;
    }

    VG_Size biomechFrameCount() const {
        VG_Size c = 0;
        for (const VG_AnimationFrame& f : m_frames) {
            if (!f.m_biomech.m_bones.empty()) ++c;
        }
        return c;
    }

    VG_Size findFrameForTime(VG_Real time_sec) const {
        if (m_frames.empty()) return 0;
        if (!std::isfinite(time_sec) || time_sec <= m_frames.front().m_time_sec) return 0;
        if (time_sec >= m_frames.back().m_time_sec) return m_frames.size() - 1;
        for (VG_Size i = 0; i + 1 < m_frames.size(); ++i) {
            if (time_sec >= m_frames[i].m_time_sec && time_sec <= m_frames[i + 1].m_time_sec) {
                return (time_sec - m_frames[i].m_time_sec <= m_frames[i + 1].m_time_sec - time_sec) ? i : (i + 1);
            }
        }
        return m_frames.size() - 1;
    }

    void recordFrame(
        VG_Real time_sec,
        uint64_t step,
        const VG_Scene& scene,
        const VG_ParticleSystem& particles,
        const VG_RigidBodySystem& rigid_bodies,
        const VG_Armature* armature = nullptr,
        const VG_BiomechRigBinding* binding = nullptr,
        const VG_BiomechSystem* biomech = nullptr,
        const VG_ActiveRagdollController* ragdoll = nullptr,
        const VG_FleshLayer* flesh = nullptr,
        const std::vector<VG_Vec3>* skinned_pos = nullptr,
        bool record_flesh_deltas = false
    ) {
        for (const VG_Entity& e : scene.m_entities) {
            if (std::find(m_entity_ids.begin(), m_entity_ids.end(), e.m_id) == m_entity_ids.end()) {
                m_entity_names.push_back(e.m_name);
                m_entity_ids.push_back(e.m_id);
            }
        }

        VG_AnimationFrame frame;
        frame.m_time_sec = std::isfinite(time_sec) ? time_sec : 0.0f;
        frame.m_step = step;
        frame.m_entities.reserve(scene.m_entities.size());

        for (const VG_Entity& e : scene.m_entities) {
            VG_EntityKeyframe kf;
            kf.m_entity_id = e.m_id;
            kf.m_position = scene.getEntityPosition(e, particles, rigid_bodies);
            if (e.m_rigid_index >= 0 && static_cast<VG_Size>(e.m_rigid_index) < rigid_bodies.size()) {
                kf.m_orientation = rigid_bodies.m_orientations[static_cast<VG_Size>(e.m_rigid_index)];
            } else if (e.m_particle_count > 0 &&
                       static_cast<VG_Size>(e.m_particle_begin) + static_cast<VG_Size>(e.m_particle_count) <= particles.size()) {
                kf.m_vertices.reserve(e.m_particle_count);
                for (VG_Index i = 0; i < e.m_particle_count; ++i) {
                    kf.m_vertices.push_back(particles.m_positions[e.m_particle_begin + i]);
                }
            }
            frame.m_entities.push_back(std::move(kf));
        }

        // Captura biomecánica (huesos locales/rígidos, músculos, ligamentos, tendones, Active Ragdoll y deltas de carne)
        if (armature != nullptr && !armature->empty() && binding != nullptr && binding->m_active) {
            const VG_Size bone_count = armature->boneCount();
            if (!m_biomech_meta.m_has_biomech) {
                m_biomech_meta.m_has_biomech = true;
                m_biomech_meta.m_armature_name = armature->m_name;
                m_biomech_meta.m_bone_names.resize(bone_count);
                m_biomech_meta.m_bone_parents.resize(bone_count);
                for (VG_Size i = 0; i < bone_count; ++i) {
                    m_biomech_meta.m_bone_names[i] = armature->m_bones[i].m_name;
                    m_biomech_meta.m_bone_parents[i] = armature->m_bones[i].m_parent_bone;
                }
                if (biomech != nullptr) {
                    m_biomech_meta.m_muscle_names.resize(biomech->m_muscles.size());
                    for (VG_Size i = 0; i < biomech->m_muscles.size(); ++i) {
                        m_biomech_meta.m_muscle_names[i] = biomech->m_muscles[i].m_name;
                    }
                    m_biomech_meta.m_tendon_names.resize(biomech->m_tendons.size());
                    for (VG_Size i = 0; i < biomech->m_tendons.size(); ++i) {
                        m_biomech_meta.m_tendon_names[i] = biomech->m_tendons[i].m_name;
                    }
                    m_biomech_meta.m_ligament_count = biomech->m_ligaments.size();
                }
            }

            std::vector<VG_Mat4> global_pose;
            binding->syncGlobalPoseFromRigids(rigid_bodies, global_pose);
            const VG_Size n_pose = std::min(bone_count, global_pose.size());
            frame.m_biomech.m_bones.resize(bone_count);

            for (VG_Size i = 0; i < n_pose; ++i) {
                const VG_SignedIndex p = armature->m_bones[i].m_parent_bone;
                VG_Mat4 local_m = global_pose[i];
                if (p >= 0 && static_cast<VG_Size>(p) < n_pose && static_cast<VG_Size>(p) != i) {
                    const VG_Mat4& gp = global_pose[static_cast<VG_Size>(p)];
                    const VG_Real det = glm::determinant(gp);
                    if (std::isfinite(det) && std::abs(det) > 1e-10f) {
                        local_m = glm::inverse(gp) * global_pose[i];
                    }
                }
                VG_BonePoseKey& bk = frame.m_biomech.m_bones[i];
                vg_decomposeTrs(local_m, bk.m_local_translation, bk.m_local_rotation, bk.m_local_scale);
                if (i < binding->m_bone_to_rigid.size()) {
                    const VG_Index rb = binding->m_bone_to_rigid[i];
                    if (rb < rigid_bodies.size()) {
                        bk.m_body_position = rigid_bodies.m_positions[rb];
                        bk.m_body_orientation = detail::vg_safeNormalizeQuat(rigid_bodies.m_orientations[rb]);
                    }
                }
            }

            if (biomech != nullptr) {
                frame.m_biomech.m_muscle_activations.resize(biomech->m_muscles.size());
                frame.m_biomech.m_muscle_tensions.resize(biomech->m_muscles.size());
                for (VG_Size i = 0; i < biomech->m_muscles.size(); ++i) {
                    frame.m_biomech.m_muscle_activations[i] = biomech->m_muscles[i].m_activation;
                    frame.m_biomech.m_muscle_tensions[i] = biomech->m_muscles[i].m_current_tension;
                }
                frame.m_biomech.m_ligament_strains.resize(biomech->m_ligaments.size());
                frame.m_biomech.m_ligament_torn.resize(biomech->m_ligaments.size());
                for (VG_Size i = 0; i < biomech->m_ligaments.size(); ++i) {
                    frame.m_biomech.m_ligament_strains[i] = biomech->m_ligaments[i].m_current_strain;
                    frame.m_biomech.m_ligament_torn[i] = biomech->m_ligaments[i].m_torn;
                }
                frame.m_biomech.m_tendon_strains.resize(biomech->m_tendons.size());
                frame.m_biomech.m_tendon_ruptured.resize(biomech->m_tendons.size());
                for (VG_Size i = 0; i < biomech->m_tendons.size(); ++i) {
                    frame.m_biomech.m_tendon_strains[i] = biomech->m_tendons[i].m_current_strain;
                    frame.m_biomech.m_tendon_ruptured[i] = biomech->m_tendons[i].m_ruptured;
                }
            }

            if (ragdoll != nullptr && ragdoll->m_active) {
                frame.m_biomech.m_balance_health = std::isfinite(ragdoll->m_balance_health) ? ragdoll->m_balance_health : 1.0f;
                frame.m_biomech.m_ragdoll_behavior = static_cast<uint8_t>(ragdoll->m_behavior);
            }

            if (record_flesh_deltas && flesh != nullptr && flesh->m_enabled && !flesh->empty() &&
                skinned_pos != nullptr && skinned_pos->size() == flesh->m_positions.size()) {
                const VG_Size vcount = skinned_pos->size();
                frame.m_biomech.m_flesh_deltas.resize(vcount);
                for (VG_Size v = 0; v < vcount; ++v) {
                    VG_Vec3 d = flesh->m_positions[v] - (*skinned_pos)[v];
                    if (!std::isfinite(d.x)) d.x = 0.0f;
                    if (!std::isfinite(d.y)) d.y = 0.0f;
                    if (!std::isfinite(d.z)) d.z = 0.0f;
                    frame.m_biomech.m_flesh_deltas[v] = d;
                }
                m_biomech_meta.m_flesh_vertex_count = vcount;
            }
        }

        m_frames.push_back(std::move(frame));
    }

    void applyFrame(
        VG_Size frame_idx,
        const VG_Scene& scene,
        VG_ParticleSystem& particles,
        VG_RigidBodySystem& rigid_bodies,
        const VG_BiomechRigBinding* binding = nullptr,
        VG_BiomechSystem* biomech = nullptr,
        VG_ActiveRagdollController* ragdoll = nullptr,
        std::vector<VG_Vec3>* out_flesh_deltas = nullptr
    ) const {
        if (frame_idx >= m_frames.size()) {
            return;
        }
        const VG_AnimationFrame& frame = m_frames[frame_idx];
        for (const VG_EntityKeyframe& kf : frame.m_entities) {
            const VG_Entity* e = scene.findEntity(kf.m_entity_id);
            if (e == nullptr) {
                continue;
            }
            if (e->m_rigid_index >= 0 && static_cast<VG_Size>(e->m_rigid_index) < rigid_bodies.size()) {
                const VG_Size r_idx = static_cast<VG_Size>(e->m_rigid_index);
                const VG_Quat q = detail::vg_safeNormalizeQuat(kf.m_orientation);
                rigid_bodies.m_positions[r_idx] = kf.m_position;
                rigid_bodies.m_prev_positions[r_idx] = kf.m_position;
                rigid_bodies.m_orientations[r_idx] = q;
                rigid_bodies.m_prev_orientations[r_idx] = q;
                rigid_bodies.m_linear_velocities[r_idx] = VG_Vec3(0.0f);
                rigid_bodies.m_angular_velocities[r_idx] = VG_Vec3(0.0f);
                rigid_bodies.wakeBody(static_cast<VG_Index>(r_idx));
            } else if (!kf.m_vertices.empty() &&
                       kf.m_vertices.size() == static_cast<VG_Size>(e->m_particle_count) &&
                       static_cast<VG_Size>(e->m_particle_begin) + static_cast<VG_Size>(e->m_particle_count) <= particles.size()) {
                for (VG_Size i = 0; i < kf.m_vertices.size(); ++i) {
                    const VG_Size p_idx = static_cast<VG_Size>(e->m_particle_begin) + i;
                    particles.m_positions[p_idx] = kf.m_vertices[i];
                    particles.m_prev_positions[p_idx] = kf.m_vertices[i];
                    particles.m_velocities[p_idx] = VG_Vec3(0.0f);
                }
            }
        }

        // Restauración biomecánica si el frame contiene datos de esqueleto/músculos
        const VG_BiomechFrame& bf = frame.m_biomech;
        if (binding != nullptr && binding->m_active && !bf.m_bones.empty()) {
            const VG_Size nb = std::min(binding->m_bone_to_rigid.size(), bf.m_bones.size());
            for (VG_Size i = 0; i < nb; ++i) {
                const VG_Index rb = binding->m_bone_to_rigid[i];
                if (rb >= rigid_bodies.size()) continue;
                const VG_BonePoseKey& bk = bf.m_bones[i];
                const VG_Quat q = detail::vg_safeNormalizeQuat(bk.m_body_orientation);
                rigid_bodies.m_positions[rb] = bk.m_body_position;
                rigid_bodies.m_prev_positions[rb] = bk.m_body_position;
                rigid_bodies.m_orientations[rb] = q;
                rigid_bodies.m_prev_orientations[rb] = q;
                rigid_bodies.m_linear_velocities[rb] = VG_Vec3(0.0f);
                rigid_bodies.m_angular_velocities[rb] = VG_Vec3(0.0f);
                rigid_bodies.wakeBody(rb);
            }
        }

        if (biomech != nullptr && !bf.m_bones.empty()) {
            const VG_Size nm = std::min({biomech->m_muscles.size(), bf.m_muscle_activations.size(), bf.m_muscle_tensions.size()});
            for (VG_Size i = 0; i < nm; ++i) {
                biomech->m_muscles[i].m_activation = bf.m_muscle_activations[i];
                biomech->m_muscles[i].m_current_tension = bf.m_muscle_tensions[i];
            }
            const VG_Size nl = std::min({biomech->m_ligaments.size(), bf.m_ligament_strains.size(), bf.m_ligament_torn.size()});
            for (VG_Size i = 0; i < nl; ++i) {
                biomech->m_ligaments[i].m_current_strain = bf.m_ligament_strains[i];
                biomech->m_ligaments[i].m_torn = bf.m_ligament_torn[i];
            }
            const VG_Size nt = std::min({biomech->m_tendons.size(), bf.m_tendon_strains.size(), bf.m_tendon_ruptured.size()});
            for (VG_Size i = 0; i < nt; ++i) {
                biomech->m_tendons[i].m_current_strain = bf.m_tendon_strains[i];
                biomech->m_tendons[i].m_ruptured = bf.m_tendon_ruptured[i];
            }
        }

        if (ragdoll != nullptr && ragdoll->m_active && !bf.m_bones.empty()) {
            ragdoll->m_balance_health = std::clamp(bf.m_balance_health, 0.0f, 1.0f);
            if (bf.m_ragdoll_behavior <= 3) {
                ragdoll->m_behavior = static_cast<VG_RagdollBehavior>(bf.m_ragdoll_behavior);
            }
        }

        if (out_flesh_deltas != nullptr) {
            *out_flesh_deltas = bf.m_flesh_deltas;
        }
    }

    // Exportación JSON v2 (.jton) lista para importar en Clysm (retrocompatible con v1, locale-independent y strings escapados).
    bool exportJson(
        const std::string& path,
        bool include_soft_vertices = true,
        bool include_flesh_deltas = true
    ) const {
        std::ofstream out(path);
        if (!out.is_open()) {
            return false;
        }
        out.imbue(std::locale::classic());
        out << std::setprecision(7);

        VG_Real fps = 60.0f;
        if (m_frames.size() >= 2) {
            const VG_Real dur = m_frames.back().m_time_sec - m_frames.front().m_time_sec;
            if (dur > 1e-4f) {
                fps = static_cast<VG_Real>(m_frames.size() - 1) / dur;
            }
        }
        auto sF = [](VG_Real v) -> VG_Real { return std::isfinite(v) ? v : 0.0f; };
        auto writeFloatVec = [&](const std::vector<VG_Real>& arr) {
            out << "[";
            for (VG_Size i = 0; i < arr.size(); ++i) {
                out << sF(arr[i]);
                if (i + 1 < arr.size()) out << ", ";
            }
            out << "]";
        };
        auto writeU8Vec = [&](const std::vector<uint8_t>& arr) {
            out << "[";
            for (VG_Size i = 0; i < arr.size(); ++i) {
                out << static_cast<unsigned int>(arr[i]);
                if (i + 1 < arr.size()) out << ", ";
            }
            out << "]";
        };
        auto writeStrVec = [&](const std::vector<std::string>& arr) {
            out << "[";
            for (VG_Size i = 0; i < arr.size(); ++i) {
                out << "\"" << detail::skel_io::escapeJson(arr[i]) << "\"";
                if (i + 1 < arr.size()) out << ", ";
            }
            out << "]";
        };

        out << "{\n";
        out << "  \"version\": 2,\n";
        out << "  \"fps\": " << sF(fps) << ",\n";
        out << "  \"frame_count\": " << m_frames.size() << ",\n";
        out << "  \"entities\": [";
        for (VG_Size i = 0; i < m_entity_names.size(); ++i) {
            out << "{\"id\": " << m_entity_ids[i] << ", \"name\": \"" << detail::skel_io::escapeJson(m_entity_names[i]) << "\"}";
            if (i + 1 < m_entity_names.size()) out << ", ";
        }
        out << "],\n";

        if (m_biomech_meta.m_has_biomech) {
            out << "  \"biomech\": {\n";
            out << "    \"armature\": \"" << detail::skel_io::escapeJson(m_biomech_meta.m_armature_name) << "\",\n";
            out << "    \"bones\": [";
            for (VG_Size i = 0; i < m_biomech_meta.m_bone_names.size(); ++i) {
                const VG_SignedIndex p = (i < m_biomech_meta.m_bone_parents.size()) ? m_biomech_meta.m_bone_parents[i] : -1;
                out << "{\"name\": \"" << detail::skel_io::escapeJson(m_biomech_meta.m_bone_names[i]) << "\", \"parent\": " << p << "}";
                if (i + 1 < m_biomech_meta.m_bone_names.size()) out << ", ";
            }
            out << "],\n";
            out << "    \"muscles\": ";
            writeStrVec(m_biomech_meta.m_muscle_names);
            out << ",\n    \"tendons\": ";
            writeStrVec(m_biomech_meta.m_tendon_names);
            out << ",\n    \"ligament_count\": " << m_biomech_meta.m_ligament_count << ",\n";
            out << "    \"flesh_vertex_count\": " << m_biomech_meta.m_flesh_vertex_count << "\n";
            out << "  },\n";
        }

        out << "  \"frames\": [\n";
        for (VG_Size f = 0; f < m_frames.size(); ++f) {
            const VG_AnimationFrame& frame = m_frames[f];
            out << "    {\n";
            out << "      \"time\": " << sF(frame.m_time_sec) << ",\n";
            out << "      \"step\": " << frame.m_step << ",\n";
            out << "      \"keys\": [\n";
            for (VG_Size k = 0; k < frame.m_entities.size(); ++k) {
                const VG_EntityKeyframe& kf = frame.m_entities[k];
                out << "        {\"id\": " << kf.m_entity_id
                    << ", \"pos\": [" << sF(kf.m_position.x) << ", " << sF(kf.m_position.y) << ", " << sF(kf.m_position.z) << "]"
                    << ", \"rot\": [" << sF(kf.m_orientation.x) << ", " << sF(kf.m_orientation.y) << ", " << sF(kf.m_orientation.z) << ", " << sF(kf.m_orientation.w) << "]";
                if (include_soft_vertices && !kf.m_vertices.empty()) {
                    out << ", \"verts\": [";
                    for (VG_Size v = 0; v < kf.m_vertices.size(); ++v) {
                        out << "[" << sF(kf.m_vertices[v].x) << ", " << sF(kf.m_vertices[v].y) << ", " << sF(kf.m_vertices[v].z) << "]";
                        if (v + 1 < kf.m_vertices.size()) out << ", ";
                    }
                    out << "]";
                }
                out << "}" << (k + 1 < frame.m_entities.size() ? "," : "") << "\n";
            }
            const bool has_bf = !frame.m_biomech.m_bones.empty();
            out << "      ]" << (has_bf ? "," : "") << "\n";

            if (has_bf) {
                const VG_BiomechFrame& bf = frame.m_biomech;
                out << "      \"biomech\": {\n";
                out << "        \"behavior\": " << static_cast<unsigned int>(bf.m_ragdoll_behavior) << ",\n";
                out << "        \"balance\": " << sF(bf.m_balance_health) << ",\n";
                out << "        \"bones\": [\n";
                for (VG_Size b = 0; b < bf.m_bones.size(); ++b) {
                    const VG_BonePoseKey& bk = bf.m_bones[b];
                    out << "          {\"lt\": [" << sF(bk.m_local_translation.x) << ", " << sF(bk.m_local_translation.y) << ", " << sF(bk.m_local_translation.z) << "]"
                        << ", \"lr\": [" << sF(bk.m_local_rotation.x) << ", " << sF(bk.m_local_rotation.y) << ", " << sF(bk.m_local_rotation.z) << ", " << sF(bk.m_local_rotation.w) << "]"
                        << ", \"ls\": [" << sF(bk.m_local_scale.x) << ", " << sF(bk.m_local_scale.y) << ", " << sF(bk.m_local_scale.z) << "]"
                        << ", \"bp\": [" << sF(bk.m_body_position.x) << ", " << sF(bk.m_body_position.y) << ", " << sF(bk.m_body_position.z) << "]"
                        << ", \"bq\": [" << sF(bk.m_body_orientation.x) << ", " << sF(bk.m_body_orientation.y) << ", " << sF(bk.m_body_orientation.z) << ", " << sF(bk.m_body_orientation.w) << "]}"
                        << (b + 1 < bf.m_bones.size() ? "," : "") << "\n";
                }
                out << "        ],\n";
                out << "        \"muscle_act\": "; writeFloatVec(bf.m_muscle_activations); out << ",\n";
                out << "        \"muscle_ten\": "; writeFloatVec(bf.m_muscle_tensions); out << ",\n";
                out << "        \"lig_strain\": "; writeFloatVec(bf.m_ligament_strains); out << ",\n";
                out << "        \"lig_torn\": ";   writeU8Vec(bf.m_ligament_torn); out << ",\n";
                out << "        \"ten_strain\": "; writeFloatVec(bf.m_tendon_strains); out << ",\n";
                out << "        \"ten_rup\": ";    writeU8Vec(bf.m_tendon_ruptured);
                if (include_flesh_deltas && !bf.m_flesh_deltas.empty()) {
                    out << ",\n        \"flesh_deltas\": [";
                    for (VG_Size v = 0; v < bf.m_flesh_deltas.size(); ++v) {
                        out << "[" << sF(bf.m_flesh_deltas[v].x) << ", " << sF(bf.m_flesh_deltas[v].y) << ", " << sF(bf.m_flesh_deltas[v].z) << "]";
                        if (v + 1 < bf.m_flesh_deltas.size()) out << ", ";
                    }
                    out << "]";
                }
                out << "\n      }\n";
            }
            out << "    }" << (f + 1 < m_frames.size() ? "," : "") << "\n";
        }
        out << "  ]\n}\n";
        return out.good();
    }

    // Importación JSON segura (v1 y v2, sin excepciones, quote-aware, no destructiva si falla).
    bool importJson(const std::string& path) {
        std::ifstream in(path);
        if (!in.is_open()) {
            return false;
        }
        std::ostringstream ss;
        ss << in.rdbuf();
        const std::string content = ss.str();

        VG_AnimationClip tmp;

        auto extractObjectSection = [](const std::string& block, const char* key, std::string& out_obj) -> bool {
            out_obj.clear();
            size_t pos = detail::skel_io::findTopLevelKeyColon(block, key);
            if (pos == std::string::npos) return false;
            while (pos < block.size() && std::isspace(static_cast<unsigned char>(block[pos]))) ++pos;
            if (pos >= block.size() || block[pos] != '{') return false;
            const size_t obj_start = pos;
            int depth = 0;
            size_t i = obj_start;
            while (i < block.size()) {
                const char ch = block[i];
                if (ch == '"') {
                    std::string dummy;
                    size_t end_i = i + 1;
                    if (!detail::skel_io::readQuotedStringAt(block, i, dummy, end_i)) return false;
                    i = end_i;
                    continue;
                }
                if (ch == '{') ++depth;
                else if (ch == '}') {
                    --depth;
                    if (depth == 0) {
                        out_obj = block.substr(obj_start, i - obj_start + 1);
                        return true;
                    }
                }
                ++i;
            }
            return false;
        };

        auto parseQuat = [](const std::string& block, const char* key, VG_Quat& out_q) {
            size_t pos = detail::skel_io::findTopLevelKeyColon(block, key);
            if (pos == std::string::npos) return;
            while (pos < block.size() && std::isspace(static_cast<unsigned char>(block[pos]))) ++pos;
            if (pos >= block.size() || block[pos] != '[') return;
            ++pos;
            float vals[4] = {0.0f, 0.0f, 0.0f, 1.0f};
            for (int k = 0; k < 4; ++k) {
                while (pos < block.size() && (std::isspace(static_cast<unsigned char>(block[pos])) || block[pos] == ',')) ++pos;
                const char* ptr = block.c_str() + pos;
                char* endp = nullptr;
                errno = 0;
                const float v = std::strtof(ptr, &endp);
                if (endp == ptr || errno == ERANGE || !std::isfinite(v)) return;
                vals[k] = v;
                pos = static_cast<size_t>(endp - block.c_str());
            }
            out_q = detail::vg_safeNormalizeQuat(VG_Quat(vals[3], vals[0], vals[1], vals[2]));
        };

        auto parseInt = [](const std::string& block, const char* key, int64_t fb) -> int64_t {
            size_t pos = detail::skel_io::findTopLevelKeyColon(block, key);
            if (pos == std::string::npos) return fb;
            while (pos < block.size() && std::isspace(static_cast<unsigned char>(block[pos]))) ++pos;
            const char* ptr = block.c_str() + pos;
            char* endp = nullptr;
            errno = 0;
            const long long v = std::strtoll(ptr, &endp, 10);
            if (endp == ptr || errno == ERANGE) return fb;
            return static_cast<int64_t>(v);
        };

        auto parseUint64 = [](const std::string& block, const char* key, uint64_t fb) -> uint64_t {
            size_t pos = detail::skel_io::findTopLevelKeyColon(block, key);
            if (pos == std::string::npos) return fb;
            while (pos < block.size() && std::isspace(static_cast<unsigned char>(block[pos]))) ++pos;
            if (pos >= block.size() || block[pos] == '-') return fb;
            const char* ptr = block.c_str() + pos;
            char* endp = nullptr;
            errno = 0;
            const unsigned long long v = std::strtoull(ptr, &endp, 10);
            if (endp == ptr || errno == ERANGE) return fb;
            return static_cast<uint64_t>(v);
        };

        auto parseFloatArray = [](const std::string& block, const char* key, std::vector<VG_Real>& out_arr) {
            out_arr.clear();
            std::string sec;
            if (!detail::skel_io::extractArraySection(block, key, sec)) return;
            size_t pos = 0;
            while (pos < sec.size()) {
                while (pos < sec.size() && (std::isspace(static_cast<unsigned char>(sec[pos])) || sec[pos] == ',')) ++pos;
                if (pos >= sec.size()) break;
                const char* ptr = sec.c_str() + pos;
                char* endp = nullptr;
                errno = 0;
                const float v = std::strtof(ptr, &endp);
                if (endp == ptr) break;
                out_arr.push_back((errno == ERANGE || !std::isfinite(v)) ? 0.0f : static_cast<VG_Real>(v));
                pos = static_cast<size_t>(endp - sec.c_str());
            }
        };

        auto parseUint8Array = [](const std::string& block, const char* key, std::vector<uint8_t>& out_arr) {
            out_arr.clear();
            std::string sec;
            if (!detail::skel_io::extractArraySection(block, key, sec)) return;
            size_t pos = 0;
            while (pos < sec.size()) {
                while (pos < sec.size() && (std::isspace(static_cast<unsigned char>(sec[pos])) || sec[pos] == ',')) ++pos;
                if (pos >= sec.size()) break;
                const char* ptr = sec.c_str() + pos;
                char* endp = nullptr;
                errno = 0;
                const unsigned long v = std::strtoul(ptr, &endp, 10);
                if (endp == ptr) break;
                out_arr.push_back((errno == ERANGE) ? static_cast<uint8_t>(0) : static_cast<uint8_t>(v != 0 ? 1 : 0));
                pos = static_cast<size_t>(endp - sec.c_str());
            }
        };

        auto parseStringArray = [](const std::string& block, const char* key, std::vector<std::string>& out_arr) {
            out_arr.clear();
            std::string sec;
            if (!detail::skel_io::extractArraySection(block, key, sec)) return;
            size_t pos = 0;
            while (pos < sec.size()) {
                if (sec[pos] == '"') {
                    std::string s;
                    size_t end_p = pos + 1;
                    if (!detail::skel_io::readQuotedStringAt(sec, pos, s, end_p)) break;
                    out_arr.push_back(std::move(s));
                    pos = end_p;
                } else {
                    ++pos;
                }
            }
        };

        auto parseVec3Array = [](const std::string& block, const char* key, std::vector<VG_Vec3>& out_arr) {
            out_arr.clear();
            std::string sec;
            if (!detail::skel_io::extractArraySection(block, key, sec)) return;
            size_t vp = 0;
            while (vp < sec.size()) {
                const size_t l = sec.find('[', vp);
                if (l == std::string::npos) break;
                const size_t r = sec.find(']', l + 1);
                if (r == std::string::npos) break;
                size_t cp = l + 1;
                float vals[3] = {0.0f, 0.0f, 0.0f};
                bool ok = true;
                for (int k = 0; k < 3; ++k) {
                    while (cp < r && (std::isspace(static_cast<unsigned char>(sec[cp])) || sec[cp] == ',')) ++cp;
                    const char* ptr = sec.c_str() + cp;
                    char* endp = nullptr;
                    errno = 0;
                    const float v = std::strtof(ptr, &endp);
                    if (endp == ptr || errno == ERANGE || !std::isfinite(v)) { ok = false; break; }
                    vals[k] = v;
                    cp = static_cast<size_t>(endp - sec.c_str());
                }
                if (ok) {
                    out_arr.emplace_back(vals[0], vals[1], vals[2]);
                }
                vp = r + 1;
            }
        };

        // 1. Leer cabecera "entities": [...]
        std::string ent_sec;
        if (detail::skel_io::extractArraySection(content, "entities", ent_sec)) {
            detail::skel_io::forEachObjectInArray(ent_sec, [&](const std::string& block) {
                VG_Index id = 0;
                detail::skel_io::extractUint(block, "id", id);
                const std::string name = detail::skel_io::extractString(block, "name");
                tmp.m_entity_ids.push_back(id);
                tmp.m_entity_names.push_back(name);
            });
        }

        // 1b. Leer cabecera opcional "biomech": {...} (v2)
        std::string bio_meta_obj;
        if (extractObjectSection(content, "biomech", bio_meta_obj)) {
            tmp.m_biomech_meta.m_has_biomech = true;
            tmp.m_biomech_meta.m_armature_name = detail::skel_io::extractString(bio_meta_obj, "armature");
            std::string bones_sec;
            if (detail::skel_io::extractArraySection(bio_meta_obj, "bones", bones_sec)) {
                detail::skel_io::forEachObjectInArray(bones_sec, [&](const std::string& bobj) {
                    tmp.m_biomech_meta.m_bone_names.push_back(detail::skel_io::extractString(bobj, "name"));
                    tmp.m_biomech_meta.m_bone_parents.push_back(static_cast<VG_SignedIndex>(parseInt(bobj, "parent", -1)));
                });
            }
            parseStringArray(bio_meta_obj, "muscles", tmp.m_biomech_meta.m_muscle_names);
            parseStringArray(bio_meta_obj, "tendons", tmp.m_biomech_meta.m_tendon_names);
            tmp.m_biomech_meta.m_ligament_count = static_cast<VG_Size>(parseUint64(bio_meta_obj, "ligament_count", 0));
            tmp.m_biomech_meta.m_flesh_vertex_count = static_cast<VG_Size>(parseUint64(bio_meta_obj, "flesh_vertex_count", 0));
        }

        // 2. Leer "frames": [...]
        std::string frames_sec;
        if (!detail::skel_io::extractArraySection(content, "frames", frames_sec)) {
            return false;
        }

        detail::skel_io::forEachObjectInArray(frames_sec, [&](const std::string& fblock) {
            VG_AnimationFrame frame;
            if (detail::skel_io::findTopLevelKeyColon(fblock, "time") == std::string::npos) {
                return;
            }
            frame.m_time_sec = detail::skel_io::extractFloat(fblock, "time", 0.0f);
            frame.m_step = parseUint64(fblock, "step", 0);

            std::string keys_sec;
            if (detail::skel_io::extractArraySection(fblock, "keys", keys_sec)) {
                detail::skel_io::forEachObjectInArray(keys_sec, [&](const std::string& kblock) {
                    VG_EntityKeyframe kf;
                    detail::skel_io::extractUint(kblock, "id", kf.m_entity_id);
                    kf.m_position = detail::skel_io::extractVec3(kblock, "pos", VG_Vec3(0.0f));
                    parseQuat(kblock, "rot", kf.m_orientation);
                    parseVec3Array(kblock, "verts", kf.m_vertices);
                    frame.m_entities.push_back(std::move(kf));
                });
            }

            std::string fbio_obj;
            if (extractObjectSection(fblock, "biomech", fbio_obj)) {
                VG_BiomechFrame& bf = frame.m_biomech;
                bf.m_ragdoll_behavior = static_cast<uint8_t>(std::clamp<int64_t>(parseInt(fbio_obj, "behavior", 0), 0, 255));
                bf.m_balance_health = detail::skel_io::extractFloat(fbio_obj, "balance", 1.0f);

                std::string fbones_sec;
                if (detail::skel_io::extractArraySection(fbio_obj, "bones", fbones_sec)) {
                    detail::skel_io::forEachObjectInArray(fbones_sec, [&](const std::string& bobj) {
                        VG_BonePoseKey bk{};
                        bk.m_local_translation = detail::skel_io::extractVec3(bobj, "lt", VG_Vec3(0.0f));
                        parseQuat(bobj, "lr", bk.m_local_rotation);
                        bk.m_local_scale = detail::skel_io::extractVec3(bobj, "ls", VG_Vec3(1.0f));
                        bk.m_body_position = detail::skel_io::extractVec3(bobj, "bp", VG_Vec3(0.0f));
                        parseQuat(bobj, "bq", bk.m_body_orientation);
                        bf.m_bones.push_back(bk);
                    });
                }
                parseFloatArray(fbio_obj, "muscle_act", bf.m_muscle_activations);
                parseFloatArray(fbio_obj, "muscle_ten", bf.m_muscle_tensions);
                parseFloatArray(fbio_obj, "lig_strain", bf.m_ligament_strains);
                parseUint8Array(fbio_obj, "lig_torn", bf.m_ligament_torn);
                parseFloatArray(fbio_obj, "ten_strain", bf.m_tendon_strains);
                parseUint8Array(fbio_obj, "ten_rup", bf.m_tendon_ruptured);
                parseVec3Array(fbio_obj, "flesh_deltas", bf.m_flesh_deltas);
                if (!bf.m_bones.empty()) {
                    tmp.m_biomech_meta.m_has_biomech = true;
                }
            }

            tmp.m_frames.push_back(std::move(frame));
        });

        if (tmp.m_frames.empty()) {
            return false;
        }
        *this = std::move(tmp);
        return true;
    }

    // Exportación CSV de huesos biomecánicos (locale-independent).
    bool exportBiomechCsv(const std::string& path) const {
        if (!hasBiomechFrames()) {
            return false;
        }
        std::ofstream out(path);
        if (!out.is_open()) {
            return false;
        }
        out.imbue(std::locale::classic());
        out << std::setprecision(7);
        out << "frame,time_sec,step,bone_idx,bone_name,local_tx,local_ty,local_tz,local_rx,local_ry,local_rz,local_rw,body_px,body_py,body_pz,body_qx,body_qy,body_qz,body_qw,balance_health\n";
        for (VG_Size f = 0; f < m_frames.size(); ++f) {
            const VG_AnimationFrame& frame = m_frames[f];
            const VG_BiomechFrame& bf = frame.m_biomech;
            for (VG_Size b = 0; b < bf.m_bones.size(); ++b) {
                const VG_BonePoseKey& bk = bf.m_bones[b];
                const std::string& bname = (b < m_biomech_meta.m_bone_names.size()) ? m_biomech_meta.m_bone_names[b] : "";
                out << f << ','
                    << frame.m_time_sec << ','
                    << frame.m_step << ','
                    << b << ','
                    << bname << ','
                    << bk.m_local_translation.x << ',' << bk.m_local_translation.y << ',' << bk.m_local_translation.z << ','
                    << bk.m_local_rotation.x << ',' << bk.m_local_rotation.y << ',' << bk.m_local_rotation.z << ',' << bk.m_local_rotation.w << ','
                    << bk.m_body_position.x << ',' << bk.m_body_position.y << ',' << bk.m_body_position.z << ','
                    << bk.m_body_orientation.x << ',' << bk.m_body_orientation.y << ',' << bk.m_body_orientation.z << ',' << bk.m_body_orientation.w << ','
                    << bf.m_balance_health << '\n';
            }
        }
        return out.good();
    }

    // Exportación CSV compacta (delega a exportBiomechCsv si no hay entidades estándar y sí huesos biomecánicos).
    bool exportCsv(const std::string& path) const {
        if (m_entity_ids.empty() && hasBiomechFrames()) {
            return exportBiomechCsv(path);
        }
        std::ofstream out(path);
        if (!out.is_open()) {
            return false;
        }
        out.imbue(std::locale::classic());
        out << std::setprecision(7);
        out << "frame,time_sec,step,entity_id,pos_x,pos_y,pos_z,rot_x,rot_y,rot_z,rot_w\n";
        for (VG_Size f = 0; f < m_frames.size(); ++f) {
            const VG_AnimationFrame& frame = m_frames[f];
            for (const VG_EntityKeyframe& kf : frame.m_entities) {
                out << f << ','
                    << frame.m_time_sec << ','
                    << frame.m_step << ','
                    << kf.m_entity_id << ','
                    << kf.m_position.x << ',' << kf.m_position.y << ',' << kf.m_position.z << ','
                    << kf.m_orientation.x << ',' << kf.m_orientation.y << ',' << kf.m_orientation.z << ',' << kf.m_orientation.w << '\n';
            }
        }
        return out.good();
    }
};

} // namespace vg
