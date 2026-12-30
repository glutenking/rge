#pragma once

#include "vg/vg_asset_types.hpp"
#include "vg/vg_rigid_body.hpp"
#include "vg/vg_types.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <string>
#include <vector>

#include <glm/gtc/matrix_transform.hpp>

namespace vg {

enum class VG_JointType : uint8_t {
    BallSocket = 0, // Sin límite angular (solo pivote de posición)
    ConeTwist  = 1, // Hombro, cadera, columna, cuello (cono de swing + torsión axial)
    Hinge      = 2  // Rodilla, codo (1 eje de bisagra + límites [min, max])
};

// Restricción articular XPBD entre dos cuerpos rígidos (hueso padre A y hueso hijo B)
struct VG_JointConstraint {
    VG_Index m_body_a = 0;
    VG_Index m_body_b = 0;
    VG_JointType m_type = VG_JointType::ConeTwist;

    VG_Vec3 m_local_anchor_a{0.0f};
    VG_Vec3 m_local_anchor_b{0.0f};

    // Eje principal del hueso (en espacio local de A y B) para límites de cono/torsión
    VG_Vec3 m_local_axis_a{0.0f, 1.0f, 0.0f};
    VG_Vec3 m_local_axis_b{0.0f, 1.0f, 0.0f};

    // Eje ortogonal de referencia (para medir torsión o eje de bisagra en Hinge)
    VG_Vec3 m_local_ortho_a{1.0f, 0.0f, 0.0f};
    VG_Vec3 m_local_ortho_b{1.0f, 0.0f, 0.0f};

    VG_Real m_pos_compliance = 0.0f;       // 0 = articulación rígida sin elongación
    VG_Real m_ang_compliance = 0.0001f;    // Compliance de los topes anatómicos
    VG_Real m_swing_limit_rad = 1.05f;     // ~60 deg por defecto para ConeTwist
    VG_Real m_twist_limit_rad = 0.65f;     // ~37 deg
    VG_Real m_hinge_min_rad = -0.05f;      // Límite inferior de bisagra
    VG_Real m_hinge_max_rad = 2.25f;       // ~130 deg flexión anatómica
    VG_Real m_angular_damping = 0.04f;     // Amortiguamiento interno de la cápsula articular
};

// Restricción unilateral de ligamento biológico (solo actúa a tracción cuando dist > m_max_length_m)
struct VG_LigamentConstraint {
    VG_Index m_body_a = 0;
    VG_Index m_body_b = 0;
    VG_Vec3 m_local_anchor_a{0.0f};
    VG_Vec3 m_local_anchor_b{0.0f};
    VG_Real m_rest_length_m = 0.10f;
    VG_Real m_max_length_m = 0.115f;       // Holgura anatómica antes de tensarse
    VG_Real m_compliance = 0.00005f;       // Muy rígido (tejido fibroso colágeno)
    VG_Real m_tear_strain = 0.85f;         // Deformación relativa máxima antes de rotura (0 = irrompible)
    VG_Real m_current_strain = 0.0f;       // Para mapa de calor visual en el editor
    uint8_t m_torn = 0;
};

namespace detail {

inline void applyRigidPosImpulseXPBD(
    VG_RigidBodySystem& bodies,
    VG_Index body_a,
    VG_Index body_b,
    const VG_Vec3& r_local_a,
    const VG_Vec3& r_local_b,
    const VG_Vec3& corr_dir, // unit vector from B toward A (or error direction)
    VG_Real error_mag,       // positive scalar magnitude to close
    VG_Real compliance,
    VG_Real h_sec
) {
    if (error_mag <= 1e-7f) return;

    const bool act_a = (bodies.m_inv_masses[body_a] > 0.0f) && (bodies.m_is_sleeping[body_a] == 0);
    const bool act_b = (bodies.m_inv_masses[body_b] > 0.0f) && (bodies.m_is_sleeping[body_b] == 0);
    if (!act_a && !act_b) return;

    const VG_Real w_a = act_a ? bodies.m_inv_masses[body_a] : 0.0f;
    const VG_Real w_b = act_b ? bodies.m_inv_masses[body_b] : 0.0f;
    const VG_Vec3 inv_Ia = act_a ? bodies.m_inv_inertias[body_a] : VG_Vec3(0.0f);
    const VG_Vec3 inv_Ib = act_b ? bodies.m_inv_inertias[body_b] : VG_Vec3(0.0f);

    const VG_Quat q_a = bodies.m_orientations[body_a];
    const VG_Quat q_b = bodies.m_orientations[body_b];
    const VG_Vec3 n_loc_a = glm::conjugate(q_a) * corr_dir;
    const VG_Vec3 n_loc_b = glm::conjugate(q_b) * corr_dir;
    const VG_Vec3 rn_loc_a = glm::cross(r_local_a, n_loc_a);
    const VG_Vec3 rn_loc_b = glm::cross(r_local_b, n_loc_b);

    const VG_Real gen_wa = w_a + glm::dot(rn_loc_a, inv_Ia * rn_loc_a);
    const VG_Real gen_wb = w_b + glm::dot(rn_loc_b, inv_Ib * rn_loc_b);
    const VG_Real alpha_tilde = compliance / std::max(h_sec * h_sec, 1e-10f);
    const VG_Real denom = gen_wa + gen_wb + alpha_tilde;
    if (denom <= 1e-9f) return;

    // A se mueve hacia -corr_dir y B hacia +corr_dir para cerrar (pA - pB)
    const VG_Real lambda = error_mag / denom;
    const VG_Vec3 p = lambda * corr_dir;

    if (act_a) {
        bodies.m_positions[body_a] -= w_a * p;
        const VG_Vec3 dtheta_a = q_a * (inv_Ia * (rn_loc_a * (-lambda)));
        const VG_Quat dq_a(0.0f, dtheta_a.x, dtheta_a.y, dtheta_a.z);
        bodies.m_orientations[body_a] = glm::normalize(q_a + 0.5f * (dq_a * q_a));
    }
    if (act_b) {
        bodies.m_positions[body_b] += w_b * p;
        const VG_Vec3 dtheta_b = q_b * (inv_Ib * (rn_loc_b * lambda));
        const VG_Quat dq_b(0.0f, dtheta_b.x, dtheta_b.y, dtheta_b.z);
        bodies.m_orientations[body_b] = glm::normalize(q_b + 0.5f * (dq_b * q_b));
    }
}

// Aplica corrección angular XPBD: rota A por +dtheta_a y B por -dtheta_b alrededor de axis_world
inline void applyRigidAngularCorrectionXPBD(
    VG_RigidBodySystem& bodies,
    VG_Index body_a,
    VG_Index body_b,
    const VG_Vec3& axis_world,
    VG_Real angle_rad,
    VG_Real compliance,
    VG_Real h_sec
) {
    if (std::abs(angle_rad) <= 1e-6f) return;

    const bool act_a = (bodies.m_inv_masses[body_a] > 0.0f) && (bodies.m_is_sleeping[body_a] == 0);
    const bool act_b = (bodies.m_inv_masses[body_b] > 0.0f) && (bodies.m_is_sleeping[body_b] == 0);
    if (!act_a && !act_b) return;

    const VG_Vec3 inv_Ia = act_a ? bodies.m_inv_inertias[body_a] : VG_Vec3(0.0f);
    const VG_Vec3 inv_Ib = act_b ? bodies.m_inv_inertias[body_b] : VG_Vec3(0.0f);

    const VG_Quat q_a = bodies.m_orientations[body_a];
    const VG_Quat q_b = bodies.m_orientations[body_b];
    const VG_Vec3 n_loc_a = glm::conjugate(q_a) * axis_world;
    const VG_Vec3 n_loc_b = glm::conjugate(q_b) * axis_world;

    const VG_Real wa = glm::dot(n_loc_a, inv_Ia * n_loc_a);
    const VG_Real wb = glm::dot(n_loc_b, inv_Ib * n_loc_b);
    const VG_Real alpha_tilde = compliance / std::max(h_sec * h_sec, 1e-10f);
    const VG_Real denom = wa + wb + alpha_tilde;
    if (denom <= 1e-9f) return;

    const VG_Real lambda = angle_rad / denom;
    if (act_a) {
        const VG_Vec3 dt_a = q_a * (inv_Ia * (n_loc_a * lambda));
        const VG_Quat dq_a(0.0f, dt_a.x, dt_a.y, dt_a.z);
        bodies.m_orientations[body_a] = glm::normalize(q_a + 0.5f * (dq_a * q_a));
    }
    if (act_b) {
        const VG_Vec3 dt_b = q_b * (inv_Ib * (n_loc_b * (-lambda)));
        const VG_Quat dq_b(0.0f, dt_b.x, dt_b.y, dt_b.z);
        bodies.m_orientations[body_b] = glm::normalize(q_b + 0.5f * (dq_b * q_b));
    }
}

inline std::string toLowerCopy(const std::string& s) {
    std::string out = s;
    std::transform(out.begin(), out.end(), out.begin(), [](unsigned char c) {
        return static_cast<char>(std::tolower(c));
    });
    return out;
}

} // namespace detail

// Sistema biomecánico XPBD: articulaciones anatómicas + ligamentos de tensión.
// Cero asignaciones dinámicas dentro de solve().
struct VG_BiomechSystem {
    std::vector<VG_JointConstraint> m_joints;
    std::vector<VG_LigamentConstraint> m_ligaments;

    void clear() {
        m_joints.clear();
        m_ligaments.clear();
    }

    bool empty() const {
        return m_joints.empty() && m_ligaments.empty();
    }

    void solve(VG_RigidBodySystem& bodies, VG_Real h_sec) {
        const VG_Size bcount = bodies.size();
        if (bcount == 0) return;

        // 1. Resolver articulaciones (pivote de posición + límites angulares anatómicos)
        for (const VG_JointConstraint& j : m_joints) {
            if (j.m_body_a >= bcount || j.m_body_b >= bcount) continue;

            // Despertar ambos huesos si uno está despierto y el otro dormido
            const bool sleep_a = bodies.m_is_sleeping[j.m_body_a] != 0;
            const bool sleep_b = bodies.m_is_sleeping[j.m_body_b] != 0;
            if (sleep_a != sleep_b) {
                if (bodies.m_inv_masses[j.m_body_a] > 0.0f) bodies.wakeBody(j.m_body_a);
                if (bodies.m_inv_masses[j.m_body_b] > 0.0f) bodies.wakeBody(j.m_body_b);
            }

            // A) Restricción de posición del pivote articular
            const VG_Vec3 p_a = bodies.m_positions[j.m_body_a] + (bodies.m_orientations[j.m_body_a] * j.m_local_anchor_a);
            const VG_Vec3 p_b = bodies.m_positions[j.m_body_b] + (bodies.m_orientations[j.m_body_b] * j.m_local_anchor_b);
            const VG_Vec3 diff = p_a - p_b;
            const VG_Real dist = glm::length(diff);
            if (dist > 1e-6f) {
                detail::applyRigidPosImpulseXPBD(
                    bodies, j.m_body_a, j.m_body_b,
                    j.m_local_anchor_a, j.m_local_anchor_b,
                    diff / dist, dist, j.m_pos_compliance, h_sec
                );
            }

            // B) Límites angulares según tipo anatómico
            if (j.m_type == VG_JointType::ConeTwist) {
                const VG_Vec3 ax_a = glm::normalize(bodies.m_orientations[j.m_body_a] * j.m_local_axis_a);
                const VG_Vec3 ax_b = glm::normalize(bodies.m_orientations[j.m_body_b] * j.m_local_axis_b);
                const VG_Real cos_swing = std::clamp(glm::dot(ax_a, ax_b), -1.0f, 1.0f);
                const VG_Real swing_rad = std::acos(cos_swing);
                if (swing_rad > j.m_swing_limit_rad) {
                    const VG_Vec3 cross_ab = glm::cross(ax_a, ax_b);
                    const VG_Real clen = glm::length(cross_ab);
                    if (clen > 1e-5f) {
                        const VG_Vec3 swing_axis = cross_ab / clen;
                        const VG_Real excess = swing_rad - j.m_swing_limit_rad;
                        detail::applyRigidAngularCorrectionXPBD(
                            bodies, j.m_body_a, j.m_body_b,
                            swing_axis, excess, j.m_ang_compliance, h_sec
                        );
                    }
                }

                // Límite de torsión axial (twist) alrededor del eje principal
                const VG_Vec3 ax_a2 = glm::normalize(bodies.m_orientations[j.m_body_a] * j.m_local_axis_a);
                const VG_Vec3 ax_b2 = glm::normalize(bodies.m_orientations[j.m_body_b] * j.m_local_axis_b);
                VG_Vec3 twist_axis = ax_a2 + ax_b2;
                const VG_Real tlen = glm::length(twist_axis);
                if (tlen > 1e-4f) {
                    twist_axis /= tlen;
                    VG_Vec3 oa = bodies.m_orientations[j.m_body_a] * j.m_local_ortho_a;
                    VG_Vec3 ob = bodies.m_orientations[j.m_body_b] * j.m_local_ortho_b;
                    oa -= glm::dot(oa, twist_axis) * twist_axis;
                    ob -= glm::dot(ob, twist_axis) * twist_axis;
                    const VG_Real la = glm::length(oa);
                    const VG_Real lb = glm::length(ob);
                    if (la > 1e-4f && lb > 1e-4f) {
                        oa /= la;
                        ob /= lb;
                        const VG_Real sin_t = glm::dot(glm::cross(oa, ob), twist_axis);
                        const VG_Real cos_t = std::clamp(glm::dot(oa, ob), -1.0f, 1.0f);
                        const VG_Real twist_rad = std::atan2(sin_t, cos_t);
                        if (std::abs(twist_rad) > j.m_twist_limit_rad) {
                            const VG_Real excess = (twist_rad > 0.0f)
                                ? (twist_rad - j.m_twist_limit_rad)
                                : (twist_rad + j.m_twist_limit_rad);
                            detail::applyRigidAngularCorrectionXPBD(
                                bodies, j.m_body_a, j.m_body_b,
                                twist_axis, excess, j.m_ang_compliance, h_sec
                            );
                        }
                    }
                }
            } else if (j.m_type == VG_JointType::Hinge) {
                // 1) Alinear los dos ejes de bisagra (elimina 2 grados de libertad rotacionales)
                const VG_Vec3 ha = glm::normalize(bodies.m_orientations[j.m_body_a] * j.m_local_ortho_a);
                const VG_Vec3 hb = glm::normalize(bodies.m_orientations[j.m_body_b] * j.m_local_ortho_b);
                const VG_Vec3 align_cross = glm::cross(ha, hb);
                const VG_Real align_sin = glm::length(align_cross);
                if (align_sin > 1e-5f) {
                    const VG_Real align_angle = std::atan2(align_sin, std::clamp(glm::dot(ha, hb), -1.0f, 1.0f));
                    detail::applyRigidAngularCorrectionXPBD(
                        bodies, j.m_body_a, j.m_body_b,
                        align_cross / align_sin, align_angle, j.m_ang_compliance * 0.5f, h_sec
                    );
                }

                // 2) Limitar el ángulo firmado de flexión [hinge_min_rad, hinge_max_rad]
                const VG_Vec3 h_axis = glm::normalize(bodies.m_orientations[j.m_body_a] * j.m_local_ortho_a);
                VG_Vec3 ba = bodies.m_orientations[j.m_body_a] * j.m_local_axis_a;
                VG_Vec3 bb = bodies.m_orientations[j.m_body_b] * j.m_local_axis_b;
                ba -= glm::dot(ba, h_axis) * h_axis;
                bb -= glm::dot(bb, h_axis) * h_axis;
                const VG_Real lba = glm::length(ba);
                const VG_Real lbb = glm::length(bb);
                if (lba > 1e-4f && lbb > 1e-4f) {
                    ba /= lba;
                    bb /= lbb;
                    const VG_Real sin_phi = glm::dot(glm::cross(ba, bb), h_axis);
                    const VG_Real cos_phi = std::clamp(glm::dot(ba, bb), -1.0f, 1.0f);
                    const VG_Real phi = std::atan2(sin_phi, cos_phi);
                    if (phi < j.m_hinge_min_rad) {
                        detail::applyRigidAngularCorrectionXPBD(
                            bodies, j.m_body_a, j.m_body_b,
                            h_axis, phi - j.m_hinge_min_rad, j.m_ang_compliance, h_sec
                        );
                    } else if (phi > j.m_hinge_max_rad) {
                        detail::applyRigidAngularCorrectionXPBD(
                            bodies, j.m_body_a, j.m_body_b,
                            h_axis, phi - j.m_hinge_max_rad, j.m_ang_compliance, h_sec
                        );
                    }
                }
            }

            // C) Amortiguamiento relativo suave de velocidad angular en la articulación
            if (j.m_angular_damping > 0.0f) {
                const bool act_a = (bodies.m_inv_masses[j.m_body_a] > 0.0f) && (bodies.m_is_sleeping[j.m_body_a] == 0);
                const bool act_b = (bodies.m_inv_masses[j.m_body_b] > 0.0f) && (bodies.m_is_sleeping[j.m_body_b] == 0);
                if (act_a && act_b) {
                    const VG_Vec3 rel_w = bodies.m_angular_velocities[j.m_body_b] - bodies.m_angular_velocities[j.m_body_a];
                    const VG_Vec3 damp = rel_w * std::clamp(j.m_angular_damping, 0.0f, 0.35f);
                    bodies.m_angular_velocities[j.m_body_a] += damp * 0.5f;
                    bodies.m_angular_velocities[j.m_body_b] -= damp * 0.5f;
                }
            }
        }

        // 2. Resolver ligamentos (tracción unilateral + cálculo de strain + rotura opcional)
        for (VG_LigamentConstraint& lig : m_ligaments) {
            if (lig.m_torn != 0 || lig.m_body_a >= bcount || lig.m_body_b >= bcount) {
                continue;
            }
            const VG_Vec3 p_a = bodies.m_positions[lig.m_body_a] + (bodies.m_orientations[lig.m_body_a] * lig.m_local_anchor_a);
            const VG_Vec3 p_b = bodies.m_positions[lig.m_body_b] + (bodies.m_orientations[lig.m_body_b] * lig.m_local_anchor_b);
            const VG_Vec3 diff = p_a - p_b;
            const VG_Real dist = glm::length(diff);
            if (dist <= lig.m_max_length_m) {
                lig.m_current_strain = 0.0f;
                continue;
            }

            const VG_Real stretch = dist - lig.m_max_length_m;
            const VG_Real denom_len = std::max(lig.m_max_length_m, 1e-4f);
            lig.m_current_strain = stretch / denom_len;
            if (lig.m_tear_strain > 0.0f && lig.m_current_strain > lig.m_tear_strain) {
                lig.m_torn = 1;
                continue;
            }

            detail::applyRigidPosImpulseXPBD(
                bodies, lig.m_body_a, lig.m_body_b,
                lig.m_local_anchor_a, lig.m_local_anchor_b,
                diff / dist, stretch, lig.m_compliance, h_sec
            );
        }
    }
};

// Vínculo entre un VG_Armature de Blender y sus cuerpos rígidos simulados en VG_RigidBodySystem
struct VG_BiomechRigBinding {
    bool m_active = false;
    VG_SignedIndex m_no_collide_group = 1;
    std::vector<VG_Index> m_bone_to_rigid;
    std::vector<VG_Mat4> m_body_to_bone_local; // Transform de hueso en el marco local de su cuerpo rígido

    void clear() {
        m_active = false;
        m_bone_to_rigid.clear();
        m_body_to_bone_local.clear();
    }

    // Reconstruye las matrices globales de cada hueso desde las posiciones/rotaciones simuladas
    void syncGlobalPoseFromRigids(
        const VG_RigidBodySystem& bodies,
        std::vector<VG_Mat4>& out_global_pose
    ) const {
        if (!m_active) return;
        const VG_Size n = m_bone_to_rigid.size();
        out_global_pose.resize(n, VG_Mat4(1.0f));
        for (VG_Size i = 0; i < n; ++i) {
            const VG_Index b_idx = m_bone_to_rigid[i];
            if (b_idx >= bodies.size()) continue;
            const VG_Mat4 body_world =
                glm::translate(VG_Mat4(1.0f), bodies.m_positions[b_idx]) *
                glm::mat4_cast(bodies.m_orientations[b_idx]);
            out_global_pose[i] = body_world * m_body_to_bone_local[i];
        }
    }
};

// Construye automáticamente un esqueleto físico articulado (huesos rígidos + articulaciones + ligamentos)
// a partir del VG_Armature importado de un archivo .glb de Blender.
inline bool vg_buildBiomechRigFromArmature(
    const VG_Armature& armature,
    VG_RigidBodySystem& bodies,
    VG_BiomechSystem& biomech,
    VG_BiomechRigBinding& out_binding,
    const VG_Vec3& world_offset = VG_Vec3(0.0f),
    VG_SignedIndex no_collide_group = 1
) {
    out_binding.clear();
    if (armature.empty()) return false;

    const VG_Size bone_count = armature.boneCount();
    std::vector<VG_Mat4> rest_local;
    std::vector<VG_Mat4> rest_global;
    armature.fillRestLocalPose(rest_local);
    armature.computeGlobalTransforms(rest_local, rest_global);

    out_binding.m_no_collide_group = no_collide_group;
    out_binding.m_bone_to_rigid.resize(bone_count, 0);
    out_binding.m_body_to_bone_local.resize(bone_count, VG_Mat4(1.0f));

    std::vector<VG_Vec3> bone_dirs(bone_count, VG_Vec3(0.0f, 1.0f, 0.0f));
    std::vector<VG_Vec3> bone_centers_w(bone_count, VG_Vec3(0.0f));

    // 1. Crear un cuerpo rígido anatómico por cada hueso del Armature
    for (VG_Size i = 0; i < bone_count; ++i) {
        const VG_Bone& bone = armature.m_bones[i];
        const VG_Vec3 head_w = world_offset + VG_Vec3(rest_global[i][3]);

        // Determinar dirección del segmento óseo hacia hijos o continuando desde el padre
        VG_Vec3 tail_dir(0.0f, 1.0f, 0.0f);
        VG_Real seg_len = std::max(0.14f, bone.m_length_m);

        VG_Vec3 child_avg(0.0f);
        VG_Index child_count = 0;
        for (VG_Size c = 0; c < bone_count; ++c) {
            if (armature.m_bones[c].m_parent_bone == static_cast<VG_SignedIndex>(i)) {
                child_avg += (world_offset + VG_Vec3(rest_global[c][3]));
                ++child_count;
            }
        }

        const std::string lname = detail::toLowerCopy(bone.m_name);
        const bool is_arm = (lname.find("arm") != std::string::npos);
        const bool is_leg = (lname.find("thigh") != std::string::npos || lname.find("shin") != std::string::npos || lname.find("leg") != std::string::npos);
        const bool is_torso = (lname.find("pelvis") != std::string::npos || lname.find("spine") != std::string::npos || lname.find("chest") != std::string::npos);
        const bool is_head = (lname.find("head") != std::string::npos);

        if (child_count == 1) {
            const VG_Vec3 diff = child_avg - head_w;
            const VG_Real dlen = glm::length(diff);
            if (dlen > 1e-4f) {
                tail_dir = diff / dlen;
                seg_len = dlen;
            }
        } else if (child_count > 1 && is_torso) {
            // Para pelvis o pecho con varios hijos (columna + brazos/piernas), orientar hacia arriba (+Y)
            tail_dir = VG_Vec3(0.0f, 1.0f, 0.0f);
            seg_len = (lname.find("pelvis") != std::string::npos) ? 0.18f : 0.22f;
        } else if (bone.m_parent_bone >= 0) {
            const VG_Vec3 phead = world_offset + VG_Vec3(rest_global[static_cast<VG_Size>(bone.m_parent_bone)][3]);
            const VG_Vec3 diff = head_w - phead;
            const VG_Real dlen = glm::length(diff);
            if (dlen > 1e-4f) {
                tail_dir = diff / dlen;
            }
            if (is_leg) {
                tail_dir = VG_Vec3(0.0f, -1.0f, 0.0f);
                seg_len = 0.42f;
            } else if (is_head) {
                tail_dir = VG_Vec3(0.0f, 1.0f, 0.0f);
                seg_len = 0.20f;
            } else if (is_arm) {
                seg_len = 0.26f;
            }
        }

        // Orientar el eje local +Y del cuerpo rígido a lo largo de tail_dir
        VG_Quat body_q(1.0f, 0.0f, 0.0f, 0.0f);
        const VG_Vec3 ref_y(0.0f, 1.0f, 0.0f);
        const VG_Real dot_y = glm::dot(ref_y, tail_dir);
        if (dot_y < -0.999f) {
            body_q = glm::angleAxis(3.14159265f, VG_Vec3(1.0f, 0.0f, 0.0f));
        } else if (dot_y < 0.999f) {
            const VG_Vec3 rot_axis = glm::normalize(glm::cross(ref_y, tail_dir));
            body_q = glm::angleAxis(std::acos(std::clamp(dot_y, -1.0f, 1.0f)), rot_axis);
        }

        // Dimensiones y masa anatómica aproximada (humano adulto ~72 kg)
        VG_Real radius = 0.055f;
        VG_Real mass_kg = 2.5f;
        VG_Vec3 half_extents(radius, std::max(0.06f, seg_len * 0.48f), radius);
        if (is_torso) {
            half_extents = VG_Vec3(0.14f, std::max(0.09f, seg_len * 0.48f), 0.095f);
            mass_kg = (lname.find("chest") != std::string::npos) ? 14.0f : 11.0f;
        } else if (is_head) {
            half_extents = VG_Vec3(0.095f, 0.11f, 0.10f);
            mass_kg = 4.8f;
        } else if (is_leg) {
            radius = (lname.find("thigh") != std::string::npos) ? 0.065f : 0.052f;
            half_extents = VG_Vec3(radius, std::max(0.12f, seg_len * 0.48f), radius);
            mass_kg = (lname.find("thigh") != std::string::npos) ? 8.0f : 4.2f;
        } else if (is_arm) {
            radius = (lname.find("upper") != std::string::npos) ? 0.048f : 0.040f;
            half_extents = VG_Vec3(radius, std::max(0.09f, seg_len * 0.48f), radius);
            mass_kg = (lname.find("upper") != std::string::npos) ? 2.4f : 1.6f;
        }

        const VG_Vec3 center_w = head_w + tail_dir * (seg_len * 0.5f);
        const VG_Index r_idx = bodies.addBox(center_w, half_extents, mass_kg, body_q);
        bodies.m_no_collide_group[r_idx] = no_collide_group;

        out_binding.m_bone_to_rigid[i] = r_idx;
        bone_dirs[i] = tail_dir;
        bone_centers_w[i] = center_w;

        // Matriz local del hueso glTF dentro del cuerpo rígido
        const VG_Mat4 body_world = glm::translate(VG_Mat4(1.0f), center_w) * glm::mat4_cast(body_q);
        const VG_Mat4 bone_world_rest = glm::translate(VG_Mat4(1.0f), world_offset) * rest_global[i];
        out_binding.m_body_to_bone_local[i] = glm::inverse(body_world) * bone_world_rest;
    }

    // 2. Crear articulaciones anatómicas y pares de ligamentos por cada conexión padre-hijo
    for (VG_Size i = 0; i < bone_count; ++i) {
        const VG_SignedIndex p_bone = armature.m_bones[i].m_parent_bone;
        if (p_bone < 0 || static_cast<VG_Size>(p_bone) >= bone_count) continue;

        const VG_Index body_a = out_binding.m_bone_to_rigid[static_cast<VG_Size>(p_bone)];
        const VG_Index body_b = out_binding.m_bone_to_rigid[i];
        const VG_Vec3 pivot_w = world_offset + VG_Vec3(rest_global[i][3]);

        const VG_Quat qa_inv = glm::conjugate(bodies.m_orientations[body_a]);
        const VG_Quat qb_inv = glm::conjugate(bodies.m_orientations[body_b]);

        VG_JointConstraint joint{};
        joint.m_body_a = body_a;
        joint.m_body_b = body_b;
        joint.m_local_anchor_a = qa_inv * (pivot_w - bodies.m_positions[body_a]);
        joint.m_local_anchor_b = qb_inv * (pivot_w - bodies.m_positions[body_b]);

        // Eje principal de reposo compartido en mundo para medir swing desde la pose anatómica
        const VG_Vec3 shared_axis_w = bone_dirs[i];
        VG_Vec3 shared_ortho_w = glm::cross(shared_axis_w, VG_Vec3(0.0f, 0.0f, 1.0f));
        if (glm::length(shared_ortho_w) < 0.1f) {
            shared_ortho_w = glm::cross(shared_axis_w, VG_Vec3(1.0f, 0.0f, 0.0f));
        }
        shared_ortho_w = glm::normalize(shared_ortho_w);

        const std::string lname = detail::toLowerCopy(armature.m_bones[i].m_name);
        if (lname.find("shin") != std::string::npos || lname.find("knee") != std::string::npos) {
            // Rodilla: bisagra en eje X (flexiona hacia atrás [0°, 130°])
            joint.m_type = VG_JointType::Hinge;
            const VG_Vec3 knee_hinge_w(1.0f, 0.0f, 0.0f);
            joint.m_local_axis_a = qa_inv * shared_axis_w;
            joint.m_local_axis_b = qb_inv * shared_axis_w;
            joint.m_local_ortho_a = qa_inv * knee_hinge_w;
            joint.m_local_ortho_b = qb_inv * knee_hinge_w;
            joint.m_hinge_min_rad = -0.05f;
            joint.m_hinge_max_rad = 2.25f;
        } else if (lname.find("forearm") != std::string::npos || lname.find("elbow") != std::string::npos) {
            // Codo: bisagra anatómica
            joint.m_type = VG_JointType::Hinge;
            const VG_Vec3 elbow_hinge_w(0.0f, 1.0f, 0.0f);
            joint.m_local_axis_a = qa_inv * shared_axis_w;
            joint.m_local_axis_b = qb_inv * shared_axis_w;
            joint.m_local_ortho_a = qa_inv * elbow_hinge_w;
            joint.m_local_ortho_b = qb_inv * elbow_hinge_w;
            joint.m_hinge_min_rad = -2.20f;
            joint.m_hinge_max_rad = 2.20f;
        } else if (lname.find("spine") != std::string::npos || lname.find("chest") != std::string::npos) {
            joint.m_type = VG_JointType::ConeTwist;
            joint.m_local_axis_a = qa_inv * shared_axis_w;
            joint.m_local_axis_b = qb_inv * shared_axis_w;
            joint.m_local_ortho_a = qa_inv * shared_ortho_w;
            joint.m_local_ortho_b = qb_inv * shared_ortho_w;
            joint.m_swing_limit_rad = 0.45f; // Columna limitada ~25 deg por segmento
            joint.m_twist_limit_rad = 0.35f;
        } else if (lname.find("head") != std::string::npos) {
            joint.m_type = VG_JointType::ConeTwist;
            joint.m_local_axis_a = qa_inv * shared_axis_w;
            joint.m_local_axis_b = qb_inv * shared_axis_w;
            joint.m_local_ortho_a = qa_inv * shared_ortho_w;
            joint.m_local_ortho_b = qb_inv * shared_ortho_w;
            joint.m_swing_limit_rad = 0.65f;
            joint.m_twist_limit_rad = 0.85f;
        } else {
            // Hombros y caderas: rango amplio ConeTwist
            joint.m_type = VG_JointType::ConeTwist;
            joint.m_local_axis_a = qa_inv * shared_axis_w;
            joint.m_local_axis_b = qb_inv * shared_axis_w;
            joint.m_local_ortho_a = qa_inv * shared_ortho_w;
            joint.m_local_ortho_b = qb_inv * shared_ortho_w;
            joint.m_swing_limit_rad = 1.30f; // ~75 deg
            joint.m_twist_limit_rad = 0.75f;
        }
        biomech.m_joints.push_back(joint);

        // Par de ligamentos colaterales estabilizando la cápsula articular
        const VG_Vec3 side_offset = shared_ortho_w * 0.045f;
        const VG_Vec3 along_offset = shared_axis_w * 0.055f;
        for (VG_Real sign : {-1.0f, 1.0f}) {
            const VG_Vec3 anchor_a_w = pivot_w - along_offset + side_offset * sign;
            const VG_Vec3 anchor_b_w = pivot_w + along_offset + side_offset * sign;
            const VG_Real rest_len = glm::length(anchor_b_w - anchor_a_w);

            VG_LigamentConstraint lig{};
            lig.m_body_a = body_a;
            lig.m_body_b = body_b;
            lig.m_local_anchor_a = qa_inv * (anchor_a_w - bodies.m_positions[body_a]);
            lig.m_local_anchor_b = qb_inv * (anchor_b_w - bodies.m_positions[body_b]);
            lig.m_rest_length_m = rest_len;
            lig.m_max_length_m = rest_len * 1.18f; // 18% holgura fisiológica antes de entrar en tensión
            lig.m_compliance = 0.00008f;
            lig.m_tear_strain = 1.25f;
            biomech.m_ligaments.push_back(lig);
        }
    }

    out_binding.m_active = true;
    return true;
}

} // namespace vg
