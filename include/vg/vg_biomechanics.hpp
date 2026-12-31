#pragma once

#include "vg/vg_asset_types.hpp"
#include "vg/vg_rigid_body.hpp"
#include "vg/vg_triangle_bvh.hpp"
#include "vg/vg_types.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <fstream>
#include <sstream>
#include <string>
#include <string_view>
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

// Fibra muscular contráctil activa (Unidad Músculo-Tendón Hill-type en XPBD):
// Al activar a(t) in [0, 1], su longitud objetivo se acorta L_target = L0 * (1 - max_contraction * a),
// generando tracción y torque real sobre los dos huesos unidos.
struct VG_MuscleFiberConstraint {
    std::string m_name;
    VG_Index m_body_a = 0;
    VG_Index m_body_b = 0;
    VG_Vec3 m_local_origin_a{0.0f};
    VG_Vec3 m_local_insert_b{0.0f};
    VG_Real m_rest_length_m = 0.25f;
    VG_Real m_max_contraction = 0.40f;     // Acortamiento fisiológico máximo (~40%)
    VG_Real m_activation = 0.0f;           // Señal neural a(t) en [0, 1]
    VG_Real m_peak_compliance = 0.00018f;  // Compliance XPBD a activación máxima (a = 1)
    VG_Real m_current_tension = 0.0f;      // Lectura normalizada [0, 1+] para mapa de calor
    VG_Real m_belly_radius_m = 0.024f;     // Radio anatómico del vientre muscular en reposo
    VG_Real m_proximal_tendon_frac = 0.20f;// Fracción tendinosa proximal (inserción hueso A)
    VG_Real m_distal_tendon_frac = 0.22f;  // Fracción tendinosa distal (inserción hueso B)
};

// Tendón anatómico dedicado (colágeno denso con retroceso elástico: Aquiles, rotuliano, bicipital, etc.)
struct VG_TendonConstraint {
    std::string m_name;
    VG_Index m_body_a = 0;
    VG_Index m_body_b = 0;
    VG_Vec3 m_local_anchor_a{0.0f};
    VG_Vec3 m_local_anchor_b{0.0f};
    VG_Real m_rest_length_m = 0.12f;
    VG_Real m_radius_m = 0.009f;
    VG_Real m_compliance = 0.0014f;       // Colágeno elástico-rígido (permite excursión fisiológica con vientre muscular)
    VG_Real m_rupture_strain = 0.65f;
    VG_Real m_current_strain = 0.0f;
    uint8_t m_ruptured = 0;
};

namespace detail {

inline VG_Vec3 safeNormalizeVec(const VG_Vec3& v, const VG_Vec3& fallback = VG_Vec3(0.0f, 1.0f, 0.0f)) {
    const VG_Real len_sq = glm::dot(v, v);
    if (!std::isfinite(len_sq) || len_sq <= 1e-10f) {
        return fallback;
    }
    return v / std::sqrt(len_sq);
}

inline VG_Vec3 pickPerpAxis(const VG_Vec3& axis) {
    const VG_Vec3 ref = (std::abs(axis.x) < 0.8f) ? VG_Vec3(1.0f, 0.0f, 0.0f) : VG_Vec3(0.0f, 0.0f, 1.0f);
    return safeNormalizeVec(glm::cross(axis, ref), VG_Vec3(0.0f, 1.0f, 0.0f));
}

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
    if (body_a == body_b || !std::isfinite(error_mag) || error_mag <= 1e-7f) return;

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
    const VG_Real alpha_tilde = std::max(0.0f, compliance) / std::max(h_sec * h_sec, 1e-10f);
    const VG_Real denom = gen_wa + gen_wb + alpha_tilde;
    if (!std::isfinite(denom) || denom <= 1e-9f) return;

    // A se mueve hacia -corr_dir y B hacia +corr_dir para cerrar (pA - pB)
    const VG_Real lambda = error_mag / denom;
    if (!std::isfinite(lambda)) return;
    const VG_Vec3 p = lambda * corr_dir;

    if (act_a) {
        bodies.m_positions[body_a] -= w_a * p;
        const VG_Vec3 dtheta_a = q_a * (inv_Ia * (rn_loc_a * (-lambda)));
        const VG_Quat dq_a(0.0f, dtheta_a.x, dtheta_a.y, dtheta_a.z);
        bodies.m_orientations[body_a] = vg_safeNormalizeQuat(q_a + 0.5f * (dq_a * q_a));
    }
    if (act_b) {
        bodies.m_positions[body_b] += w_b * p;
        const VG_Vec3 dtheta_b = q_b * (inv_Ib * (rn_loc_b * lambda));
        const VG_Quat dq_b(0.0f, dtheta_b.x, dtheta_b.y, dtheta_b.z);
        bodies.m_orientations[body_b] = vg_safeNormalizeQuat(q_b + 0.5f * (dq_b * q_b));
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
    if (body_a == body_b || !std::isfinite(angle_rad) || std::abs(angle_rad) <= 1e-6f) return;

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
    const VG_Real alpha_tilde = std::max(0.0f, compliance) / std::max(h_sec * h_sec, 1e-10f);
    const VG_Real denom = wa + wb + alpha_tilde;
    if (!std::isfinite(denom) || denom <= 1e-9f) return;

    const VG_Real lambda = angle_rad / denom;
    if (!std::isfinite(lambda)) return;
    if (act_a) {
        const VG_Vec3 dt_a = q_a * (inv_Ia * (n_loc_a * lambda));
        const VG_Quat dq_a(0.0f, dt_a.x, dt_a.y, dt_a.z);
        bodies.m_orientations[body_a] = vg_safeNormalizeQuat(q_a + 0.5f * (dq_a * q_a));
    }
    if (act_b) {
        const VG_Vec3 dt_b = q_b * (inv_Ib * (n_loc_b * (-lambda)));
        const VG_Quat dq_b(0.0f, dt_b.x, dt_b.y, dt_b.z);
        bodies.m_orientations[body_b] = vg_safeNormalizeQuat(q_b + 0.5f * (dq_b * q_b));
    }
}

inline std::string toLowerCopy(const std::string& s) {
    std::string out = s;
    std::transform(out.begin(), out.end(), out.begin(), [](unsigned char c) {
        return static_cast<char>(std::tolower(c));
    });
    return out;
}

// Búsqueda insensible a mayúsculas sin asignaciones en heap (seguro dentro de step()).
inline bool containsIgnoreCase(std::string_view hay, std::string_view needle) {
    if (needle.empty()) return true;
    if (needle.size() > hay.size()) return false;
    for (std::size_t i = 0; i + needle.size() <= hay.size(); ++i) {
        bool match = true;
        for (std::size_t j = 0; j < needle.size(); ++j) {
            const unsigned char a = static_cast<unsigned char>(hay[i + j]);
            const unsigned char b = static_cast<unsigned char>(needle[j]);
            if (std::tolower(a) != std::tolower(b)) {
                match = false;
                break;
            }
        }
        if (match) return true;
    }
    return false;
}

} // namespace detail

// Sistema biomecánico XPBD: articulaciones anatómicas + ligamentos de tensión + músculos activos.
// Cero asignaciones dinámicas dentro de solve().
struct VG_BiomechSystem {
    std::vector<VG_JointConstraint> m_joints;
    std::vector<VG_LigamentConstraint> m_ligaments;
    std::vector<VG_TendonConstraint> m_tendons;
    std::vector<VG_MuscleFiberConstraint> m_muscles;

    void clear() {
        m_joints.clear();
        m_ligaments.clear();
        m_tendons.clear();
        m_muscles.clear();
    }

    bool empty() const {
        return m_joints.empty() && m_ligaments.empty() && m_tendons.empty() && m_muscles.empty();
    }

    void relaxAllMuscles() {
        for (VG_MuscleFiberConstraint& m : m_muscles) {
            m.m_activation = 0.0f;
            m.m_current_tension = 0.0f;
        }
    }

    void setAllMuscleActivation(VG_Real activation) {
        const VG_Real a = std::clamp(activation, 0.0f, 1.0f);
        for (VG_MuscleFiberConstraint& m : m_muscles) {
            m.m_activation = a;
        }
    }

    void setMuscleActivationByKeyword(std::string_view keyword, VG_Real activation) {
        const VG_Real a = std::clamp(activation, 0.0f, 1.0f);
        for (VG_MuscleFiberConstraint& m : m_muscles) {
            if (detail::containsIgnoreCase(m.m_name, keyword)) {
                m.m_activation = a;
            }
        }
    }

    VG_Real averageMuscleActivation() const {
        if (m_muscles.empty()) return 0.0f;
        VG_Real sum = 0.0f;
        for (const VG_MuscleFiberConstraint& m : m_muscles) {
            sum += m.m_activation;
        }
        return sum / static_cast<VG_Real>(m_muscles.size());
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
                const VG_Vec3 ax_a = detail::safeNormalizeVec(bodies.m_orientations[j.m_body_a] * j.m_local_axis_a, VG_Vec3(0.0f, 1.0f, 0.0f));
                const VG_Vec3 ax_b = detail::safeNormalizeVec(bodies.m_orientations[j.m_body_b] * j.m_local_axis_b, VG_Vec3(0.0f, 1.0f, 0.0f));
                const VG_Real cos_swing = std::clamp(glm::dot(ax_a, ax_b), -1.0f, 1.0f);
                const VG_Real swing_rad = std::acos(cos_swing);
                if (swing_rad > j.m_swing_limit_rad) {
                    const VG_Vec3 cross_ab = glm::cross(ax_a, ax_b);
                    const VG_Real clen = glm::length(cross_ab);
                    // Fallback determinista para singularidad 180 deg (dot == -1)
                    const VG_Vec3 swing_axis = (clen > 1e-5f) ? (cross_ab / clen) : detail::pickPerpAxis(ax_a);
                    const VG_Real excess = swing_rad - j.m_swing_limit_rad;
                    detail::applyRigidAngularCorrectionXPBD(
                        bodies, j.m_body_a, j.m_body_b,
                        swing_axis, excess, j.m_ang_compliance, h_sec
                    );
                }

                // Límite de torsión axial (twist) alrededor del eje principal
                const VG_Vec3 ax_a2 = detail::safeNormalizeVec(bodies.m_orientations[j.m_body_a] * j.m_local_axis_a, VG_Vec3(0.0f, 1.0f, 0.0f));
                const VG_Vec3 ax_b2 = detail::safeNormalizeVec(bodies.m_orientations[j.m_body_b] * j.m_local_axis_b, VG_Vec3(0.0f, 1.0f, 0.0f));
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
                // 1) Alinear los dos ejes de bisagra (elimina 2 grados de libertad rotacionales; maneja 180 deg)
                const VG_Vec3 ha = detail::safeNormalizeVec(bodies.m_orientations[j.m_body_a] * j.m_local_ortho_a, VG_Vec3(1.0f, 0.0f, 0.0f));
                const VG_Vec3 hb = detail::safeNormalizeVec(bodies.m_orientations[j.m_body_b] * j.m_local_ortho_b, VG_Vec3(1.0f, 0.0f, 0.0f));
                const VG_Vec3 align_cross = glm::cross(ha, hb);
                const VG_Real align_sin = glm::length(align_cross);
                const VG_Real align_cos = std::clamp(glm::dot(ha, hb), -1.0f, 1.0f);
                if (align_sin > 1e-5f) {
                    const VG_Real align_angle = std::atan2(align_sin, align_cos);
                    detail::applyRigidAngularCorrectionXPBD(
                        bodies, j.m_body_a, j.m_body_b,
                        align_cross / align_sin, align_angle, j.m_ang_compliance * 0.5f, h_sec
                    );
                } else if (align_cos < 0.0f) {
                    // Singularidad anti-paralela 180 deg
                    detail::applyRigidAngularCorrectionXPBD(
                        bodies, j.m_body_a, j.m_body_b,
                        detail::pickPerpAxis(ha), 3.14159265f, j.m_ang_compliance * 0.5f, h_sec
                    );
                }

                // 2) Limitar el ángulo firmado de flexión relativo al centro del rango (evita salto en ±pi)
                const VG_Vec3 ha2 = detail::safeNormalizeVec(bodies.m_orientations[j.m_body_a] * j.m_local_ortho_a, VG_Vec3(1.0f, 0.0f, 0.0f));
                const VG_Vec3 hb2 = detail::safeNormalizeVec(bodies.m_orientations[j.m_body_b] * j.m_local_ortho_b, ha2);
                const VG_Vec3 h_axis = detail::safeNormalizeVec(ha2 + hb2, ha2);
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
                    const VG_Real center = 0.5f * (j.m_hinge_min_rad + j.m_hinge_max_rad);
                    const VG_Real half_span = std::max(0.0f, 0.5f * (j.m_hinge_max_rad - j.m_hinge_min_rad));
                    const VG_Real rel = std::remainder(phi - center, 6.28318530718f);
                    if (rel < -half_span) {
                        detail::applyRigidAngularCorrectionXPBD(
                            bodies, j.m_body_a, j.m_body_b,
                            h_axis, rel + half_span, j.m_ang_compliance, h_sec
                        );
                    } else if (rel > half_span) {
                        detail::applyRigidAngularCorrectionXPBD(
                            bodies, j.m_body_a, j.m_body_b,
                            h_axis, rel - half_span, j.m_ang_compliance, h_sec
                        );
                    }
                }
            }

            // C) Amortiguamiento angular XPBD real sobre delta-orientación relativa (sobrevive al Step 4,
            // conserva momento angular según inv_I y soporta anclajes estáticos)
            if (j.m_angular_damping > 0.0f && j.m_body_a != j.m_body_b) {
                const VG_Quat dq_a = bodies.m_orientations[j.m_body_a] * glm::conjugate(bodies.m_prev_orientations[j.m_body_a]);
                const VG_Quat dq_b = bodies.m_orientations[j.m_body_b] * glm::conjugate(bodies.m_prev_orientations[j.m_body_b]);
                VG_Quat rel_dq = dq_b * glm::conjugate(dq_a);
                if (rel_dq.w < 0.0f) rel_dq = -rel_dq;
                const VG_Vec3 rel_vec = 2.0f * VG_Vec3(rel_dq.x, rel_dq.y, rel_dq.z);
                const VG_Real rel_ang = glm::length(rel_vec);
                if (rel_ang > 1e-5f) {
                    const VG_Real damp_k = std::clamp(j.m_angular_damping * h_sec * 18.0f, 0.0f, 0.22f);
                    detail::applyRigidAngularCorrectionXPBD(
                        bodies, j.m_body_a, j.m_body_b,
                        rel_vec / rel_ang, rel_ang * damp_k, 0.0f, h_sec
                    );
                }
            }
        }

        // 2. Resolver ligamentos (tracción unilateral + cálculo de strain + rotura opcional)
        for (VG_LigamentConstraint& lig : m_ligaments) {
            if (lig.m_torn != 0 || lig.m_body_a >= bcount || lig.m_body_b >= bcount) {
                continue;
            }
            const bool sleep_a = bodies.m_is_sleeping[lig.m_body_a] != 0;
            const bool sleep_b = bodies.m_is_sleeping[lig.m_body_b] != 0;
            const VG_Vec3 p_a = bodies.m_positions[lig.m_body_a] + (bodies.m_orientations[lig.m_body_a] * lig.m_local_anchor_a);
            const VG_Vec3 p_b = bodies.m_positions[lig.m_body_b] + (bodies.m_orientations[lig.m_body_b] * lig.m_local_anchor_b);
            const VG_Vec3 diff = p_a - p_b;
            const VG_Real dist = glm::length(diff);
            if (dist <= lig.m_max_length_m || dist <= 1e-6f) {
                lig.m_current_strain = 0.0f;
                continue;
            }

            if (sleep_a != sleep_b) {
                if (bodies.m_inv_masses[lig.m_body_a] > 0.0f) bodies.wakeBody(lig.m_body_a);
                if (bodies.m_inv_masses[lig.m_body_b] > 0.0f) bodies.wakeBody(lig.m_body_b);
            }
            const VG_Real stretch = dist - lig.m_max_length_m;
            const VG_Real denom_len = std::max(lig.m_max_length_m, 1e-4f);
            lig.m_current_strain = stretch / denom_len;
            if (lig.m_tear_strain > 0.0f && lig.m_current_strain > lig.m_tear_strain) {
                lig.m_torn = 1;
                lig.m_current_strain = 0.0f;
                continue;
            }

            detail::applyRigidPosImpulseXPBD(
                bodies, lig.m_body_a, lig.m_body_b,
                lig.m_local_anchor_a, lig.m_local_anchor_b,
                diff / dist, stretch, lig.m_compliance, h_sec
            );
        }

        // 2b. Resolver tendones anatómicos (colágeno denso con almacenamiento elástico continuo)
        for (VG_TendonConstraint& ten : m_tendons) {
            if (ten.m_ruptured != 0 || ten.m_body_a >= bcount || ten.m_body_b >= bcount) {
                continue;
            }
            const VG_Vec3 p_a = bodies.m_positions[ten.m_body_a] + (bodies.m_orientations[ten.m_body_a] * ten.m_local_anchor_a);
            const VG_Vec3 p_b = bodies.m_positions[ten.m_body_b] + (bodies.m_orientations[ten.m_body_b] * ten.m_local_anchor_b);
            const VG_Vec3 diff = p_a - p_b;
            const VG_Real dist = glm::length(diff);
            const VG_Real rest_len = std::max(ten.m_rest_length_m, 1e-4f);
            const VG_Real slack_len = rest_len * 1.48f;
            if (dist <= slack_len || dist <= 1e-6f) {
                ten.m_current_strain = std::max(0.0f, (dist - rest_len) / rest_len) * 0.35f;
                continue;
            }

            const bool sleep_a = bodies.m_is_sleeping[ten.m_body_a] != 0;
            const bool sleep_b = bodies.m_is_sleeping[ten.m_body_b] != 0;
            if (sleep_a != sleep_b) {
                if (bodies.m_inv_masses[ten.m_body_a] > 0.0f) bodies.wakeBody(ten.m_body_a);
                if (bodies.m_inv_masses[ten.m_body_b] > 0.0f) bodies.wakeBody(ten.m_body_b);
            }
            const VG_Real stretch = dist - slack_len;
            ten.m_current_strain = 0.48f * 0.35f + (stretch / rest_len);
            if (ten.m_rupture_strain > 0.0f && ten.m_current_strain > ten.m_rupture_strain) {
                ten.m_ruptured = 1;
                ten.m_current_strain = 0.0f;
                continue;
            }
            detail::applyRigidPosImpulseXPBD(
                bodies, ten.m_body_a, ten.m_body_b,
                ten.m_local_anchor_a, ten.m_local_anchor_b,
                diff / dist, stretch, std::max(0.0f, ten.m_compliance), h_sec
            );
        }

        // 3. Resolver fibras musculares contráctiles activas (generan fuerza y torque reales)
        for (VG_MuscleFiberConstraint& mus : m_muscles) {
            if (mus.m_body_a >= bcount || mus.m_body_b >= bcount) continue;
            const VG_Real act = std::clamp(mus.m_activation, 0.0f, 1.0f);
            if (act <= 0.001f) {
                mus.m_current_tension = 0.0f;
                continue;
            }

            const VG_Vec3 p_a = bodies.m_positions[mus.m_body_a] + (bodies.m_orientations[mus.m_body_a] * mus.m_local_origin_a);
            const VG_Vec3 p_b = bodies.m_positions[mus.m_body_b] + (bodies.m_orientations[mus.m_body_b] * mus.m_local_insert_b);
            const VG_Vec3 diff = p_a - p_b;
            const VG_Real dist = glm::length(diff);
            const VG_Real target_len = mus.m_rest_length_m * (1.0f - std::clamp(mus.m_max_contraction, 0.0f, 0.65f) * act);

            if (dist <= target_len || dist <= 1e-6f) {
                mus.m_current_tension = act * 0.25f;
                continue;
            }

            const VG_Real error = dist - target_len;
            if (act > 0.05f && error > 0.004f) {
                if (bodies.m_inv_masses[mus.m_body_a] > 0.0f) bodies.wakeBody(mus.m_body_a);
                if (bodies.m_inv_masses[mus.m_body_b] > 0.0f) bodies.wakeBody(mus.m_body_b);
            }
            mus.m_current_tension = std::clamp(act * (0.4f + error / std::max(mus.m_rest_length_m * 0.25f, 1e-4f)), 0.0f, 1.5f);

            // A menor activación, mayor compliance (músculo más blando); a activación 1.0, máxima rigidez contráctil
            const VG_Real eff_compliance = mus.m_peak_compliance / std::max(act, 0.02f);
            detail::applyRigidPosImpulseXPBD(
                bodies, mus.m_body_a, mus.m_body_b,
                mus.m_local_origin_a, mus.m_local_insert_b,
                diff / dist, error, eff_compliance, h_sec
            );
        }
    }
};

// Capa de tejido blando / carne acoplada a la malla skinned (arquitectura SoA, cero asignaciones en step()).
// Simula inercia muscular, abultamiento por contracción y compresión realista contra el suelo o nivel BVH.
struct VG_FleshLayer {
    bool m_enabled = true;
    VG_Real m_stiffness = 220.0f;         // Rigidez de retorno hacia la malla skinned (1/s^2)
    VG_Real m_damping = 14.0f;            // Amortiguamiento viscoelástico del tejido (1/s)
    VG_Real m_max_displacement_m = 0.032f;// Límite anatómico para evitar deformaciones irreales
    VG_Real m_bulge_amplitude_m = 0.012f; // Abultamiento muscular máximo al contraer

    std::vector<VG_Vec3> m_positions;
    std::vector<VG_Vec3> m_velocities;
    std::vector<VG_Real> m_softness;      // [0 = rígido (cráneo/articulación), 1 = tejido blando móvil]

    void clear() {
        m_positions.clear();
        m_velocities.clear();
        m_softness.clear();
    }

    bool empty() const { return m_positions.empty(); }

    void initFromMesh(const VG_SkinnedMesh& mesh, const VG_Armature& armature, const std::vector<VG_Vec3>& initial_world_pos) {
        const VG_Size vcount = initial_world_pos.size();
        m_positions = initial_world_pos;
        m_velocities.assign(vcount, VG_Vec3(0.0f));
        m_softness.assign(vcount, 0.35f);

        if (!mesh.hasSkinning() || armature.empty()) return;

        for (VG_Size i = 0; i < vcount && i < mesh.m_joint_indices.size(); ++i) {
            VG_Index primary_bone = mesh.m_joint_indices[i].x;
            if (i < mesh.m_joint_weights.size()) {
                const VG_Vec4 w = mesh.m_joint_weights[i];
                const glm::uvec4 ji = mesh.m_joint_indices[i];
                VG_Real best_w = w.x;
                if (w.y > best_w) { best_w = w.y; primary_bone = ji.y; }
                if (w.z > best_w) { best_w = w.z; primary_bone = ji.z; }
                if (w.w > best_w) { best_w = w.w; primary_bone = ji.w; }
            }
            if (primary_bone >= armature.boneCount()) continue;
            const std::string bname = detail::toLowerCopy(armature.m_bones[primary_bone].m_name);
            if (bname.find("head") != std::string::npos) {
                m_softness[i] = 0.08f; // Cráneo casi rígido
            } else if (bname.find("chest") != std::string::npos || bname.find("spine") != std::string::npos ||
                       bname.find("thigh") != std::string::npos || bname.find("pelvis") != std::string::npos) {
                m_softness[i] = 0.72f; // Masas musculares grandes (pectorales, abdomen, cuádriceps, glúteos)
            } else if (bname.find("upper") != std::string::npos) {
                m_softness[i] = 0.58f; // Bíceps / tríceps
            } else {
                m_softness[i] = 0.30f; // Antebrazos / espinillas
            }
        }
    }

    // Avanza la simulación de tejido blando un paso dt_sec sin asignaciones dinámicas.
    void step(
        const std::vector<VG_Vec3>& skinned_positions,
        const std::vector<VG_Vec3>& skinned_normals,
        VG_Real dt_sec,
        VG_Real ground_y_m,
        const VG_TriangleBvh* static_bvh,
        VG_Real avg_muscle_activation,
        std::vector<VG_Vec3>& out_positions
    ) {
        const VG_Size n = skinned_positions.size();
        if (n == 0) {
            out_positions.clear();
            return;
        }

        if (!m_enabled || m_positions.size() != n || m_velocities.size() != n || m_softness.size() != n) {
            out_positions = skinned_positions;
            return;
        }

        const VG_Real dt = std::clamp(dt_sec, 1e-4f, 0.033f);
        const bool has_nrm = (skinned_normals.size() == n);
        const VG_Real bulge = std::clamp(avg_muscle_activation, 0.0f, 1.0f) * m_bulge_amplitude_m;
        const VG_Real max_disp = std::max(0.004f, m_max_displacement_m);
        const VG_Real damp_factor = std::exp(-m_damping * dt);
        constexpr VG_Real flesh_margin_m = 0.006f;

        if (out_positions.size() != n) {
            out_positions.resize(n);
        }
        for (VG_Size i = 0; i < n; ++i) {
            const VG_Real soft = m_softness[i];
            VG_Vec3 target = skinned_positions[i];
            if (has_nrm && bulge > 1e-5f) {
                target += skinned_normals[i] * (bulge * soft);
            }

            if (soft <= 0.01f) {
                m_positions[i] = target;
                m_velocities[i] = VG_Vec3(0.0f);
            } else {
                const VG_Vec3 disp_to_target = target - m_positions[i];
                const VG_Real d2_target = glm::dot(disp_to_target, disp_to_target);
                // Detección de teletransporte: evitar explosión de muelle
                if (!std::isfinite(d2_target) || d2_target > 0.25f) {
                    m_positions[i] = target;
                    m_velocities[i] = VG_Vec3(0.0f);
                } else {
                    const VG_Real eff_stiff = std::min(m_stiffness / std::max(0.25f, soft), 0.75f / (dt * dt));
                    m_velocities[i] += disp_to_target * (eff_stiff * dt);
                    m_velocities[i] *= damp_factor;
                    m_positions[i] += m_velocities[i] * dt;

                    // Limitar desplazamiento máximo respecto al hueso y quitar velocidad saliente
                    VG_Vec3 offset = m_positions[i] - target;
                    const VG_Real off_sq = glm::dot(offset, offset);
                    const VG_Real local_max = max_disp * soft;
                    if (off_sq > local_max * local_max && off_sq > 1e-10f) {
                        const VG_Vec3 dir = offset / std::sqrt(off_sq);
                        m_positions[i] = target + dir * local_max;
                        const VG_Real vn = glm::dot(m_velocities[i], dir);
                        if (vn > 0.0f) {
                            m_velocities[i] -= dir * vn;
                        }
                    }
                }
            }

            // Compresión contra plano de suelo (y = ground_y_m)
            if (m_positions[i].y < ground_y_m + flesh_margin_m) {
                m_positions[i].y = ground_y_m + flesh_margin_m;
                if (m_velocities[i].y < 0.0f) m_velocities[i].y = 0.0f;
            }

            // Compresión contra nivel estático BVH si existe (usando distancia con signo)
            if (static_bvh != nullptr && !static_bvh->empty()) {
                static_bvh->querySphere(m_positions[i], 0.02f, [&](VG_Index, const VG_BvhTriangle& tri) {
                    const VG_Vec3 closest = vg_closestPointOnTriangle(m_positions[i], tri.m_a, tri.m_b, tri.m_c);
                    const VG_Vec3 diff = m_positions[i] - closest;
                    const VG_Real signed_d = glm::dot(diff, tri.m_normal);
                    const VG_Vec3 tang = diff - signed_d * tri.m_normal;
                    if (glm::dot(tang, tang) <= 0.015f * 0.015f && signed_d < flesh_margin_m && signed_d > -0.10f) {
                        m_positions[i] += tri.m_normal * (flesh_margin_m - signed_d);
                        const VG_Real vn = glm::dot(m_velocities[i], tri.m_normal);
                        if (vn < 0.0f) m_velocities[i] -= tri.m_normal * vn;
                    }
                });
            }

            out_positions[i] = m_positions[i];
        }
    }
};

// Vínculo entre un VG_Armature de Blender y sus cuerpos rígidos simulados en VG_RigidBodySystem
struct VG_BiomechRigBinding {
    bool m_active = false;
    VG_SignedIndex m_no_collide_group = 1;
    std::vector<VG_Index> m_bone_to_rigid;
    std::vector<VG_Mat4> m_body_to_bone_local; // Transform de hueso en el marco local de su cuerpo rígido
    std::vector<std::string> m_bone_names;
    std::vector<VG_Vec3> m_bone_local_head;    // Extremo proximal del hueso en espacio local del cuerpo rígido
    std::vector<VG_Vec3> m_bone_local_tail;    // Extremo distal del hueso en espacio local del cuerpo rígido
    std::vector<VG_Real> m_bone_shaft_radius_m;// Radio de la diáfisis ósea para renderizado anatómico 3D

    void clear() {
        m_active = false;
        m_bone_to_rigid.clear();
        m_body_to_bone_local.clear();
        m_bone_names.clear();
        m_bone_local_head.clear();
        m_bone_local_tail.clear();
        m_bone_shaft_radius_m.clear();
    }

    // Reconstruye las matrices globales de cada hueso desde las posiciones/rotaciones simuladas
    void syncGlobalPoseFromRigids(
        const VG_RigidBodySystem& bodies,
        std::vector<VG_Mat4>& out_global_pose
    ) const {
        if (!m_active) return;
        const VG_Size n = std::min(m_bone_to_rigid.size(), m_body_to_bone_local.size());
        if (out_global_pose.size() != n) {
            out_global_pose.resize(n, VG_Mat4(1.0f));
        }
        for (VG_Size i = 0; i < n; ++i) {
            const VG_Index b_idx = m_bone_to_rigid[i];
            if (b_idx >= bodies.size()) {
                out_global_pose[i] = VG_Mat4(1.0f);
                continue;
            }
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
    out_binding.m_bone_names.resize(bone_count);
    out_binding.m_bone_local_head.resize(bone_count, VG_Vec3(0.0f));
    out_binding.m_bone_local_tail.resize(bone_count, VG_Vec3(0.0f));
    out_binding.m_bone_shaft_radius_m.resize(bone_count, 0.018f);

    std::vector<VG_Vec3> bone_dirs(bone_count, VG_Vec3(0.0f, 1.0f, 0.0f));
    std::vector<VG_Vec3> bone_centers_w(bone_count, VG_Vec3(0.0f));

    // 1. Crear un cuerpo rígido anatómico por cada hueso del Armature
    for (VG_Size i = 0; i < bone_count; ++i) {
        const VG_Bone& bone = armature.m_bones[i];
        const VG_Vec3 head_w = world_offset + VG_Vec3(rest_global[i][3]);
        out_binding.m_bone_names[i] = bone.m_name;

        // Determinar dirección del segmento óseo hacia hijos o continuando desde el padre
        VG_Vec3 tail_dir(0.0f, 1.0f, 0.0f);
        VG_Real seg_len = std::max(0.10f, bone.m_length_m);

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
        const bool is_hand = (lname.find("hand") != std::string::npos);
        const bool is_leg = (lname.find("thigh") != std::string::npos || lname.find("shin") != std::string::npos || lname.find("leg") != std::string::npos);
        const bool is_foot = (lname.find("foot") != std::string::npos);
        const bool is_toe = (lname.find("toe") != std::string::npos);
        const bool is_shoulder = (lname.find("shoulder") != std::string::npos || lname.find("clavicle") != std::string::npos);
        const bool is_secondary =
            (lname.find("hair") != std::string::npos ||
             lname.find("skirt") != std::string::npos ||
             lname.find("scarf") != std::string::npos ||
             lname.find("cape") != std::string::npos ||
             lname.find("tail") != std::string::npos);
        const bool is_neck = (lname.find("neck") != std::string::npos);
        const bool is_torso = (lname.find("pelvis") != std::string::npos || lname.find("hips") != std::string::npos || lname.find("spine") != std::string::npos || lname.find("chest") != std::string::npos);
        const bool is_head = (lname.find("head") != std::string::npos);

        if (is_foot) {
            tail_dir = VG_Vec3(0.0f, 0.0f, 1.0f);
            seg_len = 0.19f;
        } else if (child_count == 1) {
            const VG_Vec3 diff = child_avg - head_w;
            const VG_Real dlen = glm::length(diff);
            if (dlen > 1e-4f) {
                tail_dir = diff / dlen;
                seg_len = dlen;
            }
        } else if (child_count > 1 && is_torso) {
            tail_dir = VG_Vec3(0.0f, 1.0f, 0.0f);
            seg_len = (lname.find("pelvis") != std::string::npos) ? 0.15f : 0.21f;
        } else if (bone.m_parent_bone >= 0 && static_cast<VG_Size>(bone.m_parent_bone) < bone_count) {
            const VG_Vec3 phead = world_offset + VG_Vec3(rest_global[static_cast<VG_Size>(bone.m_parent_bone)][3]);
            const VG_Vec3 diff = head_w - phead;
            const VG_Real dlen = glm::length(diff);
            if (dlen > 1e-4f) {
                tail_dir = diff / dlen;
            }
            if (is_leg) {
                tail_dir = VG_Vec3(0.0f, -1.0f, 0.0f);
                seg_len = 0.41f;
            } else if (is_head) {
                tail_dir = VG_Vec3(0.0f, 1.0f, 0.0f);
                seg_len = 0.19f;
            } else if (is_hand) {
                seg_len = 0.15f;
            } else if (is_arm) {
                seg_len = 0.25f;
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

        // Dimensiones, masa anatómica (~74 kg adulto) y radio de diáfisis ósea
        VG_Real radius = 0.048f;
        VG_Real mass_kg = 2.0f;
        VG_Real shaft_r = 0.016f;
        VG_Vec3 half_extents(radius, std::max(0.05f, seg_len * 0.48f), radius);
        VG_Vec3 center_w = head_w + tail_dir * (seg_len * 0.5f);

        if (is_secondary) {
            half_extents = VG_Vec3(0.022f, std::clamp(seg_len * 0.45f, 0.03f, 0.08f), 0.022f);
            mass_kg = 0.12f;
            shaft_r = 0.008f;
        } else if (is_toe) {
            half_extents = VG_Vec3(0.038f, 0.045f, 0.022f);
            mass_kg = 0.25f;
            shaft_r = 0.010f;
        } else if (is_shoulder) {
            half_extents = VG_Vec3(0.040f, std::max(0.045f, seg_len * 0.45f), 0.040f);
            mass_kg = 0.85f;
            shaft_r = 0.014f;
        } else if (is_torso) {
            half_extents = VG_Vec3(0.145f, std::max(0.075f, seg_len * 0.48f), 0.095f);
            mass_kg = (lname.find("chest") != std::string::npos) ? 14.5f : 11.0f;
            shaft_r = (lname.find("pelvis") != std::string::npos || lname.find("hips") != std::string::npos) ? 0.032f : 0.024f;
        } else if (is_neck) {
            half_extents = VG_Vec3(0.048f, std::max(0.045f, seg_len * 0.48f), 0.048f);
            mass_kg = 1.6f;
            shaft_r = 0.018f;
        } else if (is_head) {
            half_extents = VG_Vec3(0.088f, 0.105f, 0.095f);
            mass_kg = 4.6f;
            shaft_r = 0.068f;
        } else if (is_foot) {
            // Caja plana para el pie: en espacio local +Y es hacia la punta (+Z mundo) y +Z local es abajo/arriba
            half_extents = VG_Vec3(0.045f, 0.105f, 0.032f);
            mass_kg = 1.1f;
            shaft_r = 0.016f;
            center_w = head_w + VG_Vec3(0.0f, -0.045f, 0.065f);
        } else if (is_leg) {
            radius = (lname.find("thigh") != std::string::npos) ? 0.066f : 0.050f;
            half_extents = VG_Vec3(radius, std::max(0.12f, seg_len * 0.48f), radius);
            mass_kg = (lname.find("thigh") != std::string::npos) ? 8.2f : 3.8f;
            shaft_r = (lname.find("thigh") != std::string::npos) ? 0.021f : 0.017f;
        } else if (is_hand) {
            half_extents = VG_Vec3(0.032f, 0.072f, 0.016f);
            mass_kg = 0.55f;
            shaft_r = 0.011f;
        } else if (is_arm) {
            radius = (lname.find("upper") != std::string::npos) ? 0.046f : 0.038f;
            half_extents = VG_Vec3(radius, std::max(0.085f, seg_len * 0.48f), radius);
            mass_kg = (lname.find("upper") != std::string::npos) ? 2.3f : 1.4f;
            shaft_r = (lname.find("upper") != std::string::npos) ? 0.016f : 0.013f;
        }

        const VG_Index r_idx = bodies.addBox(center_w, half_extents, mass_kg, body_q);
        bodies.m_no_collide_group[r_idx] = no_collide_group;

        out_binding.m_bone_to_rigid[i] = r_idx;
        out_binding.m_bone_shaft_radius_m[i] = shaft_r;
        const VG_Quat q_inv = glm::conjugate(body_q);
        out_binding.m_bone_local_head[i] = q_inv * (head_w - center_w);
        out_binding.m_bone_local_tail[i] = q_inv * ((head_w + tail_dir * seg_len) - center_w);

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
        const bool is_sec_joint =
            (lname.find("hair") != std::string::npos ||
             lname.find("skirt") != std::string::npos ||
             lname.find("scarf") != std::string::npos ||
             lname.find("cape") != std::string::npos ||
             lname.find("tail") != std::string::npos);
        const bool is_toe_joint = (lname.find("toe") != std::string::npos);
        const bool is_shoulder_joint = (lname.find("shoulder") != std::string::npos || lname.find("clavicle") != std::string::npos);
        if (is_sec_joint) {
            // Huesos secundarios (pelo, falda, bufanda): cono elástico ligero con amortiguamiento suave
            joint.m_type = VG_JointType::ConeTwist;
            joint.m_local_axis_a = qa_inv * shared_axis_w;
            joint.m_local_axis_b = qb_inv * shared_axis_w;
            joint.m_local_ortho_a = qa_inv * shared_ortho_w;
            joint.m_local_ortho_b = qb_inv * shared_ortho_w;
            joint.m_swing_limit_rad = 0.65f;
            joint.m_twist_limit_rad = 0.35f;
            joint.m_ang_compliance = 0.0020f;
            joint.m_angular_damping = 0.12f;
        } else if (is_toe_joint || is_shoulder_joint) {
            joint.m_type = VG_JointType::ConeTwist;
            joint.m_local_axis_a = qa_inv * shared_axis_w;
            joint.m_local_axis_b = qb_inv * shared_axis_w;
            joint.m_local_ortho_a = qa_inv * shared_ortho_w;
            joint.m_local_ortho_b = qb_inv * shared_ortho_w;
            joint.m_swing_limit_rad = is_shoulder_joint ? 0.28f : 0.42f;
            joint.m_twist_limit_rad = 0.20f;
        } else if (lname.find("shin") != std::string::npos || lname.find("knee") != std::string::npos ||
                   lname.find("lowerleg") != std::string::npos || lname.find("lower_leg") != std::string::npos) {
            // Rodilla: bisagra en eje X (flexiona hacia atrás [0°, 130°])
            joint.m_type = VG_JointType::Hinge;
            const VG_Vec3 knee_hinge_w(1.0f, 0.0f, 0.0f);
            joint.m_local_axis_a = qa_inv * shared_axis_w;
            joint.m_local_axis_b = qb_inv * shared_axis_w;
            joint.m_local_ortho_a = qa_inv * knee_hinge_w;
            joint.m_local_ortho_b = qb_inv * knee_hinge_w;
            joint.m_hinge_min_rad = -0.05f;
            joint.m_hinge_max_rad = 2.25f;
        } else if (lname.find("forearm") != std::string::npos || lname.find("elbow") != std::string::npos ||
                   lname.find("lowerarm") != std::string::npos || lname.find("lower_arm") != std::string::npos) {
            // Codo: detectar automáticamente brazo en A-pose (cuelga en -Y -> bisagra en -X flexiona hacia +Z)
            // vs brazo en T-pose (extiende en +/-X -> bisagra en Y)
            joint.m_type = VG_JointType::Hinge;
            const bool a_pose_arm = (std::abs(shared_axis_w.y) > 0.5f);
            const VG_Vec3 elbow_hinge_w = a_pose_arm
                ? VG_Vec3(-1.0f, 0.0f, 0.0f)
                : VG_Vec3(0.0f, (lname.find("_l") != std::string::npos || lname.find("left") != std::string::npos) ? 1.0f : -1.0f, 0.0f);
            joint.m_local_axis_a = qa_inv * shared_axis_w;
            joint.m_local_axis_b = qb_inv * shared_axis_w;
            joint.m_local_ortho_a = qa_inv * elbow_hinge_w;
            joint.m_local_ortho_b = qb_inv * elbow_hinge_w;
            joint.m_hinge_min_rad = -0.05f;
            joint.m_hinge_max_rad = 2.35f;
        } else if (lname.find("spine") != std::string::npos || lname.find("chest") != std::string::npos) {
            joint.m_type = VG_JointType::ConeTwist;
            joint.m_local_axis_a = qa_inv * shared_axis_w;
            joint.m_local_axis_b = qb_inv * shared_axis_w;
            joint.m_local_ortho_a = qa_inv * shared_ortho_w;
            joint.m_local_ortho_b = qb_inv * shared_ortho_w;
            joint.m_swing_limit_rad = 0.45f; // Columna limitada ~25 deg por segmento
            joint.m_twist_limit_rad = 0.35f;
        } else if (lname.find("foot") != std::string::npos) {
            // Tobillo: bisagra en eje X (flexión dorsal y plantar)
            joint.m_type = VG_JointType::Hinge;
            const VG_Vec3 ankle_hinge_w(1.0f, 0.0f, 0.0f);
            joint.m_local_axis_a = qa_inv * shared_axis_w;
            joint.m_local_axis_b = qb_inv * shared_axis_w;
            joint.m_local_ortho_a = qa_inv * ankle_hinge_w;
            joint.m_local_ortho_b = qb_inv * ankle_hinge_w;
            joint.m_hinge_min_rad = -0.55f;
            joint.m_hinge_max_rad = 0.75f;
        } else if (lname.find("hand") != std::string::npos) {
            // Muñeca: cono suave
            joint.m_type = VG_JointType::ConeTwist;
            joint.m_local_axis_a = qa_inv * shared_axis_w;
            joint.m_local_axis_b = qb_inv * shared_axis_w;
            joint.m_local_ortho_a = qa_inv * shared_ortho_w;
            joint.m_local_ortho_b = qb_inv * shared_ortho_w;
            joint.m_swing_limit_rad = 0.95f;
            joint.m_twist_limit_rad = 0.45f;
        } else if (lname.find("neck") != std::string::npos || lname.find("head") != std::string::npos) {
            joint.m_type = VG_JointType::ConeTwist;
            joint.m_local_axis_a = qa_inv * shared_axis_w;
            joint.m_local_axis_b = qb_inv * shared_axis_w;
            joint.m_local_ortho_a = qa_inv * shared_ortho_w;
            joint.m_local_ortho_b = qb_inv * shared_ortho_w;
            joint.m_swing_limit_rad = 0.55f;
            joint.m_twist_limit_rad = 0.75f;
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

        // No añadir ligamentos colaterales pesados ni músculos a huesos secundarios (pelo, falda, bufanda, dedos)
        if (is_sec_joint || is_toe_joint) {
            continue;
        }

        // Par de ligamentos colaterales estabilizando la cápsula articular (dimensiones anatómicas por articulación)
        const bool is_foot_joint = (lname.find("foot") != std::string::npos);
        const bool is_upperarm_joint = (lname.find("upperarm") != std::string::npos);
        VG_Real lig_side_m = 0.032f;
        VG_Real lig_along_a_m = 0.034f;
        VG_Real lig_along_b_m = 0.034f;
        if (lname.find("hand") != std::string::npos) {
            lig_side_m = 0.017f; lig_along_a_m = 0.022f; lig_along_b_m = 0.022f;
        } else if (lname.find("forearm") != std::string::npos || lname.find("elbow") != std::string::npos) {
            lig_side_m = 0.023f; lig_along_a_m = 0.030f; lig_along_b_m = 0.030f;
        } else if (is_upperarm_joint) {
            lig_side_m = 0.024f; lig_along_a_m = 0.016f; lig_along_b_m = 0.034f;
        } else if (lname.find("neck") != std::string::npos || lname.find("head") != std::string::npos) {
            lig_side_m = 0.022f; lig_along_a_m = 0.022f; lig_along_b_m = 0.024f;
        } else if (lname.find("spine") != std::string::npos || lname.find("chest") != std::string::npos) {
            lig_side_m = 0.034f; lig_along_a_m = 0.032f; lig_along_b_m = 0.032f;
        } else if (lname.find("thigh") != std::string::npos) {
            lig_side_m = 0.038f; lig_along_a_m = 0.026f; lig_along_b_m = 0.044f;
        } else if (lname.find("shin") != std::string::npos || lname.find("knee") != std::string::npos) {
            lig_side_m = 0.034f; lig_along_a_m = 0.042f; lig_along_b_m = 0.042f;
        } else if (is_foot_joint) {
            lig_side_m = 0.026f; lig_along_a_m = 0.034f; lig_along_b_m = 0.020f;
        }
        const VG_Vec3 lig_side_dir = is_foot_joint ? VG_Vec3(1.0f, 0.0f, 0.0f) : shared_ortho_w;
        const VG_Vec3 lig_along_dir = is_foot_joint ? VG_Vec3(0.0f, 1.0f, 0.0f) : shared_axis_w;
        const VG_Vec3 side_offset = lig_side_dir * lig_side_m;
        const VG_Vec3 medial_a_dir = is_upperarm_joint
            ? detail::safeNormalizeVec(bodies.m_positions[body_a] - pivot_w, -shared_axis_w)
            : -lig_along_dir;
        for (VG_Real sign : {-1.0f, 1.0f}) {
            const VG_Vec3 anchor_a_w = is_foot_joint
                ? (pivot_w + lig_along_dir * lig_along_a_m + side_offset * sign)
                : (pivot_w + medial_a_dir * lig_along_a_m + side_offset * sign);
            const VG_Vec3 anchor_b_w = is_foot_joint
                ? (pivot_w - VG_Vec3(0.0f, lig_along_b_m, -0.01f) + side_offset * sign)
                : (pivot_w + lig_along_dir * lig_along_b_m + side_offset * sign);
            const VG_Real rest_len = std::max(0.01f, glm::length(anchor_b_w - anchor_a_w));

            VG_LigamentConstraint lig{};
            lig.m_body_a = body_a;
            lig.m_body_b = body_b;
            lig.m_local_anchor_a = qa_inv * (anchor_a_w - bodies.m_positions[body_a]);
            lig.m_local_anchor_b = qb_inv * (anchor_b_w - bodies.m_positions[body_b]);
            lig.m_rest_length_m = rest_len;
            lig.m_max_length_m = rest_len * 1.28f; // Holgura fisiológica capsular para permitir flexión amplia
            lig.m_compliance = 0.00018f;
            lig.m_tear_strain = 1.40f;
            biomech.m_ligaments.push_back(lig);
        }

        // Par de músculos agonista / antagonista con brazo de palanca anatómico y vientre volumétrico
        auto addMusclePair = [&](
            const std::string& flex_name,
            const std::string& ext_name,
            const VG_Vec3& lever_dir_w,
            VG_Real lever_arm_m,
            VG_Real span_a_m,
            VG_Real span_b_m,
            VG_Real peak_comp,
            VG_Real belly_r_m
        ) {
            const VG_Vec3 lever = glm::normalize(lever_dir_w);
            const VG_Vec3 a_flex = pivot_w - shared_axis_w * span_a_m + lever * lever_arm_m;
            const VG_Vec3 b_flex = pivot_w + shared_axis_w * span_b_m + lever * lever_arm_m;
            VG_MuscleFiberConstraint m_flex{};
            m_flex.m_name = flex_name;
            m_flex.m_body_a = body_a;
            m_flex.m_body_b = body_b;
            m_flex.m_local_origin_a = qa_inv * (a_flex - bodies.m_positions[body_a]);
            m_flex.m_local_insert_b = qb_inv * (b_flex - bodies.m_positions[body_b]);
            m_flex.m_rest_length_m = glm::length(b_flex - a_flex);
            m_flex.m_max_contraction = 0.42f;
            m_flex.m_peak_compliance = peak_comp;
            m_flex.m_belly_radius_m = belly_r_m;
            biomech.m_muscles.push_back(m_flex);

            const VG_Vec3 a_ext = pivot_w - shared_axis_w * span_a_m - lever * lever_arm_m;
            const VG_Vec3 b_ext = pivot_w + shared_axis_w * span_b_m - lever * lever_arm_m;
            VG_MuscleFiberConstraint m_ext{};
            m_ext.m_name = ext_name;
            m_ext.m_body_a = body_a;
            m_ext.m_body_b = body_b;
            m_ext.m_local_origin_a = qa_inv * (a_ext - bodies.m_positions[body_a]);
            m_ext.m_local_insert_b = qb_inv * (b_ext - bodies.m_positions[body_b]);
            m_ext.m_rest_length_m = glm::length(b_ext - a_ext);
            m_ext.m_max_contraction = 0.40f;
            m_ext.m_peak_compliance = peak_comp;
            m_ext.m_belly_radius_m = belly_r_m * 0.92f;
            biomech.m_muscles.push_back(m_ext);
        };

        auto addTendon = [&](const std::string& tname, const VG_Vec3& a_w, const VG_Vec3& b_w, VG_Real rad_m) {
            VG_TendonConstraint ten{};
            ten.m_name = tname;
            ten.m_body_a = body_a;
            ten.m_body_b = body_b;
            ten.m_local_anchor_a = qa_inv * (a_w - bodies.m_positions[body_a]);
            ten.m_local_anchor_b = qb_inv * (b_w - bodies.m_positions[body_b]);
            ten.m_rest_length_m = glm::length(b_w - a_w);
            ten.m_radius_m = rad_m;
            biomech.m_tendons.push_back(ten);
        };

        const std::string side_tag = (lname.find("_l") != std::string::npos) ? "_L"
                                   : (lname.find("_r") != std::string::npos) ? "_R" : "";
        if (lname.find("forearm") != std::string::npos || lname.find("elbow") != std::string::npos) {
            addMusclePair("Biceps" + side_tag, "Triceps" + side_tag, VG_Vec3(0.0f, 0.0f, 1.0f), 0.042f, 0.14f, 0.11f, 0.00018f, 0.024f);
            addTendon("BicepsDistalTendon" + side_tag, pivot_w - shared_axis_w * 0.04f + VG_Vec3(0.0f, 0.0f, 0.036f), pivot_w + shared_axis_w * 0.07f + VG_Vec3(0.0f, 0.0f, 0.032f), 0.007f);
            addTendon("TricepsOlecranonTendon" + side_tag, pivot_w - shared_axis_w * 0.05f - VG_Vec3(0.0f, 0.0f, 0.038f), pivot_w + shared_axis_w * 0.04f - VG_Vec3(0.0f, 0.0f, 0.035f), 0.008f);
        } else if (lname.find("upperarm") != std::string::npos) {
            const bool is_left_arm = (lname.find("_l") != std::string::npos);
            const VG_Vec3 arm_lever = (std::abs(shared_axis_w.y) > 0.5f)
                ? VG_Vec3(is_left_arm ? -1.0f : 1.0f, 0.25f, 0.35f)
                : VG_Vec3(0.0f, 1.0f, 0.0f);
            addMusclePair("Deltoid" + side_tag, "Latissimus" + side_tag, arm_lever, 0.052f, 0.09f, 0.12f, 0.00022f, 0.032f);
            addTendon("RotatorCuffTendon" + side_tag, pivot_w + VG_Vec3(0.0f, 0.04f, 0.03f), pivot_w + shared_axis_w * 0.08f + VG_Vec3(0.0f, 0.02f, 0.02f), 0.008f);
        } else if (lname.find("hand") != std::string::npos) {
            addMusclePair("ForearmFlexor" + side_tag, "ForearmExtensor" + side_tag, VG_Vec3(0.0f, 0.0f, 1.0f), 0.024f, 0.13f, 0.05f, 0.00024f, 0.014f);
            addTendon("CarpalFlexorTendon" + side_tag, pivot_w - shared_axis_w * 0.06f + VG_Vec3(0.0f, 0.0f, 0.020f), pivot_w + shared_axis_w * 0.05f + VG_Vec3(0.0f, 0.0f, 0.015f), 0.0055f);
        } else if (lname.find("shin") != std::string::npos || lname.find("knee") != std::string::npos) {
            addMusclePair("Hamstring" + side_tag, "Quadriceps" + side_tag, VG_Vec3(0.0f, 0.0f, -1.0f), 0.055f, 0.21f, 0.14f, 0.00014f, 0.036f);
            addTendon("PatellarTendon" + side_tag, pivot_w - shared_axis_w * 0.04f + VG_Vec3(0.0f, 0.0f, 0.052f), pivot_w + shared_axis_w * 0.08f + VG_Vec3(0.0f, 0.0f, 0.046f), 0.011f);
        } else if (lname.find("foot") != std::string::npos) {
            const VG_Vec3 calf_origin = pivot_w + VG_Vec3(0.0f, 0.24f, -0.042f);
            const VG_Vec3 heel_insert = pivot_w + VG_Vec3(0.0f, -0.045f, -0.042f);
            VG_MuscleFiberConstraint calf{};
            calf.m_name = "Gastrocnemius" + side_tag;
            calf.m_body_a = body_a;
            calf.m_body_b = body_b;
            calf.m_local_origin_a = qa_inv * (calf_origin - bodies.m_positions[body_a]);
            calf.m_local_insert_b = qb_inv * (heel_insert - bodies.m_positions[body_b]);
            calf.m_rest_length_m = glm::length(heel_insert - calf_origin);
            calf.m_max_contraction = 0.36f;
            calf.m_peak_compliance = 0.00014f;
            calf.m_belly_radius_m = 0.030f;
            calf.m_proximal_tendon_frac = 0.16f;
            calf.m_distal_tendon_frac = 0.38f; // Tendón de Aquiles largo
            biomech.m_muscles.push_back(calf);

            const VG_Vec3 tib_origin = pivot_w + VG_Vec3(0.0f, 0.22f, 0.038f);
            const VG_Vec3 arch_insert = pivot_w + VG_Vec3(0.0f, -0.025f, 0.085f);
            VG_MuscleFiberConstraint tib{};
            tib.m_name = "TibialisAnterior" + side_tag;
            tib.m_body_a = body_a;
            tib.m_body_b = body_b;
            tib.m_local_origin_a = qa_inv * (tib_origin - bodies.m_positions[body_a]);
            tib.m_local_insert_b = qb_inv * (arch_insert - bodies.m_positions[body_b]);
            tib.m_rest_length_m = glm::length(arch_insert - tib_origin);
            tib.m_max_contraction = 0.34f;
            tib.m_peak_compliance = 0.00018f;
            tib.m_belly_radius_m = 0.020f;
            biomech.m_muscles.push_back(tib);

            // Tendón de Aquiles (el más fuerte del cuerpo humano)
            addTendon("AchillesTendon" + side_tag, pivot_w + VG_Vec3(0.0f, 0.12f, -0.044f), heel_insert, 0.0115f);
        } else if (lname.find("thigh") != std::string::npos) {
            addMusclePair("HipFlexor" + side_tag, "Gluteus" + side_tag, VG_Vec3(0.0f, 0.0f, 1.0f), 0.072f, 0.11f, 0.16f, 0.00014f, 0.040f);
        } else if (lname.find("spine") != std::string::npos || lname.find("chest") != std::string::npos) {
            addMusclePair("Abdominals_" + armature.m_bones[i].m_name, "Erector_" + armature.m_bones[i].m_name,
                VG_Vec3(0.0f, 0.0f, 1.0f), 0.088f, 0.10f, 0.11f, 0.00012f, 0.036f);
        } else if (lname.find("neck") != std::string::npos || lname.find("head") != std::string::npos) {
            addMusclePair("Sternocleidomastoid_" + armature.m_bones[i].m_name, "Trapezius_" + armature.m_bones[i].m_name,
                VG_Vec3(0.0f, 0.0f, 1.0f), 0.050f, 0.07f, 0.07f, 0.00020f, 0.018f);
            if (lname.find("head") != std::string::npos) {
                addTendon("NuchalTendon", pivot_w + VG_Vec3(0.0f, -0.08f, -0.042f), pivot_w + VG_Vec3(0.0f, 0.04f, -0.048f), 0.0075f);
            }
        }
    }

    out_binding.m_active = true;
    return true;
}

// Aplica los parámetros de huesos secundarios ("springs": limit, stiffness, drag) de un perfil JSON de CLYSM (ej. brisa.json).
inline bool vg_applyClysmCharacterProfileJson(
    const std::string& json_path,
    const VG_Armature& armature,
    const VG_BiomechRigBinding& binding,
    VG_BiomechSystem& biomech
) {
    if (!binding.m_active || armature.empty()) return false;
    std::ifstream in(json_path);
    if (!in.is_open()) return false;
    std::ostringstream ss;
    ss << in.rdbuf();
    const std::string text = ss.str();

    const size_t sp_key = text.find("\"springs\"");
    if (sp_key == std::string::npos) return false;
    const size_t arr_l = text.find('[', sp_key);
    if (arr_l == std::string::npos) return false;

    int depth = 0;
    size_t arr_r = std::string::npos;
    for (size_t i = arr_l; i < text.size(); ++i) {
        if (text[i] == '[') ++depth;
        else if (text[i] == ']') {
            --depth;
            if (depth == 0) { arr_r = i; break; }
        }
    }
    if (arr_r == std::string::npos) return false;

    auto extractNum = [](const std::string& obj, const char* key, VG_Real fallback) -> VG_Real {
        const std::string pat = std::string("\"") + key + "\"";
        size_t p = obj.find(pat);
        if (p == std::string::npos) return fallback;
        p = obj.find(':', p + pat.size());
        if (p == std::string::npos) return fallback;
        ++p;
        while (p < obj.size() && std::isspace(static_cast<unsigned char>(obj[p]))) ++p;
        char* endp = nullptr;
        const float v = std::strtof(obj.c_str() + p, &endp);
        return (endp != obj.c_str() + p && std::isfinite(v)) ? static_cast<VG_Real>(v) : fallback;
    };

    bool applied_any = false;
    size_t i = arr_l + 1;
    while (i < arr_r) {
        if (text[i] != '{') { ++i; continue; }
        int bdepth = 0;
        size_t obj_r = i;
        while (obj_r < arr_r) {
            if (text[obj_r] == '{') ++bdepth;
            else if (text[obj_r] == '}') {
                --bdepth;
                if (bdepth == 0) break;
            }
            ++obj_r;
        }
        const std::string obj = text.substr(i, obj_r - i + 1);
        i = obj_r + 1;

        const VG_Real stiffness = extractNum(obj, "stiffness", 60.0f);
        const VG_Real drag = extractNum(obj, "drag", 2.0f);
        const VG_Real limit_deg = extractNum(obj, "limit", 35.0f);

        // Extraer nombres dentro de "bones": [...]
        const size_t bk = obj.find("\"bones\"");
        if (bk == std::string::npos) continue;
        const size_t bl = obj.find('[', bk);
        const size_t br = (bl != std::string::npos) ? obj.find(']', bl) : std::string::npos;
        if (bl == std::string::npos || br == std::string::npos) continue;

        size_t p = bl + 1;
        while (p < br) {
            const size_t q1 = obj.find('"', p);
            if (q1 == std::string::npos || q1 >= br) break;
            const size_t q2 = obj.find('"', q1 + 1);
            if (q2 == std::string::npos || q2 >= br) break;
            const std::string bname = detail::toLowerCopy(obj.substr(q1 + 1, q2 - q1 - 1));
            p = q2 + 1;

            for (VG_Size bi = 0; bi < armature.boneCount() && bi < binding.m_bone_to_rigid.size(); ++bi) {
                if (detail::toLowerCopy(armature.m_bones[bi].m_name) != bname) continue;
                const VG_Index rb = binding.m_bone_to_rigid[bi];
                for (VG_JointConstraint& j : biomech.m_joints) {
                    if (j.m_body_b == rb) {
                        j.m_swing_limit_rad = glm::radians(std::clamp(limit_deg, 10.0f, 85.0f));
                        j.m_ang_compliance = std::clamp(0.12f / std::max(stiffness, 10.0f), 0.0005f, 0.01f);
                        j.m_angular_damping = std::clamp(drag * 0.055f, 0.05f, 0.35f);
                        applied_any = true;
                    }
                }
            }
        }
    }
    return applied_any;
}

} // namespace vg
