#pragma once

#include "vg/vg_types.hpp"

#include <glm/gtc/quaternion.hpp>

#include <cmath>
#include <vector>

namespace vg {

// Contenedor SoA para cuerpos rígidos XPBD (cajas orientadas con cuaternión).
struct VG_RigidBodySystem {
    std::vector<VG_Vec3> m_positions;
    std::vector<VG_Vec3> m_prev_positions;
    std::vector<VG_Quat> m_orientations;
    std::vector<VG_Quat> m_prev_orientations;
    std::vector<VG_Vec3> m_linear_velocities;
    std::vector<VG_Vec3> m_angular_velocities;
    std::vector<VG_Real> m_inv_masses;
    std::vector<VG_Vec3> m_inv_inertias;
    std::vector<VG_Vec3> m_half_extents;

    void reserve(VG_Size capacity) {
        m_positions.reserve(capacity);
        m_prev_positions.reserve(capacity);
        m_orientations.reserve(capacity);
        m_prev_orientations.reserve(capacity);
        m_linear_velocities.reserve(capacity);
        m_angular_velocities.reserve(capacity);
        m_inv_masses.reserve(capacity);
        m_inv_inertias.reserve(capacity);
        m_half_extents.reserve(capacity);
    }

    void clear() {
        m_positions.clear();
        m_prev_positions.clear();
        m_orientations.clear();
        m_prev_orientations.clear();
        m_linear_velocities.clear();
        m_angular_velocities.clear();
        m_inv_masses.clear();
        m_inv_inertias.clear();
        m_half_extents.clear();
    }

    VG_Index addBox(
        const VG_Vec3& position,
        const VG_Vec3& half_extents,
        VG_Real mass_kg,
        const VG_Quat& orientation = VG_Quat(1.0f, 0.0f, 0.0f, 0.0f),
        const VG_Vec3& angular_velocity = VG_Vec3(0.0f)
    ) {
        const VG_Index index = static_cast<VG_Index>(m_positions.size());
        const VG_Real inv_mass = (mass_kg > 0.0f) ? (1.0f / mass_kg) : 0.0f;
        VG_Vec3 inv_inertia(0.0f);
        if (mass_kg > 0.0f) {
            const VG_Vec3 size = half_extents * 2.0f;
            const VG_Real factor = mass_kg / 12.0f;
            inv_inertia = VG_Vec3(
                1.0f / (factor * (size.y * size.y + size.z * size.z)),
                1.0f / (factor * (size.x * size.x + size.z * size.z)),
                1.0f / (factor * (size.x * size.x + size.y * size.y))
            );
        }

        const VG_Quat q = glm::normalize(orientation);
        m_positions.push_back(position);
        m_prev_positions.push_back(position);
        m_orientations.push_back(q);
        m_prev_orientations.push_back(q);
        m_linear_velocities.push_back(VG_Vec3(0.0f));
        m_angular_velocities.push_back(angular_velocity);
        m_inv_masses.push_back(inv_mass);
        m_inv_inertias.push_back(inv_inertia);
        m_half_extents.push_back(half_extents);
        return index;
    }

    VG_Size size() const {
        return m_positions.size();
    }
};

inline void vg_stepRigidBodies(
    VG_RigidBodySystem& bodies,
    const VG_Vec3& gravity,
    VG_Real ground_y_m,
    VG_Real dt_sec,
    VG_Index substeps = VG_DEFAULT_SUBSTEPS
) {
    if (substeps == 0 || bodies.size() == 0) {
        return;
    }

    const VG_Real h = dt_sec / static_cast<VG_Real>(substeps);
    const VG_Real inv_h = 1.0f / h;
    const VG_Size count = bodies.size();

    for (VG_Index s = 0; s < substeps; ++s) {
        for (VG_Size i = 0; i < count; ++i) {
            const VG_Real w = bodies.m_inv_masses[i];
            if (w <= 0.0f) {
                continue;
            }

            // 1. Predicción lineal y angular (cuaternión)
            bodies.m_prev_positions[i] = bodies.m_positions[i];
            bodies.m_prev_orientations[i] = bodies.m_orientations[i];

            bodies.m_linear_velocities[i] += h * gravity;
            bodies.m_positions[i] += h * bodies.m_linear_velocities[i];

            const VG_Vec3 omega = bodies.m_angular_velocities[i];
            const VG_Quat omega_q(0.0f, omega.x, omega.y, omega.z);
            VG_Quat q = bodies.m_orientations[i] + (0.5f * h) * (omega_q * bodies.m_orientations[i]);
            bodies.m_orientations[i] = glm::normalize(q);

            // 2. Colisión de las 8 esquinas de la caja contra el plano y = ground_y_m
            const VG_Vec3 he = bodies.m_half_extents[i];
            const VG_Vec3 corners[8] = {
                {-he.x, -he.y, -he.z}, { he.x, -he.y, -he.z},
                {-he.x,  he.y, -he.z}, { he.x,  he.y, -he.z},
                {-he.x, -he.y,  he.z}, { he.x, -he.y,  he.z},
                {-he.x,  he.y,  he.z}, { he.x,  he.y,  he.z}
            };

            const VG_Vec3 inv_I = bodies.m_inv_inertias[i];
            for (const VG_Vec3& local_c : corners) {
                const VG_Vec3 r = bodies.m_orientations[i] * local_c;
                const VG_Vec3 world_c = bodies.m_positions[i] + r;
                if (world_c.y < ground_y_m) {
                    const VG_Real penetration = ground_y_m - world_c.y;
                    const VG_Vec3 n(0.0f, 1.0f, 0.0f);
                    const VG_Vec3 r_cross_n = glm::cross(r, n);
                    const VG_Vec3 local_rn = glm::conjugate(bodies.m_orientations[i]) * r_cross_n;
                    const VG_Real angular_w = glm::dot(local_rn, inv_I * local_rn);
                    const VG_Real w_sum = w + angular_w;
                    if (w_sum <= 1e-8f) {
                        continue;
                    }
                    const VG_Real lambda = penetration / w_sum;
                    bodies.m_positions[i] += (w * lambda) * n;

                    const VG_Vec3 world_dtheta = bodies.m_orientations[i] * (inv_I * (local_rn * lambda));
                    const VG_Quat dq(0.0f, world_dtheta.x, world_dtheta.y, world_dtheta.z);
                    bodies.m_orientations[i] = glm::normalize(
                        bodies.m_orientations[i] + 0.5f * (dq * bodies.m_orientations[i])
                    );
                }
            }

            // 3. Actualización de velocidades lineales y angulares
            bodies.m_linear_velocities[i] =
                (bodies.m_positions[i] - bodies.m_prev_positions[i]) * inv_h * 0.9995f;

            const VG_Quat dq = bodies.m_orientations[i] * glm::conjugate(bodies.m_prev_orientations[i]);
            const VG_Real sign = (dq.w < 0.0f) ? -1.0f : 1.0f;
            bodies.m_angular_velocities[i] =
                VG_Vec3(dq.x, dq.y, dq.z) * (2.0f * sign * inv_h * 0.998f);
        }
    }
}

} // namespace vg
