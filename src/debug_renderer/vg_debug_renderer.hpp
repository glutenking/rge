#pragma once

#include "vg/vg_particle_system.hpp"
#include "vg/vg_rigid_body.hpp"
#include "vg/vg_types.hpp"
#include "vg/vg_xpbd_solver.hpp"

#include <raylib.h>

#include <algorithm>
#include <cmath>

namespace vg {

inline Vector3 vg_toRaylib(const VG_Vec3& v) {
    return Vector3{v.x, v.y, v.z};
}

inline Color vg_stressToColor(
    const VG_DistanceConstraint& c,
    const VG_ParticleSystem& particles
) {
    if (c.m_rest_length_m <= 1e-6f) {
        return Color{60, 220, 100, 255};
    }
    const VG_Real dist = glm::length(
        particles.m_positions[c.m_idx_a] - particles.m_positions[c.m_idx_b]
    );
    const VG_Real strain = std::abs(dist - c.m_rest_length_m) / c.m_rest_length_m;
    const VG_Real t = std::clamp(strain * 12.0f, 0.0f, 1.0f);
    const unsigned char r = static_cast<unsigned char>(60.0f + 195.0f * t);
    const unsigned char g = static_cast<unsigned char>(220.0f - 180.0f * t);
    const unsigned char b = static_cast<unsigned char>(100.0f - 70.0f * t);
    return Color{r, g, b, 255};
}

inline void vg_drawGridAndAxes(int32_t slices = 12, VG_Real spacing_m = 1.0f) {
    DrawGrid(slices, spacing_m);
    DrawLine3D({0.0f, 0.0f, 0.0f}, {1.0f, 0.0f, 0.0f}, RED);
    DrawLine3D({0.0f, 0.0f, 0.0f}, {0.0f, 1.0f, 0.0f}, GREEN);
    DrawLine3D({0.0f, 0.0f, 0.0f}, {0.0f, 0.0f, 1.0f}, BLUE);
}

inline void vg_drawSurfaceTriangles(
    const VG_ParticleSystem& particles,
    const VG_XpbdSolver& solver,
    Color fill_color = {70, 140, 220, 90}
) {
    for (const VG_SurfaceTriangle& tri : solver.m_surface_triangles) {
        const Vector3 a = vg_toRaylib(particles.m_positions[tri.m_idx_a]);
        const Vector3 b = vg_toRaylib(particles.m_positions[tri.m_idx_b]);
        const Vector3 c = vg_toRaylib(particles.m_positions[tri.m_idx_c]);
        DrawTriangle3D(a, b, c, fill_color);
        DrawTriangle3D(a, c, b, fill_color);
    }
}

inline void vg_drawDistanceConstraints(
    const VG_ParticleSystem& particles,
    const VG_XpbdSolver& solver
) {
    for (const VG_DistanceConstraint& c : solver.m_distance_constraints) {
        const Vector3 a = vg_toRaylib(particles.m_positions[c.m_idx_a]);
        const Vector3 b = vg_toRaylib(particles.m_positions[c.m_idx_b]);
        DrawLine3D(a, b, vg_stressToColor(c, particles));
    }
}

inline void vg_drawParticles(
    const VG_ParticleSystem& particles,
    const VG_XpbdSolver& solver,
    bool lightweight_cubes
) {
    for (VG_Size i = 0; i < particles.size(); ++i) {
        const Color color = (particles.m_inv_masses[i] <= 0.0f) ? ORANGE : SKYBLUE;
        const Vector3 p = vg_toRaylib(particles.m_positions[i]);
        if (lightweight_cubes) {
            const VG_Real d = solver.m_particle_radius_m * 0.9f;
            DrawCube(p, d, d, d, color);
        } else {
            DrawSphere(p, solver.m_particle_radius_m, color);
        }
    }
}

inline void vg_drawRigidBodies(const VG_RigidBodySystem& bodies) {
    constexpr int edges[12][2] = {
        {0, 1}, {1, 3}, {3, 2}, {2, 0},
        {4, 5}, {5, 7}, {7, 6}, {6, 4},
        {0, 4}, {1, 5}, {2, 6}, {3, 7}
    };
    for (VG_Size i = 0; i < bodies.size(); ++i) {
        const VG_Vec3 he = bodies.m_half_extents[i];
        const VG_Vec3 local_corners[8] = {
            {-he.x, -he.y, -he.z}, { he.x, -he.y, -he.z},
            {-he.x,  he.y, -he.z}, { he.x,  he.y, -he.z},
            {-he.x, -he.y,  he.z}, { he.x, -he.y,  he.z},
            {-he.x,  he.y,  he.z}, { he.x,  he.y,  he.z}
        };
        Vector3 world_corners[8];
        for (int c = 0; c < 8; ++c) {
            world_corners[c] = vg_toRaylib(
                bodies.m_positions[i] + bodies.m_orientations[i] * local_corners[c]
            );
        }
        const bool sleeping = (i < bodies.m_is_sleeping.size()) && (bodies.m_is_sleeping[i] != 0);
        const Color wire_color = sleeping ? Color{120, 210, 160, 255} : GOLD;
        const Color center_color = sleeping ? GREEN : ORANGE;
        for (const auto& e : edges) {
            DrawLine3D(world_corners[e[0]], world_corners[e[1]], wire_color);
        }
        DrawSphere(vg_toRaylib(bodies.m_positions[i]), 0.05f, center_color);
    }
}

} // namespace vg
