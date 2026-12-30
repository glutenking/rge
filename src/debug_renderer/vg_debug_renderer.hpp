#pragma once

#include "vg/vg_flexbody.hpp"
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
    const VG_Real plastic_strain = (c.m_initial_rest_length_m > 1e-6f)
        ? (std::abs(c.m_rest_length_m - c.m_initial_rest_length_m) / c.m_initial_rest_length_m)
        : 0.0f;
    if (plastic_strain > 0.01f) {
        // Zonas con abolladura permanente: naranja -> magenta intenso (visibles incluso en reposo)
        const VG_Real pt = std::clamp(plastic_strain * 4.0f, 0.0f, 1.0f);
        const unsigned char r = 255;
        const unsigned char g = static_cast<unsigned char>(150.0f - 125.0f * pt);
        const unsigned char b = static_cast<unsigned char>(25.0f + 175.0f * pt);
        return Color{r, g, b, 255};
    }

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

inline void vg_drawFlexbodies(
    const std::vector<VG_FlexbodyMesh>& flexbodies,
    Color base_color = {185, 75, 65, 255},
    bool draw_wireframe = true
) {
    const VG_Vec3 light_dir = glm::normalize(VG_Vec3(0.45f, 0.85f, 0.35f));
    const Color wire_color{55, 25, 25, 180};

    for (const VG_FlexbodyMesh& fb : flexbodies) {
        const auto& verts = fb.m_deformed_vertices;
        const auto& idx = fb.m_indices;
        const VG_Size v_count = verts.size();

        for (VG_Size i = 0; i + 2 < idx.size(); i += 3) {
            const VG_Index i0 = idx[i];
            const VG_Index i1 = idx[i + 1];
            const VG_Index i2 = idx[i + 2];
            if (i0 >= v_count || i1 >= v_count || i2 >= v_count || fb.isTriangleTorn(i)) {
                continue;
            }

            const VG_Vec3& p0 = verts[i0];
            const VG_Vec3& p1 = verts[i1];
            const VG_Vec3& p2 = verts[i2];
            const VG_Vec3 cross_n = glm::cross(p1 - p0, p2 - p0);
            const VG_Real n_len = glm::length(cross_n);
            const VG_Vec3 n = (n_len > 1e-6f) ? (cross_n / n_len) : VG_Vec3(0.0f, 1.0f, 0.0f);
            const float ndl = std::abs(glm::dot(n, light_dir));
            const float shade = 0.28f + 0.72f * ndl;

            const Color fc{
                static_cast<unsigned char>(std::clamp(static_cast<float>(base_color.r) * shade, 0.0f, 255.0f)),
                static_cast<unsigned char>(std::clamp(static_cast<float>(base_color.g) * shade, 0.0f, 255.0f)),
                static_cast<unsigned char>(std::clamp(static_cast<float>(base_color.b) * shade, 0.0f, 255.0f)),
                base_color.a
            };

            const Vector3 v0 = vg_toRaylib(p0);
            const Vector3 v1 = vg_toRaylib(p1);
            const Vector3 v2 = vg_toRaylib(p2);
            DrawTriangle3D(v0, v1, v2, fc);
            DrawTriangle3D(v0, v2, v1, fc);

            if (draw_wireframe) {
                DrawLine3D(v0, v1, wire_color);
                DrawLine3D(v1, v2, wire_color);
                DrawLine3D(v2, v0, wire_color);
            }
        }
    }
}

inline void vg_drawDistanceConstraints(
    const VG_ParticleSystem& particles,
    const VG_XpbdSolver& solver
) {
    for (const VG_DistanceConstraint& c : solver.m_distance_constraints) {
        if (c.m_broken != 0) {
            continue;
        }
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

inline void vg_drawRigidBodies(const VG_RigidBodySystem& bodies, bool solid_shading = true) {
    constexpr int edges[12][2] = {
        {0, 1}, {1, 3}, {3, 2}, {2, 0},
        {4, 5}, {5, 7}, {7, 6}, {6, 4},
        {0, 4}, {1, 5}, {2, 6}, {3, 7}
    };
    constexpr int faces[6][4] = {
        {0, 2, 3, 1}, // -Z
        {4, 5, 7, 6}, // +Z
        {0, 1, 5, 4}, // -Y
        {2, 6, 7, 3}, // +Y
        {0, 4, 6, 2}, // -X
        {1, 3, 7, 5}  // +X
    };
    const VG_Vec3 local_normals[6] = {
        { 0.0f,  0.0f, -1.0f},
        { 0.0f,  0.0f,  1.0f},
        { 0.0f, -1.0f,  0.0f},
        { 0.0f,  1.0f,  0.0f},
        {-1.0f,  0.0f,  0.0f},
        { 1.0f,  0.0f,  0.0f}
    };
    const VG_Vec3 light_dir = glm::normalize(VG_Vec3(0.45f, 0.85f, 0.35f));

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

        if (solid_shading) {
            const float br = sleeping ? 115.0f : 230.0f;
            const float bg = sleeping ? 195.0f : 175.0f;
            const float bb = sleeping ? 150.0f : 75.0f;
            for (int f = 0; f < 6; ++f) {
                const VG_Vec3 wn = bodies.m_orientations[i] * local_normals[f];
                const float ndl = std::max(0.0f, glm::dot(wn, light_dir));
                const float shade = 0.28f + 0.72f * ndl;
                const Color fc{
                    static_cast<unsigned char>(std::clamp(br * shade, 0.0f, 255.0f)),
                    static_cast<unsigned char>(std::clamp(bg * shade, 0.0f, 255.0f)),
                    static_cast<unsigned char>(std::clamp(bb * shade, 0.0f, 255.0f)),
                    255
                };
                const Vector3 v0 = world_corners[faces[f][0]];
                const Vector3 v1 = world_corners[faces[f][1]];
                const Vector3 v2 = world_corners[faces[f][2]];
                const Vector3 v3 = world_corners[faces[f][3]];
                DrawTriangle3D(v0, v1, v2, fc);
                DrawTriangle3D(v0, v2, v3, fc);
            }
        }

        const Color wire_color = solid_shading
            ? (sleeping ? Color{55, 110, 80, 255} : Color{110, 75, 25, 255})
            : (sleeping ? Color{120, 210, 160, 255} : GOLD);
        for (const auto& e : edges) {
            DrawLine3D(world_corners[e[0]], world_corners[e[1]], wire_color);
        }
        if (!solid_shading) {
            DrawSphere(vg_toRaylib(bodies.m_positions[i]), 0.05f, sleeping ? GREEN : ORANGE);
        }
    }
}

} // namespace vg
