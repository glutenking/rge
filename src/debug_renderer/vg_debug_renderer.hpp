#pragma once

#include "vg/vg_asset_types.hpp"
#include "vg/vg_biomechanics.hpp"
#include "vg/vg_camera_track.hpp"
#include "vg/vg_flexbody.hpp"
#include "vg/vg_particle_system.hpp"
#include "vg/vg_rigid_body.hpp"
#include "vg/vg_triangle_bvh.hpp"
#include "vg/vg_trigger_volume.hpp"
#include "vg/vg_types.hpp"
#include "vg/vg_xpbd_solver.hpp"

#include <raylib.h>
#include <rlgl.h>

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

// Dibuja un asset glTF 2.0 (.glb) con materiales PBR (color base + sombreado direccional)
// y superposición opcional del esqueleto de Blender (Armature).
inline void vg_drawGlbAssetPreview(
    const VG_GlbAsset& asset,
    const std::vector<VG_Vec3>& skinned_positions,
    const std::vector<VG_Vec3>& skinned_normals,
    const std::vector<VG_Mat4>& global_bone_mats,
    const VG_Vec3& world_offset = VG_Vec3(0.0f),
    bool show_bones = true,
    VG_SignedIndex selected_bone = -1
) {
    const VG_SkinnedMesh& mesh = asset.m_mesh;
    const std::vector<VG_Vec3>& verts = (skinned_positions.size() == mesh.m_positions.size())
        ? skinned_positions
        : mesh.m_positions;
    const bool has_nrm = (skinned_normals.size() == verts.size());
    const VG_Vec3 light_dir = glm::normalize(VG_Vec3(0.45f, 0.82f, 0.36f));

    auto drawRange = [&](VG_Index offset, VG_Index count, VG_SignedIndex mat_idx) {
        VG_Vec4 base_col(0.75f, 0.78f, 0.82f, 1.0f);
        VG_Real roughness = 0.55f;
        if (mat_idx >= 0 && static_cast<VG_Size>(mat_idx) < asset.m_materials.size()) {
            base_col = asset.m_materials[static_cast<VG_Size>(mat_idx)].m_base_color_factor;
            roughness = asset.m_materials[static_cast<VG_Size>(mat_idx)].m_roughness_factor;
        }
        const VG_Real br = base_col.r * 255.0f;
        const VG_Real bg = base_col.g * 255.0f;
        const VG_Real bb = base_col.b * 255.0f;
        const VG_Real spec_boost = (1.0f - std::clamp(roughness, 0.0f, 1.0f)) * 0.18f;

        for (VG_Index i = offset; i + 2 < offset + count && i + 2 < mesh.m_indices.size(); i += 3) {
            const VG_Index i0 = mesh.m_indices[i];
            const VG_Index i1 = mesh.m_indices[i + 1];
            const VG_Index i2 = mesh.m_indices[i + 2];
            if (i0 >= verts.size() || i1 >= verts.size() || i2 >= verts.size()) continue;

            const VG_Vec3 p0 = verts[i0] + world_offset;
            const VG_Vec3 p1 = verts[i1] + world_offset;
            const VG_Vec3 p2 = verts[i2] + world_offset;

            VG_Vec3 n;
            if (has_nrm) {
                n = skinned_normals[i0] + skinned_normals[i1] + skinned_normals[i2];
                const VG_Real nlen = glm::length(n);
                n = (nlen > 1e-6f) ? (n / nlen) : VG_Vec3(0.0f, 1.0f, 0.0f);
            } else {
                const VG_Vec3 cr = glm::cross(p1 - p0, p2 - p0);
                const VG_Real clen = glm::length(cr);
                n = (clen > 1e-6f) ? (cr / clen) : VG_Vec3(0.0f, 1.0f, 0.0f);
            }

            const VG_Real ndl = std::max(0.0f, glm::dot(n, light_dir));
            const VG_Real shade = 0.28f + 0.72f * ndl + spec_boost * (ndl * ndl);
            const Color fc{
                static_cast<unsigned char>(std::clamp(br * shade, 0.0f, 255.0f)),
                static_cast<unsigned char>(std::clamp(bg * shade, 0.0f, 255.0f)),
                static_cast<unsigned char>(std::clamp(bb * shade, 0.0f, 255.0f)),
                255
            };
            DrawTriangle3D(vg_toRaylib(p0), vg_toRaylib(p1), vg_toRaylib(p2), fc);
            DrawTriangle3D(vg_toRaylib(p0), vg_toRaylib(p2), vg_toRaylib(p1), fc);
        }
    };

    if (!mesh.m_submeshes.empty()) {
        for (const VG_SubMesh& sub : mesh.m_submeshes) {
            drawRange(sub.m_index_offset, sub.m_index_count, sub.m_material_index);
        }
    } else {
        drawRange(0, static_cast<VG_Index>(mesh.m_indices.size()), -1);
    }

    if (show_bones && !asset.m_armature.empty() && global_bone_mats.size() == asset.m_armature.boneCount()) {
        for (VG_Size i = 0; i < asset.m_armature.boneCount(); ++i) {
            const VG_Bone& bone = asset.m_armature.m_bones[i];
            const VG_Vec3 head = VG_Vec3(global_bone_mats[i][3]) + world_offset;
            const bool is_sel = (static_cast<VG_SignedIndex>(i) == selected_bone);
            const Color joint_col = is_sel ? YELLOW : Color{40, 235, 255, 255};
            DrawSphere(vg_toRaylib(head), is_sel ? 0.042f : 0.028f, joint_col);
            if (bone.m_parent_bone >= 0 && static_cast<VG_Size>(bone.m_parent_bone) < global_bone_mats.size()) {
                const VG_Vec3 parent_head = VG_Vec3(global_bone_mats[static_cast<VG_Size>(bone.m_parent_bone)][3]) + world_offset;
                DrawLine3D(vg_toRaylib(parent_head), vg_toRaylib(head), is_sel ? YELLOW : Color{255, 195, 60, 255});
            }
        }
    }
}

// Dibuja un domo atmosférico procedural (zenit -> horizonte -> suelo + disco solar)
inline void vg_drawEnvironmentSkyDome(const VG_EnvironmentSettings& env, const Camera3D& camera) {
    if (!env.m_draw_sky_dome) return;

    auto toColor = [](const VG_Vec3& rgb) -> Color {
        return Color{
            static_cast<unsigned char>(std::clamp(rgb.r * 255.0f, 0.0f, 255.0f)),
            static_cast<unsigned char>(std::clamp(rgb.g * 255.0f, 0.0f, 255.0f)),
            static_cast<unsigned char>(std::clamp(rgb.b * 255.0f, 0.0f, 255.0f)),
            255
        };
    };

    const float radius = 85.0f;
    constexpr int rings = 10;
    constexpr int slices = 24;
    const VG_Vec3 cam_pos{camera.position.x, camera.position.y, camera.position.z};

    rlDisableDepthMask();
    rlDisableBackfaceCulling();
    rlBegin(RL_TRIANGLES);
    for (int r = 0; r < rings; ++r) {
        const float t0 = static_cast<float>(r) / static_cast<float>(rings);
        const float t1 = static_cast<float>(r + 1) / static_cast<float>(rings);
        const float phi0 = -1.5707963f + t0 * 3.1415926f;
        const float phi1 = -1.5707963f + t1 * 3.1415926f;

        auto sampleSky = [&](float phi) -> Color {
            const float s = std::sin(phi);
            if (s >= 0.0f) {
                const float k = std::pow(s, 0.65f);
                return toColor(glm::mix(env.m_sky_horizon_rgb, env.m_sky_zenith_rgb, k));
            }
            const float k = std::pow(-s, 0.5f);
            return toColor(glm::mix(env.m_sky_horizon_rgb, env.m_ground_rgb, k));
        };

        const Color c0 = sampleSky(phi0);
        const Color c1 = sampleSky(phi1);
        const float y0 = std::sin(phi0);
        const float y1 = std::sin(phi1);
        const float rc0 = std::cos(phi0);
        const float rc1 = std::cos(phi1);

        for (int s = 0; s < slices; ++s) {
            const float a0 = (static_cast<float>(s) / static_cast<float>(slices)) * 6.2831853f;
            const float a1 = (static_cast<float>(s + 1) / static_cast<float>(slices)) * 6.2831853f;

            const VG_Vec3 p00 = cam_pos + VG_Vec3(rc0 * std::cos(a0), y0, rc0 * std::sin(a0)) * radius;
            const VG_Vec3 p10 = cam_pos + VG_Vec3(rc0 * std::cos(a1), y0, rc0 * std::sin(a1)) * radius;
            const VG_Vec3 p01 = cam_pos + VG_Vec3(rc1 * std::cos(a0), y1, rc1 * std::sin(a0)) * radius;
            const VG_Vec3 p11 = cam_pos + VG_Vec3(rc1 * std::cos(a1), y1, rc1 * std::sin(a1)) * radius;

            rlColor4ub(c0.r, c0.g, c0.b, 255); rlVertex3f(p00.x, p00.y, p00.z);
            rlColor4ub(c1.r, c1.g, c1.b, 255); rlVertex3f(p01.x, p01.y, p01.z);
            rlColor4ub(c1.r, c1.g, c1.b, 255); rlVertex3f(p11.x, p11.y, p11.z);

            rlColor4ub(c0.r, c0.g, c0.b, 255); rlVertex3f(p00.x, p00.y, p00.z);
            rlColor4ub(c1.r, c1.g, c1.b, 255); rlVertex3f(p11.x, p11.y, p11.z);
            rlColor4ub(c0.r, c0.g, c0.b, 255); rlVertex3f(p10.x, p10.y, p10.z);
        }
    }
    rlEnd();
    rlEnableBackfaceCulling();

    // Disco solar en la dirección de la luz principal
    const VG_Real sun_len = glm::length(env.m_sun_dir);
    if (sun_len > 1e-4f) {
        const VG_Vec3 sun_pos = cam_pos + (env.m_sun_dir / sun_len) * (radius * 0.92f);
        DrawSphere(vg_toRaylib(sun_pos), 3.2f, Color{255, 245, 210, 255});
    }
    rlEnableDepthMask();
}

// Dibuja un nivel estático (.glb) iluminado con la luz del entorno y cajas BVH opcionales
inline void vg_drawStaticLevel(
    const VG_GlbAsset& level_asset,
    const VG_EnvironmentSettings& env,
    bool show_bvh_bounds = false,
    const VG_TriangleBvh* bvh = nullptr
) {
    const VG_SkinnedMesh& mesh = level_asset.m_mesh;
    const VG_Real sun_len = glm::length(env.m_sun_dir);
    const VG_Vec3 light_dir = (sun_len > 1e-4f) ? (env.m_sun_dir / sun_len) : VG_Vec3(0.45f, 0.82f, 0.36f);
    const VG_Vec3 amb_rgb = env.m_sky_horizon_rgb * 0.32f;

    auto drawRange = [&](VG_Index offset, VG_Index count, VG_SignedIndex mat_idx) {
        VG_Vec3 base_rgb(0.42f, 0.44f, 0.48f);
        VG_Real roughness = 0.75f;
        if (mat_idx >= 0 && static_cast<VG_Size>(mat_idx) < level_asset.m_materials.size()) {
            const auto& mat = level_asset.m_materials[static_cast<VG_Size>(mat_idx)];
            base_rgb = VG_Vec3(mat.m_base_color_factor);
            roughness = mat.m_roughness_factor;
        }
        const VG_Real spec_boost = (1.0f - std::clamp(roughness, 0.0f, 1.0f)) * 0.16f;

        for (VG_Index i = offset; i + 2 < offset + count && i + 2 < mesh.m_indices.size(); i += 3) {
            const VG_Index i0 = mesh.m_indices[i];
            const VG_Index i1 = mesh.m_indices[i + 1];
            const VG_Index i2 = mesh.m_indices[i + 2];
            if (i0 >= mesh.m_positions.size() || i1 >= mesh.m_positions.size() || i2 >= mesh.m_positions.size()) {
                continue;
            }
            const VG_Vec3& p0 = mesh.m_positions[i0];
            const VG_Vec3& p1 = mesh.m_positions[i1];
            const VG_Vec3& p2 = mesh.m_positions[i2];
            const VG_Vec3 cr = glm::cross(p1 - p0, p2 - p0);
            const VG_Real clen = glm::length(cr);
            const VG_Vec3 n = (clen > 1e-6f) ? (cr / clen) : VG_Vec3(0.0f, 1.0f, 0.0f);

            const VG_Real ndl = std::max(0.0f, glm::dot(n, light_dir));
            const VG_Vec3 col = base_rgb * (amb_rgb + VG_Vec3(0.75f * ndl * env.m_sun_intensity + spec_boost * ndl * ndl));
            const Color fc{
                static_cast<unsigned char>(std::clamp(col.r * 255.0f, 0.0f, 255.0f)),
                static_cast<unsigned char>(std::clamp(col.g * 255.0f, 0.0f, 255.0f)),
                static_cast<unsigned char>(std::clamp(col.b * 255.0f, 0.0f, 255.0f)),
                255
            };
            DrawTriangle3D(vg_toRaylib(p0), vg_toRaylib(p1), vg_toRaylib(p2), fc);
        }
    };

    if (!mesh.m_submeshes.empty()) {
        for (const VG_SubMesh& sub : mesh.m_submeshes) {
            drawRange(sub.m_index_offset, sub.m_index_count, sub.m_material_index);
        }
    } else {
        drawRange(0, static_cast<VG_Index>(mesh.m_indices.size()), -1);
    }

    if (show_bvh_bounds && bvh != nullptr && !bvh->empty()) {
        for (const VG_BvhNode& node : bvh->m_nodes) {
            if (!node.isLeaf()) continue;
            const VG_Vec3 center = 0.5f * (node.m_min + node.m_max);
            const VG_Vec3 size = node.m_max - node.m_min;
            DrawCubeWiresV(vg_toRaylib(center), vg_toRaylib(size), Color{60, 220, 140, 140});
        }
    }
}

// Dibuja la trayectoria Catmull-Rom de la cámara cinematográfica y los marcadores de keyframes
inline void vg_drawCameraTrackPath(const VG_CameraTrack& track) {
    if (track.empty()) return;

    const Color path_col{80, 225, 255, 220};
    const Color kf_col{255, 210, 70, 255};
    const Color look_col{255, 110, 90, 200};

    if (track.keyframeCount() >= 2 && track.durationSec() > 1e-4f) {
        const VG_Index samples = static_cast<VG_Index>(std::min<VG_Size>(128, track.keyframeCount() * 16));
        const VG_Real t0 = track.startTimeSec();
        const VG_Real dur = track.durationSec();
        VG_CameraSample prev{};
        track.evaluate(t0, prev);
        for (VG_Index i = 1; i <= samples; ++i) {
            const VG_Real t = t0 + dur * (static_cast<VG_Real>(i) / static_cast<VG_Real>(samples));
            VG_CameraSample curr{};
            if (track.evaluate(t, curr)) {
                DrawLine3D(vg_toRaylib(prev.m_position), vg_toRaylib(curr.m_position), path_col);
                prev = curr;
            }
        }
    }

    for (const VG_CameraKeyframe& kf : track.m_keyframes) {
        DrawSphere(vg_toRaylib(kf.m_position), 0.12f, kf_col);
        const VG_Vec3 dir = kf.m_target - kf.m_position;
        const VG_Real dlen = glm::length(dir);
        if (dlen > 1e-4f) {
            const VG_Vec3 tip = kf.m_position + (dir / dlen) * std::min(dlen, 1.2f);
            DrawLine3D(vg_toRaylib(kf.m_position), vg_toRaylib(tip), look_col);
        }
    }
}

// Dibuja articulaciones anatómicas y fibras de ligamentos con mapa de calor de tensión en vivo
inline void vg_drawBiomechOverlay(
    const VG_RigidBodySystem& bodies,
    const VG_BiomechSystem& biomech
) {
    const VG_Size bcount = bodies.size();
    for (const VG_JointConstraint& j : biomech.m_joints) {
        if (j.m_body_a >= bcount || j.m_body_b >= bcount) continue;
        const VG_Vec3 pa = bodies.m_positions[j.m_body_a] + (bodies.m_orientations[j.m_body_a] * j.m_local_anchor_a);
        const Color jcol = (j.m_type == VG_JointType::Hinge)
            ? Color{55, 225, 255, 255}
            : Color{255, 200, 50, 255};
        DrawSphere(vg_toRaylib(pa), 0.032f, jcol);
    }
    for (const VG_LigamentConstraint& lig : biomech.m_ligaments) {
        if (lig.m_body_a >= bcount || lig.m_body_b >= bcount) continue;
        const VG_Vec3 pa = bodies.m_positions[lig.m_body_a] + (bodies.m_orientations[lig.m_body_a] * lig.m_local_anchor_a);
        const VG_Vec3 pb = bodies.m_positions[lig.m_body_b] + (bodies.m_orientations[lig.m_body_b] * lig.m_local_anchor_b);
        Color col{70, 220, 120, 230};
        if (lig.m_torn != 0) {
            col = Color{130, 130, 140, 120};
        } else if (lig.m_current_strain > 0.005f) {
            const float t = std::clamp(lig.m_current_strain / 0.45f, 0.0f, 1.0f);
            col = Color{
                static_cast<unsigned char>(std::clamp(70.0f + 185.0f * t, 0.0f, 255.0f)),
                static_cast<unsigned char>(std::clamp(220.0f * (1.0f - 0.85f * t), 0.0f, 255.0f)),
                40,
                255
            };
        }
        DrawLine3D(vg_toRaylib(pa), vg_toRaylib(pb), col);
    }
    for (const VG_MuscleFiberConstraint& mus : biomech.m_muscles) {
        if (mus.m_body_a >= bcount || mus.m_body_b >= bcount) continue;
        const VG_Vec3 pa = bodies.m_positions[mus.m_body_a] + (bodies.m_orientations[mus.m_body_a] * mus.m_local_origin_a);
        const VG_Vec3 pb = bodies.m_positions[mus.m_body_b] + (bodies.m_orientations[mus.m_body_b] * mus.m_local_insert_b);
        const float act = std::clamp(mus.m_activation, 0.0f, 1.0f);
        const float tens = std::clamp(mus.m_current_tension, 0.0f, 1.0f);
        const float heat = std::max(act, tens);
        const Color mcol{
            static_cast<unsigned char>(std::clamp(135.0f + 120.0f * heat, 0.0f, 255.0f)),
            static_cast<unsigned char>(std::clamp(40.0f + 125.0f * tens, 0.0f, 255.0f)),
            static_cast<unsigned char>(std::clamp(58.0f - 28.0f * heat, 0.0f, 255.0f)),
            static_cast<unsigned char>(act > 0.02f ? 255 : 165)
        };
        DrawLine3D(vg_toRaylib(pa), vg_toRaylib(pb), mcol);
        if (act > 0.05f) {
            DrawSphere(vg_toRaylib(0.5f * (pa + pb)), 0.014f + 0.010f * act, mcol);
        }
    }
}

// Draws trigger volumes (translucent OBB or sphere + wireframe), color-coded by action
inline void vg_drawTriggerVolumes(
    const VG_TriggerSystem& triggers,
    VG_Index selected_trigger_id = 0
) {
    if (triggers.m_triggers.empty()) {
        return;
    }
    constexpr int edges[12][2] = {
        {0, 1}, {1, 3}, {3, 2}, {2, 0},
        {4, 5}, {5, 7}, {7, 6}, {6, 4},
        {0, 4}, {1, 5}, {2, 6}, {3, 7}
    };
    constexpr int faces[6][4] = {
        {0, 2, 3, 1},
        {4, 5, 7, 6},
        {0, 1, 5, 4},
        {2, 6, 7, 3},
        {0, 4, 6, 2},
        {1, 3, 7, 5}
    };

    for (const VG_TriggerVolume& trig : triggers.m_triggers) {
        const bool is_sel = (selected_trigger_id != 0 && trig.m_id == selected_trigger_id);
        Color base{145, 175, 200, 255};
        if (!trig.m_enabled) {
            base = Color{110, 115, 125, 255};
        } else if (trig.m_any_inside) {
            base = Color{80, 255, 130, 255};
        } else {
            switch (trig.m_action) {
                case VG_TriggerAction::None:
                    base = Color{145, 180, 205, 255};
                    break;
                case VG_TriggerAction::Impulse:
                    base = Color{255, 165, 45, 255};
                    break;
                case VG_TriggerAction::GravityChange:
                    base = Color{180, 95, 255, 255};
                    break;
                case VG_TriggerAction::MotionGraphTransition:
                    base = Color{55, 220, 235, 255};
                    break;
            }
        }

        const unsigned char fill_alpha = !trig.m_enabled ? 24 : (trig.m_any_inside ? 90 : (is_sel ? 68 : 44));
        const Color fill_col{base.r, base.g, base.b, fill_alpha};
        const Color wire_col = is_sel
            ? Color{255, 240, 90, 255}
            : Color{base.r, base.g, base.b, static_cast<unsigned char>(trig.m_enabled ? 235 : 120)};

        if (trig.m_shape == VG_TriggerShape::Sphere) {
            const Vector3 center = vg_toRaylib(trig.m_position);
            const float radius = std::max(0.05f, trig.m_radius_m);
            DrawSphere(center, radius, fill_col);
            DrawSphereWires(center, radius, 12, 12, wire_col);
        } else {
            const VG_Vec3 he = glm::max(trig.m_half_extents, VG_Vec3(0.05f));
            const VG_Vec3 local_corners[8] = {
                {-he.x, -he.y, -he.z}, { he.x, -he.y, -he.z},
                {-he.x,  he.y, -he.z}, { he.x,  he.y, -he.z},
                {-he.x, -he.y,  he.z}, { he.x, -he.y,  he.z},
                {-he.x,  he.y,  he.z}, { he.x,  he.y,  he.z}
            };
            const VG_Real q_len = glm::length(trig.m_orientation);
            const VG_Quat q = (q_len > 1e-6f) ? (trig.m_orientation / q_len) : VG_Quat{1.0f, 0.0f, 0.0f, 0.0f};
            Vector3 world_corners[8];
            for (int c = 0; c < 8; ++c) {
                world_corners[c] = vg_toRaylib(trig.m_position + (q * local_corners[c]));
            }
            for (int f = 0; f < 6; ++f) {
                const Vector3 v0 = world_corners[faces[f][0]];
                const Vector3 v1 = world_corners[faces[f][1]];
                const Vector3 v2 = world_corners[faces[f][2]];
                const Vector3 v3 = world_corners[faces[f][3]];
                DrawTriangle3D(v0, v1, v2, fill_col);
                DrawTriangle3D(v0, v2, v3, fill_col);
                DrawTriangle3D(v0, v2, v1, fill_col);
                DrawTriangle3D(v0, v3, v2, fill_col);
            }
            for (int e = 0; e < 12; ++e) {
                DrawLine3D(world_corners[edges[e][0]], world_corners[edges[e][1]], wire_col);
            }
        }
    }
}

} // namespace vg
