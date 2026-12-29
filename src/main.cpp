#include "vg/vg_obj_loader.hpp"
#include "vg/vg_particle_system.hpp"
#include "vg/vg_types.hpp"
#include "vg/vg_xpbd_solver.hpp"

#include <raylib.h>

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace {

inline Vector3 toRaylib(const vg::VG_Vec3& v) {
    return Vector3{v.x, v.y, v.z};
}

inline Color stressToColor(
    const vg::VG_DistanceConstraint& c,
    const vg::VG_ParticleSystem& particles
) {
    // Mapeo por deformación relativa (strain = |dist - rest| / rest):
    // verde (reposo) -> amarillo -> rojo (estrés/deformación alta)
    if (c.m_rest_length_m <= 1e-6f) {
        return Color{60, 220, 100, 255};
    }
    const vg::VG_Real dist = glm::length(
        particles.m_positions[c.m_idx_a] - particles.m_positions[c.m_idx_b]
    );
    const vg::VG_Real strain = std::abs(dist - c.m_rest_length_m) / c.m_rest_length_m;
    const vg::VG_Real t = std::clamp(strain * 12.0f, 0.0f, 1.0f);
    const unsigned char r = static_cast<unsigned char>(60.0f + 195.0f * t);
    const unsigned char g = static_cast<unsigned char>(220.0f - 180.0f * t);
    const unsigned char b = static_cast<unsigned char>(100.0f - 70.0f * t);
    return Color{r, g, b, 255};
}

void buildScene(vg::VG_ParticleSystem& particles, vg::VG_XpbdSolver& solver) {
    particles.clear();
    solver.clearConstraints();

    // 1. Cadena colgante (5 partículas, nodo superior fijo)
    const vg::VG_Vec3 chain_origin{-1.5f, 3.0f, 0.0f};
    const vg::VG_Real link_len_m = 0.55f;
    vg::VG_Index prev_idx = particles.addParticle(chain_origin, 0.0f);

    for (vg::VG_Index i = 1; i < 5; ++i) {
        const vg::VG_Vec3 pos{
            chain_origin.x + static_cast<vg::VG_Real>(i) * link_len_m,
            chain_origin.y,
            chain_origin.z
        };
        const vg::VG_Index idx = particles.addParticle(pos, 1.0f);
        solver.addDistanceConstraint(particles, prev_idx, idx, 0.0001f);
        prev_idx = idx;
    }

    // 2. Dos cubos deformables (tetraédricos) con caras triangulares para colisión vértice-triángulo
    auto addSoftCube = [&](const vg::VG_Vec3& origin, vg::VG_Real size_m, vg::VG_Index body_id) {
        const vg::VG_Index base = static_cast<vg::VG_Index>(particles.size());
        for (int z = 0; z < 2; ++z) {
            for (int y = 0; y < 2; ++y) {
                for (int x = 0; x < 2; ++x) {
                    const vg::VG_Index idx = particles.addParticle(
                        origin + vg::VG_Vec3(x * size_m, y * size_m, z * size_m),
                        1.0f,
                        vg::VG_Vec3(0.0f),
                        0.03f
                    );
                    solver.setParticleBodyId(idx, body_id);
                }
            }
        }

        constexpr vg::VG_Real cube_compliance = 0.0008f;
        for (vg::VG_Index i = 0; i < 8; ++i) {
            for (vg::VG_Index j = i + 1; j < 8; ++j) {
                solver.addDistanceConstraint(particles, base + i, base + j, cube_compliance);
            }
        }

        constexpr vg::VG_Real volume_compliance = 0.00005f;
        const vg::VG_Index tets[5][4] = {
            {0, 1, 2, 4},
            {3, 1, 4, 2},
            {5, 1, 4, 7},
            {6, 2, 4, 7},
            {7, 1, 2, 4}
        };
        for (const auto& t : tets) {
            solver.addVolumeConstraint(
                particles,
                base + t[0],
                base + t[1],
                base + t[2],
                base + t[3],
                volume_compliance
            );
        }

        // 12 triángulos de superficie del cubo (índices locales: x + 2*y + 4*z)
        const vg::VG_Index tris[12][3] = {
            // Cara trasera (z = 0)
            {0, 2, 1}, {1, 2, 3},
            // Cara frontal (z = 1)
            {4, 5, 6}, {5, 7, 6},
            // Cara inferior (y = 0)
            {0, 1, 4}, {1, 5, 4},
            // Cara superior (y = 1)
            {2, 6, 3}, {3, 6, 7},
            // Cara izquierda (x = 0)
            {0, 4, 2}, {2, 4, 6},
            // Cara derecha (x = 1)
            {1, 3, 5}, {3, 7, 5}
        };
        for (const auto& tr : tris) {
            solver.addSurfaceTriangle(base + tr[0], base + tr[1], base + tr[2], body_id);
        }
    };

    addSoftCube({1.0f, 1.0f, -0.5f}, 0.9f, 1);
    addSoftCube({1.25f, 2.8f, -0.4f}, 0.85f, 2);

    // 3. Pila de 6 esferas libres con leve desfase en X y Z para dispersarse en todo el plano
    const vg::VG_Real offsets_x[6] = {0.0f, 0.04f, -0.05f, 0.06f, -0.03f, 0.02f};
    const vg::VG_Real offsets_z[6] = {0.0f, 0.03f, -0.04f, -0.02f, 0.05f, -0.03f};
    for (vg::VG_Index i = 0; i < 6; ++i) {
        const vg::VG_Index idx = particles.addParticle(
            vg::VG_Vec3(
                -0.35f + offsets_x[i],
                0.6f + static_cast<vg::VG_Real>(i) * 0.24f,
                0.6f + offsets_z[i]
            ),
            1.0f,
            vg::VG_Vec3(0.0f),
            0.002f
        );
        solver.setParticleBodyId(idx, 10 + i);
    }

    // Construir grupos de Graph Coloring para restricciones de distancia
    solver.buildDistanceColorGroups(particles.size());
}

void buildObjScene(vg::VG_ParticleSystem& particles, vg::VG_XpbdSolver& solver) {
    particles.clear();
    solver.clearConstraints();

    vg::VG_ObjMesh cube_mesh;
    if (vg::vg_loadObj("assets/cube.obj", cube_mesh)) {
        vg::vg_addObjToSolver(cube_mesh, particles, solver, {-0.8f, 2.2f, 0.0f}, 1.0f, 0.0005f, 1);
    }

    vg::VG_ObjMesh pyramid_mesh;
    if (vg::vg_loadObj("assets/pyramid.obj", pyramid_mesh)) {
        vg::vg_addObjToSolver(pyramid_mesh, particles, solver, {0.9f, 2.0f, 0.0f}, 1.1f, 0.0005f, 2);
    }

    solver.buildDistanceColorGroups(particles.size());
}

void buildStressScene(vg::VG_ParticleSystem& particles, vg::VG_XpbdSolver& solver, vg::VG_Index n) {
    particles.clear();
    solver.clearConstraints();

    const vg::VG_Index nx = n;
    const vg::VG_Index ny = n;
    const vg::VG_Index nz = n;
    const vg::VG_Real spacing_m = (n <= 10) ? 0.28f : 0.24f;
    const vg::VG_Real half_span = static_cast<vg::VG_Real>(n - 1) * spacing_m * 0.5f;
    const vg::VG_Vec3 origin{-half_span, 1.4f, -half_span};

    auto gridIdx = [nx, ny](vg::VG_Index x, vg::VG_Index y, vg::VG_Index z) -> vg::VG_Index {
        return x + nx * (y + ny * z);
    };

    for (vg::VG_Index z = 0; z < nz; ++z) {
        for (vg::VG_Index y = 0; y < ny; ++y) {
            for (vg::VG_Index x = 0; x < nx; ++x) {
                const vg::VG_Vec3 pos = origin + vg::VG_Vec3(
                    static_cast<vg::VG_Real>(x) * spacing_m,
                    static_cast<vg::VG_Real>(y) * spacing_m,
                    static_cast<vg::VG_Real>(z) * spacing_m
                );
                const vg::VG_Index idx = particles.addParticle(pos, 1.0f, vg::VG_Vec3(0.0f), 0.01f);
                solver.setParticleBodyId(idx, 1);
            }
        }
    }

    constexpr vg::VG_Real lattice_compliance = 0.0005f;
    for (vg::VG_Index z = 0; z < nz; ++z) {
        for (vg::VG_Index y = 0; y < ny; ++y) {
            for (vg::VG_Index x = 0; x < nx; ++x) {
                const vg::VG_Index a = gridIdx(x, y, z);
                if (x + 1 < nx) solver.addDistanceConstraint(particles, a, gridIdx(x + 1, y, z), lattice_compliance);
                if (y + 1 < ny) solver.addDistanceConstraint(particles, a, gridIdx(x, y + 1, z), lattice_compliance);
                if (z + 1 < nz) solver.addDistanceConstraint(particles, a, gridIdx(x, y, z + 1), lattice_compliance);
            }
        }
    }

    solver.buildDistanceColorGroups(particles.size());
}

} // namespace

int main() {
    constexpr int32_t window_width = 1280;
    constexpr int32_t window_height = 720;

    InitWindow(window_width, window_height, "motorvg — Sandbox (Hito 1: XPBD)");
    SetTargetFPS(120);

    Camera3D camera{};
    camera.position = {4.5f, 3.2f, 6.5f};
    camera.target = {0.0f, 1.2f, 0.0f};
    camera.up = {0.0f, 1.0f, 0.0f};
    camera.fovy = 45.0f;
    camera.projection = CAMERA_PERSPECTIVE;

    vg::VG_ParticleSystem particles;
    particles.reserve(4096);

    vg::VG_XpbdSolver solver;
    solver.initBroadphase(4096, 8192);
    solver.reserveConstraints(16384);

    int scene_mode = 1; // 1 = Normal, 2 = 1K, 3 = 11.5K, 4 = OBJ
    bool stress_mode = false;
    vg::VG_Index stress_dim = 10;
    buildScene(particles, solver);

    const vg::VG_Real fixed_dt_sec = vg::VG_DEFAULT_FIXED_DT_SEC;
    const vg::VG_Index substeps = vg::VG_DEFAULT_SUBSTEPS;

    vg::VG_Real accumulator_sec = 0.0f;
    uint64_t physics_steps = 0;

    // Estado de cámara orbital
    vg::VG_Real cam_yaw_rad = 0.6f;
    vg::VG_Real cam_pitch_rad = 0.35f;
    vg::VG_Real cam_distance_m = 8.2f;

    while (!WindowShouldClose()) {
        if (IsKeyPressed(KEY_ONE)) {
            scene_mode = 1;
            stress_mode = false;
            buildScene(particles, solver);
            physics_steps = 0;
        }
        if (IsKeyPressed(KEY_TWO)) {
            scene_mode = 2;
            stress_mode = true;
            stress_dim = 10;
            buildStressScene(particles, solver, stress_dim);
            physics_steps = 0;
        }
        if (IsKeyPressed(KEY_THREE)) {
            scene_mode = 3;
            stress_mode = true;
            stress_dim = 16;
            buildStressScene(particles, solver, stress_dim);
            physics_steps = 0;
        }
        if (IsKeyPressed(KEY_FOUR)) {
            scene_mode = 4;
            stress_mode = false;
            buildObjScene(particles, solver);
            physics_steps = 0;
        }
        if (IsKeyPressed(KEY_C)) {
            solver.m_enable_sphere_collisions = !solver.m_enable_sphere_collisions;
        }
        if (IsKeyPressed(KEY_R)) {
            if (scene_mode == 4) {
                buildObjScene(particles, solver);
            } else if (stress_mode) {
                buildStressScene(particles, solver, stress_dim);
            } else {
                buildScene(particles, solver);
            }
            physics_steps = 0;
        }

        // Control de cámara orbital (clic derecho/izquierdo + rueda + WASD para mover target)
        const vg::VG_Real frame_dt_sec = std::min(GetFrameTime(), 0.25f);
        if (IsMouseButtonDown(MOUSE_BUTTON_LEFT) || IsMouseButtonDown(MOUSE_BUTTON_RIGHT)) {
            const Vector2 md = GetMouseDelta();
            cam_yaw_rad -= md.x * 0.008f;
            cam_pitch_rad = std::clamp(cam_pitch_rad + md.y * 0.008f, -1.2f, 1.45f);
        }
        const vg::VG_Real wheel = GetMouseWheelMove();
        if (wheel != 0.0f) {
            cam_distance_m = std::clamp(cam_distance_m - wheel * 0.6f, 2.0f, 25.0f);
        }

        const vg::VG_Real pan_speed = 3.5f * frame_dt_sec;
        const vg::VG_Vec3 forward_xz{-std::sin(cam_yaw_rad), 0.0f, -std::cos(cam_yaw_rad)};
        const vg::VG_Vec3 right_xz{std::cos(cam_yaw_rad), 0.0f, -std::sin(cam_yaw_rad)};
        if (IsKeyDown(KEY_W)) { camera.target.x += forward_xz.x * pan_speed; camera.target.z += forward_xz.z * pan_speed; }
        if (IsKeyDown(KEY_S)) { camera.target.x -= forward_xz.x * pan_speed; camera.target.z -= forward_xz.z * pan_speed; }
        if (IsKeyDown(KEY_D)) { camera.target.x += right_xz.x * pan_speed; camera.target.z += right_xz.z * pan_speed; }
        if (IsKeyDown(KEY_A)) { camera.target.x -= right_xz.x * pan_speed; camera.target.z -= right_xz.z * pan_speed; }

        camera.position = {
            camera.target.x + cam_distance_m * std::cos(cam_pitch_rad) * std::sin(cam_yaw_rad),
            camera.target.y + cam_distance_m * std::sin(cam_pitch_rad),
            camera.target.z + cam_distance_m * std::cos(cam_pitch_rad) * std::cos(cam_yaw_rad)
        };

        // Clamp para evitar spiral of death al depurar o mover la ventana
        accumulator_sec += frame_dt_sec;

        while (accumulator_sec >= fixed_dt_sec) {
            solver.step(particles, fixed_dt_sec, substeps);
            accumulator_sec -= fixed_dt_sec;
            ++physics_steps;
        }

        BeginDrawing();
        ClearBackground({24, 26, 32, 255});

        BeginMode3D(camera);
        DrawGrid(12, 1.0f);
        DrawLine3D({0.0f, 0.0f, 0.0f}, {1.0f, 0.0f, 0.0f}, RED);
        DrawLine3D({0.0f, 0.0f, 0.0f}, {0.0f, 1.0f, 0.0f}, GREEN);
        DrawLine3D({0.0f, 0.0f, 0.0f}, {0.0f, 0.0f, 1.0f}, BLUE);

        // Dibujar restricciones de distancia con mapa de calor de tensión (verde -> rojo)
        for (const vg::VG_DistanceConstraint& c : solver.m_distance_constraints) {
            const Vector3 a = toRaylib(particles.m_positions[c.m_idx_a]);
            const Vector3 b = toRaylib(particles.m_positions[c.m_idx_b]);
            DrawLine3D(a, b, stressToColor(c, particles));
        }

        // Dibujar nodos/partículas (en modo estrés usamos cubos ligeros para no saturar el render)
        for (vg::VG_Size i = 0; i < particles.size(); ++i) {
            const Color color = (particles.m_inv_masses[i] <= 0.0f) ? ORANGE : SKYBLUE;
            if (stress_mode) {
                const vg::VG_Real d = solver.m_particle_radius_m * 0.9f;
                DrawCube(toRaylib(particles.m_positions[i]), d, d, d, color);
            } else {
                DrawSphere(toRaylib(particles.m_positions[i]), solver.m_particle_radius_m, color);
            }
        }
        EndMode3D();

        char hud[256];
        std::snprintf(
            hud,
            sizeof(hud),
            "%s | Part: %zu | Dist: %zu (%zu cols) | [1] Normal [2] 1K [3] 11.5K [4] OBJ [R]",
            scene_mode == 4 ? "OBJ" : (stress_mode ? (stress_dim >= 16 ? "ESTRES 11.5K" : "ESTRES 1K") : "NORMAL"),
            particles.size(),
            solver.m_distance_constraints.size(),
            solver.m_distance_color_offsets.size() > 0 ? solver.m_distance_color_offsets.size() - 1 : 0
        );
        DrawText(hud, 16, 16, 18, RAYWHITE);
        DrawFPS(16, 42);

        char perf_hud[128];
        std::snprintf(
            perf_hud,
            sizeof(perf_hud),
            "step: %.3f ms | Colisiones esfera [C]: %s",
            solver.m_last_step_ms,
            solver.m_enable_sphere_collisions ? "ON" : "OFF"
        );
        DrawText(perf_hud, 16, 66, 18, {160, 220, 255, 255});

        EndDrawing();
    }

    CloseWindow();
    return 0;
}
