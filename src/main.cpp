#include "vg/vg_obj_loader.hpp"
#include "vg/vg_particle_system.hpp"
#include "vg/vg_rigid_body.hpp"
#include "vg/vg_types.hpp"
#include "vg/vg_xpbd_solver.hpp"

#include "debug_renderer/vg_capture_recorder.hpp"
#include "debug_renderer/vg_debug_renderer.hpp"

#include <raylib.h>

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace {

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

void buildRigidScene(vg::VG_RigidBodySystem& rigid_bodies) {
    rigid_bodies.clear();
    // Columna escalonada en altura (sin solapamiento inicial) para validar choques y apilamiento OBB-OBB
    rigid_bodies.addBox(
        {-0.20f, 0.90f, 0.00f},
        {0.55f, 0.35f, 0.55f},
        3.0f,
        glm::angleAxis(0.18f, glm::normalize(vg::VG_Vec3(1.0f, 0.2f, 0.4f))),
        {0.3f, 0.5f, -0.2f}
    );
    rigid_bodies.addBox(
        {0.10f, 2.50f, -0.05f},
        {0.45f, 0.35f, 0.45f},
        2.2f,
        glm::angleAxis(-0.32f, glm::normalize(vg::VG_Vec3(0.3f, 0.1f, 1.0f))),
        {-0.5f, 0.4f, 0.5f}
    );
    rigid_bodies.addBox(
        {-0.10f, 4.00f, 0.06f},
        {0.40f, 0.40f, 0.40f},
        1.8f,
        glm::angleAxis(0.28f, glm::normalize(vg::VG_Vec3(0.5f, 1.0f, 0.2f))),
        {0.4f, -0.5f, 0.6f}
    );
    rigid_bodies.addBox(
        {0.25f, 5.45f, -0.08f},
        {0.35f, 0.45f, 0.35f},
        1.5f,
        glm::angleAxis(0.25f, glm::normalize(vg::VG_Vec3(0.2f, 1.0f, 0.4f))),
        {-0.3f, -0.5f, 0.5f}
    );
}

void buildMixedScene(
    vg::VG_ParticleSystem& particles,
    vg::VG_XpbdSolver& solver,
    vg::VG_RigidBodySystem& rigid_bodies
) {
    particles.clear();
    solver.clearConstraints();
    rigid_bodies.clear();

    // Dos cajas rígidas en la base
    rigid_bodies.addBox(
        {-0.45f, 0.90f, 0.0f},
        {0.65f, 0.35f, 0.65f},
        4.0f,
        glm::angleAxis(0.12f, glm::normalize(vg::VG_Vec3(0.2f, 1.0f, 0.3f)))
    );
    rigid_bodies.addBox(
        {0.85f, 1.80f, 0.0f},
        {0.40f, 0.40f, 0.40f},
        2.0f,
        glm::angleAxis(-0.25f, glm::normalize(vg::VG_Vec3(1.0f, 0.2f, 0.4f))),
        {-0.6f, 0.3f, 0.5f}
    );

    // Cubo soft-body que cae sobre la caja rígida
    const vg::VG_Vec3 cube_origin{-0.75f, 2.2f, -0.35f};
    const vg::VG_Real size_m = 0.75f;
    const vg::VG_Index base = static_cast<vg::VG_Index>(particles.size());
    for (int z = 0; z < 2; ++z) {
        for (int y = 0; y < 2; ++y) {
            for (int x = 0; x < 2; ++x) {
                const vg::VG_Index idx = particles.addParticle(
                    cube_origin + vg::VG_Vec3(x * size_m, y * size_m, z * size_m),
                    1.0f,
                    vg::VG_Vec3(0.0f),
                    0.03f
                );
                solver.setParticleBodyId(idx, 1);
            }
        }
    }
    for (vg::VG_Index i = 0; i < 8; ++i) {
        for (vg::VG_Index j = i + 1; j < 8; ++j) {
            solver.addDistanceConstraint(particles, base + i, base + j, 0.0008f);
        }
    }
    const vg::VG_Index tets[5][4] = {
        {0, 1, 2, 4}, {3, 1, 4, 2}, {5, 1, 4, 7}, {6, 2, 4, 7}, {7, 1, 2, 4}
    };
    for (const auto& t : tets) {
        solver.addVolumeConstraint(particles, base + t[0], base + t[1], base + t[2], base + t[3], 0.00005f);
    }
    const vg::VG_Index tris[12][3] = {
        {0, 2, 1}, {1, 2, 3}, {4, 5, 6}, {5, 7, 6},
        {0, 1, 4}, {1, 5, 4}, {2, 6, 3}, {3, 6, 7},
        {0, 4, 2}, {2, 4, 6}, {1, 3, 5}, {3, 7, 5}
    };
    for (const auto& tr : tris) {
        solver.addSurfaceTriangle(base + tr[0], base + tr[1], base + tr[2], 1);
    }

    // 5 esferas libres que rebotan contra las cajas rígidas y el cubo soft-body
    for (vg::VG_Index i = 0; i < 5; ++i) {
        const vg::VG_Index idx = particles.addParticle(
            {-0.35f + static_cast<vg::VG_Real>(i) * 0.22f, 3.6f + static_cast<vg::VG_Real>(i) * 0.20f, 0.10f},
            0.8f,
            vg::VG_Vec3(0.0f),
            0.003f
        );
        solver.setParticleBodyId(idx, 10 + i);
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

    vg::VG_RigidBodySystem rigid_bodies;
    rigid_bodies.reserve(16);

    vg::VG_CaptureRecorder capture_recorder;

    int scene_mode = 1; // 1 = Normal, 2 = 1K, 3 = 11.5K, 4 = OBJ, 5 = Rigid, 6 = Mixto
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

    // Estado de picking con ratón (clic izquierdo para agarrar y lanzar partículas / cajas rígidas)
    vg::VG_SignedIndex grabbed_idx = -1;
    vg::VG_Real grabbed_inv_mass = 0.0f;
    vg::VG_Real grabbed_depth_m = 0.0f;
    vg::VG_Vec3 grabbed_prev_pos{0.0f};

    vg::VG_SignedIndex grabbed_rigid_idx = -1;
    vg::VG_Real grabbed_rigid_inv_mass = 0.0f;
    vg::VG_Vec3 grabbed_rigid_inv_inertia{0.0f};
    vg::VG_Real grabbed_rigid_depth_m = 0.0f;
    vg::VG_Vec3 grabbed_rigid_offset{0.0f};
    vg::VG_Vec3 grabbed_rigid_prev_pos{0.0f};
    vg::VG_Vec3 grabbed_rigid_vel{0.0f};

    auto resetGrab = [&]() {
        grabbed_idx = -1;
        grabbed_rigid_idx = -1;
    };

    // Ajuste en vivo de parámetros de material
    vg::VG_Real mat_dist_compliance = 0.0008f;
    vg::VG_Real mat_vol_compliance = 0.00005f;
    int selected_param = 0; // 0 = dist_comp, 1 = vol_comp, 2 = damping, 3 = col_friction
    const char* active_preset = "Goma";

    auto applyMaterialToSolver = [&]() {
        for (vg::VG_DistanceConstraint& c : solver.m_distance_constraints) {
            c.m_compliance = mat_dist_compliance;
        }
        for (vg::VG_VolumeConstraint& c : solver.m_volume_constraints) {
            c.m_compliance = mat_vol_compliance;
        }
    };

    while (!WindowShouldClose()) {
        if (IsKeyPressed(KEY_ONE)) {
            resetGrab();
            scene_mode = 1;
            stress_mode = false;
            buildScene(particles, solver);
            physics_steps = 0;
        }
        if (IsKeyPressed(KEY_TWO)) {
            resetGrab();
            scene_mode = 2;
            stress_mode = true;
            stress_dim = 10;
            buildStressScene(particles, solver, stress_dim);
            physics_steps = 0;
        }
        if (IsKeyPressed(KEY_THREE)) {
            resetGrab();
            scene_mode = 3;
            stress_mode = true;
            stress_dim = 16;
            buildStressScene(particles, solver, stress_dim);
            physics_steps = 0;
        }
        if (IsKeyPressed(KEY_FOUR)) {
            resetGrab();
            scene_mode = 4;
            stress_mode = false;
            buildObjScene(particles, solver);
            physics_steps = 0;
        }
        if (IsKeyPressed(KEY_FIVE)) {
            resetGrab();
            scene_mode = 5;
            stress_mode = false;
            particles.clear();
            solver.clearConstraints();
            buildRigidScene(rigid_bodies);
            physics_steps = 0;
        }
        if (IsKeyPressed(KEY_SIX)) {
            resetGrab();
            scene_mode = 6;
            stress_mode = false;
            buildMixedScene(particles, solver, rigid_bodies);
            physics_steps = 0;
        }
        if (IsKeyPressed(KEY_C)) {
            solver.m_enable_sphere_collisions = !solver.m_enable_sphere_collisions;
        }
        if (IsKeyPressed(KEY_F9)) {
            const bool long_rec = IsKeyDown(KEY_LEFT_SHIFT) || IsKeyDown(KEY_RIGHT_SHIFT);
            capture_recorder.toggleSession(long_rec ? 10.0f : 4.0f, long_rec ? 6.0f : 10.0f);
        }
        const bool trigger_single_shot = IsKeyPressed(KEY_F10);
        // Presets de material (F1 = Gelatina, F2 = Goma, F3 = Rigido)
        if (IsKeyPressed(KEY_F1)) {
            mat_dist_compliance = 0.0020f;
            mat_vol_compliance = 0.00050f;
            solver.m_damping = 0.9999f;
            active_preset = "Gelatina";
            applyMaterialToSolver();
        }
        if (IsKeyPressed(KEY_F2)) {
            mat_dist_compliance = 0.0008f;
            mat_vol_compliance = 0.00005f;
            solver.m_damping = 0.9998f;
            active_preset = "Goma";
            applyMaterialToSolver();
        }
        if (IsKeyPressed(KEY_F3)) {
            mat_dist_compliance = 0.00001f;
            mat_vol_compliance = 0.000001f;
            solver.m_damping = 0.9995f;
            active_preset = "Rigido";
            applyMaterialToSolver();
        }
        // Ajuste fino del parámetro seleccionado (Arriba/Abajo elegir, Izq/Der modificar, Shift = x10)
        if (IsKeyPressed(KEY_UP)) {
            selected_param = (selected_param + 3) % 4;
        }
        if (IsKeyPressed(KEY_DOWN)) {
            selected_param = (selected_param + 1) % 4;
        }
        const int dir = (IsKeyPressed(KEY_RIGHT) ? 1 : 0) - (IsKeyPressed(KEY_LEFT) ? 1 : 0);
        if (dir != 0) {
            const vg::VG_Real mult = IsKeyDown(KEY_LEFT_SHIFT) || IsKeyDown(KEY_RIGHT_SHIFT) ? 10.0f : 1.0f;
            active_preset = "Custom";
            if (selected_param == 0) {
                mat_dist_compliance = std::max(0.0f, mat_dist_compliance + dir * 0.00005f * mult);
            } else if (selected_param == 1) {
                mat_vol_compliance = std::max(0.0f, mat_vol_compliance + dir * 0.00001f * mult);
            } else if (selected_param == 2) {
                solver.m_damping = std::clamp(solver.m_damping + dir * 0.0001f * mult, 0.95f, 1.0f);
            } else if (selected_param == 3) {
                solver.m_collision_friction = std::clamp(solver.m_collision_friction + dir * 0.005f * mult, 0.0f, 0.5f);
            }
            applyMaterialToSolver();
        }
        if (IsKeyPressed(KEY_R)) {
            resetGrab();
            if (scene_mode == 6) {
                buildMixedScene(particles, solver, rigid_bodies);
            } else if (scene_mode == 5) {
                buildRigidScene(rigid_bodies);
            } else if (scene_mode == 4) {
                buildObjScene(particles, solver);
            } else if (stress_mode) {
                buildStressScene(particles, solver, stress_dim);
            } else {
                buildScene(particles, solver);
            }
            physics_steps = 0;
        }

        // Control de cámara orbital (clic derecho + rueda + WASD para mover target)
        const vg::VG_Real frame_dt_sec = std::min(GetFrameTime(), 0.25f);
        if (IsMouseButtonDown(MOUSE_BUTTON_RIGHT)) {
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

        // Picking con clic izquierdo (cajas rígidas OBB en [5] y [6], partículas si no golpea ninguna caja)
        if (IsMouseButtonPressed(MOUSE_BUTTON_LEFT) && !stress_mode) {
            const Ray ray = GetScreenToWorldRay(GetMousePosition(), camera);
            const vg::VG_Vec3 ray_origin{ray.position.x, ray.position.y, ray.position.z};
            const vg::VG_Vec3 ray_dir = glm::normalize(vg::VG_Vec3{ray.direction.x, ray.direction.y, ray.direction.z});

            bool picked_rigid = false;
            if (scene_mode == 5 || scene_mode == 6) {
                vg::VG_Real best_t = 1e30f;
                vg::VG_SignedIndex best_idx = -1;

                for (vg::VG_Size i = 0; i < rigid_bodies.size(); ++i) {
                    if (rigid_bodies.m_inv_masses[i] <= 0.0f) {
                        continue;
                    }
                    const vg::VG_Quat q_inv = glm::conjugate(rigid_bodies.m_orientations[i]);
                    const vg::VG_Vec3 local_orig = q_inv * (ray_origin - rigid_bodies.m_positions[i]);
                    const vg::VG_Vec3 local_dir = q_inv * ray_dir;
                    const vg::VG_Vec3 he = rigid_bodies.m_half_extents[i];

                    vg::VG_Real t_min = 0.0f;
                    vg::VG_Real t_max = best_t;
                    bool hit = true;
                    for (int axis = 0; axis < 3; ++axis) {
                        const vg::VG_Real orig_a = local_orig[axis];
                        const vg::VG_Real dir_a = local_dir[axis];
                        if (std::abs(dir_a) < 1e-6f) {
                            if (orig_a < -he[axis] || orig_a > he[axis]) {
                                hit = false;
                                break;
                            }
                        } else {
                            const vg::VG_Real inv_d = 1.0f / dir_a;
                            vg::VG_Real t1 = (-he[axis] - orig_a) * inv_d;
                            vg::VG_Real t2 = ( he[axis] - orig_a) * inv_d;
                            if (t1 > t2) std::swap(t1, t2);
                            t_min = std::max(t_min, t1);
                            t_max = std::min(t_max, t2);
                            if (t_min > t_max) {
                                hit = false;
                                break;
                            }
                        }
                    }
                    if (hit && t_min < best_t) {
                        best_t = t_min;
                        best_idx = static_cast<vg::VG_SignedIndex>(i);
                    }
                }

                if (best_idx >= 0) {
                    const vg::VG_Size idx = static_cast<vg::VG_Size>(best_idx);
                    const vg::VG_Vec3 hit_pt = ray_origin + ray_dir * best_t;
                    rigid_bodies.wakeIsland(static_cast<vg::VG_Index>(idx));
                    grabbed_rigid_idx = best_idx;
                    grabbed_rigid_inv_mass = rigid_bodies.m_inv_masses[idx];
                    grabbed_rigid_inv_inertia = rigid_bodies.m_inv_inertias[idx];
                    grabbed_rigid_depth_m = best_t;
                    grabbed_rigid_offset = rigid_bodies.m_positions[idx] - hit_pt;
                    grabbed_rigid_prev_pos = rigid_bodies.m_positions[idx];
                    grabbed_rigid_vel = vg::VG_Vec3(0.0f);
                    rigid_bodies.m_inv_masses[idx] = 0.0f;
                    rigid_bodies.m_inv_inertias[idx] = vg::VG_Vec3(0.0f);
                    rigid_bodies.m_linear_velocities[idx] = vg::VG_Vec3(0.0f);
                    rigid_bodies.m_angular_velocities[idx] = vg::VG_Vec3(0.0f);
                    picked_rigid = true;
                }
            }
            if (!picked_rigid && scene_mode != 5) {
                vg::VG_Real best_dist = 0.28f;
                vg::VG_SignedIndex best_idx = -1;
                vg::VG_Real best_depth = 0.0f;

                for (vg::VG_Size i = 0; i < particles.size(); ++i) {
                    if (particles.m_inv_masses[i] <= 0.0f) {
                        continue;
                    }
                    const vg::VG_Vec3 to_p = particles.m_positions[i] - ray_origin;
                    const vg::VG_Real t = glm::dot(to_p, ray_dir);
                    if (t < 0.0f) {
                        continue;
                    }
                    const vg::VG_Vec3 closest = ray_origin + ray_dir * t;
                    const vg::VG_Real d = glm::length(particles.m_positions[i] - closest);
                    if (d < best_dist) {
                        best_dist = d;
                        best_idx = static_cast<vg::VG_SignedIndex>(i);
                        best_depth = t;
                    }
                }

                if (best_idx >= 0) {
                    grabbed_idx = best_idx;
                    grabbed_inv_mass = particles.m_inv_masses[static_cast<vg::VG_Size>(best_idx)];
                    grabbed_depth_m = best_depth;
                    grabbed_prev_pos = particles.m_positions[static_cast<vg::VG_Size>(best_idx)];
                    particles.m_inv_masses[static_cast<vg::VG_Size>(best_idx)] = 0.0f;
                }
            }
        }

        if (grabbed_rigid_idx >= 0 && IsMouseButtonDown(MOUSE_BUTTON_LEFT)) {
            const Ray ray = GetScreenToWorldRay(GetMousePosition(), camera);
            const vg::VG_Vec3 ray_origin{ray.position.x, ray.position.y, ray.position.z};
            const vg::VG_Vec3 ray_dir = glm::normalize(vg::VG_Vec3{ray.direction.x, ray.direction.y, ray.direction.z});
            const vg::VG_Size idx = static_cast<vg::VG_Size>(grabbed_rigid_idx);
            vg::VG_Vec3 target_pos = ray_origin + ray_dir * grabbed_rigid_depth_m + grabbed_rigid_offset;
            // Calcular la semialtura vertical real de la caja rotada para que ninguna esquina atraviese el suelo
            const glm::mat3 rot = glm::mat3_cast(rigid_bodies.m_orientations[idx]);
            const vg::VG_Vec3 he = rigid_bodies.m_half_extents[idx];
            const vg::VG_Real support_y =
                std::abs(rot[0].y) * he.x +
                std::abs(rot[1].y) * he.y +
                std::abs(rot[2].y) * he.z;
            const vg::VG_Real min_y = solver.m_ground_y_m + support_y;
            if (target_pos.y < min_y) {
                target_pos.y = min_y;
            }
            grabbed_rigid_prev_pos = rigid_bodies.m_positions[idx];
            rigid_bodies.m_positions[idx] = target_pos;
            rigid_bodies.m_prev_positions[idx] = target_pos;
            if (frame_dt_sec > 1e-5f) {
                const vg::VG_Vec3 inst_vel = (target_pos - grabbed_rigid_prev_pos) / frame_dt_sec;
                grabbed_rigid_vel = 0.5f * grabbed_rigid_vel + 0.5f * inst_vel;
            }
            rigid_bodies.m_linear_velocities[idx] = grabbed_rigid_vel;
            // Despertar solo si la caja arrastrada roza o impacta otra isla (margen ajustado de 2 cm)
            rigid_bodies.wakeIsland(static_cast<vg::VG_Index>(idx), 0.02f);
        }

        if (grabbed_rigid_idx >= 0 && IsMouseButtonReleased(MOUSE_BUTTON_LEFT)) {
            const vg::VG_Size idx = static_cast<vg::VG_Size>(grabbed_rigid_idx);
            rigid_bodies.m_inv_masses[idx] = grabbed_rigid_inv_mass;
            rigid_bodies.m_inv_inertias[idx] = grabbed_rigid_inv_inertia;
            const vg::VG_Real speed = glm::length(grabbed_rigid_vel);
            if (speed > 18.0f) {
                grabbed_rigid_vel = grabbed_rigid_vel * (18.0f / speed);
            }
            rigid_bodies.m_linear_velocities[idx] = grabbed_rigid_vel;
            rigid_bodies.wakeBody(static_cast<vg::VG_Index>(idx));
            grabbed_rigid_idx = -1;
        }

        if (grabbed_idx >= 0 && IsMouseButtonDown(MOUSE_BUTTON_LEFT)) {
            const Ray ray = GetScreenToWorldRay(GetMousePosition(), camera);
            const vg::VG_Vec3 ray_origin{ray.position.x, ray.position.y, ray.position.z};
            const vg::VG_Vec3 ray_dir = glm::normalize(vg::VG_Vec3{ray.direction.x, ray.direction.y, ray.direction.z});
            vg::VG_Vec3 target_pos = ray_origin + ray_dir * grabbed_depth_m;
            if (target_pos.y < solver.m_ground_y_m + solver.m_particle_radius_m) {
                target_pos.y = solver.m_ground_y_m + solver.m_particle_radius_m;
            }
            const vg::VG_Size idx = static_cast<vg::VG_Size>(grabbed_idx);
            grabbed_prev_pos = particles.m_positions[idx];
            particles.m_positions[idx] = target_pos;
            particles.m_prev_positions[idx] = target_pos;
        }

        if (grabbed_idx >= 0 && IsMouseButtonReleased(MOUSE_BUTTON_LEFT)) {
            const vg::VG_Size idx = static_cast<vg::VG_Size>(grabbed_idx);
            particles.m_inv_masses[idx] = grabbed_inv_mass;
            if (frame_dt_sec > 1e-5f) {
                particles.m_velocities[idx] = (particles.m_positions[idx] - grabbed_prev_pos) / frame_dt_sec;
            }
            grabbed_idx = -1;
        }

        // Clamp para evitar spiral of death al depurar o mover la ventana
        accumulator_sec += frame_dt_sec;

        while (accumulator_sec >= fixed_dt_sec) {
            if (scene_mode == 5) {
                vg::vg_stepRigidBodies(rigid_bodies, solver.m_gravity, solver.m_ground_y_m, fixed_dt_sec, substeps);
            } else if (scene_mode == 6) {
                const vg::VG_Real sub_dt = fixed_dt_sec / static_cast<vg::VG_Real>(substeps);
                for (vg::VG_Index s = 0; s < substeps; ++s) {
                    solver.step(particles, sub_dt, 1);
                    vg::vg_stepRigidBodies(rigid_bodies, solver.m_gravity, solver.m_ground_y_m, sub_dt, 1);
                    vg::vg_solveRigidParticleCollisions(rigid_bodies, particles, solver.m_particle_radius_m, 0.45f);
                }
            } else {
                solver.step(particles, fixed_dt_sec, substeps);
            }
            accumulator_sec -= fixed_dt_sec;
            ++physics_steps;
            capture_recorder.recordPhysicsStep(physics_steps, scene_mode, particles, rigid_bodies);
        }

        BeginDrawing();
        ClearBackground({24, 26, 32, 255});

        BeginMode3D(camera);
        vg::vg_drawGridAndAxes(12, 1.0f);
        if (scene_mode == 5) {
            vg::vg_drawRigidBodies(rigid_bodies);
        } else if (scene_mode == 6) {
            vg::vg_drawRigidBodies(rigid_bodies);
            vg::vg_drawSurfaceTriangles(particles, solver);
            vg::vg_drawDistanceConstraints(particles, solver);
            vg::vg_drawParticles(particles, solver, false);
        } else {
            vg::vg_drawSurfaceTriangles(particles, solver);
            vg::vg_drawDistanceConstraints(particles, solver);
            vg::vg_drawParticles(particles, solver, stress_mode);
        }
        if (grabbed_rigid_idx >= 0 && (scene_mode == 5 || scene_mode == 6)) {
            const Vector3 gp = vg::vg_toRaylib(rigid_bodies.m_positions[static_cast<vg::VG_Size>(grabbed_rigid_idx)]);
            DrawSphereWires(gp, 0.22f, 8, 8, YELLOW);
        }
        if (grabbed_idx >= 0) {
            const Vector3 gp = vg::vg_toRaylib(particles.m_positions[static_cast<vg::VG_Size>(grabbed_idx)]);
            DrawSphereWires(gp, solver.m_particle_radius_m * 1.4f, 8, 8, YELLOW);
        }
        EndMode3D();

        char hud[256];
        std::snprintf(
            hud,
            sizeof(hud),
            "%s | [1] Normal [2] 1K [3] 11.5K [4] OBJ [5] Rig [6] Mixto [R]",
            scene_mode == 6 ? "MIXTO" : (scene_mode == 5 ? "RIGIDOS" : (scene_mode == 4 ? "OBJ" : (stress_mode ? (stress_dim >= 16 ? "ESTRES 11.5K" : "ESTRES 1K") : "NORMAL")))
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

        // Panel compacto de materiales (abajo izquierda)
        const int py = window_height - 122;
        DrawRectangle(12, py - 8, 385, 118, {16, 18, 24, 195});
        char mat_title[128];
        std::snprintf(mat_title, sizeof(mat_title), "Material [%s]  [F1] Gel [F2] Goma [F3] Rigido", active_preset);
        DrawText(mat_title, 20, py, 16, GOLD);

        char lines[4][96];
        std::snprintf(lines[0], sizeof(lines[0]), "%s dist_compliance:    %.6f", selected_param == 0 ? ">" : " ", mat_dist_compliance);
        std::snprintf(lines[1], sizeof(lines[1]), "%s vol_compliance:     %.6f", selected_param == 1 ? ">" : " ", mat_vol_compliance);
        std::snprintf(lines[2], sizeof(lines[2]), "%s damping:            %.4f", selected_param == 2 ? ">" : " ", solver.m_damping);
        std::snprintf(lines[3], sizeof(lines[3]), "%s collision_friction: %.4f", selected_param == 3 ? ">" : " ", solver.m_collision_friction);
        for (int i = 0; i < 4; ++i) {
            DrawText(lines[i], 20, py + 22 + i * 19, 16, selected_param == i ? YELLOW : LIGHTGRAY);
        }

        if (trigger_single_shot) {
            capture_recorder.captureSingleShot();
        }
        capture_recorder.updateAndCaptureFrame(frame_dt_sec);
        capture_recorder.drawOverlay(window_width);

        EndDrawing();
    }

    CloseWindow();
    return 0;
}
