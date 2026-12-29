#include "vg/vg_particle_system.hpp"
#include "vg/vg_rigid_body.hpp"
#include "vg/vg_types.hpp"
#include "vg/vg_xpbd_solver.hpp"

#include "debug_renderer/vg_debug_renderer.hpp"

#include <imgui.h>
#include <imgui_internal.h>
#include <raylib.h>
#include <rlImGui.h>

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace {

void buildInitialEditorScene(
    vg::VG_ParticleSystem& particles,
    vg::VG_XpbdSolver& solver,
    vg::VG_RigidBodySystem& rigid_bodies
) {
    particles.clear();
    solver.clearConstraints();
    rigid_bodies.clear();

    // Dos cajas rígidas en escena de arranque
    rigid_bodies.addBox(
        {-0.45f, 0.90f, 0.0f},
        {0.55f, 0.35f, 0.55f},
        3.0f,
        glm::angleAxis(0.15f, glm::normalize(vg::VG_Vec3(0.2f, 1.0f, 0.3f)))
    );
    rigid_bodies.addBox(
        {-0.30f, 2.25f, 0.05f},
        {0.40f, 0.40f, 0.40f},
        1.8f,
        glm::angleAxis(-0.28f, glm::normalize(vg::VG_Vec3(0.4f, 0.2f, 1.0f)))
    );

    // Cubo soft-body al lado derecho
    const vg::VG_Vec3 cube_origin{0.85f, 1.50f, -0.35f};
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

    solver.buildDistanceColorGroups(particles.size());
}

void setupDefaultDockLayout(ImGuiID dockspace_id) {
    ImGui::DockBuilderRemoveNode(dockspace_id);
    ImGui::DockBuilderAddNode(dockspace_id, ImGuiDockNodeFlags_DockSpace);
    ImGui::DockBuilderSetNodeSize(dockspace_id, ImGui::GetMainViewport()->Size);

    ImGuiID dock_main = dockspace_id;
    ImGuiID dock_left = ImGui::DockBuilderSplitNode(dock_main, ImGuiDir_Left, 0.20f, nullptr, &dock_main);
    ImGuiID dock_right = ImGui::DockBuilderSplitNode(dock_main, ImGuiDir_Right, 0.25f, nullptr, &dock_main);
    ImGuiID dock_bottom = ImGui::DockBuilderSplitNode(dock_main, ImGuiDir_Down, 0.24f, nullptr, &dock_main);

    ImGui::DockBuilderDockWindow("Hierarchy", dock_left);
    ImGui::DockBuilderDockWindow("Inspector", dock_right);
    ImGui::DockBuilderDockWindow("Assets", dock_bottom);
    ImGui::DockBuilderDockWindow("Timeline", dock_bottom);
    ImGui::DockBuilderDockWindow("Viewport", dock_main);

    ImGui::DockBuilderFinish(dockspace_id);
}

} // namespace

int main() {
    SetConfigFlags(FLAG_WINDOW_RESIZABLE | FLAG_MSAA_4X_HINT);
    InitWindow(1600, 900, "motorvg Editor — Clysm Physics Studio");
    SetTargetFPS(120);

    rlImGuiSetup(true);
    ImGuiIO& io = ImGui::GetIO();
    io.ConfigFlags |= ImGuiConfigFlags_DockingEnable;

    Camera3D camera{};
    camera.position = {4.2f, 2.8f, 5.8f};
    camera.target = {0.2f, 1.0f, 0.0f};
    camera.up = {0.0f, 1.0f, 0.0f};
    camera.fovy = 45.0f;
    camera.projection = CAMERA_PERSPECTIVE;

    vg::VG_Real cam_yaw_rad = 0.62f;
    vg::VG_Real cam_pitch_rad = 0.34f;
    vg::VG_Real cam_distance_m = 7.4f;

    vg::VG_ParticleSystem particles;
    particles.reserve(1024);
    vg::VG_XpbdSolver solver;
    solver.initBroadphase(1024, 2048);
    solver.reserveConstraints(4096);
    vg::VG_RigidBodySystem rigid_bodies;
    rigid_bodies.reserve(64);
    buildInitialEditorScene(particles, solver, rigid_bodies);

    int32_t vp_width = 960;
    int32_t vp_height = 540;
    RenderTexture2D viewport_rt = LoadRenderTexture(vp_width, vp_height);

    bool is_playing = true;
    bool dock_initialized = false;
    vg::VG_Real accumulator_sec = 0.0f;
    const vg::VG_Real fixed_dt_sec = vg::VG_DEFAULT_FIXED_DT_SEC;
    const vg::VG_Index substeps = vg::VG_DEFAULT_SUBSTEPS;
    uint64_t physics_steps = 0;

    while (!WindowShouldClose()) {
        const vg::VG_Real frame_dt_sec = std::min(GetFrameTime(), 0.25f);

        if (is_playing) {
            accumulator_sec += frame_dt_sec;
            while (accumulator_sec >= fixed_dt_sec) {
                const vg::VG_Real sub_dt = fixed_dt_sec / static_cast<vg::VG_Real>(substeps);
                for (vg::VG_Index s = 0; s < substeps; ++s) {
                    solver.step(particles, sub_dt, 1);
                    vg::vg_stepRigidBodies(rigid_bodies, solver.m_gravity, solver.m_ground_y_m, sub_dt, 1);
                    vg::vg_solveRigidParticleCollisions(rigid_bodies, particles, solver.m_particle_radius_m, 0.45f);
                }
                accumulator_sec -= fixed_dt_sec;
                ++physics_steps;
            }
        }

        // Actualizar cámara orbital
        camera.position = {
            camera.target.x + cam_distance_m * std::cos(cam_pitch_rad) * std::sin(cam_yaw_rad),
            camera.target.y + cam_distance_m * std::sin(cam_pitch_rad),
            camera.target.z + cam_distance_m * std::cos(cam_pitch_rad) * std::cos(cam_yaw_rad)
        };

        // Renderizar escena 3D dentro del RenderTexture del Viewport
        BeginTextureMode(viewport_rt);
        ClearBackground({24, 26, 32, 255});
        BeginMode3D(camera);
        vg::vg_drawGridAndAxes(12, 1.0f);
        vg::vg_drawRigidBodies(rigid_bodies);
        vg::vg_drawSurfaceTriangles(particles, solver);
        vg::vg_drawDistanceConstraints(particles, solver);
        vg::vg_drawParticles(particles, solver, false);
        EndMode3D();
        EndTextureMode();

        // Comenzar frame de ventana + ImGui docking
        BeginDrawing();
        ClearBackground({18, 20, 24, 255});

        rlImGuiBegin();

        // Barra superior estilo Unity
        if (ImGui::BeginMainMenuBar()) {
            if (ImGui::BeginMenu("File")) {
                if (ImGui::MenuItem("Reset Scene")) {
                    buildInitialEditorScene(particles, solver, rigid_bodies);
                    physics_steps = 0;
                }
                ImGui::EndMenu();
            }
            if (ImGui::BeginMenu("Layout")) {
                if (ImGui::MenuItem("Reset Default Layout")) {
                    dock_initialized = false;
                }
                ImGui::EndMenu();
            }
            ImGui::Separator();
            if (ImGui::Button(is_playing ? "Pause" : "Play")) {
                is_playing = !is_playing;
            }
            if (ImGui::Button("Step")) {
                const vg::VG_Real sub_dt = fixed_dt_sec / static_cast<vg::VG_Real>(substeps);
                for (vg::VG_Index s = 0; s < substeps; ++s) {
                    solver.step(particles, sub_dt, 1);
                    vg::vg_stepRigidBodies(rigid_bodies, solver.m_gravity, solver.m_ground_y_m, sub_dt, 1);
                    vg::vg_solveRigidParticleCollisions(rigid_bodies, particles, solver.m_particle_radius_m, 0.45f);
                }
                ++physics_steps;
            }
            if (ImGui::Button("Reset")) {
                buildInitialEditorScene(particles, solver, rigid_bodies);
                physics_steps = 0;
            }
            ImGui::Text("  |  Steps: %llu  |  FPS: %d", static_cast<unsigned long long>(physics_steps), GetFPS());
            ImGui::EndMainMenuBar();
        }

        const ImGuiID dockspace_id = ImGui::DockSpaceOverViewport(0, ImGui::GetMainViewport());
        if (!dock_initialized) {
            setupDefaultDockLayout(dockspace_id);
            dock_initialized = true;
        }

        // Panel Hierarchy (base para feat/scene-entities)
        if (ImGui::Begin("Hierarchy")) {
            ImGui::TextDisabled("Scene (Hito 8)");
            ImGui::Separator();
            ImGui::BulletText("Rigid Bodies: %zu", rigid_bodies.size());
            ImGui::BulletText("Soft Particles: %zu", particles.size());
        }
        ImGui::End();

        // Panel Inspector (base para feat/inspector-panel)
        if (ImGui::Begin("Inspector")) {
            ImGui::TextDisabled("Solver Parameters");
            ImGui::Separator();
            ImGui::DragFloat("Gravity Y", &solver.m_gravity.y, 0.1f, -30.0f, 30.0f);
            ImGui::DragFloat("Damping", &solver.m_damping, 0.0001f, 0.90f, 1.0f, "%.4f");
            ImGui::DragFloat("Particle Radius", &solver.m_particle_radius_m, 0.005f, 0.02f, 0.30f);
            ImGui::Text("step(): %.3f ms", solver.m_last_step_ms);
        }
        ImGui::End();

        // Panel Assets (base para feat/asset-browser-serialization)
        if (ImGui::Begin("Assets")) {
            ImGui::TextDisabled("assets/");
            ImGui::Separator();
            ImGui::BulletText("cube.obj");
            ImGui::BulletText("pyramid.obj");
        }
        ImGui::End();

        // Panel Timeline (base para feat/timeline-playback)
        if (ImGui::Begin("Timeline")) {
            ImGui::Text("Simulation Step: %llu", static_cast<unsigned long long>(physics_steps));
            ImGui::TextDisabled("Grabacion de keyframes en RAM -> Hito 9");
        }
        ImGui::End();

        // Panel Viewport 3D embebido en RenderTexture
        ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(0.0f, 0.0f));
        if (ImGui::Begin("Viewport")) {
            const ImVec2 avail = ImGui::GetContentRegionAvail();
            const int32_t new_w = std::max(64, static_cast<int32_t>(avail.x));
            const int32_t new_h = std::max(64, static_cast<int32_t>(avail.y));
            if (new_w != vp_width || new_h != vp_height) {
                vp_width = new_w;
                vp_height = new_h;
                UnloadRenderTexture(viewport_rt);
                viewport_rt = LoadRenderTexture(vp_width, vp_height);
            }

            rlImGuiImageRenderTextureFit(&viewport_rt, true);

            if (ImGui::IsWindowHovered()) {
                if (IsMouseButtonDown(MOUSE_BUTTON_RIGHT)) {
                    const Vector2 md = GetMouseDelta();
                    cam_yaw_rad -= md.x * 0.008f;
                    cam_pitch_rad = std::clamp(cam_pitch_rad + md.y * 0.008f, -1.2f, 1.45f);
                }
                const vg::VG_Real wheel = GetMouseWheelMove();
                if (wheel != 0.0f) {
                    cam_distance_m = std::clamp(cam_distance_m - wheel * 0.6f, 2.0f, 25.0f);
                }
            }
        }
        ImGui::End();
        ImGui::PopStyleVar();

        rlImGuiEnd();
        EndDrawing();
    }

    UnloadRenderTexture(viewport_rt);
    rlImGuiShutdown();
    CloseWindow();
    return 0;
}
