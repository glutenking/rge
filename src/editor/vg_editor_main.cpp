#include "vg/vg_particle_system.hpp"
#include "vg/vg_rigid_body.hpp"
#include "vg/vg_scene.hpp"
#include "vg/vg_types.hpp"
#include "vg/vg_xpbd_solver.hpp"

#include "debug_renderer/vg_capture_recorder.hpp"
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
    vg::VG_Scene& scene,
    vg::VG_ParticleSystem& particles,
    vg::VG_XpbdSolver& solver,
    vg::VG_RigidBodySystem& rigid_bodies
) {
    scene.clear(particles, solver, rigid_bodies);

    const vg::VG_Index base_id = scene.addRigidBox(
        rigid_bodies,
        "Base Box",
        {-0.45f, 0.90f, 0.0f},
        {0.55f, 0.35f, 0.55f},
        vg::vg_materialWood(),
        glm::angleAxis(0.15f, glm::normalize(vg::VG_Vec3(0.2f, 1.0f, 0.3f)))
    );
    scene.addRigidBox(
        rigid_bodies,
        "Top Box",
        {-0.30f, 2.25f, 0.05f},
        {0.40f, 0.40f, 0.40f},
        vg::vg_materialWood(),
        glm::angleAxis(-0.28f, glm::normalize(vg::VG_Vec3(0.4f, 0.2f, 1.0f))),
        base_id
    );
    scene.addSoftCube(
        particles,
        solver,
        "Soft Cube",
        {1.20f, 1.85f, 0.0f},
        0.75f,
        vg::vg_materialRubber()
    );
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

void drawHierarchyNode(
    vg::VG_Scene& scene,
    vg::VG_Index entity_id
) {
    vg::VG_Entity* e = scene.findEntity(entity_id);
    if (e == nullptr) {
        return;
    }

    bool has_children = false;
    for (const vg::VG_Entity& other : scene.m_entities) {
        if (other.m_parent_id == entity_id) {
            has_children = true;
            break;
        }
    }

    ImGuiTreeNodeFlags flags =
        ImGuiTreeNodeFlags_OpenOnArrow |
        ImGuiTreeNodeFlags_SpanAvailWidth |
        ImGuiTreeNodeFlags_DefaultOpen;
    if (!has_children) {
        flags |= ImGuiTreeNodeFlags_Leaf | ImGuiTreeNodeFlags_NoTreePushOnOpen;
    }
    if (scene.m_selected_id == entity_id) {
        flags |= ImGuiTreeNodeFlags_Selected;
    }

    const char* tag = (e->m_descriptor.m_type == vg::VG_BodyType::SoftBody) ? "[Soft]" : "[Rigid]";
    char label[160];
    std::snprintf(label, sizeof(label), "%s %s", tag, e->m_name.c_str());

    const bool open = ImGui::TreeNodeEx(
        reinterpret_cast<void*>(static_cast<uintptr_t>(entity_id)),
        flags,
        "%s",
        label
    );
    if (ImGui::IsItemClicked()) {
        scene.m_selected_id = entity_id;
    }

    if (has_children && open) {
        for (const vg::VG_Entity& other : scene.m_entities) {
            if (other.m_parent_id == entity_id) {
                drawHierarchyNode(scene, other.m_id);
            }
        }
        ImGui::TreePop();
    }
}

bool raycastViewportEntities(
    const vg::VG_Scene& scene,
    const vg::VG_ParticleSystem& particles,
    const vg::VG_RigidBodySystem& rigid_bodies,
    const Ray& ray,
    vg::VG_Index& out_entity_id
) {
    const vg::VG_Vec3 ray_origin{ray.position.x, ray.position.y, ray.position.z};
    const vg::VG_Vec3 ray_dir = glm::normalize(vg::VG_Vec3{ray.direction.x, ray.direction.y, ray.direction.z});
    vg::VG_Real best_t = 1e30f;
    bool found = false;

    for (const vg::VG_Entity& e : scene.m_entities) {
        if (e.m_rigid_index >= 0 && static_cast<vg::VG_Size>(e.m_rigid_index) < rigid_bodies.size()) {
            const vg::VG_Size idx = static_cast<vg::VG_Size>(e.m_rigid_index);
            const vg::VG_Quat q_inv = glm::conjugate(rigid_bodies.m_orientations[idx]);
            const vg::VG_Vec3 local_orig = q_inv * (ray_origin - rigid_bodies.m_positions[idx]);
            const vg::VG_Vec3 local_dir = q_inv * ray_dir;
            const vg::VG_Vec3 he = rigid_bodies.m_half_extents[idx];

            vg::VG_Real t_min = 0.0f;
            vg::VG_Real t_max = best_t;
            bool hit = true;
            for (int axis = 0; axis < 3; ++axis) {
                const vg::VG_Real oa = local_orig[axis];
                const vg::VG_Real da = local_dir[axis];
                if (std::abs(da) < 1e-6f) {
                    if (oa < -he[axis] || oa > he[axis]) { hit = false; break; }
                } else {
                    const vg::VG_Real inv_d = 1.0f / da;
                    vg::VG_Real t1 = (-he[axis] - oa) * inv_d;
                    vg::VG_Real t2 = ( he[axis] - oa) * inv_d;
                    if (t1 > t2) std::swap(t1, t2);
                    t_min = std::max(t_min, t1);
                    t_max = std::min(t_max, t2);
                    if (t_min > t_max) { hit = false; break; }
                }
            }
            if (hit && t_min < best_t) {
                best_t = t_min;
                out_entity_id = e.m_id;
                found = true;
            }
        } else if (e.m_particle_count > 0) {
            const vg::VG_Vec3 center = scene.getEntityPosition(e, particles, rigid_bodies);
            const vg::VG_Real radius = glm::length(e.m_initial_half_extents) * 1.15f;
            const vg::VG_Vec3 to_c = center - ray_origin;
            const vg::VG_Real t = glm::dot(to_c, ray_dir);
            if (t >= 0.0f && t < best_t) {
                const vg::VG_Vec3 closest = ray_origin + ray_dir * t;
                if (glm::length(center - closest) <= radius) {
                    best_t = t;
                    out_entity_id = e.m_id;
                    found = true;
                }
            }
        }
    }
    return found;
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

    vg::VG_Scene scene;
    vg::VG_ParticleSystem particles;
    particles.reserve(1024);
    vg::VG_XpbdSolver solver;
    solver.initBroadphase(1024, 2048);
    solver.reserveConstraints(4096);
    vg::VG_RigidBodySystem rigid_bodies;
    rigid_bodies.reserve(64);
    vg::VG_CaptureRecorder capture_recorder;
    buildInitialEditorScene(scene, particles, solver, rigid_bodies);

    int32_t vp_width = 960;
    int32_t vp_height = 540;
    RenderTexture2D viewport_rt = LoadRenderTexture(vp_width, vp_height);
    ImVec2 vp_screen_pos{0.0f, 0.0f};
    ImVec2 vp_screen_size{960.0f, 540.0f};

    bool is_playing = true;
    bool dock_initialized = false;
    vg::VG_Real accumulator_sec = 0.0f;
    const vg::VG_Real fixed_dt_sec = vg::VG_DEFAULT_FIXED_DT_SEC;
    const vg::VG_Index substeps = vg::VG_DEFAULT_SUBSTEPS;
    uint64_t physics_steps = 0;
    int32_t spawn_counter = 1;

    while (!WindowShouldClose()) {
        const vg::VG_Real frame_dt_sec = std::min(GetFrameTime(), 0.25f);

        if (IsKeyPressed(KEY_F9)) {
            const bool long_rec = IsKeyDown(KEY_LEFT_SHIFT) || IsKeyDown(KEY_RIGHT_SHIFT);
            capture_recorder.toggleSession(long_rec ? 10.0f : 4.0f, long_rec ? 6.0f : 10.0f);
        }
        const bool trigger_single_shot = IsKeyPressed(KEY_F10);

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
                capture_recorder.recordPhysicsStep(physics_steps, 5, particles, rigid_bodies);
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

        // Resaltar entidad seleccionada en el Viewport
        if (const vg::VG_Entity* sel = scene.findEntity(scene.m_selected_id)) {
            const vg::VG_Vec3 pos = scene.getEntityPosition(*sel, particles, rigid_bodies);
            const vg::VG_Real r = glm::length(sel->m_initial_half_extents) * 1.15f;
            DrawSphereWires(vg::vg_toRaylib(pos), r, 10, 10, YELLOW);
        }
        EndMode3D();
        EndTextureMode();

        BeginDrawing();
        ClearBackground({18, 20, 24, 255});

        rlImGuiBegin();

        // Barra superior estilo Unity
        if (ImGui::BeginMainMenuBar()) {
            if (ImGui::BeginMenu("File")) {
                if (ImGui::MenuItem("Reset Scene")) {
                    buildInitialEditorScene(scene, particles, solver, rigid_bodies);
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
                buildInitialEditorScene(scene, particles, solver, rigid_bodies);
                physics_steps = 0;
            }
            ImGui::Separator();
            if (ImGui::Button(capture_recorder.isRecording() ? "Stop REC [F9]" : "Rec 4s [F9]")) {
                capture_recorder.toggleSession(4.0f, 10.0f);
            }
            if (ImGui::Button("Rec 10s")) {
                capture_recorder.toggleSession(10.0f, 6.0f);
            }
            ImGui::Text("  |  Entities: %zu  |  Steps: %llu  |  FPS: %d",
                scene.m_entities.size(),
                static_cast<unsigned long long>(physics_steps),
                GetFPS());
            ImGui::EndMainMenuBar();
        }

        const ImGuiID dockspace_id = ImGui::DockSpaceOverViewport(0, ImGui::GetMainViewport());
        if (!dock_initialized) {
            setupDefaultDockLayout(dockspace_id);
            dock_initialized = true;
        }

        // Panel Hierarchy interactivo con árbol padre-hijo y creación rápida
        if (ImGui::Begin("Hierarchy")) {
            auto findSpawnPosition = [&](vg::VG_Real base_x, vg::VG_Real base_y, vg::VG_Real base_z, vg::VG_Real min_sep) -> vg::VG_Vec3 {
                // Desplazamiento en espiral + elevación si ya hay otra entidad cerca para evitar spawn solapado
                for (int attempt = 0; attempt < 32; ++attempt) {
                    const vg::VG_Real angle = static_cast<vg::VG_Real>(attempt) * 2.39996f; // ángulo áureo
                    const vg::VG_Real radius = (attempt == 0) ? 0.0f : (0.55f * std::sqrt(static_cast<vg::VG_Real>(attempt)));
                    const vg::VG_Vec3 candidate{
                        base_x + std::cos(angle) * radius,
                        base_y + (attempt / 8) * 1.1f,
                        base_z + std::sin(angle) * radius
                    };
                    bool overlaps = false;
                    for (const vg::VG_Entity& other : scene.m_entities) {
                        const vg::VG_Vec3 op = scene.getEntityPosition(other, particles, rigid_bodies);
                        if (glm::length(candidate - op) < min_sep) {
                            overlaps = true;
                            break;
                        }
                    }
                    if (!overlaps) {
                        return candidate;
                    }
                }
                return vg::VG_Vec3{base_x, base_y + 2.5f, base_z};
            };

            if (ImGui::Button("+ Rigid Box")) {
                char name[64];
                std::snprintf(name, sizeof(name), "RigidBox_%d", spawn_counter++);
                const vg::VG_Vec3 spawn_pos = findSpawnPosition(-0.2f, 3.0f, 0.0f, 1.05f);
                const vg::VG_Index id = scene.addRigidBox(
                    rigid_bodies,
                    name,
                    spawn_pos,
                    {0.40f, 0.40f, 0.40f},
                    vg::vg_materialWood()
                );
                scene.m_selected_id = id;
            }
            ImGui::SameLine();
            if (ImGui::Button("+ Soft Cube")) {
                char name[64];
                std::snprintf(name, sizeof(name), "SoftCube_%d", spawn_counter++);
                const vg::VG_Vec3 spawn_pos = findSpawnPosition(0.9f, 3.0f, 0.0f, 1.15f);
                const vg::VG_Index id = scene.addSoftCube(
                    particles,
                    solver,
                    name,
                    spawn_pos,
                    0.70f,
                    vg::vg_materialRubber()
                );
                scene.m_selected_id = id;
            }
            ImGui::Separator();

            for (const vg::VG_Entity& e : scene.m_entities) {
                if (e.m_parent_id == vg::VG_INVALID_ENTITY_ID) {
                    drawHierarchyNode(scene, e.m_id);
                }
            }
        }
        ImGui::End();

        // Panel Inspector (muestra entidad seleccionada + parámetros del solver)
        if (ImGui::Begin("Inspector")) {
            if (vg::VG_Entity* sel = scene.findEntity(scene.m_selected_id)) {
                ImGui::TextColored(ImVec4(1.0f, 0.85f, 0.25f, 1.0f), "Entity: %s (ID %u)", sel->m_name.c_str(), sel->m_id);
                ImGui::Text("Type: %s", sel->m_descriptor.m_type == vg::VG_BodyType::SoftBody ? "SoftBody" : "RigidBody");
                vg::VG_Vec3 pos = scene.getEntityPosition(*sel, particles, rigid_bodies);
                ImGui::Text("Position: (%.2f, %.2f, %.2f)", pos.x, pos.y, pos.z);
                ImGui::Separator();
            } else {
                ImGui::TextDisabled("Selecciona una entidad en Hierarchy o Viewport");
                ImGui::Separator();
            }

            ImGui::TextDisabled("Global Solver");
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

            vp_screen_pos = ImGui::GetCursorScreenPos();
            vp_screen_size = avail;
            rlImGuiImageRenderTextureFit(&viewport_rt, true);

            if (ImGui::IsWindowHovered()) {
                // Selección de entidad con clic izquierdo dentro del Viewport
                if (IsMouseButtonPressed(MOUSE_BUTTON_LEFT)) {
                    const Vector2 mp = GetMousePosition();
                    const Vector2 local_mp{
                        (mp.x - vp_screen_pos.x) * (static_cast<float>(vp_width) / std::max(1.0f, vp_screen_size.x)),
                        (mp.y - vp_screen_pos.y) * (static_cast<float>(vp_height) / std::max(1.0f, vp_screen_size.y))
                    };
                    const Ray ray = GetScreenToWorldRayEx(local_mp, camera, vp_width, vp_height);
                    vg::VG_Index hit_id = vg::VG_INVALID_ENTITY_ID;
                    if (raycastViewportEntities(scene, particles, rigid_bodies, ray, hit_id)) {
                        scene.m_selected_id = hit_id;
                    }
                }
                // Cámara orbital con clic derecho + rueda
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
        if (trigger_single_shot) {
            capture_recorder.captureSingleShot();
        }
        capture_recorder.updateAndCaptureFrame(frame_dt_sec);
        capture_recorder.drawOverlay(GetScreenWidth());
        EndDrawing();
    }

    UnloadRenderTexture(viewport_rt);
    rlImGuiShutdown();
    CloseWindow();
    return 0;
}
