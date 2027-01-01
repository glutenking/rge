#include "vg/vg_active_ragdoll.hpp"
#include "vg/vg_animation_clip.hpp"
#include "vg/vg_asset_importer.hpp"
#include "vg/vg_biomechanics.hpp"
#include "vg/vg_camera_track.hpp"
#include "vg/vg_glb_exporter.hpp"
#include "vg/vg_gltf_loader.hpp"
#include "vg/vg_input.hpp"
#include "vg/vg_motion_graph.hpp"
#include "vg/vg_obj_loader.hpp"
#include "vg/vg_particle_system.hpp"
#include "vg/vg_prefab.hpp"
#include "vg/vg_rigid_body.hpp"
#include "vg/vg_scene.hpp"
#include "vg/vg_scene_io.hpp"
#include "vg/vg_types.hpp"
#include "vg/vg_vehicle.hpp"
#include "vg/vg_xpbd_solver.hpp"

#include "debug_renderer/vg_capture_recorder.hpp"
#include "debug_renderer/vg_debug_renderer.hpp"
#include "editor/vg_raylib_input.hpp"
#include "renderer/vg_pbr_renderer.hpp"

#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtc/type_ptr.hpp>
#include <imgui.h>
#include <imgui_internal.h>
#include <ImGuizmo.h>
#include <raylib.h>
#include <rlgl.h>
#include <rlImGui.h>

#include <algorithm>
#include <cfloat>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <string>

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

void buildCrashTestScene(
    vg::VG_Scene& scene,
    vg::VG_ParticleSystem& particles,
    vg::VG_XpbdSolver& solver,
    vg::VG_RigidBodySystem& rigid_bodies
) {
    scene.clear(particles, solver, rigid_bodies);

    scene.addRigidBox(
        rigid_bodies,
        "Concrete Wall",
        {2.30f, 1.00f, 0.0f},
        {0.45f, 1.00f, 1.40f},
        vg::vg_materialStatic()
    );
    const vg::VG_Index chassis_id = scene.addBeamFrame(
        particles,
        solver,
        "Crash Chassis",
        {-2.40f, 0.85f, 0.0f},
        {2.40f, 0.85f, 1.15f},
        4, 2, 2,
        vg::vg_materialCrashMetal(),
        {11.5f, 0.0f, 0.0f}
    );
    scene.m_selected_id = chassis_id;
}

std::string resolveAssetPath(const std::string& path) {
    namespace fs = std::filesystem;
    if (fs::exists(path)) return path;
    const std::string up1 = "../" + path;
    if (fs::exists(up1)) return up1;
    const std::string up2 = "../../" + path;
    if (fs::exists(up2)) return up2;
    return path;
}

void ensureProjectWorkingDir() {
    namespace fs = std::filesystem;
    if (fs::exists("assets") && fs::is_directory("assets")) {
        return;
    }
    if (fs::exists("../assets") && fs::is_directory("../assets")) {
        fs::current_path("..");
        return;
    }
    if (fs::exists("../../assets") && fs::is_directory("../../assets")) {
        fs::current_path("../..");
        return;
    }
}

void buildFlexbodyCrashScene(
    vg::VG_Scene& scene,
    vg::VG_ParticleSystem& particles,
    vg::VG_XpbdSolver& solver,
    vg::VG_RigidBodySystem& rigid_bodies
) {
    const std::string skel_path = resolveAssetPath("assets/crash_car.vgskel");
    vg::VG_Skeleton car_skel;
    if (!vg::vg_loadSkeletonJson(skel_path, car_skel)) {
        std::fprintf(stderr, "[vg_editor] WARN: no se pudo cargar %s; usando buildCrashTestScene.\n", skel_path.c_str());
        buildCrashTestScene(scene, particles, solver, rigid_bodies);
        return;
    }

    scene.clear(particles, solver, rigid_bodies);
    scene.addRigidBox(
        rigid_bodies,
        "Concrete Wall",
        {2.40f, 1.00f, 0.0f},
        {0.45f, 1.00f, 1.40f},
        vg::vg_materialStatic()
    );
    const vg::VG_Index car_id = scene.addSkeleton(
        particles,
        solver,
        car_skel,
        {-2.20f, 0.12f, 0.0f},
        1.0f,
        {21.0f, 0.0f, 0.0f},
        skel_path
    );
    scene.m_selected_id = car_id;
}

void buildCarVsCarCrashScene(
    vg::VG_Scene& scene,
    vg::VG_ParticleSystem& particles,
    vg::VG_XpbdSolver& solver,
    vg::VG_RigidBodySystem& rigid_bodies
) {
    const std::string skel_path = resolveAssetPath("assets/crash_car.vgskel");
    vg::VG_Skeleton car_skel;
    if (!vg::vg_loadSkeletonJson(skel_path, car_skel)) {
        buildCrashTestScene(scene, particles, solver, rigid_bodies);
        return;
    }

    scene.clear(particles, solver, rigid_bodies);
    vg::VG_Skeleton skel_a = car_skel;
    skel_a.m_name = "Crash Car A";
    vg::VG_Skeleton skel_b = car_skel;
    skel_b.m_name = "Crash Car B";

    const vg::VG_Index id_a = scene.addSkeleton(
        particles,
        solver,
        skel_a,
        {-2.50f, 0.12f, -0.22f},
        1.0f,
        {20.0f, 0.0f, 0.0f},
        skel_path
    );
    scene.addSkeleton(
        particles,
        solver,
        skel_b,
        {1.20f, 0.12f, 0.22f},
        1.0f,
        {-3.0f, 0.0f, 0.0f},
        skel_path
    );
    scene.m_selected_id = id_a;
}

void buildBeamNGArenaScene(
    vg::VG_Scene& scene,
    vg::VG_ParticleSystem& particles,
    vg::VG_XpbdSolver& solver,
    vg::VG_RigidBodySystem& rigid_bodies
) {
    const std::string skel_path = resolveAssetPath("assets/crash_car.vgskel");
    vg::VG_Skeleton car_skel;
    if (!vg::vg_loadSkeletonJson(skel_path, car_skel)) {
        buildCrashTestScene(scene, particles, solver, rigid_bodies);
        return;
    }

    scene.clear(particles, solver, rigid_bodies);
    const vg::VG_Index car_id = scene.addSkeleton(
        particles,
        solver,
        car_skel,
        {-5.0f, 0.12f, 0.0f},
        1.0f,
        vg::VG_Vec3(0.0f),
        skel_path
    );

    // Rampa inclinada 14 grados
    scene.addRigidBox(
        rigid_bodies,
        "Launch Ramp",
        {1.5f, 0.25f, -2.6f},
        {2.2f, 0.18f, 1.3f},
        vg::vg_materialStatic(),
        glm::angleAxis(glm::radians(14.0f), vg::VG_Vec3(0.0f, 0.0f, 1.0f))
    );
    // Pilar de hormigón central
    scene.addRigidBox(
        rigid_bodies,
        "Concrete Pillar",
        {5.0f, 1.1f, 0.0f},
        {0.40f, 1.1f, 0.40f},
        vg::vg_materialStatic()
    );
    // Pila de cajas de madera para embestir
    scene.addRigidBox(rigid_bodies, "Crate_1", {4.8f, 0.4f, 2.6f}, {0.4f, 0.4f, 0.4f}, vg::vg_materialWood());
    scene.addRigidBox(rigid_bodies, "Crate_2", {4.8f, 1.2f, 2.6f}, {0.4f, 0.4f, 0.4f}, vg::vg_materialWood());
    scene.addRigidBox(rigid_bodies, "Crate_3", {4.8f, 2.0f, 2.6f}, {0.4f, 0.4f, 0.4f}, vg::vg_materialWood());

    scene.m_selected_id = car_id;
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
    ImGui::DockBuilderDockWindow("Motion Graph", dock_main);

    ImGui::DockBuilderFinish(dockspace_id);
}

void drawHierarchyNode(
    vg::VG_Scene& scene,
    vg::VG_Index entity_id,
    vg::VG_Index& out_delete_id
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
        ImGuiTreeNodeFlags_AllowOverlap |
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

    ImGui::PushID(static_cast<int>(entity_id) + 30000);
    const bool open = ImGui::TreeNodeEx(
        reinterpret_cast<void*>(static_cast<uintptr_t>(entity_id)),
        flags,
        "%s",
        label
    );
    if (ImGui::IsItemClicked()) {
        scene.m_selected_id = entity_id;
    }
    if (ImGui::BeginPopupContextItem("EntityCtx")) {
        if (ImGui::MenuItem("Delete")) {
            out_delete_id = entity_id;
        }
        ImGui::EndPopup();
    }
    ImGui::SameLine(std::max(10.0f, ImGui::GetContentRegionMax().x - 22.0f));
    if (ImGui::SmallButton("x")) {
        out_delete_id = entity_id;
    }
    ImGui::PopID();

    if (has_children && open) {
        for (const vg::VG_Entity& other : scene.m_entities) {
            if (other.m_parent_id == entity_id) {
                drawHierarchyNode(scene, other.m_id, out_delete_id);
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

int main(int argc, char** argv) {
    ensureProjectWorkingDir();

    bool verify_flexbody = false;
    bool verify_car_vs_car = false;
    bool visual_audit = false;
    std::string visual_audit_dir;
    for (int i = 1; i < argc; ++i) {
        if (std::strcmp(argv[i], "--verify-flexbody") == 0) {
            verify_flexbody = true;
        } else if (std::strcmp(argv[i], "--verify-car-vs-car") == 0) {
            verify_car_vs_car = true;
        } else if (std::strcmp(argv[i], "--visual-audit") == 0 && i + 1 < argc) {
            visual_audit = true;
            visual_audit_dir = argv[++i];
        }
    }

    SetConfigFlags(FLAG_WINDOW_RESIZABLE | FLAG_MSAA_4X_HINT);
    InitWindow(1600, 900, "motorvg Editor — Clysm Physics Studio");
    SetExitKey(KEY_NULL);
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
    vg::VG_InputMap input_map;
    const std::filesystem::path input_config_path = "config/input_bindings.json";
    input_map.loadFromJson(input_config_path);
    bool open_controls_modal = false;
    int rebinding_action = -1;
    bool rebinding_secondary = false;
    std::string controls_status_msg;
    bool possess_active = false;
    vg::VG_Index possess_entity_id = vg::VG_INVALID_ENTITY_ID;
    vg::VG_InputContext possess_context = vg::VG_InputContext::Global;
    vg::VG_Real possess_cam_dist_m = 4.5f;
    vg::VG_Real possess_cam_height_m = 0.7f;
    vg::VG_Real possess_jump_cooldown_sec = 0.0f;
    vg::VG_AnimationClip anim_clip;
    bool anim_recording = false;
    bool anim_playing_back = false;
    bool anim_record_flesh = false;
    int32_t anim_cursor = 0;
    vg::VG_Real anim_time_sec = 0.0f;
    std::vector<vg::VG_Vec3> playback_flesh_deltas;
    std::string export_status_msg;
    if (verify_flexbody) {
        buildFlexbodyCrashScene(scene, particles, solver, rigid_bodies);
        camera.target = {0.2f, 0.7f, 0.0f};
        cam_yaw_rad = 0.25f;
        cam_pitch_rad = 0.28f;
        cam_distance_m = 8.4f;
    } else if (verify_car_vs_car) {
        buildCarVsCarCrashScene(scene, particles, solver, rigid_bodies);
        camera.target = {0.0f, 0.7f, 0.0f};
        cam_yaw_rad = 0.28f;
        cam_pitch_rad = 0.30f;
        cam_distance_m = 9.5f;
    } else {
        buildInitialEditorScene(scene, particles, solver, rigid_bodies);
    }
    int32_t verify_frame = 0;

    int32_t vp_width = 960;
    int32_t vp_height = 540;
    RenderTexture2D viewport_rt = LoadRenderTexture(vp_width, vp_height);
    ImVec2 vp_screen_pos{0.0f, 0.0f};
    ImVec2 vp_screen_size{960.0f, 540.0f};

    bool is_playing = false;
    bool has_play_snapshot = false;
    vg::VG_Scene snap_scene;
    vg::VG_ParticleSystem snap_particles;
    vg::VG_RigidBodySystem snap_rigids;
    vg::VG_BiomechSystem biomech_system;
    vg::VG_BiomechRigBinding biomech_binding;
    vg::VG_ActiveRagdollController active_ragdoll;
    vg::VG_TimelineEventTrack timeline_events;
    vg::VG_MotionGraph motion_graph;
    motion_graph.buildDefaultShowcaseGraph();
    vg::VG_Index mg_selected_state_id = motion_graph.m_entry_state_id;
    int32_t mg_selected_tr_idx = -1;
    vg::VG_Index mg_linking_from_id = 0;
    ImVec2 mg_canvas_pan{0.0f, 0.0f};
    int mg_add_preset_idx = 1;
    int mg_blend_upper_idx = 0;
    float mg_blend_weight = 0.85f;
    bool mg_auto_stop_rec = false;
    bool mg_dock_synced = false;
    bool mg_is_focused = false;
    vg::VG_Index mg_ctx_state_id = 0;
    std::string mg_status_msg;

    auto deleteMotionGraphState = [&](vg::VG_Index del_id) -> bool {
        if (del_id == 0) return false;
        std::string removed_name;
        if (const vg::VG_MotionState* st = motion_graph.findState(del_id)) {
            removed_name = st->m_name;
        }
        if (!motion_graph.removeState(del_id)) {
            return false;
        }
        if (mg_linking_from_id == del_id) {
            mg_linking_from_id = 0;
        }
        if (mg_ctx_state_id == del_id) {
            mg_ctx_state_id = 0;
        }
        if (mg_selected_state_id == del_id || motion_graph.findState(mg_selected_state_id) == nullptr) {
            mg_selected_state_id = motion_graph.m_entry_state_id;
        }
        mg_selected_tr_idx = -1;
        if (mg_blend_upper_idx >= static_cast<int>(motion_graph.m_states.size())) {
            mg_blend_upper_idx = 0;
        }
        mg_status_msg = "Estado eliminado: '" + removed_name + "'";
        return true;
    };
    float timeline_sim_sec = 0.0f;
    float new_event_time_sec = 1.5f;
    vg::VG_FleshLayer biomech_flesh;
    std::vector<vg::VG_Vec3> flesh_deformed_pos;
    vg::VG_BiomechSystem snap_biomech;
    vg::VG_BiomechRigBinding snap_biomech_binding;
    vg::VG_ActiveRagdollController snap_active_ragdoll;
    vg::VG_Vec3 snap_gravity{0.0f, -9.81f, 0.0f};
    vg::VG_AnatomyLayerSettings anatomy_layers;
    bool show_biomech_overlay = false;
    bool show_biomech_hitboxes = false;
    bool demo_muscle_wave = false;
    float demo_muscle_phase_sec = 0.0f;
    std::vector<vg::VG_DistanceConstraint> snap_dist;
    std::vector<vg::VG_VolumeConstraint> snap_vol;
    std::vector<vg::VG_SurfaceTriangle> snap_tris;
    std::vector<vg::VG_Index> snap_body_ids;

    auto capturePlaySnapshot = [&]() {
        snap_scene = scene;
        snap_particles = particles;
        snap_rigids = rigid_bodies;
        snap_biomech = biomech_system;
        snap_biomech_binding = biomech_binding;
        snap_active_ragdoll = active_ragdoll;
        snap_gravity = solver.m_gravity;
        snap_dist = solver.m_distance_constraints;
        snap_vol = solver.m_volume_constraints;
        snap_tris = solver.m_surface_triangles;
        snap_body_ids = solver.m_particle_body_ids;
        has_play_snapshot = true;
    };

    bool dock_initialized = false;
    bool solid_shading = true;
    bool show_flexbodies = true;
    bool show_beams_nodes = !(verify_flexbody || verify_car_vs_car);
    bool drive_mode = false;
    bool follow_camera = false;

    struct VG_EditorAssetEntry {
        std::string m_rel_path;
        std::string m_filename;
        std::string m_ext;
        bool m_is_imported = false;
        bool m_is_clysm_companion = false;
        bool m_is_prefab = false;
    };
    std::vector<VG_EditorAssetEntry> asset_browser_entries;
    vg::VG_AssetImportOptions asset_import_opts{};
    bool asset_import_auto_on_drop = false;
    bool asset_import_auto_spawn = false;
    bool show_asset_importer_window = false;
    char manual_import_path_buf[512] = "";
    std::vector<std::string> pending_import_files;
    vg::VG_AssetImportResult pending_import_probe{};
    std::string last_imported_asset_path;
    std::string asset_import_status_msg;
    bool asset_import_status_ok = true;

    auto refreshAssetBrowserList = [&]() {
        namespace fs = std::filesystem;
        asset_browser_entries.clear();
        std::error_code ec;
        fs::create_directories("assets/imported", ec);
        fs::create_directories("assets/prefabs", ec);

        auto scanFolder = [&](const fs::path& dir_p, bool is_imported_dir, bool is_prefab_dir = false) {
            if (!fs::exists(dir_p, ec) || !fs::is_directory(dir_p, ec)) return;
            std::vector<fs::path> found;
            for (const auto& entry : fs::directory_iterator(dir_p, ec)) {
                if (entry.is_regular_file(ec)) {
                    found.push_back(entry.path());
                }
            }
            std::sort(found.begin(), found.end(), [](const fs::path& a, const fs::path& b) {
                return a.filename().string() < b.filename().string();
            });
            for (const fs::path& p : found) {
                const std::string ext = vg::vg_lowercaseAssetExt(p.string());
                if (is_prefab_dir) {
                    if (ext != ".vgprefab") continue;
                } else if (ext != ".glb" && ext != ".gltf" && ext != ".obj" && ext != ".vgskel" && ext != ".json") {
                    continue;
                }
                VG_EditorAssetEntry item{};
                item.m_rel_path = p.generic_string();
                item.m_filename = p.filename().string();
                item.m_ext = ext;
                item.m_is_imported = is_imported_dir;
                item.m_is_prefab = is_prefab_dir;
                if (ext == ".json") {
                    fs::path sib_glb = p;
                    sib_glb.replace_extension(".glb");
                    fs::path sib_gltf = p;
                    sib_gltf.replace_extension(".gltf");
                    item.m_is_clysm_companion = fs::exists(sib_glb, ec) || fs::exists(sib_gltf, ec);
                }
                asset_browser_entries.push_back(std::move(item));
            }
        };

        scanFolder("assets/prefabs", false, true);
        scanFolder("assets/imported", true);
        scanFolder("assets", false);
    };
    refreshAssetBrowserList();

    auto prefabSlug = [](const std::string& name) {
        std::string slug;
        for (const char ch : name) {
            const unsigned char uc = static_cast<unsigned char>(ch);
            if (std::isalnum(uc)) slug.push_back(static_cast<char>(std::tolower(uc)));
            else if (!slug.empty() && slug.back() != '_') slug.push_back('_');
        }
        while (!slug.empty() && slug.back() == '_') slug.pop_back();
        return slug.empty() ? std::string("prefab") : slug;
    };
    auto savePrefabToAssets = [&](const vg::VG_Prefab& pf) {
        const std::string path = "assets/prefabs/" + prefabSlug(pf.m_name) + ".vgprefab";
        asset_import_status_ok = vg::vg_savePrefabJson(path, pf);
        asset_import_status_msg = asset_import_status_ok ? "Prefab guardado: " + path : "Error al guardar prefab: " + path;
        refreshAssetBrowserList();
    };
    vg::VG_VehicleDriveState vehicle_drive;
    bool skeleton_edit_mode = false;
    int32_t skel_tool = 0; // 0=Select/Move, 1=Add Node, 2=Connect, 3=Delete Beam
    vg::VG_SignedIndex selected_node_idx = -1;
    vg::VG_SignedIndex connect_node_a = -1;
    vg::VG_Real launch_speed_mps = 12.0f;
    ImGuizmo::OPERATION gizmo_op = ImGuizmo::TRANSLATE;
    vg::VG_Real accumulator_sec = 0.0f;
    const vg::VG_Real fixed_dt_sec = vg::VG_DEFAULT_FIXED_DT_SEC;
    const vg::VG_Index substeps = vg::VG_DEFAULT_SUBSTEPS;
    uint64_t physics_steps = 0;
    int32_t spawn_counter = 1;

    // Estado de picking con ratón dentro del Viewport (rígidos y partículas/soft-bodies)
    vg::VG_SignedIndex grabbed_part_idx = -1;
    vg::VG_Real grabbed_part_inv_mass = 0.0f;
    vg::VG_Real grabbed_part_depth_m = 0.0f;
    vg::VG_Vec3 grabbed_part_prev_pos{0.0f};
    vg::VG_Vec3 grab_target_pos{0.0f};
    vg::VG_Real node_grab_stiffness = 0.35f;
    struct PinnedNode {
        vg::VG_Index m_idx = 0;
        vg::VG_Real m_orig_inv_mass = 1.0f;
    };
    std::vector<PinnedNode> pinned_nodes;

    auto unpinAllNodes = [&]() {
        for (const PinnedNode& pn : pinned_nodes) {
            if (pn.m_idx < particles.size()) {
                particles.m_inv_masses[pn.m_idx] = pn.m_orig_inv_mass;
            }
        }
        pinned_nodes.clear();
    };

    vg::VG_SignedIndex grabbed_rigid_idx = -1;
    vg::VG_Real grabbed_rigid_inv_mass = 0.0f;
    vg::VG_Vec3 grabbed_rigid_inv_inertia{0.0f};
    vg::VG_Real grabbed_rigid_depth_m = 0.0f;
    vg::VG_Vec3 grabbed_rigid_offset{0.0f};
    vg::VG_Vec3 grabbed_rigid_prev_pos{0.0f};
    vg::VG_Vec3 grabbed_rigid_vel{0.0f};

    // Renderizador PBR en tiempo real + Shadow Mapping (Hito 16.1)
    vg::VG_PbrRenderer pbr_renderer;
    pbr_renderer.init(2048);
    vg::VG_PbrRenderSettings pbr_cfg;
    vg::VG_PbrAssetGpu rig_preview_gpu;
    vg::VG_PbrAssetGpu static_level_gpu;
    float sun_azimuth_deg = 42.0f;
    float sun_elevation_deg = 52.0f;

    auto updateSunFromAngles = [&](vg::VG_EnvironmentSettings& env) {
        const float az = glm::radians(sun_azimuth_deg);
        const float el = glm::radians(sun_elevation_deg);
        env.m_sun_dir = glm::normalize(vg::VG_Vec3(
            std::cos(el) * std::cos(az),
            std::sin(el),
            std::cos(el) * std::sin(az)
        ));
    };

    // Previsualización de assets Blender (.glb con Armature + PBR)
    struct GlbRigPreviewState {
        bool m_active = false;
        bool m_show_bones = true;
        vg::VG_GlbAsset m_asset;
        vg::VG_Vec3 m_offset{0.0f, 0.0f, 2.5f};
        vg::VG_SignedIndex m_selected_bone = 0;
        float m_bone_rot_z_deg = 0.0f;
        float m_bone_rot_x_deg = 0.0f;
        std::vector<vg::VG_Mat4> m_local_pose;
        std::vector<vg::VG_Mat4> m_global_pose;
        std::vector<vg::VG_Mat4> m_skin_mats;
        std::vector<vg::VG_Vec3> m_skinned_pos;
        std::vector<vg::VG_Vec3> m_skinned_nrm;

        void load(const std::string& path, vg::VG_PbrAssetGpu& gpu) {
            if (vg::vg_loadGlbAsset(path, m_asset)) {
                m_active = true;
                m_selected_bone = m_asset.hasArmature() ? 0 : -1;
                m_bone_rot_z_deg = 0.0f;
                m_bone_rot_x_deg = 0.0f;
                m_asset.m_armature.fillRestLocalPose(m_local_pose);
                gpu.uploadFromAsset(m_asset, true);
                updateSkinning(gpu);
            }
        }

        void updateSkinning(vg::VG_PbrAssetGpu& gpu) {
            if (!m_active) return;
            if (m_asset.hasArmature()) {
                m_asset.m_armature.fillRestLocalPose(m_local_pose);
                if (m_selected_bone >= 0 && static_cast<vg::VG_Size>(m_selected_bone) < m_local_pose.size()) {
                    vg::VG_Mat4 rot = glm::rotate(vg::VG_Mat4(1.0f), glm::radians(m_bone_rot_z_deg), vg::VG_Vec3(0.0f, 0.0f, 1.0f));
                    rot = glm::rotate(rot, glm::radians(m_bone_rot_x_deg), vg::VG_Vec3(1.0f, 0.0f, 0.0f));
                    m_local_pose[static_cast<vg::VG_Size>(m_selected_bone)] =
                        m_asset.m_armature.m_bones[static_cast<vg::VG_Size>(m_selected_bone)].m_rest_local_matrix * rot;
                }
                m_asset.m_armature.computeGlobalTransforms(m_local_pose, m_global_pose);
                m_asset.m_armature.computeSkinMatrices(m_global_pose, m_skin_mats);
                vg::vg_skinMeshCpu(m_asset.m_mesh, m_skin_mats, m_skinned_pos, m_skinned_nrm);
                gpu.updateDynamicVertices(m_skinned_pos, m_skinned_nrm);
            } else {
                m_skinned_pos = m_asset.m_mesh.m_positions;
                m_skinned_nrm = m_asset.m_mesh.m_normals;
                m_global_pose.clear();
            }
        }
    };
    GlbRigPreviewState rig_preview;

    // Entorno / Skybox y Nivel Estático con colisión BVH (Hito 15.2)
    vg::VG_EnvironmentSettings env_settings = vg::vg_envDaylight();
    vg::VG_GlbAsset static_level_asset;
    vg::VG_TriangleBvh static_level_bvh;
    bool static_level_active = false;
    bool show_bvh_bounds = false;

    auto loadStaticLevel = [&](const std::string& path) {
        if (vg::vg_loadGlbAsset(path, static_level_asset)) {
            static_level_bvh.build(static_level_asset.m_mesh.m_positions, static_level_asset.m_mesh.m_indices);
            static_level_active = !static_level_bvh.empty();
            solver.m_static_level_bvh = static_level_active ? &static_level_bvh : nullptr;
            if (static_level_active) {
                static_level_gpu.uploadFromAsset(static_level_asset, false);
            }
        }
    };
    auto unloadStaticLevel = [&]() {
        static_level_active = false;
        static_level_bvh.clear();
        static_level_asset.clear();
        static_level_gpu.unload();
        solver.m_static_level_bvh = nullptr;
    };

    auto syncOrbitFromCamera = [&]() {
        const vg::VG_Vec3 offset{
            camera.position.x - camera.target.x,
            camera.position.y - camera.target.y,
            camera.position.z - camera.target.z
        };
        const vg::VG_Real dist = glm::length(offset);
        if (dist > 1e-4f) {
            cam_distance_m = std::clamp(dist, 0.5f, 35.0f);
            cam_pitch_rad = std::clamp(std::asin(std::clamp(offset.y / dist, -1.0f, 1.0f)), -1.2f, 1.45f);
            cam_yaw_rad = std::atan2(offset.x, offset.z);
        }
    };

    auto removeGroupedBoneRigids = [&](vg::VG_SignedIndex group_id) {
        if (group_id < 0) return;
        vg::VG_RigidBodySystem kept;
        kept.reserve(rigid_bodies.size());
        for (vg::VG_Size i = 0; i < rigid_bodies.size(); ++i) {
            if (i < rigid_bodies.m_no_collide_group.size() && rigid_bodies.m_no_collide_group[i] == group_id) {
                continue;
            }
            const vg::VG_Index ni = kept.addBox(
                rigid_bodies.m_positions[i],
                rigid_bodies.m_half_extents[i],
                (rigid_bodies.m_inv_masses[i] > 0.0f) ? (1.0f / rigid_bodies.m_inv_masses[i]) : 0.0f,
                rigid_bodies.m_orientations[i],
                rigid_bodies.m_angular_velocities[i]
            );
            kept.m_prev_positions[ni] = rigid_bodies.m_prev_positions[i];
            kept.m_prev_orientations[ni] = rigid_bodies.m_prev_orientations[i];
            kept.m_linear_velocities[ni] = rigid_bodies.m_linear_velocities[i];
            kept.m_sleep_timers[ni] = rigid_bodies.m_sleep_timers[i];
            kept.m_is_sleeping[ni] = rigid_bodies.m_is_sleeping[i];
            kept.m_no_collide_group[ni] = rigid_bodies.m_no_collide_group[i];
            for (vg::VG_Entity& e : scene.m_entities) {
                if (e.m_rigid_index == static_cast<vg::VG_SignedIndex>(i)) {
                    e.m_rigid_index = static_cast<vg::VG_SignedIndex>(ni);
                }
            }
        }
        rigid_bodies = std::move(kept);
    };

    auto clearBiomechAndRigState = [&]() {
        biomech_system.clear();
        biomech_binding.clear();
        biomech_flesh.clear();
        if (possess_active && possess_context == vg::VG_InputContext::OnFoot) {
            possess_active = false;
            possess_entity_id = vg::VG_INVALID_ENTITY_ID;
            possess_context = vg::VG_InputContext::Global;
            input_map.setContext(vg::VG_InputContext::Global);
        }
        active_ragdoll.clear();
        rig_preview.m_active = false;
        rig_preview_gpu.unload();
        timeline_events.clear();
        timeline_sim_sec = 0.0f;
        demo_muscle_wave = false;
        demo_muscle_phase_sec = 0.0f;
        vehicle_drive = vg::VG_VehicleDriveState{};
        solver.m_gravity = vg::VG_Vec3(0.0f, -9.81f, 0.0f);
    };

    auto loadCharacterRig = [&](const std::string& rel) {
        grabbed_part_idx = -1;
        grabbed_rigid_idx = -1;
        pinned_nodes.clear();
        is_playing = false;
        has_play_snapshot = false;
        clearBiomechAndRigState();
        scene.clear(particles, solver, rigid_bodies);
        rig_preview.m_offset = vg::VG_Vec3(0.0f, 0.0f, 0.0f);
        rig_preview.m_show_bones = false;
        rig_preview.load(rel, rig_preview_gpu);
        if (rig_preview.m_active && rig_preview.m_asset.hasArmature()) {
            vg::vg_buildBiomechRigFromArmature(
                rig_preview.m_asset.m_armature,
                rigid_bodies,
                biomech_system,
                biomech_binding,
                vg::VG_Vec3(0.0f, 0.02f, 0.0f),
                1
            );
            // Aplicar perfil companion de CLYSM si existe (<nombre>.json junto al .glb)
            std::filesystem::path profile_p(rel);
            profile_p.replace_extension(".json");
            if (std::filesystem::exists(profile_p)) {
                vg::vg_applyClysmCharacterProfileJson(
                    profile_p.generic_string(),
                    rig_preview.m_asset.m_armature,
                    biomech_binding,
                    biomech_system
                );
            }
            biomech_binding.syncGlobalPoseFromRigids(rigid_bodies, rig_preview.m_global_pose);
            rig_preview.m_asset.m_armature.computeSkinMatrices(rig_preview.m_global_pose, rig_preview.m_skin_mats);
            vg::vg_skinMeshCpu(rig_preview.m_asset.m_mesh, rig_preview.m_skin_mats, rig_preview.m_skinned_pos, rig_preview.m_skinned_nrm);
            biomech_flesh.initFromMesh(rig_preview.m_asset.m_mesh, rig_preview.m_asset.m_armature, rig_preview.m_skinned_pos);
            rig_preview_gpu.updateDynamicVertices(rig_preview.m_skinned_pos, rig_preview.m_skinned_nrm);
            active_ragdoll.init(rigid_bodies, biomech_binding);
            active_ragdoll.m_behavior = vg::VG_RagdollBehavior::StandBalance;
            if (!rig_preview_gpu.m_has_anatomical_layers) {
                anatomy_layers.m_skin_mode = 2;
                anatomy_layers.m_show_bones = false;
                anatomy_layers.m_show_muscles = false;
                anatomy_layers.m_show_tendons = false;
                anatomy_layers.m_show_ligaments = false;
                anatomy_layers.m_show_physics_fibers = false;
            }
            camera.position = {1.55f, 1.32f, 2.35f};
            camera.target = {0.0f, 0.88f, 0.0f};
            camera.up = {0.0f, 1.0f, 0.0f};
            syncOrbitFromCamera();
        }
        physics_steps = 0;
    };

    auto capturePoseToMotionState = [&](vg::VG_Index overwrite_state_id) {
        if (!biomech_binding.m_active || !active_ragdoll.m_active) {
            mg_status_msg = "Carga un personaje con Rig para capturar pose.";
            return;
        }
        const vg::VG_RagdollPoseModifiers mods = active_ragdoll.capturePoseModifiersFromBodies(rigid_bodies, biomech_binding);
        if (overwrite_state_id != 0) {
            if (vg::VG_MotionState* st = motion_graph.findState(overwrite_state_id)) {
                st->m_pose_mods = mods;
                st->m_behavior = vg::VG_RagdollBehavior::StandBalance;
                st->m_walk_speed_mps = 0.0f;
                mg_status_msg = "Pose actualizada en estado '" + st->m_name + "'.";
            }
            return;
        }
        vg::VG_MotionState st{};
        st.m_name = "Custom Pose " + std::to_string(motion_graph.m_states.size() + 1);
        st.m_behavior = vg::VG_RagdollBehavior::StandBalance;
        st.m_duration_sec = 1.8f;
        st.m_walk_speed_mps = 0.0f;
        st.m_pose_mods = mods;
        st.m_editor_pos = {
            60.0f + static_cast<float>(motion_graph.m_states.size() % 4) * 215.0f,
            70.0f + static_cast<float>(motion_graph.m_states.size() / 4) * 125.0f
        };
        const vg::VG_Index nid = motion_graph.addState(std::move(st));
        mg_selected_state_id = nid;
        mg_selected_tr_idx = -1;
        mg_status_msg = "Pose capturada en Motion Graph (#" + std::to_string(nid) + ").";
    };

    // Carga la escena de demostración "Humano Anatómico Completo" (17 huesos, 16 articulaciones,
    // 32 ligamentos, 13 tendones dedicados, 32 músculos activos y piel X-Ray / PBR)
    auto loadAnatomicalHumanShowcase = [&]() {
        grabbed_part_idx = -1;
        grabbed_rigid_idx = -1;
        pinned_nodes.clear();
        skeleton_edit_mode = false;
        connect_node_a = -1;
        drive_mode = false;
        follow_camera = false;
        show_beams_nodes = false;
        is_playing = false;
        has_play_snapshot = false;

        clearBiomechAndRigState();
        scene.clear(particles, solver, rigid_bodies);

        rig_preview.m_offset = vg::VG_Vec3(0.0f, 0.0f, 0.0f);
        rig_preview.m_show_bones = false;
        rig_preview.load("assets/anatomical_human.glb", rig_preview_gpu);
        if (rig_preview.m_active && rig_preview.m_asset.hasArmature()) {
            vg::vg_buildBiomechRigFromArmature(
                rig_preview.m_asset.m_armature,
                rigid_bodies,
                biomech_system,
                biomech_binding,
                vg::VG_Vec3(0.0f, 0.02f, 0.0f),
                1
            );
            biomech_system.setMuscleActivationByKeyword("abdominals", 0.55f);
            biomech_system.setMuscleActivationByKeyword("erector", 0.55f);
            biomech_system.setMuscleActivationByKeyword("biceps_l", 0.65f);
            biomech_system.setMuscleActivationByKeyword("quadriceps", 0.45f);
            biomech_binding.syncGlobalPoseFromRigids(rigid_bodies, rig_preview.m_global_pose);
            rig_preview.m_asset.m_armature.computeSkinMatrices(rig_preview.m_global_pose, rig_preview.m_skin_mats);
            vg::vg_skinMeshCpu(rig_preview.m_asset.m_mesh, rig_preview.m_skin_mats, rig_preview.m_skinned_pos, rig_preview.m_skinned_nrm);
            biomech_flesh.initFromMesh(rig_preview.m_asset.m_mesh, rig_preview.m_asset.m_armature, rig_preview.m_skinned_pos);
            rig_preview_gpu.updateDynamicVertices(rig_preview.m_skinned_pos, rig_preview.m_skinned_nrm);
            active_ragdoll.init(rigid_bodies, biomech_binding);
            active_ragdoll.m_behavior = vg::VG_RagdollBehavior::StandBalance;
        }
        timeline_sim_sec = 0.0f;
        timeline_events.resetFiredFlags();
        motion_graph.resetRuntime();
        mg_auto_stop_rec = false;

        // Configurar capas anatómicas en modo Écorché completo (músculos estriados + esqueleto + tendones + ligamentos)
        anatomy_layers.m_skin_mode = 0;
        anatomy_layers.m_show_bones = true;
        anatomy_layers.m_show_muscles = true;
        anatomy_layers.m_show_tendons = true;
        anatomy_layers.m_show_ligaments = true;
        anatomy_layers.m_show_physics_fibers = false;
        show_biomech_overlay = false;
        show_biomech_hitboxes = false;
        demo_muscle_wave = false;
        demo_muscle_phase_sec = 0.0f;

        pbr_cfg.m_enabled = true;
        pbr_cfg.m_shadows_enabled = true;
        pbr_cfg.m_shadow_extent_m = 8.0f;
        pbr_cfg.m_shadow_bias = 0.0008f;
        pbr_cfg.m_normal_strength = 1.0f;
        pbr_cfg.m_sss_strength = 1.0f;
        pbr_cfg.m_rim_strength = 0.34f;
        pbr_cfg.m_ambient_strength = 0.42f;
        pbr_cfg.m_point_light_enabled = true;
        pbr_cfg.m_point_light_pos = {1.8f, 2.2f, 2.4f};
        pbr_cfg.m_point_light_intensity = 3.2f;
        pbr_cfg.m_exposure = 1.04f;

        camera.position = {1.65f, 1.38f, 2.55f};
        camera.target = {0.0f, 0.92f, 0.0f};
        camera.up = {0.0f, 1.0f, 0.0f};
        camera.fovy = 42.0f;
        syncOrbitFromCamera();

        physics_steps = 0;
    };

    // Pista de cámara cinematográfica y exportador de secuencias PNG HQ (Hito 16.2)
    vg::VG_CameraTrack cam_track;
    bool cam_track_playing = false;
    bool cam_track_loop = true;
    bool show_cam_track = true;
    float cam_track_time_sec = 0.0f;
    float cam_new_kf_time_sec = 0.0f;
    float cam_new_kf_roll_deg = 0.0f;
    bool seq_exporting = false;
    int seq_export_fps_idx = 0;
    int seq_export_fps = 30;
    int seq_export_frame = 0;
    int seq_export_total = 0;
    std::string seq_export_dir;
    std::string cam_status_msg;

    auto applyCameraSample = [&](const vg::VG_CameraSample& s) {
        camera.position = vg::vg_toRaylib(s.m_position);
        camera.target = vg::vg_toRaylib(s.m_target);
        camera.up = vg::vg_toRaylib(s.m_up);
        camera.fovy = s.m_fov_deg;
    };

    auto resetGrab = [&]() {
        grabbed_part_idx = -1;
        grabbed_rigid_idx = -1;
    };

    auto restorePlaySnapshot = [&]() {
        if (!has_play_snapshot) {
            return;
        }
        resetGrab();
        pinned_nodes.clear();
        scene = snap_scene;
        particles = snap_particles;
        rigid_bodies = snap_rigids;
        biomech_system = snap_biomech;
        biomech_binding = snap_biomech_binding;
        active_ragdoll = snap_active_ragdoll;
        solver.m_gravity = snap_gravity;
        timeline_sim_sec = 0.0f;
        timeline_events.resetFiredFlags();
        motion_graph.resetRuntime();
        mg_auto_stop_rec = false;
        solver.m_distance_constraints = snap_dist;
        solver.m_volume_constraints = snap_vol;
        solver.m_surface_triangles = snap_tris;
        solver.m_particle_body_ids = snap_body_ids;
        solver.buildDistanceColorGroups(particles.size());
        physics_steps = 0;
        accumulator_sec = 0.0f;
    };

    while (!WindowShouldClose()) {
        const vg::VG_Real frame_dt_sec = std::min(GetFrameTime(), 0.25f);
        if (possess_jump_cooldown_sec > 0.0f) {
            possess_jump_cooldown_sec = std::max(0.0f, possess_jump_cooldown_sec - frame_dt_sec);
        }
        auto exitPossess = [&]() {
            if (!possess_active) return;
            if (possess_context == vg::VG_InputContext::Vehicle) {
                drive_mode = false;
            }
            possess_active = false;
            possess_entity_id = vg::VG_INVALID_ENTITY_ID;
            possess_context = vg::VG_InputContext::Global;
            input_map.setContext(vg::VG_InputContext::Global);
        };
        auto enterPossess = [&](vg::VG_InputContext ctx, vg::VG_Index ent_id) {
            possess_active = true;
            possess_context = ctx;
            possess_entity_id = ent_id;
            input_map.setContext(ctx);
            skeleton_edit_mode = false;
            connect_node_a = -1;
            grabbed_part_idx = -1;
            grabbed_rigid_idx = -1;
            if (!is_playing) {
                if (!has_play_snapshot) {
                    capturePlaySnapshot();
                }
                is_playing = true;
            }
            if (ctx == vg::VG_InputContext::Vehicle) {
                scene.m_selected_id = ent_id;
                drive_mode = true;
                if (const vg::VG_Entity* ent = scene.findEntity(ent_id)) {
                    if (ent->m_particle_count > 0 && vehicle_drive.m_entity_id != ent->m_id) {
                        vg::vg_initVehicleDrive(vehicle_drive, ent->m_id, ent->m_particle_begin, ent->m_particle_count, particles);
                    }
                }
                possess_cam_dist_m = 6.2f;
                possess_cam_height_m = 1.05f;
            } else if (ctx == vg::VG_InputContext::OnFoot) {
                drive_mode = false;
                if (biomech_binding.m_active) {
                    active_ragdoll.m_active = true;
                    rigid_bodies.wakeAll();
                }
                possess_cam_dist_m = 3.6f;
                possess_cam_height_m = 0.65f;
            } else if (ctx == vg::VG_InputContext::Object) {
                drive_mode = false;
                scene.m_selected_id = ent_id;
                possess_cam_dist_m = 4.6f;
                possess_cam_height_m = 0.45f;
            }
        };
        if (possess_active) {
            input_map.setContext(possess_context);
        }
        vg::vg_pollRaylibInput(input_map);

        auto spawnAssetInEditor = [&](const std::string& rel, const std::string& fname, const std::string& ext) {
            if (ext == ".glb" || ext == ".gltf") {
                vg::VG_GlbAsset test_asset;
                if (vg::vg_loadGlbAsset(rel, test_asset) && test_asset.hasArmature()) {
                    loadCharacterRig(rel);
                    return;
                }
            }
            vg::VG_ObjMesh mesh;
            if (vg::vg_loadMesh(rel, mesh)) {
                if (mesh.m_vertices.size() > 2000) {
                    export_status_msg = "Malla densa para SoftBody (" + std::to_string(mesh.m_vertices.size()) + " verts); usa Flexbody/Rig/Level.";
                    asset_import_status_ok = true;
                    asset_import_status_msg = export_status_msg;
                } else {
                    const vg::VG_Index new_id = scene.addSoftMesh(
                        particles, solver, fname, mesh, rel, {0.0f, 3.0f, 0.0f}, 1.0f, vg::vg_materialRubber()
                    );
                    scene.m_selected_id = new_id;
                }
            }
        };

        auto executeAssetImportBatch = [&](const std::vector<std::string>& files_to_import) {
            if (files_to_import.empty()) return;
            vg::VG_Size ok_count = 0;
            vg::VG_AssetImportResult last_res{};
            std::string first_err;
            for (const std::string& src_file : files_to_import) {
                vg::VG_AssetImportResult res{};
                if (vg::vg_importAssetFile(src_file, asset_import_opts, res)) {
                    ++ok_count;
                    last_res = res;
                } else if (first_err.empty()) {
                    first_err = res.m_error_msg;
                }
            }
            refreshAssetBrowserList();
            if (ok_count > 0) {
                last_imported_asset_path = last_res.m_imported_path;
                asset_import_status_ok = (ok_count == files_to_import.size());
                if (files_to_import.size() == 1) {
                    asset_import_status_msg = "Importado: " + last_res.m_imported_path +
                        " (" + std::to_string(last_res.m_vertex_count) + " verts, " +
                        std::to_string(last_res.m_triangle_count) + " tris" +
                        (last_res.m_bone_count > 0 ? (", " + std::to_string(last_res.m_bone_count) + " bones") : "") + ")";
                } else {
                    asset_import_status_msg = "Importados " + std::to_string(ok_count) + "/" +
                        std::to_string(files_to_import.size()) + " assets en assets/imported/ (ultimo: " +
                        last_res.m_imported_path + ")";
                }
                if (asset_import_auto_spawn) {
                    const std::filesystem::path imp_p(last_res.m_imported_path);
                    spawnAssetInEditor(
                        last_res.m_imported_path,
                        imp_p.filename().string(),
                        vg::vg_lowercaseAssetExt(last_res.m_imported_path)
                    );
                }
            } else {
                asset_import_status_ok = false;
                asset_import_status_msg = "Error al importar: " + (first_err.empty() ? "fallo desconocido." : first_err);
            }
        };

        if (IsFileDropped()) {
            FilePathList dropped = LoadDroppedFiles();
            std::vector<std::string> valid_drops;
            int skipped_ext = 0;
            for (unsigned int di = 0; di < dropped.count; ++di) {
                if (dropped.paths[di] == nullptr) continue;
                const std::string p_str(dropped.paths[di]);
                if (vg::vg_isSupportedImportAssetExt(p_str)) {
                    valid_drops.push_back(p_str);
                } else {
                    ++skipped_ext;
                }
            }
            UnloadDroppedFiles(dropped);

            if (!valid_drops.empty()) {
                if (asset_import_auto_on_drop) {
                    executeAssetImportBatch(valid_drops);
                } else {
                    pending_import_files = std::move(valid_drops);
                    vg::vg_probeImportAsset(pending_import_files.front(), pending_import_probe);
                    std::snprintf(manual_import_path_buf, sizeof(manual_import_path_buf), "%s", pending_import_files.front().c_str());
                    show_asset_importer_window = true;
                }
            } else if (skipped_ext > 0) {
                asset_import_status_ok = false;
                asset_import_status_msg = "Drag & Drop ignorado: solo se admiten archivos .glb, .gltf y .obj.";
            }
        }

        if (rebinding_action < 0 && possess_active && IsKeyPressed(KEY_ESCAPE)) {
            exitPossess();
        }

        if (rebinding_action >= 0) {
            const vg::VG_KeyCode captured = vg::vg_capturePressedRaylibKey();
            if (captured != vg::VG_KeyCode::None) {
                const auto target_action = static_cast<vg::VG_InputAction>(rebinding_action);
                if (captured == vg::VG_KeyCode::Escape) {
                    controls_status_msg = "Rebind canceled.";
                } else if (captured == vg::VG_KeyCode::Backspace) {
                    if (rebinding_secondary) {
                        input_map.setSecondaryKey(target_action, vg::VG_KeyCode::None);
                    } else {
                        input_map.setPrimaryKey(target_action, vg::VG_KeyCode::None);
                    }
                    controls_status_msg = std::string("Cleared binding for ") + vg::vg_inputActionLabel(target_action) + ".";
                } else {
                    if (rebinding_secondary) {
                        input_map.setSecondaryKey(target_action, captured);
                    } else {
                        input_map.setPrimaryKey(target_action, captured);
                    }
                    controls_status_msg = std::string("Bound ") + vg::vg_inputActionLabel(target_action) + " -> " + vg::vg_keyCodeName(captured) + ".";
                }
                rebinding_action = -1;
            }
        }

        if (IsKeyPressed(KEY_F9)) {
            const bool long_rec = IsKeyDown(KEY_LEFT_SHIFT) || IsKeyDown(KEY_RIGHT_SHIFT);
            capture_recorder.toggleSession(long_rec ? 10.0f : 4.0f, long_rec ? 6.0f : 10.0f);
        }
        const bool hotkey_single_shot = IsKeyPressed(KEY_F10);
        bool trigger_single_shot = hotkey_single_shot;
        if (!io.WantTextInput && !possess_active) {
            if (IsKeyPressed(KEY_SPACE)) {
                if (!is_playing && !has_play_snapshot) {
                    capturePlaySnapshot();
                }
                is_playing = !is_playing;
                if (is_playing) {
                    skeleton_edit_mode = false;
                    connect_node_a = -1;
                }
            }
            if (!IsMouseButtonDown(MOUSE_BUTTON_RIGHT)) {
                if (IsKeyPressed(KEY_W)) {
                    gizmo_op = ImGuizmo::TRANSLATE;
                }
                if (IsKeyPressed(KEY_E)) {
                    gizmo_op = ImGuizmo::ROTATE;
                }
                if (IsKeyPressed(KEY_R)) {
                    if (IsKeyDown(KEY_LEFT_SHIFT) || IsKeyDown(KEY_RIGHT_SHIFT)) {
                        resetGrab();
                        clearBiomechAndRigState();
                        buildInitialEditorScene(scene, particles, solver, rigid_bodies);
                        physics_steps = 0;
                    } else {
                        gizmo_op = ImGuizmo::SCALE;
                    }
                }
            }
        }

        if (is_playing && !anim_playing_back) {
            playback_flesh_deltas.clear();
            vg::VG_VehicleInput v_input{};
            if (drive_mode && !io.WantTextInput) {
                if (possess_active && possess_context == vg::VG_InputContext::Vehicle) {
                    v_input = vg::vg_vehicleInputFromMap(input_map);
                } else {
                    const vg::VG_InputContext prev_ctx = input_map.getContext();
                    input_map.setContext(vg::VG_InputContext::Vehicle);
                    input_map.update();
                    v_input = vg::vg_vehicleInputFromMap(input_map);
                    input_map.setContext(prev_ctx);
                    input_map.update();
                }

                if (const vg::VG_Entity* sel = scene.findEntity(scene.m_selected_id)) {
                    if (sel->m_particle_count > 0 && vehicle_drive.m_entity_id != sel->m_id) {
                        vg::vg_initVehicleDrive(vehicle_drive, sel->m_id, sel->m_particle_begin, sel->m_particle_count, particles);
                    }
                }
            }

            // Control en vivo por VG_InputMap en modo [POSSESS] (Personaje / Objeto)
            bool possess_jump_requested = false;
            vg::VG_Vec3 possess_obj_push(0.0f);
            vg::VG_Vec3 possess_obj_torque_axis(0.0f);
            if (possess_active && !io.WantTextInput) {
                const vg::VG_Vec3 cam_fwd_xz{-std::sin(cam_yaw_rad), 0.0f, -std::cos(cam_yaw_rad)};
                const vg::VG_Vec3 cam_right_xz{std::cos(cam_yaw_rad), 0.0f, -std::sin(cam_yaw_rad)};
                const vg::VG_Vec2 move2d = input_map.getMoveAxis2D();

                if (possess_context == vg::VG_InputContext::OnFoot && active_ragdoll.m_active && biomech_binding.m_active) {
                    const bool crouching = input_map.isDown(vg::VG_InputAction::Crouch);
                    const bool sprinting = input_map.isDown(vg::VG_InputAction::Sprint);
                    const vg::VG_Vec3 wish_dir = cam_fwd_xz * move2d.y + cam_right_xz * move2d.x;
                    const vg::VG_Real wish_len = glm::length(wish_dir);
                    if (wish_len > 0.05f) {
                        const vg::VG_Vec3 n_dir = wish_dir / wish_len;
                        active_ragdoll.m_facing_yaw_rad = std::atan2(n_dir.x, n_dir.z);
                        active_ragdoll.m_behavior = vg::VG_RagdollBehavior::WalkCycle;
                        active_ragdoll.m_walk_speed_mps = crouching ? 0.72f : (sprinting ? 2.65f : 1.35f);
                        active_ragdoll.m_pose_mods.m_cadence_scale = crouching ? 0.75f : (sprinting ? 1.45f : 1.0f);
                        active_ragdoll.m_pose_mods.m_stride_scale = crouching ? 0.72f : (sprinting ? 1.35f : 1.0f);
                        active_ragdoll.m_pose_mods.m_crouch_m = crouching ? 0.34f : 0.0f;
                    } else {
                        active_ragdoll.m_behavior = vg::VG_RagdollBehavior::StandBalance;
                        active_ragdoll.m_pose_mods.m_crouch_m = crouching ? 0.34f : 0.0f;
                    }
                    if (input_map.wasPressed(vg::VG_InputAction::Jump) && possess_jump_cooldown_sec <= 0.0f) {
                        possess_jump_requested = true;
                        possess_jump_cooldown_sec = 0.65f;
                        rigid_bodies.wakeAll();
                        for (vg::VG_Size bi = 0; bi < biomech_binding.m_bone_to_rigid.size(); ++bi) {
                            const vg::VG_Index rb_idx = biomech_binding.m_bone_to_rigid[bi];
                            if (rb_idx < rigid_bodies.size() && rigid_bodies.m_inv_masses[rb_idx] > 0.0f) {
                                const vg::VG_Real boost = (static_cast<vg::VG_SignedIndex>(bi) == active_ragdoll.m_pelvis_bone) ? 4.4f : 3.2f;
                                rigid_bodies.m_linear_velocities[rb_idx].y += boost;
                            }
                        }
                    }
                } else if (possess_context == vg::VG_InputContext::Object) {
                    const vg::VG_Vec3 horiz = cam_fwd_xz * move2d.y + cam_right_xz * move2d.x;
                    const vg::VG_Real vert = input_map.getAxis(vg::VG_InputAction::ObjMoveDown, vg::VG_InputAction::ObjMoveUp);
                    possess_obj_push = horiz + vg::VG_Vec3(0.0f, vert, 0.0f);
                    if (glm::length(horiz) > 1e-4f) {
                        possess_obj_torque_axis = glm::cross(vg::VG_Vec3(0.0f, 1.0f, 0.0f), glm::normalize(horiz));
                    }
                    if (input_map.wasPressed(vg::VG_InputAction::ObjImpulse) && possess_jump_cooldown_sec <= 0.0f) {
                        possess_jump_requested = true;
                        possess_jump_cooldown_sec = 0.35f;
                    }
                }
            }

            accumulator_sec += frame_dt_sec;
            if (demo_muscle_wave && biomech_binding.m_active && !biomech_system.m_muscles.empty()) {
                demo_muscle_phase_sec += frame_dt_sec;
                const float w_arm = 0.5f + 0.5f * std::sin(demo_muscle_phase_sec * 2.2f);
                const float w_leg = 0.5f + 0.5f * std::sin(demo_muscle_phase_sec * 1.6f + 1.2f);
                biomech_system.setMuscleActivationByKeyword("biceps_l", w_arm);
                biomech_system.setMuscleActivationByKeyword("triceps_l", 1.0f - w_arm);
                biomech_system.setMuscleActivationByKeyword("biceps_r", 1.0f - w_arm);
                biomech_system.setMuscleActivationByKeyword("triceps_r", w_arm);
                biomech_system.setMuscleActivationByKeyword("hamstring", w_leg * 0.7f);
                biomech_system.setMuscleActivationByKeyword("quadriceps", (1.0f - w_leg) * 0.7f);
                biomech_system.setMuscleActivationByKeyword("abdominals", 0.65f);
                biomech_system.setMuscleActivationByKeyword("erector", 0.65f);
            }
            while (accumulator_sec >= fixed_dt_sec) {
                timeline_events.evaluate(timeline_sim_sec, rigid_bodies, biomech_binding, active_ragdoll, solver.m_gravity);
                if (motion_graph.m_enabled && biomech_binding.m_active && active_ragdoll.m_active) {
                    motion_graph.evaluate(fixed_dt_sec, rigid_bodies, biomech_binding, active_ragdoll, solver.m_gravity);
                }
                if (possess_active && possess_context == vg::VG_InputContext::Object) {
                    if (const vg::VG_Entity* pent = scene.findEntity(possess_entity_id)) {
                        const bool has_push = glm::length(possess_obj_push) > 1e-4f;
                        if (pent->m_rigid_index >= 0 && static_cast<vg::VG_Size>(pent->m_rigid_index) < rigid_bodies.size()) {
                            const vg::VG_Size r_idx = static_cast<vg::VG_Size>(pent->m_rigid_index);
                            if (rigid_bodies.m_inv_masses[r_idx] > 0.0f) {
                                if (has_push || possess_jump_requested) {
                                    rigid_bodies.wakeIsland(static_cast<vg::VG_Index>(r_idx));
                                }
                                if (has_push) {
                                    rigid_bodies.m_linear_velocities[r_idx] += possess_obj_push * (16.0f * fixed_dt_sec);
                                    rigid_bodies.m_angular_velocities[r_idx] += possess_obj_torque_axis * (12.0f * fixed_dt_sec);
                                }
                                if (possess_jump_requested) {
                                    rigid_bodies.m_linear_velocities[r_idx].y += 5.8f;
                                    possess_jump_requested = false;
                                }
                            }
                        } else if (pent->m_particle_count > 0 && (pent->m_particle_begin + pent->m_particle_count) <= particles.size()) {
                            if (has_push || possess_jump_requested) {
                                const vg::VG_Vec3 dv = possess_obj_push * (16.0f * fixed_dt_sec) +
                                    vg::VG_Vec3(0.0f, possess_jump_requested ? 5.8f : 0.0f, 0.0f);
                                for (vg::VG_Index i = 0; i < pent->m_particle_count; ++i) {
                                    const vg::VG_Size p_idx = pent->m_particle_begin + i;
                                    if (particles.m_inv_masses[p_idx] > 0.0f) {
                                        particles.m_velocities[p_idx] += dv;
                                    }
                                }
                                possess_jump_requested = false;
                            }
                        }
                    }
                }
                const vg::VG_Real sub_dt = fixed_dt_sec / static_cast<vg::VG_Real>(substeps);
                for (vg::VG_Index s = 0; s < substeps; ++s) {
                    if (drive_mode && vehicle_drive.m_entity_id == scene.m_selected_id) {
                        vg::vg_stepVehicleDrive(vehicle_drive, particles, v_input, solver.m_ground_y_m, sub_dt,
                            static_level_active ? &static_level_bvh : nullptr);
                    }
                    if (active_ragdoll.m_active && biomech_binding.m_active) {
                        active_ragdoll.step(
                            rigid_bodies, biomech_system, biomech_binding, solver.m_ground_y_m,
                            static_level_active ? &static_level_bvh : nullptr, sub_dt, solver.m_gravity
                        );
                    }
                    solver.step(particles, sub_dt, 1);
                    vg::vg_stepRigidBodiesWithConstraints(
                        rigid_bodies, solver.m_gravity, solver.m_ground_y_m, sub_dt, 1,
                        [&](vg::VG_RigidBodySystem& rb, vg::VG_Real h) {
                            if (active_ragdoll.m_active && biomech_binding.m_active) {
                                active_ragdoll.solvePoseMotorsXPBD(rb, biomech_binding, h);
                            }
                            if (!biomech_system.empty()) {
                                biomech_system.solve(rb, h);
                            }
                        }
                    );
                    if (static_level_active) {
                        vg::vg_solveRigidBodiesVsStaticBvh(rigid_bodies, static_level_bvh);
                    }
                    vg::vg_solveRigidParticleCollisions(rigid_bodies, particles, solver.m_particle_radius_m, 0.45f, sub_dt);
                }
                accumulator_sec -= fixed_dt_sec;
                timeline_sim_sec += fixed_dt_sec;
                ++physics_steps;
                if (anim_recording) {
                    if (anim_record_flesh && biomech_binding.m_active && rig_preview.m_active &&
                        rig_preview.m_asset.hasArmature() && biomech_flesh.m_enabled && !biomech_flesh.empty()) {
                        biomech_binding.syncGlobalPoseFromRigids(rigid_bodies, rig_preview.m_global_pose);
                        rig_preview.m_asset.m_armature.computeSkinMatrices(rig_preview.m_global_pose, rig_preview.m_skin_mats);
                        vg::vg_skinMeshCpu(rig_preview.m_asset.m_mesh, rig_preview.m_skin_mats, rig_preview.m_skinned_pos, rig_preview.m_skinned_nrm);
                        biomech_flesh.step(
                            rig_preview.m_skinned_pos,
                            rig_preview.m_skinned_nrm,
                            fixed_dt_sec,
                            solver.m_ground_y_m,
                            static_level_active ? &static_level_bvh : nullptr,
                            biomech_system.averageMuscleActivation(),
                            flesh_deformed_pos
                        );
                    }
                    anim_clip.recordFrame(
                        anim_time_sec,
                        physics_steps,
                        scene,
                        particles,
                        rigid_bodies,
                        (biomech_binding.m_active && rig_preview.m_active && rig_preview.m_asset.hasArmature())
                            ? &rig_preview.m_asset.m_armature : nullptr,
                        biomech_binding.m_active ? &biomech_binding : nullptr,
                        !biomech_system.empty() ? &biomech_system : nullptr,
                        active_ragdoll.m_active ? &active_ragdoll : nullptr,
                        (biomech_flesh.m_enabled && !biomech_flesh.empty()) ? &biomech_flesh : nullptr,
                        !rig_preview.m_skinned_pos.empty() ? &rig_preview.m_skinned_pos : nullptr,
                        anim_record_flesh
                    );
                    anim_cursor = static_cast<int32_t>(anim_clip.frameCount()) - 1;
                    anim_time_sec += fixed_dt_sec;
                    if (mg_auto_stop_rec && motion_graph.m_enabled && motion_graph.m_finished) {
                        anim_recording = false;
                        is_playing = false;
                        mg_auto_stop_rec = false;
                        mg_status_msg = "Grafo grabado (" + std::to_string(anim_clip.frameCount()) + " frames). Exporta en Timeline (.glb/.jton).";
                        export_status_msg = mg_status_msg;
                        break;
                    }
                }
                capture_recorder.recordPhysicsStep(physics_steps, 5, particles, rigid_bodies);
            }

            if (follow_camera && drive_mode) {
                if (const vg::VG_Entity* sel = scene.findEntity(scene.m_selected_id)) {
                    const vg::VG_Vec3 target_pos = scene.getEntityPosition(*sel, particles, rigid_bodies);
                    const float blend = std::clamp(frame_dt_sec * 6.0f, 0.0f, 1.0f);
                    camera.target.x += (target_pos.x - camera.target.x) * blend;
                    camera.target.y += (target_pos.y - camera.target.y) * blend;
                    camera.target.z += (target_pos.z - camera.target.z) * blend;
                }
            }
        } else if (anim_playing_back && anim_clip.frameCount() > 0) {
            static vg::VG_Real pb_accum = 0.0f;
            pb_accum += frame_dt_sec;
            while (pb_accum >= fixed_dt_sec) {
                pb_accum -= fixed_dt_sec;
                anim_cursor = (anim_cursor + 1) % static_cast<int32_t>(anim_clip.frameCount());
                anim_clip.applyFrame(
                    static_cast<vg::VG_Size>(anim_cursor),
                    scene, particles, rigid_bodies,
                    &biomech_binding, &biomech_system, &active_ragdoll, &playback_flesh_deltas
                );
            }
        }

        // Seguimiento suave del doll con la cámara (funciona tanto en [PLAY] como en Playback)
        if (follow_camera && !drive_mode && !seq_exporting && !cam_track_playing &&
            biomech_binding.m_active && active_ragdoll.m_pelvis_bone >= 0 &&
            static_cast<vg::VG_Size>(active_ragdoll.m_pelvis_bone) < biomech_binding.m_bone_to_rigid.size()) {
            const vg::VG_Index prb = biomech_binding.m_bone_to_rigid[static_cast<vg::VG_Size>(active_ragdoll.m_pelvis_bone)];
            if (prb < rigid_bodies.size()) {
                const vg::VG_Vec3 target_pos = rigid_bodies.m_positions[prb] + vg::VG_Vec3(0.0f, 0.05f, 0.0f);
                const float blend = std::clamp(frame_dt_sec * 6.5f, 0.0f, 1.0f);
                camera.target.x += (target_pos.x - camera.target.x) * blend;
                camera.target.y += (target_pos.y - camera.target.y) * blend;
                camera.target.z += (target_pos.z - camera.target.z) * blend;
            }
        }

        // Cámara orbital o tercera persona en modo [POSSESS] con colisión por raycast contra BVH
        if (possess_active) {
            vg::VG_Vec3 target_pos(camera.target.x, camera.target.y, camera.target.z);
            bool have_target = false;
            if (possess_context == vg::VG_InputContext::OnFoot && biomech_binding.m_active &&
                active_ragdoll.m_pelvis_bone >= 0 &&
                static_cast<vg::VG_Size>(active_ragdoll.m_pelvis_bone) < biomech_binding.m_bone_to_rigid.size()) {
                const vg::VG_Index prb = biomech_binding.m_bone_to_rigid[static_cast<vg::VG_Size>(active_ragdoll.m_pelvis_bone)];
                if (prb < rigid_bodies.size()) {
                    target_pos = rigid_bodies.m_positions[prb] + vg::VG_Vec3(0.0f, possess_cam_height_m, 0.0f);
                    have_target = true;
                }
            } else if (const vg::VG_Entity* pent = scene.findEntity(possess_entity_id)) {
                target_pos = scene.getEntityPosition(*pent, particles, rigid_bodies) + vg::VG_Vec3(0.0f, possess_cam_height_m, 0.0f);
                have_target = true;
            }
            if (have_target) {
                const float blend = std::clamp(frame_dt_sec * 10.0f, 0.0f, 1.0f);
                camera.target.x += (target_pos.x - camera.target.x) * blend;
                camera.target.y += (target_pos.y - camera.target.y) * blend;
                camera.target.z += (target_pos.z - camera.target.z) * blend;
            }

            const vg::VG_Vec3 orbit_dir{
                std::cos(cam_pitch_rad) * std::sin(cam_yaw_rad),
                std::sin(cam_pitch_rad),
                std::cos(cam_pitch_rad) * std::cos(cam_yaw_rad)
            };
            vg::VG_Real desired_dist = possess_cam_dist_m;
            if (static_level_active && !static_level_bvh.empty()) {
                vg::VG_RaycastHit hit{};
                if (static_level_bvh.raycast(
                        vg::VG_Vec3(camera.target.x, camera.target.y, camera.target.z),
                        orbit_dir,
                        desired_dist + 0.35f,
                        hit)) {
                    desired_dist = std::max(0.85f, hit.m_distance_m - 0.35f);
                }
            }
            vg::VG_Vec3 cam_pos{
                camera.target.x + desired_dist * orbit_dir.x,
                camera.target.y + desired_dist * orbit_dir.y,
                camera.target.z + desired_dist * orbit_dir.z
            };
            cam_pos.y = std::max(cam_pos.y, solver.m_ground_y_m + 0.35f);
            camera.position = {cam_pos.x, cam_pos.y, cam_pos.z};
        } else {
            // Actualizar cámara orbital
            camera.position = {
                camera.target.x + cam_distance_m * std::cos(cam_pitch_rad) * std::sin(cam_yaw_rad),
                camera.target.y + cam_distance_m * std::sin(cam_pitch_rad),
                camera.target.z + cam_distance_m * std::cos(cam_pitch_rad) * std::cos(cam_yaw_rad)
            };
        }

        // Evaluar secuencia PNG / cámara cinematográfica ANTES del skinning para evitar lag de 1 frame
        if (seq_exporting) {
            const float t_start = !cam_track.empty() ? cam_track.startTimeSec() : 0.0f;
            const float t_eval = t_start +
                static_cast<float>(seq_export_frame) / static_cast<float>(std::max(1, seq_export_fps));
            cam_track_time_sec = t_eval;
            if (!cam_track.empty()) {
                vg::VG_CameraSample sample{};
                if (cam_track.evaluate(t_eval, sample)) {
                    applyCameraSample(sample);
                }
            }
            if (anim_clip.frameCount() > 0) {
                const vg::VG_Size fidx = anim_clip.findFrameForTime(t_eval);
                anim_clip.applyFrame(
                    fidx, scene, particles, rigid_bodies,
                    &biomech_binding, &biomech_system, &active_ragdoll, &playback_flesh_deltas
                );
            }
        } else if (cam_track_playing && !cam_track.empty()) {
            cam_track_time_sec += frame_dt_sec;
            if (cam_track_time_sec > cam_track.endTimeSec()) {
                if (cam_track_loop && cam_track.durationSec() > 1e-4f) {
                    cam_track_time_sec = cam_track.startTimeSec();
                } else {
                    cam_track_time_sec = cam_track.endTimeSec();
                    cam_track_playing = false;
                }
            }
            vg::VG_CameraSample sample{};
            if (cam_track.evaluate(cam_track_time_sec, sample)) {
                applyCameraSample(sample);
            }
        }

        // Renderizar escena 3D dentro del RenderTexture del Viewport
        scene.updateFlexbodies(particles);
        if (biomech_binding.m_active && rig_preview.m_active && rig_preview.m_asset.hasArmature()) {
            biomech_binding.syncGlobalPoseFromRigids(rigid_bodies, rig_preview.m_global_pose);
            rig_preview.m_asset.m_armature.computeSkinMatrices(rig_preview.m_global_pose, rig_preview.m_skin_mats);
            vg::vg_skinMeshCpu(rig_preview.m_asset.m_mesh, rig_preview.m_skin_mats, rig_preview.m_skinned_pos, rig_preview.m_skinned_nrm);
            if (biomech_flesh.m_enabled && !biomech_flesh.empty()) {
                if (is_playing) {
                    biomech_flesh.step(
                        rig_preview.m_skinned_pos,
                        rig_preview.m_skinned_nrm,
                        frame_dt_sec,
                        solver.m_ground_y_m,
                        static_level_active ? &static_level_bvh : nullptr,
                        biomech_system.averageMuscleActivation(),
                        flesh_deformed_pos
                    );
                    rig_preview.m_skinned_pos = flesh_deformed_pos;
                } else {
                    if (!playback_flesh_deltas.empty() &&
                        playback_flesh_deltas.size() == rig_preview.m_skinned_pos.size()) {
                        for (vg::VG_Size vi = 0; vi < rig_preview.m_skinned_pos.size(); ++vi) {
                            rig_preview.m_skinned_pos[vi] += playback_flesh_deltas[vi];
                        }
                    }
                    biomech_flesh.m_positions = rig_preview.m_skinned_pos;
                    std::fill(biomech_flesh.m_velocities.begin(), biomech_flesh.m_velocities.end(), vg::VG_Vec3(0.0f));
                }
            }
            rig_preview_gpu.updateDynamicVertices(rig_preview.m_skinned_pos, rig_preview.m_skinned_nrm);
        }
        const vg::VG_Vec3 rig_render_offset = biomech_binding.m_active ? vg::VG_Vec3(0.0f) : rig_preview.m_offset;
        const bool skip_bone_boxes = biomech_binding.m_active && !show_biomech_hitboxes;

        const bool use_pbr = pbr_cfg.m_enabled && pbr_renderer.isInitialized();
        if (use_pbr && pbr_cfg.m_shadows_enabled) {
            vg::VG_Vec3 shadow_focus{camera.target.x, 0.0f, camera.target.z};
            if (biomech_binding.m_active && active_ragdoll.m_pelvis_bone >= 0 &&
                static_cast<vg::VG_Size>(active_ragdoll.m_pelvis_bone) < biomech_binding.m_bone_to_rigid.size()) {
                const vg::VG_Index prb = biomech_binding.m_bone_to_rigid[static_cast<vg::VG_Size>(active_ragdoll.m_pelvis_bone)];
                if (prb < rigid_bodies.size()) {
                    shadow_focus = {rigid_bodies.m_positions[prb].x, 0.0f, rigid_bodies.m_positions[prb].z};
                }
            }
            pbr_renderer.beginShadowPass(env_settings, pbr_cfg, shadow_focus);
            if (static_level_active) {
                pbr_renderer.drawAssetGpu(static_level_gpu, static_level_asset, vg::VG_Vec3(0.0f), true);
            }
            pbr_renderer.drawRigidBodies(rigid_bodies, true, skip_bone_boxes);
            if (biomech_binding.m_active) {
                pbr_renderer.drawAnatomicalPhysicsExtras(
                    rigid_bodies, biomech_system, biomech_binding, anatomy_layers,
                    rig_preview_gpu.m_has_anatomical_layers, true
                );
            }
            if (rig_preview.m_active) {
                const vg::VG_AnatomyLayerSettings* filter = biomech_binding.m_active ? &anatomy_layers : nullptr;
                if (rig_preview_gpu.m_has_anatomical_layers || !biomech_binding.m_active || anatomy_layers.m_skin_mode != 0) {
                    pbr_renderer.drawAssetGpu(rig_preview_gpu, rig_preview.m_asset, rig_render_offset, true, filter);
                }
            }
            pbr_renderer.endShadowPass();
        }

        BeginTextureMode(viewport_rt);
        ClearBackground({24, 26, 32, 255});
        BeginMode3D(camera);
        vg::vg_drawEnvironmentSkyDome(env_settings, camera);
        if (use_pbr) {
            pbr_renderer.beginMainPass(camera, env_settings, pbr_cfg);
            if (static_level_active) {
                pbr_renderer.drawAssetGpu(static_level_gpu, static_level_asset, vg::VG_Vec3(0.0f), false);
            } else {
                pbr_renderer.drawGroundPlane(solver.m_ground_y_m);
            }
            pbr_renderer.drawRigidBodies(rigid_bodies, false, skip_bone_boxes);
            if (biomech_binding.m_active) {
                pbr_renderer.drawAnatomicalPhysicsExtras(
                    rigid_bodies, biomech_system, biomech_binding, anatomy_layers,
                    rig_preview_gpu.m_has_anatomical_layers, false
                );
            }
            if (rig_preview.m_active) {
                const vg::VG_AnatomyLayerSettings* filter = biomech_binding.m_active ? &anatomy_layers : nullptr;
                const float mus_heat = biomech_binding.m_active ? biomech_system.averageMuscleActivation() : 0.0f;
                if (rig_preview_gpu.m_has_anatomical_layers || !biomech_binding.m_active || anatomy_layers.m_skin_mode != 0) {
                    pbr_renderer.drawAssetGpu(rig_preview_gpu, rig_preview.m_asset, rig_render_offset, false, filter, mus_heat);
                }
                if (biomech_binding.m_active && anatomy_layers.m_skin_mode == 1) {
                    // Silueta translúcida X-Ray de la sub-malla cuyo material sea "skin"
                    const auto& m_idx = rig_preview.m_asset.m_mesh.m_indices;
                    const auto& m_pos = rig_preview.m_skinned_pos;
                    vg::VG_Size skin_start = 0;
                    vg::VG_Size skin_end = m_idx.size();
                    for (const vg::VG_SubMesh& sub : rig_preview.m_asset.m_mesh.m_submeshes) {
                        if (sub.m_material_index >= 0 &&
                            static_cast<vg::VG_Size>(sub.m_material_index) < rig_preview.m_asset.m_materials.size()) {
                            const std::string mn = vg::detail::toLowerCopy(
                                rig_preview.m_asset.m_materials[static_cast<vg::VG_Size>(sub.m_material_index)].m_name
                            );
                            if (mn.find("skin") != std::string::npos) {
                                skin_start = sub.m_index_offset;
                                skin_end = sub.m_index_offset + sub.m_index_count;
                                break;
                            }
                        }
                    }
                    if (skin_start == 0 && skin_end == m_idx.size() && !rig_preview.m_asset.m_mesh.m_submeshes.empty()) {
                        skin_start = rig_preview.m_asset.m_mesh.m_submeshes[0].m_index_offset;
                        skin_end = skin_start + rig_preview.m_asset.m_mesh.m_submeshes[0].m_index_count;
                    }
                    const Color xray_col{165, 220, 250, 52};
                    for (vg::VG_Size ti = skin_start; ti + 2 < skin_end && ti + 2 < m_idx.size(); ti += 3) {
                        const vg::VG_Index i0 = m_idx[ti];
                        const vg::VG_Index i1 = m_idx[ti + 1];
                        const vg::VG_Index i2 = m_idx[ti + 2];
                        if (i0 < m_pos.size() && i1 < m_pos.size() && i2 < m_pos.size()) {
                            const Vector3 v0 = vg::vg_toRaylib(m_pos[i0] + rig_render_offset);
                            const Vector3 v1 = vg::vg_toRaylib(m_pos[i1] + rig_render_offset);
                            const Vector3 v2 = vg::vg_toRaylib(m_pos[i2] + rig_render_offset);
                            DrawLine3D(v0, v1, xray_col);
                            DrawLine3D(v1, v2, xray_col);
                        }
                    }
                }
            }
            if (!seq_exporting && show_biomech_overlay && !biomech_system.empty()) {
                vg::vg_drawBiomechOverlay(rigid_bodies, biomech_system);
            }
            if (static_level_active && show_bvh_bounds) {
                for (const vg::VG_BvhNode& node : static_level_bvh.m_nodes) {
                    if (!node.isLeaf()) continue;
                    const vg::VG_Vec3 c = 0.5f * (node.m_min + node.m_max);
                    const vg::VG_Vec3 s = node.m_max - node.m_min;
                    DrawCubeWiresV(vg::vg_toRaylib(c), vg::vg_toRaylib(s), Color{60, 220, 140, 140});
                }
            }
            if (rig_preview.m_active && rig_preview.m_show_bones &&
                !rig_preview.m_asset.m_armature.empty() &&
                rig_preview.m_global_pose.size() == rig_preview.m_asset.m_armature.boneCount()) {
                for (vg::VG_Size i = 0; i < rig_preview.m_asset.m_armature.boneCount(); ++i) {
                    const vg::VG_Bone& bone = rig_preview.m_asset.m_armature.m_bones[i];
                    const vg::VG_Vec3 head = vg::VG_Vec3(rig_preview.m_global_pose[i][3]) + rig_render_offset;
                    const bool is_sel = (static_cast<vg::VG_SignedIndex>(i) == rig_preview.m_selected_bone);
                    DrawSphere(vg::vg_toRaylib(head), is_sel ? 0.042f : 0.028f, is_sel ? YELLOW : Color{40, 235, 255, 255});
                    if (bone.m_parent_bone >= 0 && static_cast<vg::VG_Size>(bone.m_parent_bone) < rig_preview.m_global_pose.size()) {
                        const vg::VG_Vec3 phead = vg::VG_Vec3(rig_preview.m_global_pose[static_cast<vg::VG_Size>(bone.m_parent_bone)][3]) + rig_render_offset;
                        DrawLine3D(vg::vg_toRaylib(phead), vg::vg_toRaylib(head), is_sel ? YELLOW : Color{255, 195, 60, 255});
                    }
                }
            }
            if (!seq_exporting) {
                vg::vg_drawGridAndAxes(12, 1.0f);
                if (show_cam_track && !cam_track.empty()) {
                    vg::vg_drawCameraTrackPath(cam_track);
                }
            }
        } else {
            if (static_level_active) {
                vg::vg_drawStaticLevel(static_level_asset, env_settings, show_bvh_bounds, &static_level_bvh);
            }
            if (!seq_exporting) {
                vg::vg_drawGridAndAxes(12, 1.0f);
                if (show_cam_track && !cam_track.empty()) {
                    vg::vg_drawCameraTrackPath(cam_track);
                }
            }
            vg::vg_drawRigidBodies(rigid_bodies, solid_shading);
            if (rig_preview.m_active) {
                vg::vg_drawGlbAssetPreview(
                    rig_preview.m_asset,
                    rig_preview.m_skinned_pos,
                    rig_preview.m_skinned_nrm,
                    rig_preview.m_global_pose,
                    rig_render_offset,
                    rig_preview.m_show_bones,
                    rig_preview.m_selected_bone
                );
            }
            if (!seq_exporting && show_biomech_overlay && !biomech_system.empty()) {
                vg::vg_drawBiomechOverlay(rigid_bodies, biomech_system);
            }
        }
        if (show_flexbodies) {
            vg::vg_drawFlexbodies(scene.m_flexbodies);
        }
        const vg::VG_Entity* sel_draw = scene.findEntity(scene.m_selected_id);
        const bool skel_edit_active =
            skeleton_edit_mode &&
            !is_playing &&
            sel_draw != nullptr &&
            sel_draw->m_particle_count > 0 &&
            (sel_draw->m_particle_begin + sel_draw->m_particle_count) <= particles.size();
        if (show_beams_nodes || skel_edit_active) {
            if (!show_flexbodies || scene.m_flexbodies.empty()) {
                vg::vg_drawSurfaceTriangles(particles, solver);
            }
            vg::vg_drawDistanceConstraints(particles, solver);
            vg::vg_drawParticles(particles, solver, false);
        }
        if (skel_edit_active) {
            if (selected_node_idx >= static_cast<vg::VG_SignedIndex>(sel_draw->m_particle_begin) &&
                selected_node_idx < static_cast<vg::VG_SignedIndex>(sel_draw->m_particle_begin + sel_draw->m_particle_count)) {
                DrawSphere(
                    vg::vg_toRaylib(particles.m_positions[static_cast<vg::VG_Size>(selected_node_idx)]),
                    solver.m_particle_radius_m * 1.6f,
                    YELLOW
                );
            }
            if (connect_node_a >= static_cast<vg::VG_SignedIndex>(sel_draw->m_particle_begin) &&
                connect_node_a < static_cast<vg::VG_SignedIndex>(sel_draw->m_particle_begin + sel_draw->m_particle_count)) {
                DrawSphere(
                    vg::vg_toRaylib(particles.m_positions[static_cast<vg::VG_Size>(connect_node_a)]),
                    solver.m_particle_radius_m * 1.75f,
                    SKYBLUE
                );
            }
        }

        // Resaltar entidad seleccionada de forma discreta (caja wireframe ajustada en lugar de esfera gigante)
        if (const vg::VG_Entity* sel = scene.findEntity(scene.m_selected_id)) {
            const Color sel_col{255, 220, 90, 175};
            if (sel->m_rigid_index >= 0 && static_cast<vg::VG_Size>(sel->m_rigid_index) < rigid_bodies.size()) {
                const vg::VG_Size r_idx = static_cast<vg::VG_Size>(sel->m_rigid_index);
                const vg::VG_Vec3 he = rigid_bodies.m_half_extents[r_idx] + vg::VG_Vec3(0.02f);
                const vg::VG_Vec3 lc[8] = {
                    {-he.x, -he.y, -he.z}, { he.x, -he.y, -he.z},
                    {-he.x,  he.y, -he.z}, { he.x,  he.y, -he.z},
                    {-he.x, -he.y,  he.z}, { he.x, -he.y,  he.z},
                    {-he.x,  he.y,  he.z}, { he.x,  he.y,  he.z}
                };
                constexpr int box_edges[12][2] = {
                    {0,1},{1,3},{3,2},{2,0},{4,5},{5,7},{7,6},{6,4},{0,4},{1,5},{2,6},{3,7}
                };
                Vector3 wc[8];
                for (int c = 0; c < 8; ++c) {
                    wc[c] = vg::vg_toRaylib(rigid_bodies.m_positions[r_idx] + rigid_bodies.m_orientations[r_idx] * lc[c]);
                }
                for (const auto& ed : box_edges) {
                    DrawLine3D(wc[ed[0]], wc[ed[1]], sel_col);
                }
            } else if (sel->m_particle_count > 0 && (sel->m_particle_begin + sel->m_particle_count) <= particles.size()) {
                vg::VG_Vec3 mn = particles.m_positions[sel->m_particle_begin];
                vg::VG_Vec3 mx = mn;
                for (vg::VG_Index i = 1; i < sel->m_particle_count; ++i) {
                    const vg::VG_Vec3 p = particles.m_positions[sel->m_particle_begin + i];
                    mn = glm::min(mn, p);
                    mx = glm::max(mx, p);
                }
                mn -= vg::VG_Vec3(0.05f);
                mx += vg::VG_Vec3(0.05f);
                const vg::VG_Vec3 center = 0.5f * (mn + mx);
                const vg::VG_Vec3 size = mx - mn;
                DrawCubeWiresV(vg::vg_toRaylib(center), vg::vg_toRaylib(size), sel_col);
            }
        }
        if (grabbed_part_idx >= 0 && static_cast<vg::VG_Size>(grabbed_part_idx) < particles.size()) {
            const Vector3 gp = vg::vg_toRaylib(particles.m_positions[static_cast<vg::VG_Size>(grabbed_part_idx)]);
            const Vector3 tp = vg::vg_toRaylib(grab_target_pos);
            DrawLine3D(gp, tp, ORANGE);
            DrawSphere(tp, solver.m_particle_radius_m * 0.7f, YELLOW);
            DrawSphereWires(gp, solver.m_particle_radius_m * 1.5f, 8, 8, ORANGE);
        }
        for (const PinnedNode& pn : pinned_nodes) {
            if (pn.m_idx < particles.size()) {
                const Vector3 pp = vg::vg_toRaylib(particles.m_positions[pn.m_idx]);
                const float s = solver.m_particle_radius_m * 1.7f;
                DrawCube(pp, s, s, s, Color{240, 60, 220, 255});
            }
        }
        EndMode3D();
        EndTextureMode();

        if (seq_exporting) {
            Image shot = LoadImageFromTexture(viewport_rt.texture);
            ImageFlipVertical(&shot);
            char frame_file[256];
            std::snprintf(frame_file, sizeof(frame_file), "%s/frame_%04d.png", seq_export_dir.c_str(), seq_export_frame);
            ExportImage(shot, frame_file);
            UnloadImage(shot);
            ++seq_export_frame;
            if (seq_export_frame >= seq_export_total) {
                seq_exporting = false;
                cam_status_msg = "Secuencia HQ exportada (" + std::to_string(seq_export_total) + " frames) en " + seq_export_dir;
            }
        }

        BeginDrawing();
        ClearBackground({18, 20, 24, 255});

        rlImGuiBegin();
        ImGuizmo::BeginFrame();

        // Barra superior estilo Unity
        if (ImGui::BeginMainMenuBar()) {
            if (ImGui::BeginMenu("File")) {
                if (ImGui::MenuItem("Save Scene (assets/scene.json)")) {
                    std::filesystem::create_directories("assets");
                    vg::vg_saveSceneJson("assets/scene.json", scene, particles, rigid_bodies);
                }
                if (ImGui::MenuItem("Load Scene (assets/scene.json)")) {
                    resetGrab();
                    clearBiomechAndRigState();
                    vg::vg_loadSceneJson("assets/scene.json", scene, particles, solver, rigid_bodies);
                    physics_steps = 0;
                }
                ImGui::Separator();
                if (ImGui::MenuItem("Load Crash Test (BeamNG)")) {
                    resetGrab();
                    clearBiomechAndRigState();
                    is_playing = false;
                    has_play_snapshot = false;
                    buildCrashTestScene(scene, particles, solver, rigid_bodies);
                    physics_steps = 0;
                }
                if (ImGui::MenuItem("Load Flexbody Crash Test (Car)")) {
                    resetGrab();
                    clearBiomechAndRigState();
                    pinned_nodes.clear();
                    is_playing = false;
                    has_play_snapshot = false;
                    show_beams_nodes = false;
                    buildFlexbodyCrashScene(scene, particles, solver, rigid_bodies);
                    physics_steps = 0;
                }
                if (ImGui::MenuItem("Load Car vs Car Crash (BeamNG)")) {
                    resetGrab();
                    clearBiomechAndRigState();
                    pinned_nodes.clear();
                    is_playing = false;
                    has_play_snapshot = false;
                    show_beams_nodes = false;
                    drive_mode = false;
                    buildCarVsCarCrashScene(scene, particles, solver, rigid_bodies);
                    physics_steps = 0;
                }
                if (ImGui::MenuItem("Load BeamNG Arena (Drivable)")) {
                    resetGrab();
                    clearBiomechAndRigState();
                    pinned_nodes.clear();
                    skeleton_edit_mode = false;
                    connect_node_a = -1;
                    show_beams_nodes = false;
                    buildBeamNGArenaScene(scene, particles, solver, rigid_bodies);
                    if (const vg::VG_Entity* car = scene.findEntity(scene.m_selected_id)) {
                        vg::vg_initVehicleDrive(vehicle_drive, car->m_id, car->m_particle_begin, car->m_particle_count, particles);
                    }
                    capturePlaySnapshot();
                    drive_mode = true;
                    follow_camera = true;
                    is_playing = true;
                    physics_steps = 0;
                }
                if (ImGui::MenuItem("Load Anatomical Human (Bones/Muscles/Tendons/Ligaments)")) {
                    loadAnatomicalHumanShowcase();
                }
                if (ImGui::MenuItem("Reset Scene")) {
                    resetGrab();
                    clearBiomechAndRigState();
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
            if (ImGui::Button("Anatomical Human")) {
                loadAnatomicalHumanShowcase();
            }
            if (ImGui::Button("Controls / Keybindings")) {
                open_controls_modal = true;
                controls_status_msg.clear();
            }
            ImGui::Separator();
            if (ImGui::Button(is_playing ? "Pause" : "Play")) {
                if (!is_playing && !has_play_snapshot) {
                    capturePlaySnapshot();
                }
                is_playing = !is_playing;
                if (is_playing) {
                    skeleton_edit_mode = false;
                    connect_node_a = -1;
                }
            }
            if (ImGui::Button("Stop/Restore")) {
                is_playing = false;
                if (has_play_snapshot) {
                    restorePlaySnapshot();
                    has_play_snapshot = false;
                }
            }
            if (ImGui::Button("Step")) {
                timeline_events.evaluate(timeline_sim_sec, rigid_bodies, biomech_binding, active_ragdoll, solver.m_gravity);
                const vg::VG_Real sub_dt = fixed_dt_sec / static_cast<vg::VG_Real>(substeps);
                for (vg::VG_Index s = 0; s < substeps; ++s) {
                    if (drive_mode && vehicle_drive.m_entity_id == scene.m_selected_id) {
                        vg::vg_stepVehicleDrive(vehicle_drive, particles, vg::VG_VehicleInput{}, solver.m_ground_y_m, sub_dt,
                            static_level_active ? &static_level_bvh : nullptr);
                    }
                    if (active_ragdoll.m_active && biomech_binding.m_active) {
                        active_ragdoll.step(
                            rigid_bodies, biomech_system, biomech_binding, solver.m_ground_y_m,
                            static_level_active ? &static_level_bvh : nullptr, sub_dt, solver.m_gravity
                        );
                    }
                    solver.step(particles, sub_dt, 1);
                    vg::vg_stepRigidBodiesWithConstraints(
                        rigid_bodies, solver.m_gravity, solver.m_ground_y_m, sub_dt, 1,
                        [&](vg::VG_RigidBodySystem& rb, vg::VG_Real h) {
                            if (active_ragdoll.m_active && biomech_binding.m_active) {
                                active_ragdoll.solvePoseMotorsXPBD(rb, biomech_binding, h);
                            }
                            if (!biomech_system.empty()) {
                                biomech_system.solve(rb, h);
                            }
                        }
                    );
                    if (static_level_active) {
                        vg::vg_solveRigidBodiesVsStaticBvh(rigid_bodies, static_level_bvh);
                    }
                    vg::vg_solveRigidParticleCollisions(rigid_bodies, particles, solver.m_particle_radius_m, 0.45f, sub_dt);
                }
                timeline_sim_sec += fixed_dt_sec;
                ++physics_steps;
            }
            if (ImGui::Button("Reset")) {
                resetGrab();
                clearBiomechAndRigState();
                is_playing = false;
                has_play_snapshot = false;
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
            if (ImGui::Button("Captura [F10]")) {
                trigger_single_shot = true;
            }
            ImGui::Separator();
            if (ImGui::SmallButton(gizmo_op == ImGuizmo::TRANSLATE ? "[Move W]" : "Move W")) {
                gizmo_op = ImGuizmo::TRANSLATE;
            }
            if (ImGui::SmallButton(gizmo_op == ImGuizmo::ROTATE ? "[Rot E]" : "Rot E")) {
                gizmo_op = ImGuizmo::ROTATE;
            }
            if (ImGui::SmallButton(gizmo_op == ImGuizmo::SCALE ? "[Scale R]" : "Scale R")) {
                gizmo_op = ImGuizmo::SCALE;
            }
            if (capture_recorder.isRecording()) {
                ImGui::TextColored(ImVec4(1.0f, 0.35f, 0.35f, 1.0f), "  [REC]");
            }
            if (possess_active) {
                ImGui::TextColored(ImVec4(0.35f, 0.90f, 1.0f, 1.0f), "  [POSSESS: %s]", vg::vg_inputContextName(possess_context));
                ImGui::SameLine();
                if (ImGui::SmallButton("Exit [Esc]")) {
                    exitPossess();
                }
            } else {
                ImGui::TextColored(
                    is_playing ? ImVec4(0.45f, 0.95f, 0.55f, 1.0f) : ImVec4(0.95f, 0.80f, 0.35f, 1.0f),
                    is_playing ? "  [PLAY]" : "  [EDIT]"
                );
            }
            ImGui::Text("  |  Entities: %zu  |  Steps: %llu  |  FPS: %d",
                scene.m_entities.size(),
                static_cast<unsigned long long>(physics_steps),
                GetFPS());
            if (drive_mode) {
                ImGui::TextColored(ImVec4(0.45f, 0.90f, 1.0f, 1.0f), "  |  Speed: %.0f km/h [VG_InputMap]", vehicle_drive.m_last_speed_kmh);
            }
            ImGui::EndMainMenuBar();
        }

        if (open_controls_modal) {
            ImGui::OpenPopup("Controls / Keybindings");
            open_controls_modal = false;
        }
        if (ImGui::BeginPopupModal("Controls / Keybindings", nullptr, ImGuiWindowFlags_AlwaysAutoResize)) {
            if (rebinding_action >= 0) {
                ImGui::TextColored(
                    ImVec4(1.0f, 0.85f, 0.25f, 1.0f),
                    "Press any key for '%s' (%s)...  [Esc: Cancel | Backspace: Clear]",
                    vg::vg_inputActionLabel(static_cast<vg::VG_InputAction>(rebinding_action)),
                    rebinding_secondary ? "Secondary" : "Primary"
                );
            } else {
                ImGui::TextDisabled("Click a binding button and press a key. File: %s", input_config_path.string().c_str());
            }
            if (!controls_status_msg.empty()) {
                ImGui::TextColored(ImVec4(0.55f, 0.90f, 0.65f, 1.0f), "%s", controls_status_msg.c_str());
            }
            ImGui::Separator();

            if (ImGui::BeginTabBar("InputContextTabs")) {
                for (vg::VG_Size c = 0; c < vg::VG_INPUT_CONTEXT_COUNT; ++c) {
                    const auto ctx = static_cast<vg::VG_InputContext>(c);
                    if (ImGui::BeginTabItem(vg::vg_inputContextName(ctx))) {
                        if (ImGui::BeginTable("BindingsTable", 3, ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg | ImGuiTableFlags_SizingFixedFit)) {
                            ImGui::TableSetupColumn("Action");
                            ImGui::TableSetupColumn("Primary");
                            ImGui::TableSetupColumn("Secondary");
                            ImGui::TableHeadersRow();
                            for (vg::VG_Size a = 0; a < vg::VG_INPUT_ACTION_COUNT; ++a) {
                                const auto action = static_cast<vg::VG_InputAction>(a);
                                if (vg::vg_inputActionContext(action) != ctx) {
                                    continue;
                                }
                                const vg::VG_ActionBinding binding = input_map.getBinding(action);
                                ImGui::TableNextRow();
                                ImGui::TableNextColumn();
                                ImGui::TextUnformatted(vg::vg_inputActionLabel(action));

                                ImGui::TableNextColumn();
                                const bool waiting_p = (rebinding_action == static_cast<int>(a) && !rebinding_secondary);
                                std::string btn_p = waiting_p ? "[Press Key...]" : std::string(vg::vg_keyCodeName(binding.m_primary));
                                btn_p += "##p_" + std::to_string(a);
                                if (ImGui::Button(btn_p.c_str(), ImVec2(130.0f, 0.0f))) {
                                    rebinding_action = static_cast<int>(a);
                                    rebinding_secondary = false;
                                }

                                ImGui::TableNextColumn();
                                const bool waiting_s = (rebinding_action == static_cast<int>(a) && rebinding_secondary);
                                std::string btn_s = waiting_s ? "[Press Key...]" : std::string(vg::vg_keyCodeName(binding.m_secondary));
                                btn_s += "##s_" + std::to_string(a);
                                if (ImGui::Button(btn_s.c_str(), ImVec2(130.0f, 0.0f))) {
                                    rebinding_action = static_cast<int>(a);
                                    rebinding_secondary = true;
                                }
                            }
                            ImGui::EndTable();
                        }
                        ImGui::EndTabItem();
                    }
                }
                ImGui::EndTabBar();
            }

            ImGui::Separator();
            if (ImGui::Button("Save")) {
                if (input_map.saveToJson(input_config_path)) {
                    controls_status_msg = "Saved to config/input_bindings.json";
                } else {
                    controls_status_msg = "ERROR: Failed to save config/input_bindings.json";
                }
            }
            ImGui::SameLine();
            if (ImGui::Button("Reload")) {
                if (input_map.loadFromJson(input_config_path)) {
                    controls_status_msg = "Loaded from config/input_bindings.json";
                } else {
                    controls_status_msg = "File missing/invalid; restored defaults.";
                }
                rebinding_action = -1;
            }
            ImGui::SameLine();
            if (ImGui::Button("Reset Defaults")) {
                input_map.resetToDefaults();
                rebinding_action = -1;
                controls_status_msg = "Restored default bindings.";
            }
            ImGui::SameLine();
            if (ImGui::Button("Close")) {
                rebinding_action = -1;
                ImGui::CloseCurrentPopup();
            }
            ImGui::EndPopup();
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
            if (ImGui::Button("+ Beam Frame")) {
                char name[64];
                std::snprintf(name, sizeof(name), "BeamFrame_%d", spawn_counter++);
                const vg::VG_Vec3 spawn_pos = findSpawnPosition(-0.5f, 1.2f, 0.0f, 1.6f);
                const vg::VG_Index id = scene.addBeamFrame(
                    particles,
                    solver,
                    name,
                    spawn_pos,
                    {1.80f, 0.70f, 0.90f},
                    3, 2, 2,
                    vg::vg_materialCrashMetal()
                );
                scene.m_selected_id = id;
            }
            ImGui::SameLine();
            if (ImGui::Button("+ Skeleton")) {
                char name[64];
                std::snprintf(name, sizeof(name), "Skeleton_%d", spawn_counter++);
                const vg::VG_Vec3 spawn_pos = findSpawnPosition(0.0f, 1.0f, 0.0f, 1.2f);
                const vg::VG_Index id = scene.addEmptySkeleton(
                    particles,
                    solver,
                    name,
                    spawn_pos,
                    vg::vg_materialCrashMetal()
                );
                scene.m_selected_id = id;
                skeleton_edit_mode = true;
                skel_tool = 0;
                selected_node_idx = -1;
                connect_node_a = -1;
            }
            if (ImGui::Button("+ Ramp")) {
                char name[64];
                std::snprintf(name, sizeof(name), "Ramp_%d", spawn_counter++);
                const vg::VG_Vec3 spawn_pos = findSpawnPosition(2.0f, 0.25f, 0.0f, 2.0f);
                const vg::VG_Index id = scene.addRigidBox(
                    rigid_bodies,
                    name,
                    spawn_pos,
                    {2.2f, 0.18f, 1.3f},
                    vg::vg_materialStatic(),
                    glm::angleAxis(glm::radians(14.0f), vg::VG_Vec3(0.0f, 0.0f, 1.0f))
                );
                scene.m_selected_id = id;
            }
            ImGui::Separator();

            vg::VG_Index pending_delete_id = vg::VG_INVALID_ENTITY_ID;
            if (!io.WantTextInput && !mg_is_focused && IsKeyPressed(KEY_DELETE) && scene.m_selected_id != vg::VG_INVALID_ENTITY_ID) {
                pending_delete_id = scene.m_selected_id;
            }
            for (const vg::VG_Entity& e : scene.m_entities) {
                if (e.m_parent_id == vg::VG_INVALID_ENTITY_ID) {
                    drawHierarchyNode(scene, e.m_id, pending_delete_id);
                }
            }
            if (pending_delete_id != vg::VG_INVALID_ENTITY_ID) {
                resetGrab();
                pinned_nodes.clear();
                if (vehicle_drive.m_entity_id == pending_delete_id) {
                    vehicle_drive = vg::VG_VehicleDriveState{};
                    drive_mode = false;
                }
                vg::VG_SignedIndex rem_rb = -1;
                if (scene.removeEntity(pending_delete_id, particles, solver, rigid_bodies, &rem_rb)) {
                    if (rem_rb >= 0 && biomech_binding.m_active) {
                        for (vg::VG_Index& b_rb : biomech_binding.m_bone_to_rigid) {
                            if (static_cast<vg::VG_SignedIndex>(b_rb) > rem_rb) --b_rb;
                        }
                        for (auto& j : biomech_system.m_joints) {
                            if (static_cast<vg::VG_SignedIndex>(j.m_body_a) > rem_rb) --j.m_body_a;
                            if (static_cast<vg::VG_SignedIndex>(j.m_body_b) > rem_rb) --j.m_body_b;
                        }
                        for (auto& l : biomech_system.m_ligaments) {
                            if (static_cast<vg::VG_SignedIndex>(l.m_body_a) > rem_rb) --l.m_body_a;
                            if (static_cast<vg::VG_SignedIndex>(l.m_body_b) > rem_rb) --l.m_body_b;
                        }
                        for (auto& t : biomech_system.m_tendons) {
                            if (static_cast<vg::VG_SignedIndex>(t.m_body_a) > rem_rb) --t.m_body_a;
                            if (static_cast<vg::VG_SignedIndex>(t.m_body_b) > rem_rb) --t.m_body_b;
                        }
                        for (auto& m : biomech_system.m_muscles) {
                            if (static_cast<vg::VG_SignedIndex>(m.m_body_a) > rem_rb) --m.m_body_a;
                            if (static_cast<vg::VG_SignedIndex>(m.m_body_b) > rem_rb) --m.m_body_b;
                        }
                    }
                    has_play_snapshot = false;
                }
            }
            if (rig_preview.m_active) {
                ImGui::Separator();
                const std::string rig_disp_name = !rig_preview.m_asset.m_armature.m_name.empty()
                    ? rig_preview.m_asset.m_armature.m_name
                    : std::filesystem::path(rig_preview.m_asset.m_source_path).filename().string();
                ImGui::TextColored(ImVec4(0.45f, 0.90f, 1.0f, 1.0f), "[Rig] %s",
                    rig_disp_name.empty() ? "Character" : rig_disp_name.c_str());
                ImGui::SameLine(std::max(10.0f, ImGui::GetContentRegionMax().x - 22.0f));
                if (ImGui::SmallButton("x##DelRig")) {
                    resetGrab();
                    if (biomech_binding.m_active) {
                        removeGroupedBoneRigids(biomech_binding.m_no_collide_group);
                    }
                    clearBiomechAndRigState();
                    has_play_snapshot = false;
                }
                if (biomech_binding.m_active) {
                    ImGui::TextDisabled("  %zu bones | %zu muscles",
                        biomech_binding.m_bone_to_rigid.size(), biomech_system.m_muscles.size());
                }
            }
            if (static_level_active) {
                ImGui::TextColored(ImVec4(0.55f, 0.95f, 0.65f, 1.0f), "[BVH] Static Level (%zu tris)",
                    static_level_bvh.triangleCount());
                ImGui::SameLine(std::max(10.0f, ImGui::GetContentRegionMax().x - 22.0f));
                if (ImGui::SmallButton("x##DelLevel")) {
                    unloadStaticLevel();
                }
            }
        }
        ImGui::End();

        // Panel Inspector completo estilo Unity (Transform, Flags, Presets, Material y Solver)
        if (ImGui::Begin("Inspector")) {
            ImGui::PushItemWidth(-FLT_MIN);
            if (vg::VG_Entity* sel = scene.findEntity(scene.m_selected_id)) {
                char name_buf[128];
                std::snprintf(name_buf, sizeof(name_buf), "%s", sel->m_name.c_str());
                ImGui::TextDisabled("Name");
                if (ImGui::InputText("##Name", name_buf, sizeof(name_buf))) {
                    sel->m_name = name_buf;
                }

                const bool is_rigid = (sel->m_rigid_index >= 0 && static_cast<vg::VG_Size>(sel->m_rigid_index) < rigid_bodies.size());
                const bool is_soft = (sel->m_particle_count > 0);
                const bool is_static_body = (!is_soft && sel->m_descriptor.m_material.m_mass_kg <= 0.0f);
                ImGui::TextDisabled("ID: %u  |  Type: %s", sel->m_id, is_soft ? "SoftBody" : (is_static_body ? "Static" : "RigidBody"));
                if (!is_static_body || is_soft) {
                    const bool is_this_possessed = possess_active && possess_entity_id == sel->m_id;
                    if (is_this_possessed) {
                        if (ImGui::Button("Exit Possess [Esc]", ImVec2(-FLT_MIN, 0.0f))) {
                            exitPossess();
                        }
                    } else {
                        std::string lname = sel->m_name;
                        std::transform(lname.begin(), lname.end(), lname.begin(), [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
                        const bool looks_like_vehicle = is_soft && (
                            lname.find("car") != std::string::npos ||
                            lname.find("vehic") != std::string::npos ||
                            lname.find("auto") != std::string::npos ||
                            lname.find("coche") != std::string::npos ||
                            lname.find("truck") != std::string::npos ||
                            lname.find("buggy") != std::string::npos ||
                            (drive_mode && vehicle_drive.m_entity_id == sel->m_id)
                        );
                        if (ImGui::Button(looks_like_vehicle ? "Possess Vehicle" : "Possess", ImVec2(-FLT_MIN, 0.0f))) {
                            enterPossess(looks_like_vehicle ? vg::VG_InputContext::Vehicle : vg::VG_InputContext::Object, sel->m_id);
                        }
                        if (is_soft && !looks_like_vehicle) {
                            if (ImGui::SmallButton("Possess as Vehicle")) {
                                enterPossess(vg::VG_InputContext::Vehicle, sel->m_id);
                            }
                        }
                    }
                }
                ImGui::Separator();

                // --- Transform ---
                if (ImGui::CollapsingHeader("Transform", ImGuiTreeNodeFlags_DefaultOpen)) {
                    vg::VG_Vec3 pos = scene.getEntityPosition(*sel, particles, rigid_bodies);
                    vg::VG_Vec3 new_pos = pos;
                    ImGui::TextDisabled("Position (X / Y / Z)");
                    if (ImGui::DragFloat3("##TransformPos", &new_pos.x, 0.05f)) {
                        const vg::VG_Vec3 delta = new_pos - pos;
                        if (is_rigid) {
                            const vg::VG_Size r_idx = static_cast<vg::VG_Size>(sel->m_rigid_index);
                            rigid_bodies.wakeIsland(static_cast<vg::VG_Index>(r_idx));
                            rigid_bodies.m_positions[r_idx] = new_pos;
                            rigid_bodies.m_prev_positions[r_idx] = new_pos;
                        } else if (is_soft) {
                            for (vg::VG_Index i = 0; i < sel->m_particle_count; ++i) {
                                const vg::VG_Size p_idx = sel->m_particle_begin + i;
                                particles.m_positions[p_idx] += delta;
                                particles.m_prev_positions[p_idx] += delta;
                            }
                        }
                    }

                    if (is_rigid) {
                        const vg::VG_Size r_idx = static_cast<vg::VG_Size>(sel->m_rigid_index);
                        vg::VG_Vec3 he = rigid_bodies.m_half_extents[r_idx];
                        ImGui::TextDisabled("Half Extents (X / Y / Z)");
                        if (ImGui::DragFloat3("##HalfExtents", &he.x, 0.02f, 0.1f, 5.0f)) {
                            rigid_bodies.m_half_extents[r_idx] = glm::max(he, vg::VG_Vec3(0.05f));
                            sel->m_initial_half_extents = rigid_bodies.m_half_extents[r_idx];
                            const vg::VG_Real mass = (rigid_bodies.m_inv_masses[r_idx] > 0.0f) ? (1.0f / rigid_bodies.m_inv_masses[r_idx]) : 0.0f;
                            rigid_bodies.m_inv_inertias[r_idx] = vg::VG_RigidBodySystem::computeBoxInvInertia(mass, rigid_bodies.m_half_extents[r_idx]);
                            rigid_bodies.wakeBody(static_cast<vg::VG_Index>(r_idx));
                        }
                    }
                }

                // --- Physics Flags & State ---
                if (ImGui::CollapsingHeader("Behavior & Flags", ImGuiTreeNodeFlags_DefaultOpen)) {
                    auto flagCheckbox = [&](const char* label, vg::VG_BodyFlags flag) {
                        bool val = sel->m_descriptor.hasFlag(flag);
                        if (ImGui::Checkbox(label, &val)) {
                            sel->m_descriptor.setFlag(flag, val);
                        }
                    };
                    flagCheckbox("Gravity", vg::VG_BODY_FLAG_GRAVITY);
                    flagCheckbox("Can Sleep", vg::VG_BODY_FLAG_CAN_SLEEP);
                    flagCheckbox("Wake With Island", vg::VG_BODY_FLAG_WAKE_WITH_ISLAND);
                    flagCheckbox("Pickable", vg::VG_BODY_FLAG_PICKABLE);

                    if (is_rigid) {
                        const vg::VG_Size r_idx = static_cast<vg::VG_Size>(sel->m_rigid_index);
                        const bool sleeping = (rigid_bodies.m_is_sleeping[r_idx] != 0);
                        ImGui::Text("State: %s", sleeping ? "SLEEPING" : "AWAKE");
                        ImGui::SameLine();
                        if (ImGui::Button(sleeping ? "Wake Up" : "Sleep Now")) {
                            if (sleeping) {
                                rigid_bodies.wakeIsland(static_cast<vg::VG_Index>(r_idx));
                            } else {
                                rigid_bodies.m_is_sleeping[r_idx] = 1;
                                rigid_bodies.m_linear_velocities[r_idx] = vg::VG_Vec3(0.0f);
                                rigid_bodies.m_angular_velocities[r_idx] = vg::VG_Vec3(0.0f);
                            }
                        }
                    }
                }

                // --- Material Presets & Tuning ---
                if (ImGui::CollapsingHeader("Material (XPBD)", ImGuiTreeNodeFlags_DefaultOpen)) {
                    auto applyEntityMaterial = [&]() {
                        vg::VG_BodyMaterial& m = sel->m_descriptor.m_material;
                        if (is_rigid) {
                            const vg::VG_Size r_idx = static_cast<vg::VG_Size>(sel->m_rigid_index);
                            if (m.m_mass_kg > 0.0f) {
                                rigid_bodies.m_inv_masses[r_idx] = 1.0f / m.m_mass_kg;
                                const vg::VG_Vec3 sz = rigid_bodies.m_half_extents[r_idx] * 2.0f;
                                const vg::VG_Real f = m.m_mass_kg / 12.0f;
                                rigid_bodies.m_inv_inertias[r_idx] = vg::VG_Vec3(
                                    1.0f / (f * (sz.y * sz.y + sz.z * sz.z)),
                                    1.0f / (f * (sz.x * sz.x + sz.z * sz.z)),
                                    1.0f / (f * (sz.x * sz.x + sz.y * sz.y))
                                );
                                sel->m_descriptor.m_type = vg::VG_BodyType::RigidBody;
                            } else {
                                rigid_bodies.m_inv_masses[r_idx] = 0.0f;
                                rigid_bodies.m_inv_inertias[r_idx] = vg::VG_Vec3(0.0f);
                                rigid_bodies.m_linear_velocities[r_idx] = vg::VG_Vec3(0.0f);
                                rigid_bodies.m_angular_velocities[r_idx] = vg::VG_Vec3(0.0f);
                                sel->m_descriptor.m_type = vg::VG_BodyType::Static;
                            }
                            rigid_bodies.wakeBody(static_cast<vg::VG_Index>(r_idx));
                        } else if (is_soft) {
                            const vg::VG_Real inv_m = (m.m_mass_kg > 0.0f) ? (static_cast<vg::VG_Real>(sel->m_particle_count) / m.m_mass_kg) : 0.0f;
                            for (vg::VG_Index i = 0; i < sel->m_particle_count; ++i) {
                                const vg::VG_Size p_idx = sel->m_particle_begin + i;
                                particles.m_inv_masses[p_idx] = inv_m;
                                particles.m_frictions[p_idx] = m.m_dynamic_friction * 0.06f;
                            }
                            for (vg::VG_Index i = 0; i < sel->m_dist_count; ++i) {
                                vg::VG_DistanceConstraint& dc = solver.m_distance_constraints[sel->m_dist_begin + i];
                                dc.m_compliance = m.m_distance_compliance;
                                dc.m_yield_strain = m.m_yield_strain;
                                dc.m_plasticity_rate = m.m_plasticity_rate;
                                dc.m_max_plastic_strain = m.m_max_plastic_strain;
                                dc.m_break_strain = m.m_break_strain;
                            }
                            for (vg::VG_Index i = 0; i < sel->m_vol_count; ++i) {
                                solver.m_volume_constraints[sel->m_vol_begin + i].m_compliance = m.m_volume_compliance;
                            }
                        }
                    };

                    if (ImGui::Button("Jelly"))  { sel->m_descriptor.m_material = vg::vg_materialJelly();  applyEntityMaterial(); }
                    ImGui::SameLine();
                    if (ImGui::Button("Rubber")) { sel->m_descriptor.m_material = vg::vg_materialRubber(); applyEntityMaterial(); }
                    ImGui::SameLine();
                    if (ImGui::Button("Wood"))   { sel->m_descriptor.m_material = vg::vg_materialWood();   applyEntityMaterial(); }
                    ImGui::SameLine();
                    if (ImGui::Button("Metal"))  { sel->m_descriptor.m_material = vg::vg_materialMetal();  applyEntityMaterial(); }
                    if (ImGui::Button("Crash Metal")) { sel->m_descriptor.m_material = vg::vg_materialCrashMetal(); applyEntityMaterial(); }
                    if (is_rigid) {
                        ImGui::SameLine();
                        if (ImGui::Button("Static")) { sel->m_descriptor.m_material = vg::vg_materialStatic(); applyEntityMaterial(); }
                    }

                    vg::VG_BodyMaterial& m = sel->m_descriptor.m_material;
                    bool changed = false;
                    ImGui::TextDisabled("Mass (kg)");
                    changed |= ImGui::DragFloat("##MassKg", &m.m_mass_kg, 0.1f, 0.0f, 100.0f, "%.2f");
                    if (is_soft) {
                        ImGui::TextDisabled("Dist Compliance");
                        changed |= ImGui::DragFloat("##DistComp", &m.m_distance_compliance, 0.00005f, 0.0f, 0.02f, "%.6f");
                        ImGui::TextDisabled("Vol Compliance");
                        changed |= ImGui::DragFloat("##VolComp", &m.m_volume_compliance, 0.00001f, 0.0f, 0.01f, "%.6f");
                        ImGui::TextDisabled("Yield Strain (0 = elastic)");
                        changed |= ImGui::SliderFloat("##YieldStrain", &m.m_yield_strain, 0.0f, 0.30f, "%.3f");
                        ImGui::TextDisabled("Plasticity Rate");
                        changed |= ImGui::SliderFloat("##PlasticityRate", &m.m_plasticity_rate, 0.0f, 1.0f, "%.2f");
                        ImGui::TextDisabled("Break Strain (0 = unbreakable)");
                        changed |= ImGui::SliderFloat("##BreakStrain", &m.m_break_strain, 0.0f, 1.0f, "%.2f");

                        vg::VG_Index intact = 0;
                        vg::VG_Index broken = 0;
                        vg::VG_Real max_dent = 0.0f;
                        for (vg::VG_Index i = 0; i < sel->m_dist_count; ++i) {
                            const vg::VG_DistanceConstraint& dc = solver.m_distance_constraints[sel->m_dist_begin + i];
                            if (dc.m_broken != 0) {
                                ++broken;
                            } else {
                                ++intact;
                                if (dc.m_initial_rest_length_m > 1e-6f) {
                                    const vg::VG_Real p = std::abs(dc.m_rest_length_m - dc.m_initial_rest_length_m) / dc.m_initial_rest_length_m;
                                    max_dent = std::max(max_dent, p);
                                }
                            }
                        }
                        ImGui::TextWrapped("Beams: %u intact / %u broken  |  Max Dent: %.1f%%", intact, broken, max_dent * 100.0f);
                        if (ImGui::Button("Save .vgskel")) {
                            std::filesystem::create_directories("assets");
                            std::string slug = sel->m_name;
                            for (char& ch : slug) {
                                if (ch == ' ') ch = '_';
                                else if (ch >= 'A' && ch <= 'Z') ch = static_cast<char>(ch - 'A' + 'a');
                            }
                            if (slug.empty()) slug = "skeleton";
                            const vg::VG_Skeleton exported = vg::vg_extractSkeletonFromEntity(
                                sel->m_name,
                                sel->m_mesh_path,
                                particles,
                                solver,
                                sel->m_particle_begin,
                                sel->m_particle_count,
                                sel->m_dist_begin,
                                sel->m_dist_count,
                                sel->m_body_id
                            );
                            vg::vg_saveSkeletonJson("assets/" + slug + ".vgskel", exported);
                        }
                    }
                    ImGui::TextDisabled("Restitution");
                    changed |= ImGui::SliderFloat("##Restitution", &m.m_restitution, 0.0f, 1.0f);
                    ImGui::TextDisabled("Static Friction");
                    changed |= ImGui::SliderFloat("##StaticFriction", &m.m_static_friction, 0.0f, 1.5f);
                    ImGui::TextDisabled("Dynamic Friction");
                    changed |= ImGui::SliderFloat("##DynamicFriction", &m.m_dynamic_friction, 0.0f, 1.5f);
                    if (changed) {
                        applyEntityMaterial();
                    }
                    if (ImGui::Button("Save Prefab")) {
                        vg::VG_Prefab pf = vg::vg_makePrefabFromEntity(*sel);
                        if (pf.m_kind == vg::VG_PrefabKind::Skeleton && pf.m_skeleton_path.empty()) {
                            pf.m_skeleton_path = "assets/prefabs/" + prefabSlug(pf.m_name) + ".vgskel";
                            const vg::VG_Skeleton exported = vg::vg_extractSkeletonFromEntity(
                                sel->m_name, sel->m_mesh_path, particles, solver,
                                sel->m_particle_begin, sel->m_particle_count,
                                sel->m_dist_begin, sel->m_dist_count, sel->m_body_id
                            );
                            std::filesystem::create_directories("assets/prefabs");
                            vg::vg_saveSkeletonJson(pf.m_skeleton_path, exported);
                        }
                        savePrefabToAssets(pf);
                    }
                }

                // --- Skeleton Editor (Node-Beam) ---
                if (is_soft && ImGui::CollapsingHeader("Skeleton Editor (Node-Beam)", ImGuiTreeNodeFlags_DefaultOpen)) {
                    if (ImGui::Checkbox("Edit Skeleton", &skeleton_edit_mode)) {
                        if (skeleton_edit_mode && is_playing) {
                            is_playing = false;
                        }
                        connect_node_a = -1;
                    }
                    if (skeleton_edit_mode) {
                        if (ImGui::SmallButton(skel_tool == 0 ? "[Select/Move]" : "Select/Move")) { skel_tool = 0; connect_node_a = -1; }
                        ImGui::SameLine();
                        if (ImGui::SmallButton(skel_tool == 1 ? "[Add Node]" : "Add Node")) { skel_tool = 1; connect_node_a = -1; }
                        if (ImGui::SmallButton(skel_tool == 2 ? "[Connect]" : "Connect")) { skel_tool = 2; connect_node_a = -1; }
                        ImGui::SameLine();
                        if (ImGui::SmallButton(skel_tool == 3 ? "[Delete Beam]" : "Delete Beam")) { skel_tool = 3; connect_node_a = -1; }

                        if (selected_node_idx >= static_cast<vg::VG_SignedIndex>(sel->m_particle_begin) &&
                            selected_node_idx < static_cast<vg::VG_SignedIndex>(sel->m_particle_begin + sel->m_particle_count)) {
                            const vg::VG_Size n_idx = static_cast<vg::VG_Size>(selected_node_idx);
                            vg::VG_Vec3 np = particles.m_positions[n_idx];
                            ImGui::TextDisabled("Node #%d Pos", static_cast<int>(n_idx - sel->m_particle_begin));
                            if (ImGui::DragFloat3("##SkelNodePos", &np.x, 0.02f)) {
                                particles.m_positions[n_idx] = np;
                                particles.m_prev_positions[n_idx] = np;
                                particles.m_velocities[n_idx] = vg::VG_Vec3(0.0f);
                                for (vg::VG_Index i = 0; i < sel->m_dist_count; ++i) {
                                    vg::VG_DistanceConstraint& dc = solver.m_distance_constraints[sel->m_dist_begin + i];
                                    if (dc.m_idx_a == n_idx || dc.m_idx_b == n_idx) {
                                        const vg::VG_Real nl = glm::length(particles.m_positions[dc.m_idx_a] - particles.m_positions[dc.m_idx_b]);
                                        dc.m_rest_length_m = nl;
                                        dc.m_initial_rest_length_m = nl;
                                        dc.m_broken = 0;
                                    }
                                }
                            }
                            vg::VG_Real n_mass = (particles.m_inv_masses[n_idx] > 0.0f) ? (1.0f / particles.m_inv_masses[n_idx]) : 0.0f;
                            ImGui::TextDisabled("Node Mass (0 = pinned)");
                            if (ImGui::DragFloat("##SkelNodeMass", &n_mass, 0.05f, 0.0f, 50.0f, "%.2f")) {
                                particles.m_inv_masses[n_idx] = (n_mass > 0.0f) ? (1.0f / n_mass) : 0.0f;
                            }
                        } else {
                            ImGui::TextWrapped("Haz clic en un nodo del Viewport para editarlo.");
                        }
                    }
                    if (sel->m_flexbody_index >= 0) {
                        if (ImGui::Button("Re-bind Flexbody")) {
                            scene.rebindEntityFlexbody(sel->m_id, particles);
                        }
                    }
                }

                // --- Impulse / Launch ---
                if (ImGui::CollapsingHeader("Impulse / Launch", ImGuiTreeNodeFlags_DefaultOpen)) {
                    ImGui::TextDisabled("Launch Speed (m/s)");
                    ImGui::DragFloat("##LaunchSpeed", &launch_speed_mps, 0.25f, 0.5f, 60.0f, "%.1f");
                    auto applyLaunch = [&](vg::VG_Real vx) {
                        if (is_rigid) {
                            const vg::VG_Size r_idx = static_cast<vg::VG_Size>(sel->m_rigid_index);
                            if (rigid_bodies.m_inv_masses[r_idx] > 0.0f) {
                                rigid_bodies.wakeIsland(static_cast<vg::VG_Index>(r_idx));
                                rigid_bodies.m_linear_velocities[r_idx] = vg::VG_Vec3(vx, 0.0f, 0.0f);
                            }
                        } else if (is_soft) {
                            for (vg::VG_Index i = 0; i < sel->m_particle_count; ++i) {
                                const vg::VG_Size p_idx = sel->m_particle_begin + i;
                                if (particles.m_inv_masses[p_idx] > 0.0f) {
                                    particles.m_velocities[p_idx] = vg::VG_Vec3(vx, 0.0f, 0.0f);
                                }
                            }
                        }
                    };
                    if (ImGui::Button("Launch +X")) { applyLaunch(launch_speed_mps); }
                    ImGui::SameLine();
                    if (ImGui::Button("Launch -X")) { applyLaunch(-launch_speed_mps); }
                }
                ImGui::Separator();
            } else {
                ImGui::TextWrapped("Selecciona una entidad en Hierarchy o Viewport.");
                ImGui::Separator();
            }

            if (ImGui::CollapsingHeader("Global Solver", ImGuiTreeNodeFlags_DefaultOpen)) {
                ImGui::TextDisabled("Gravity Y");
                ImGui::DragFloat("##GravityY", &solver.m_gravity.y, 0.1f, -30.0f, 30.0f);
                ImGui::TextDisabled("Damping");
                ImGui::DragFloat("##Damping", &solver.m_damping, 0.0001f, 0.90f, 1.0f, "%.4f");
                ImGui::TextDisabled("Particle Radius");
                ImGui::DragFloat("##ParticleRadius", &solver.m_particle_radius_m, 0.005f, 0.02f, 0.30f);
                ImGui::Checkbox("Sphere Collisions", &solver.m_enable_sphere_collisions);
                ImGui::Checkbox("Solid Flat Shading", &solid_shading);
                ImGui::Checkbox("Show Flexbodies", &show_flexbodies);
                ImGui::Checkbox("Show Beams / Nodes", &show_beams_nodes);
                ImGui::Checkbox("Drive Selected Car (VG_InputMap)", &drive_mode);
                ImGui::Checkbox("Follow Camera", &follow_camera);
                ImGui::TextDisabled("Node Grab Strength (Play, [P] pin)");
                ImGui::SliderFloat("##NodeGrabStr", &node_grab_stiffness, 0.05f, 1.0f, "%.2f");
                if (!pinned_nodes.empty()) {
                    char unpin_label[64];
                    std::snprintf(unpin_label, sizeof(unpin_label), "Unpin All (%zu)", pinned_nodes.size());
                    if (ImGui::Button(unpin_label)) {
                        unpinAllNodes();
                    }
                }
                ImGui::Text("step(): %.3f ms", solver.m_last_step_ms);
            }
            if (ImGui::CollapsingHeader("Environment & PBR Lighting")) {
                ImGui::Checkbox("PBR Cook-Torrance + ACES", &pbr_cfg.m_enabled);
                ImGui::Checkbox("Soft Shadows (2048 PCF)", &pbr_cfg.m_shadows_enabled);
                ImGui::Checkbox("Draw Sky Dome", &env_settings.m_draw_sky_dome);
                if (ImGui::SmallButton("Daylight")) {
                    env_settings = vg::vg_envDaylight();
                    sun_azimuth_deg = 42.0f;
                    sun_elevation_deg = 52.0f;
                }
                ImGui::SameLine();
                if (ImGui::SmallButton("Sunset")) {
                    env_settings = vg::vg_envSunset();
                    sun_azimuth_deg = 32.0f;
                    sun_elevation_deg = 16.0f;
                }
                ImGui::SameLine();
                if (ImGui::SmallButton("Night")) {
                    env_settings = vg::vg_envNightStudio();
                    sun_azimuth_deg = 132.0f;
                    sun_elevation_deg = 58.0f;
                }
                bool sun_moved = false;
                ImGui::TextDisabled("Sun Azimuth (deg)");
                sun_moved |= ImGui::SliderFloat("##SunAzimuth", &sun_azimuth_deg, -180.0f, 180.0f, "%.0f deg");
                ImGui::TextDisabled("Sun Elevation (deg)");
                sun_moved |= ImGui::SliderFloat("##SunElevation", &sun_elevation_deg, 6.0f, 85.0f, "%.0f deg");
                if (sun_moved) {
                    updateSunFromAngles(env_settings);
                }
                ImGui::TextDisabled("Sun Intensity");
                ImGui::SliderFloat("##SunIntensity", &env_settings.m_sun_intensity, 0.2f, 2.5f, "%.2f");
                ImGui::TextDisabled("Exposure (ACES)");
                ImGui::SliderFloat("##ExposureACES", &pbr_cfg.m_exposure, 0.4f, 2.4f, "%.2f");
                ImGui::TextDisabled("Normal Map Depth");
                ImGui::SliderFloat("##NormalDepth", &pbr_cfg.m_normal_strength, 0.0f, 2.0f, "%.2f");
                ImGui::TextDisabled("Subsurface Scattering (SSS)");
                ImGui::SliderFloat("##SubsurfaceSSS", &pbr_cfg.m_sss_strength, 0.0f, 2.0f, "%.2f");
                ImGui::TextDisabled("Studio Rim Light");
                ImGui::SliderFloat("##StudioRim", &pbr_cfg.m_rim_strength, 0.0f, 1.0f, "%.2f");
                ImGui::TextDisabled("Ambient Sky IBL");
                ImGui::SliderFloat("##AmbientIBL", &pbr_cfg.m_ambient_strength, 0.05f, 1.5f, "%.2f");
                ImGui::TextDisabled("Sky Zenith Color");
                ImGui::ColorEdit3("##SkyZenith", &env_settings.m_sky_zenith_rgb.x);
                ImGui::TextDisabled("Sky Horizon Color");
                ImGui::ColorEdit3("##SkyHorizon", &env_settings.m_sky_horizon_rgb.x);
                ImGui::Checkbox("Warm Fill Point Light", &pbr_cfg.m_point_light_enabled);
                if (pbr_cfg.m_point_light_enabled) {
                    ImGui::TextDisabled("Point Light Position");
                    ImGui::DragFloat3("##PointLightPos", &pbr_cfg.m_point_light_pos.x, 0.1f);
                    ImGui::TextDisabled("Point Light Intensity");
                    ImGui::SliderFloat("##PointIntensity", &pbr_cfg.m_point_light_intensity, 0.0f, 40.0f, "%.1f");
                }
                ImGui::Separator();
                if (static_level_active) {
                    ImGui::TextWrapped("Level: %s", static_level_asset.m_source_path.c_str());
                    ImGui::Text("BVH Tris: %zu | Nodes: %zu", static_level_bvh.triangleCount(), static_level_bvh.nodeCount());
                    ImGui::Checkbox("Show BVH Leaf Bounds", &show_bvh_bounds);
                    if (ImGui::Button("Unload Static Level")) {
                        unloadStaticLevel();
                    }
                } else {
                    ImGui::TextDisabled("No static level loaded");
                    if (ImGui::Button("Load Demo Arena Level")) {
                        loadStaticLevel("assets/demo_arena_level.glb");
                    }
                }
                if (!rig_preview.m_active) {
                    if (ImGui::Button("Load Anatomical Human (Full 3D)")) {
                        loadAnatomicalHumanShowcase();
                    }
                }
            }
            if (rig_preview.m_active && ImGui::CollapsingHeader("Blender GLB Rig & PBR", ImGuiTreeNodeFlags_DefaultOpen)) {
                ImGui::TextWrapped("Asset: %s", rig_preview.m_asset.m_source_path.c_str());
                ImGui::TextWrapped("Verts: %zu | Tris: %zu | Submeshes: %zu",
                    rig_preview.m_asset.m_mesh.m_positions.size(),
                    rig_preview.m_asset.m_mesh.m_indices.size() / 3,
                    rig_preview.m_asset.m_mesh.m_submeshes.size());
                ImGui::TextWrapped("Bones: %zu | Mats: %zu | Imgs: %zu",
                    rig_preview.m_asset.m_armature.boneCount(),
                    rig_preview.m_asset.m_materials.size(),
                    rig_preview.m_asset.m_images.size());
                ImGui::Checkbox("Show Armature Bones", &rig_preview.m_show_bones);
                ImGui::TextDisabled("Preview Offset");
                ImGui::DragFloat3("##RigOffset", &rig_preview.m_offset.x, 0.05f);
                if (ImGui::Button("Save Rig Prefab")) {
                    vg::VG_Prefab pf;
                    pf.m_kind = vg::VG_PrefabKind::CharacterRig;
                    pf.m_name = std::filesystem::path(rig_preview.m_asset.m_source_path).stem().string();
                    if (pf.m_name.empty()) pf.m_name = "Character";
                    pf.m_mesh_path = rig_preview.m_asset.m_source_path;
                    pf.m_input_context = vg::VG_InputContext::OnFoot;
                    pf.m_ragdoll_behavior = active_ragdoll.m_behavior;
                    pf.m_walk_speed_mps = active_ragdoll.m_walk_speed_mps;
                    pf.m_motor_strength = active_ragdoll.m_motor_strength;
                    savePrefabToAssets(pf);
                }

                if (rig_preview.m_asset.hasArmature()) {
                    ImGui::Separator();
                    ImGui::TextDisabled("Select Bone (Test FK + Skinning)");
                    if (ImGui::BeginListBox("##RigBones", ImVec2(-FLT_MIN, 110.0f))) {
                        for (vg::VG_Size b = 0; b < rig_preview.m_asset.m_armature.boneCount(); ++b) {
                            const auto& bone = rig_preview.m_asset.m_armature.m_bones[b];
                            const bool is_sel = (static_cast<vg::VG_SignedIndex>(b) == rig_preview.m_selected_bone);
                            char label[128];
                            std::snprintf(label, sizeof(label), "[%zu] %s (len %.2fm)", b, bone.m_name.c_str(), bone.m_length_m);
                            if (ImGui::Selectable(label, is_sel)) {
                                rig_preview.m_selected_bone = static_cast<vg::VG_SignedIndex>(b);
                                rig_preview.m_bone_rot_z_deg = 0.0f;
                                rig_preview.m_bone_rot_x_deg = 0.0f;
                                rig_preview.updateSkinning(rig_preview_gpu);
                            }
                        }
                        ImGui::EndListBox();
                    }
                    bool pose_changed = false;
                    ImGui::TextDisabled("Bone Rot Z (deg)");
                    pose_changed |= ImGui::SliderFloat("##BoneRotZ", &rig_preview.m_bone_rot_z_deg, -135.0f, 135.0f);
                    ImGui::TextDisabled("Bone Rot X (deg)");
                    pose_changed |= ImGui::SliderFloat("##BoneRotX", &rig_preview.m_bone_rot_x_deg, -135.0f, 135.0f);
                    if (pose_changed) {
                        rig_preview.updateSkinning(rig_preview_gpu);
                    }
                    if (ImGui::Button("Reset Pose")) {
                        rig_preview.m_bone_rot_z_deg = 0.0f;
                        rig_preview.m_bone_rot_x_deg = 0.0f;
                        if (biomech_binding.m_active && active_ragdoll.m_active) {
                            for (vg::VG_Size bi = 0; bi < biomech_binding.m_bone_to_rigid.size() && bi < active_ragdoll.m_rest_orientations.size(); ++bi) {
                                const vg::VG_Index rb = biomech_binding.m_bone_to_rigid[bi];
                                if (rb < rigid_bodies.size()) {
                                    rigid_bodies.m_orientations[rb] = active_ragdoll.m_rest_orientations[bi];
                                    rigid_bodies.m_prev_orientations[rb] = active_ragdoll.m_rest_orientations[bi];
                                    rigid_bodies.m_angular_velocities[rb] = vg::VG_Vec3(0.0f);
                                }
                            }
                        }
                        rig_preview.updateSkinning(rig_preview_gpu);
                    }
                    ImGui::SameLine();
                    if (biomech_binding.m_active && ImGui::Button("Capture Pose -> Graph")) {
                        capturePoseToMotionState(0);
                    }
                }
                if (ImGui::Button("Close Rig Preview")) {
                    if (biomech_binding.m_active) {
                        removeGroupedBoneRigids(biomech_binding.m_no_collide_group);
                    }
                    rig_preview.m_active = false;
                    rig_preview_gpu.unload();
                    biomech_system.clear();
                    biomech_binding.clear();
                    biomech_flesh.clear();
                    active_ragdoll.clear();
                    demo_muscle_wave = false;
                }
                if (rig_preview.m_asset.hasArmature()) {
                    ImGui::Separator();
                    ImGui::TextWrapped("XPBD Biomechanics (Bones, Muscles, Tendons & Ligaments)");
                    ImGui::TextWrapped("Bones: %zu | Joints: %zu | Ligaments: %zu",
                        biomech_binding.m_bone_to_rigid.size(),
                        biomech_system.m_joints.size(),
                        biomech_system.m_ligaments.size());
                    ImGui::TextWrapped("Muscles: %zu | Dedicated Tendons: %zu",
                        biomech_system.m_muscles.size(),
                        biomech_system.m_tendons.size());
                    ImGui::TextDisabled("Skin Layer");
                    ImGui::Combo("##SkinLayer", &anatomy_layers.m_skin_mode, "Hidden (Ecorche)\0X-Ray Wireframe\0Solid PBR Skin\0");
                    ImGui::Checkbox("3D Ivory Bones", &anatomy_layers.m_show_bones);
                    ImGui::Checkbox("3D Volumetric Muscles", &anatomy_layers.m_show_muscles);
                    ImGui::Checkbox("3D Collagen Tendons", &anatomy_layers.m_show_tendons);
                    ImGui::Checkbox("3D Joint Ligaments", &anatomy_layers.m_show_ligaments);
                    ImGui::Checkbox("Show XPBD Physics Fibers", &anatomy_layers.m_show_physics_fibers);
                    ImGui::Checkbox("Debug Lines Overlay", &show_biomech_overlay);
                    ImGui::Checkbox("Show Bone Hitboxes", &show_biomech_hitboxes);
                    ImGui::Checkbox("Auto Demo Flex Wave (in Play)", &demo_muscle_wave);
                    ImGui::Checkbox("Soft Tissue / Flesh Simulation", &biomech_flesh.m_enabled);
                    if (biomech_flesh.m_enabled) {
                        ImGui::TextDisabled("Flesh Stiffness");
                        ImGui::SliderFloat("##FleshStiffness", &biomech_flesh.m_stiffness, 60.0f, 500.0f, "%.0f");
                        ImGui::TextDisabled("Muscle Bulge (m)");
                        ImGui::SliderFloat("##MuscleBulge", &biomech_flesh.m_bulge_amplitude_m, 0.0f, 0.03f, "%.3f");
                    }
                    if (ImGui::Button("Spawn Biomech Ragdoll")) {
                        if (biomech_binding.m_active) {
                            removeGroupedBoneRigids(biomech_binding.m_no_collide_group);
                        }
                        biomech_system.clear();
                        biomech_binding.clear();
                        const vg::VG_Vec3 spawn_pos = rig_preview.m_offset + vg::VG_Vec3(0.0f, 0.05f, 0.0f);
                        vg::vg_buildBiomechRigFromArmature(
                            rig_preview.m_asset.m_armature,
                            rigid_bodies,
                            biomech_system,
                            biomech_binding,
                            spawn_pos,
                            1
                        );
                        biomech_binding.syncGlobalPoseFromRigids(rigid_bodies, rig_preview.m_global_pose);
                        rig_preview.m_asset.m_armature.computeSkinMatrices(rig_preview.m_global_pose, rig_preview.m_skin_mats);
                        vg::vg_skinMeshCpu(rig_preview.m_asset.m_mesh, rig_preview.m_skin_mats, rig_preview.m_skinned_pos, rig_preview.m_skinned_nrm);
                        biomech_flesh.initFromMesh(rig_preview.m_asset.m_mesh, rig_preview.m_asset.m_armature, rig_preview.m_skinned_pos);
                        active_ragdoll.init(rigid_bodies, biomech_binding);
                        active_ragdoll.m_behavior = vg::VG_RagdollBehavior::StandBalance;
                        has_play_snapshot = false;
                    }
                    if (biomech_binding.m_active) {
                        ImGui::SameLine();
                        if (ImGui::Button("Push Chest")) {
                            const vg::VG_Size chest_bone = (active_ragdoll.m_chest_bone >= 0)
                                ? static_cast<vg::VG_Size>(active_ragdoll.m_chest_bone)
                                : std::min<vg::VG_Size>(2, biomech_binding.m_bone_to_rigid.size() - 1);
                            const vg::VG_Index rb_idx = biomech_binding.m_bone_to_rigid[chest_bone];
                            if (rb_idx < rigid_bodies.size()) {
                                rigid_bodies.wakeAll();
                                const vg::VG_Vec3 imp(3.8f, 0.4f, 1.5f);
                                rigid_bodies.m_linear_velocities[rb_idx] += imp;
                                if (active_ragdoll.m_pelvis_bone >= 0 &&
                                    static_cast<vg::VG_Size>(active_ragdoll.m_pelvis_bone) < biomech_binding.m_bone_to_rigid.size()) {
                                    const vg::VG_Index prb = biomech_binding.m_bone_to_rigid[static_cast<vg::VG_Size>(active_ragdoll.m_pelvis_bone)];
                                    if (prb < rigid_bodies.size()) {
                                        rigid_bodies.m_linear_velocities[prb] += imp * 0.45f;
                                    }
                                }
                                active_ragdoll.m_balance_health = std::max(0.0f, active_ragdoll.m_balance_health - 0.55f);
                            }
                        }

                        if (active_ragdoll.m_active) {
                            ImGui::Separator();
                            ImGui::TextDisabled("Active Ragdoll (Euphoria Balance & Gait)");
                            const bool possessing_char = (possess_active && possess_context == vg::VG_InputContext::OnFoot);
                            if (possessing_char) {
                                if (ImGui::Button("Exit Possess [Esc]", ImVec2(-FLT_MIN, 0.0f))) {
                                    exitPossess();
                                }
                            } else if (ImGui::Button("Possess Character", ImVec2(-FLT_MIN, 0.0f))) {
                                enterPossess(vg::VG_InputContext::OnFoot, vg::VG_INVALID_ENTITY_ID);
                            }
                            int beh_idx = static_cast<int>(active_ragdoll.m_behavior);
                            if (ImGui::Combo("##RagdollBehavior", &beh_idx, "Passive (Limp)\0Stand & Balance\0Walk Cycle\0Impact Brace\0")) {
                                active_ragdoll.m_behavior = static_cast<vg::VG_RagdollBehavior>(beh_idx);
                                if (active_ragdoll.m_behavior != vg::VG_RagdollBehavior::Passive) {
                                    rigid_bodies.wakeAll();
                                }
                            }
                            ImGui::TextDisabled("Balance Integrity");
                            ImGui::ProgressBar(active_ragdoll.m_balance_health, ImVec2(-FLT_MIN, 0.0f));
                            ImGui::TextDisabled("Motor Strength");
                            ImGui::SliderFloat("##MotorStrength", &active_ragdoll.m_motor_strength, 0.0f, 2.0f, "%.2f");
                            ImGui::TextDisabled("Walk Speed (m/s)");
                            ImGui::SliderFloat("##WalkSpeed", &active_ragdoll.m_walk_speed_mps, 0.3f, 2.4f, "%.2f");
                            float yaw_deg = glm::degrees(active_ragdoll.m_facing_yaw_rad);
                            ImGui::TextDisabled("Facing Heading (deg)");
                            if (ImGui::SliderFloat("##WalkYaw", &yaw_deg, -180.0f, 180.0f, "%.0f deg")) {
                                active_ragdoll.m_facing_yaw_rad = glm::radians(yaw_deg);
                            }
                            ImGui::Checkbox("Auto Balance Recovery", &active_ragdoll.m_auto_recover);
                        }
                        if (!biomech_system.m_muscles.empty()) {
                            ImGui::TextDisabled("Active Muscle Presets");
                            if (ImGui::SmallButton("Relax")) biomech_system.relaxAllMuscles();
                            ImGui::SameLine();
                            if (ImGui::SmallButton("Core Brace")) {
                                biomech_system.relaxAllMuscles();
                                biomech_system.setMuscleActivationByKeyword("abdominals", 0.85f);
                                biomech_system.setMuscleActivationByKeyword("erector", 0.85f);
                                biomech_system.setMuscleActivationByKeyword("neck", 0.6f);
                                biomech_system.setMuscleActivationByKeyword("trapezius", 0.6f);
                            }
                            ImGui::SameLine();
                            if (ImGui::SmallButton("Flex Arms")) {
                                biomech_system.relaxAllMuscles();
                                biomech_system.setMuscleActivationByKeyword("biceps", 1.0f);
                                biomech_system.setMuscleActivationByKeyword("deltoid", 0.75f);
                            }
                            if (ImGui::SmallButton("Bend Knees")) {
                                biomech_system.relaxAllMuscles();
                                biomech_system.setMuscleActivationByKeyword("hamstring", 0.95f);
                                biomech_system.setMuscleActivationByKeyword("hipflexor", 0.65f);
                            }
                            ImGui::SameLine();
                            if (ImGui::SmallButton("Full Tense")) {
                                biomech_system.setAllMuscleActivation(0.90f);
                            }
                            if (ImGui::BeginChild("MuscleSliders", ImVec2(-FLT_MIN, 150.0f), true)) {
                                ImGui::PushItemWidth(-FLT_MIN);
                                for (vg::VG_Size mi = 0; mi < biomech_system.m_muscles.size(); ++mi) {
                                    ImGui::PushID(static_cast<int>(mi) + 9100);
                                    ImGui::TextWrapped("%s", biomech_system.m_muscles[mi].m_name.c_str());
                                    ImGui::SliderFloat("##MusAct",
                                        &biomech_system.m_muscles[mi].m_activation, 0.0f, 1.0f, "%.2f");
                                    ImGui::PopID();
                                }
                                ImGui::PopItemWidth();
                            }
                            ImGui::EndChild();
                        }
                    }
                }
                if (!rig_preview.m_asset.m_materials.empty()) {
                    ImGui::Separator();
                    ImGui::TextDisabled("PBR Materials");
                    for (vg::VG_Size m = 0; m < rig_preview.m_asset.m_materials.size(); ++m) {
                        const auto& mat = rig_preview.m_asset.m_materials[m];
                        ImGui::ColorButton(mat.m_name.c_str(),
                            ImVec4(mat.m_base_color_factor.r, mat.m_base_color_factor.g, mat.m_base_color_factor.b, 1.0f),
                            ImGuiColorEditFlags_NoTooltip, ImVec2(14, 14));
                        ImGui::SameLine();
                        ImGui::TextWrapped("%s (M:%.2f R:%.2f)", mat.m_name.c_str(), mat.m_metallic_factor, mat.m_roughness_factor);
                    }
                }
            }
            ImGui::PopItemWidth();
        }
        ImGui::End();

        // Panel Assets real: escanea assets/imported/ y assets/ con soporte Drag & Drop (.glb/.gltf/.obj)
        if (ImGui::Begin("Assets")) {
            namespace fs = std::filesystem;
            if (ImGui::Button("Save assets/scene.json")) {
                fs::create_directories("assets");
                vg::vg_saveSceneJson("assets/scene.json", scene, particles, rigid_bodies);
                refreshAssetBrowserList();
            }
            ImGui::SameLine();
            if (ImGui::Button("Load assets/scene.json")) {
                resetGrab();
                clearBiomechAndRigState();
                vg::vg_loadSceneJson("assets/scene.json", scene, particles, solver, rigid_bodies);
                physics_steps = 0;
            }
            ImGui::SameLine();
            if (ImGui::Button("Import Asset...")) {
                show_asset_importer_window = true;
            }
            ImGui::SameLine();
            if (ImGui::Button("Refresh")) {
                refreshAssetBrowserList();
            }
            ImGui::SameLine();
            ImGui::Checkbox("Auto-Drop", &asset_import_auto_on_drop);
            if (ImGui::IsItemHovered()) {
                ImGui::SetTooltip("Si esta activo, soltar .glb/.gltf/.obj en la ventana importa directo a assets/imported/ con la escala/orientacion actual. Si no, abre el dialogo de ajustes.");
            }
            ImGui::SameLine();
            ImGui::TextDisabled("| Drag & Drop .glb / .gltf / .obj -> assets/imported/");

            if (!asset_import_status_msg.empty()) {
                const ImVec4 col = asset_import_status_ok
                    ? ImVec4(0.45f, 0.95f, 0.55f, 1.0f)
                    : ImVec4(0.98f, 0.45f, 0.40f, 1.0f);
                ImGui::TextColored(col, "%s", asset_import_status_msg.c_str());
            }
            ImGui::Separator();

            auto spawnPrefabAsset = [&](const std::string& rel) {
                vg::VG_Prefab pf;
                if (!vg::vg_loadPrefabJson(rel, pf)) {
                    asset_import_status_ok = false;
                    asset_import_status_msg = "Prefab invalido o corrupto: " + rel;
                    return;
                }
                if (pf.m_kind == vg::VG_PrefabKind::CharacterRig) {
                    loadCharacterRig(pf.m_mesh_path);
                    if (rig_preview.m_active && active_ragdoll.m_active) {
                        active_ragdoll.m_behavior = pf.m_ragdoll_behavior;
                        active_ragdoll.m_walk_speed_mps = pf.m_walk_speed_mps;
                        active_ragdoll.m_motor_strength = pf.m_motor_strength;
                    }
                    asset_import_status_ok = rig_preview.m_active;
                    asset_import_status_msg = rig_preview.m_active ? "Rig prefab instanciado: " + pf.m_name : "No se pudo cargar el rig: " + pf.m_mesh_path;
                    return;
                }
                resetGrab();
                const vg::VG_Index new_id = vg::vg_spawnPrefabInScene(pf, {0.0f, 1.5f, 0.0f}, scene, particles, solver, rigid_bodies);
                asset_import_status_ok = (new_id != vg::VG_INVALID_ENTITY_ID);
                asset_import_status_msg = asset_import_status_ok ? "Prefab instanciado: " + pf.m_name : "No se pudo instanciar prefab (assets faltantes): " + rel;
                if (asset_import_status_ok) scene.m_selected_id = new_id;
            };

            auto renderAssetRow = [&](const VG_EditorAssetEntry& item) {
                const std::string& ext = item.m_ext;
                const std::string& rel = item.m_rel_path;
                const std::string& fname = item.m_filename;

                ImGui::PushID(rel.c_str());
                if (item.m_is_prefab) {
                    ImGui::Text("[PREFAB] %s", fname.c_str());
                    ImGui::SameLine();
                    if (ImGui::SmallButton("Spawn")) {
                        spawnPrefabAsset(rel);
                    }
                } else if (ext == ".obj" || ext == ".glb" || ext == ".gltf") {
                    const char* badge = (ext == ".glb") ? "[GLB]" : ((ext == ".gltf") ? "[GLTF]" : "[OBJ]");
                    if (!last_imported_asset_path.empty() && rel == last_imported_asset_path) {
                        ImGui::TextColored(ImVec4(0.45f, 0.95f, 0.60f, 1.0f), "[NEW] %s %s", badge, fname.c_str());
                    } else {
                        ImGui::Text("%s %s", badge, fname.c_str());
                    }
                    ImGui::SameLine();
                    if (ImGui::SmallButton("Spawn")) {
                        spawnAssetInEditor(rel, fname, ext);
                    }
                    ImGui::SameLine();
                    if (ImGui::SmallButton("Flexbody")) {
                        vg::VG_ObjMesh mesh;
                        if (vg::vg_loadMesh(rel, mesh)) {
                            vg::VG_Skeleton skel = vg::vg_generateSkeletonFromObj(
                                mesh, 3, 2, 2, vg::vg_materialCrashMetal(), fname, rel
                            );
                            const vg::VG_Index new_id = scene.addSkeleton(
                                particles, solver, skel, {0.0f, 1.5f, 0.0f}, 1.0f, vg::VG_Vec3(0.0f), ""
                            );
                            scene.m_selected_id = new_id;
                        }
                    }
                    if (ext == ".glb" || ext == ".gltf") {
                        ImGui::SameLine();
                        if (ImGui::SmallButton("Rig")) {
                            loadCharacterRig(rel);
                        }
                        ImGui::SameLine();
                        if (ImGui::SmallButton("Level")) {
                            loadStaticLevel(rel);
                        }
                    }
                } else if (ext == ".vgskel") {
                    ImGui::Text("[SKEL] %s", fname.c_str());
                    ImGui::SameLine();
                    if (ImGui::SmallButton("Spawn")) {
                        vg::VG_Skeleton skel;
                        if (vg::vg_loadSkeletonJson(rel, skel)) {
                            const vg::VG_Index new_id = scene.addSkeleton(
                                particles, solver, skel, {0.0f, 1.2f, 0.0f}, 1.0f, vg::VG_Vec3(0.0f), rel
                            );
                            scene.m_selected_id = new_id;
                        }
                    }
                } else if (ext == ".json") {
                    if (item.m_is_clysm_companion) {
                        ImGui::TextDisabled("[CLYSM] %s (auto con Rig)", fname.c_str());
                    } else {
                        ImGui::Text("[SCENE] %s", fname.c_str());
                        ImGui::SameLine();
                        if (ImGui::SmallButton("Load")) {
                            resetGrab();
                            vg::vg_loadSceneJson(rel, scene, particles, solver, rigid_bodies);
                            physics_steps = 0;
                        }
                    }
                }
                ImGui::PopID();
            };

            vg::VG_Size imported_count = 0;
            vg::VG_Size builtin_count = 0;
            vg::VG_Size prefab_count = 0;
            for (const auto& item : asset_browser_entries) {
                if (item.m_is_prefab) ++prefab_count;
                else if (item.m_is_imported) ++imported_count;
                else ++builtin_count;
            }

            ImGui::TextColored(ImVec4(1.0f, 0.80f, 0.40f, 1.0f), "Prefabs (assets/prefabs/ — %zu)", prefab_count);
            for (const auto& item : asset_browser_entries) {
                if (item.m_is_prefab) renderAssetRow(item);
            }
            ImGui::Separator();

            if (imported_count > 0) {
                ImGui::TextColored(ImVec4(0.55f, 0.85f, 1.0f, 1.0f), "Imported (assets/imported/ — %zu)", imported_count);
                for (const auto& item : asset_browser_entries) {
                    if (item.m_is_imported && !item.m_is_prefab) renderAssetRow(item);
                }
                ImGui::Separator();
            }

            if (builtin_count > 0) {
                ImGui::TextDisabled("Built-in Assets (assets/ — %zu)", builtin_count);
                for (const auto& item : asset_browser_entries) {
                    if (!item.m_is_imported && !item.m_is_prefab) renderAssetRow(item);
                }
            } else if (imported_count == 0) {
                ImGui::TextDisabled("No hay assets en assets/ ni assets/imported/. Arrastra un .glb, .gltf u .obj.");
            }
        }
        ImGui::End();

        if (show_asset_importer_window) {
            ImGui::SetNextWindowSize(ImVec2(540.0f, 470.0f), ImGuiCond_FirstUseEver);
            if (ImGui::Begin("Asset Importer (Drag & Drop -> assets/imported/)", &show_asset_importer_window)) {
                ImGui::PushItemWidth(-FLT_MIN);

                if (!pending_import_files.empty()) {
                    ImGui::TextColored(ImVec4(0.45f, 0.92f, 0.65f, 1.0f), "Archivos listos para importar (%zu):", pending_import_files.size());
                    for (vg::VG_Size fi = 0; fi < std::min<vg::VG_Size>(pending_import_files.size(), 4u); ++fi) {
                        ImGui::BulletText("%s", pending_import_files[fi].c_str());
                    }
                    if (pending_import_files.size() > 4u) {
                        ImGui::TextDisabled("... y %zu archivo(s) mas.", pending_import_files.size() - 4u);
                    }
                } else {
                    ImGui::TextDisabled("Arrastra .glb / .gltf / .obj a la ventana o indica una ruta local:");
                }

                ImGui::TextDisabled("Ruta manual (.glb / .gltf / .obj)");
                if (ImGui::InputText("##ManualImportPath", manual_import_path_buf, sizeof(manual_import_path_buf))) {
                    const std::string typed(manual_import_path_buf);
                    if (!typed.empty() && std::filesystem::exists(typed)) {
                        pending_import_files = {typed};
                        vg::vg_probeImportAsset(typed, pending_import_probe);
                    }
                }

                if (pending_import_probe.m_success) {
                    const vg::VG_Vec3 raw_dim = pending_import_probe.dimensions();
                    const glm::mat3 r3(asset_import_opts.computeRotationMatrix());
                    const glm::mat3 abs_r3(
                        glm::abs(r3[0]),
                        glm::abs(r3[1]),
                        glm::abs(r3[2])
                    );
                    const vg::VG_Vec3 final_dim = (abs_r3 * raw_dim) * asset_import_opts.sanitizedScale();
                    ImGui::Separator();
                    ImGui::TextWrapped(
                        "Geometria: %zu verts | %zu tris | %zu bones | %zu mats",
                        pending_import_probe.m_vertex_count,
                        pending_import_probe.m_triangle_count,
                        pending_import_probe.m_bone_count,
                        pending_import_probe.m_material_count
                    );
                    ImGui::TextWrapped(
                        "Dimension original: %.3f x %.3f x %.3f  ->  Final (m): %.3f x %.3f x %.3f",
                        raw_dim.x, raw_dim.y, raw_dim.z,
                        final_dim.x, final_dim.y, final_dim.z
                    );
                } else if (!pending_import_probe.m_error_msg.empty()) {
                    ImGui::TextColored(ImVec4(0.98f, 0.45f, 0.40f, 1.0f), "%s", pending_import_probe.m_error_msg.c_str());
                }

                ImGui::Separator();
                ImGui::TextDisabled("Presets de Escala Uniforme");
                if (ImGui::SmallButton("1.0 (m / Blender)")) asset_import_opts.m_uniform_scale = 1.0f;
                ImGui::SameLine();
                if (ImGui::SmallButton("0.01 (cm -> m / Mixamo)")) asset_import_opts.m_uniform_scale = 0.01f;
                ImGui::SameLine();
                if (ImGui::SmallButton("0.1 (dm -> m)")) asset_import_opts.m_uniform_scale = 0.1f;
                ImGui::SameLine();
                if (ImGui::SmallButton("10.0")) asset_import_opts.m_uniform_scale = 10.0f;
                ImGui::SameLine();
                if (ImGui::SmallButton("100.0")) asset_import_opts.m_uniform_scale = 100.0f;

                ImGui::TextDisabled("Factor de escala uniforme");
                ImGui::DragFloat("##ImportUniformScale", &asset_import_opts.m_uniform_scale, 0.01f, 0.0001f, 1000.0f, "%.4f");

                ImGui::TextDisabled("Orientacion / Conversion de Eje Vertical");
                int axis_idx = static_cast<int>(asset_import_opts.m_up_axis);
                if (ImGui::Combo(
                        "##ImportUpAxis",
                        &axis_idx,
                        "Y-Up (Estandar glTF / Blender Export)\0Z-Up -> Y-Up (-90 deg X / OBJ crudo)\0Invertir Frente (+180 deg Y)\0Z-Up -> Y-Up + 180 deg Y\0")) {
                    asset_import_opts.m_up_axis = static_cast<vg::VG_AssetUpAxis>(axis_idx);
                }

                ImGui::TextDisabled("Rotacion adicional XYZ (grados)");
                ImGui::DragFloat3("##ImportExtraRot", &asset_import_opts.m_extra_rotation_deg.x, 1.0f, -360.0f, 360.0f, "%.1f deg");

                if (ImGui::SmallButton("Reset Escala y Orientacion")) {
                    asset_import_opts.m_uniform_scale = 1.0f;
                    asset_import_opts.m_up_axis = vg::VG_AssetUpAxis::YUpStandard;
                    asset_import_opts.m_extra_rotation_deg = vg::VG_Vec3(0.0f);
                    asset_import_opts.m_snap_to_ground = false;
                }

                ImGui::Separator();
                ImGui::Checkbox("Apoyar base en suelo (Y = 0)", &asset_import_opts.m_snap_to_ground);
                ImGui::Checkbox("Empaquetar .gltf externo como .glb binario", &asset_import_opts.m_pack_gltf_to_glb);
                ImGui::Checkbox("Sobrescribir si ya existe en assets/imported/", &asset_import_opts.m_overwrite_existing);
                ImGui::Checkbox("Spawnear automaticamente en la escena al importar", &asset_import_auto_spawn);
                ImGui::Checkbox("Auto-importar futuros Drag & Drop sin abrir este dialogo", &asset_import_auto_on_drop);

                ImGui::Separator();
                const bool has_target = !pending_import_files.empty() || manual_import_path_buf[0] != '\0';
                ImGui::BeginDisabled(!has_target);
                if (ImGui::Button("Importar a assets/imported/", ImVec2(260.0f, 0.0f))) {
                    std::vector<std::string> targets = pending_import_files;
                    if (targets.empty() && manual_import_path_buf[0] != '\0') {
                        targets.emplace_back(manual_import_path_buf);
                    }
                    executeAssetImportBatch(targets);
                    if (asset_import_status_ok) {
                        pending_import_files.clear();
                        pending_import_probe = vg::VG_AssetImportResult{};
                        show_asset_importer_window = false;
                    }
                }
                ImGui::EndDisabled();
                ImGui::SameLine();
                if (ImGui::Button("Cerrar", ImVec2(-FLT_MIN, 0.0f))) {
                    pending_import_files.clear();
                    show_asset_importer_window = false;
                }

                ImGui::PopItemWidth();
            }
            ImGui::End();
        }

        // Panel Timeline + Exportación de animaciones físicas para Clysm
        if (ImGui::Begin("Timeline")) {
            if (ImGui::Button(anim_recording ? "Stop Rec" : "Rec Keyframes")) {
                if (!anim_recording) {
                    anim_clip.clear();
                    anim_time_sec = 0.0f;
                    anim_cursor = 0;
                    anim_playing_back = false;
                    is_playing = true;
                    anim_recording = true;
                } else {
                    anim_recording = false;
                }
            }
            ImGui::SameLine();
            if (ImGui::Button(anim_playing_back ? "Stop Playback" : "Playback")) {
                if (anim_clip.frameCount() > 0) {
                    anim_recording = false;
                    anim_playing_back = !anim_playing_back;
                    if (anim_playing_back) {
                        is_playing = false;
                    }
                }
            }
            ImGui::SameLine();
            if (ImGui::Button("Clear Clip")) {
                anim_recording = false;
                anim_playing_back = false;
                anim_clip.clear();
                playback_flesh_deltas.clear();
                anim_cursor = 0;
                anim_time_sec = 0.0f;
            }
            ImGui::SameLine();
            ImGui::Checkbox("Flesh Deltas", &anim_record_flesh);
            if (ImGui::IsItemHovered()) {
                ImGui::SetTooltip("Graba los desplazamientos por vertice de VG_FleshLayer en cada frame (mayor uso de RAM y .jton).");
            }
            ImGui::SameLine();
                if (ImGui::Button("Import .jton...")) {
                    ImGui::OpenPopup("ImportJtonPopup");
                }
                if (ImGui::BeginPopup("ImportJtonPopup")) {
                    namespace fs = std::filesystem;
                    ImGui::TextDisabled("Selecciona un clip .jton en exports/");
                    ImGui::Separator();
                    bool found_any = false;
                    if (fs::exists("exports") && fs::is_directory("exports")) {
                        for (const auto& entry : fs::directory_iterator("exports")) {
                            if (!entry.is_regular_file()) continue;
                            const std::string ext = entry.path().extension().string();
                            if (ext != ".jton" && ext != ".json") continue;
                            found_any = true;
                            const std::string rel = entry.path().generic_string();
                            const std::string fname = entry.path().filename().string();
                            if (ImGui::Selectable(fname.c_str())) {
                                if (anim_clip.importJson(rel)) {
                                    anim_recording = false;
                                    anim_playing_back = false;
                                    is_playing = false;
                                    anim_cursor = 0;
                                    anim_clip.applyFrame(
                                        0, scene, particles, rigid_bodies,
                                        &biomech_binding, &biomech_system, &active_ragdoll, &playback_flesh_deltas
                                    );
                                    export_status_msg = "Importado: " + rel;
                                } else {
                                    export_status_msg = "Error al leer: " + rel;
                                }
                                ImGui::CloseCurrentPopup();
                            }
                        }
                    }
                    if (!found_any) {
                        ImGui::TextDisabled("No hay archivos .jton en exports/");
                    }
                    ImGui::EndPopup();
                }
            ImGui::SameLine();
            if (anim_clip.hasBiomechFrames()) {
                ImGui::Text("  |  Step: %llu  |  Frames: %zu  |  Biomech: %zu bones, %zu muscles",
                    static_cast<unsigned long long>(physics_steps),
                    anim_clip.frameCount(),
                    anim_clip.m_biomech_meta.m_bone_names.size(),
                    anim_clip.m_biomech_meta.m_muscle_names.size());
            } else {
                ImGui::Text("  |  Step: %llu  |  Frames: %zu",
                    static_cast<unsigned long long>(physics_steps),
                    anim_clip.frameCount());
            }

            if (anim_clip.frameCount() > 0) {
                const int32_t max_frame = static_cast<int32_t>(anim_clip.frameCount()) - 1;
                if (ImGui::SliderInt("Scrub Frame", &anim_cursor, 0, max_frame)) {
                    anim_recording = false;
                    anim_playing_back = false;
                    is_playing = false;
                    anim_clip.applyFrame(
                        static_cast<vg::VG_Size>(anim_cursor),
                        scene, particles, rigid_bodies,
                        &biomech_binding, &biomech_system, &active_ragdoll, &playback_flesh_deltas
                    );
                }

                const bool can_export_glb = rig_preview.m_active && rig_preview.m_asset.hasArmature() && anim_clip.hasBiomechFrames();
                ImGui::BeginDisabled(!can_export_glb);
                if (ImGui::Button("Export .glb (Animated)")) {
                    namespace fs = std::filesystem;
                    fs::create_directories("exports");
                    char path_buf[128];
                    for (int idx = 1; idx < 10000; ++idx) {
                        std::snprintf(path_buf, sizeof(path_buf), "exports/clysm_biomech_%03d.glb", idx);
                        if (!fs::exists(path_buf)) break;
                    }
                    if (vg::vg_exportBiomechGlb(path_buf, rig_preview.m_asset, anim_clip)) {
                        const auto kb = fs::file_size(path_buf) / 1024u;
                        export_status_msg = std::string("Exportado: ") + path_buf +
                            " (" + std::to_string(kb) + " KB, " +
                            std::to_string(rig_preview.m_asset.m_armature.boneCount()) + " bones, " +
                            std::to_string(anim_clip.biomechFrameCount()) + " frames)";
                    } else {
                        export_status_msg = "Error al exportar .glb biomecanico";
                    }
                }
                ImGui::EndDisabled();
                if (!can_export_glb && ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled)) {
                    ImGui::SetTooltip("Carga un personaje con Armature y graba al menos 1 frame biomecanico.");
                }
                ImGui::SameLine();
                if (ImGui::Button("Export .jton (Clysm)")) {
                    namespace fs = std::filesystem;
                    fs::create_directories("exports");
                    char path_buf[128];
                    for (int idx = 1; idx < 10000; ++idx) {
                        std::snprintf(path_buf, sizeof(path_buf), "exports/clysm_anim_%03d.jton", idx);
                        if (!fs::exists(path_buf)) break;
                    }
                    if (anim_clip.exportJson(path_buf, true, anim_record_flesh)) {
                        export_status_msg = std::string("Exportado: ") + path_buf;
                    }
                }
                ImGui::SameLine();
                if (ImGui::Button("Export CSV")) {
                    std::filesystem::create_directories("exports");
                    if (anim_clip.exportCsv("exports/clysm_anim.csv")) {
                        export_status_msg = "Exportado: exports/clysm_anim.csv";
                    }
                }
                if (!export_status_msg.empty()) {
                    ImGui::SameLine();
                    ImGui::TextColored(ImVec4(0.45f, 0.95f, 0.55f, 1.0f), "%s", export_status_msg.c_str());
                }
            } else {
                ImGui::TextDisabled("Pulsa 'Rec Keyframes' para grabar la simulacion en RAM.");
            }

            ImGui::Separator();
            ImGui::Text("Choreography Events (t=%.2fs | %zu events)", timeline_sim_sec, timeline_events.m_events.size());
            ImGui::SetNextItemWidth(75.0f);
            ImGui::DragFloat("Ev Time", &new_event_time_sec, 0.1f, 0.0f, 60.0f, "%.1fs");
            ImGui::SameLine();
            if (ImGui::SmallButton("+ Walk")) {
                timeline_events.addEvent({new_event_time_sec, vg::VG_TimelineEventType::RagdollBehavior, vg::VG_Vec3(0.0f), vg::VG_RagdollBehavior::WalkCycle, 0});
                new_event_time_sec += 1.5f;
            }
            ImGui::SameLine();
            if (ImGui::SmallButton("+ Shove")) {
                timeline_events.addEvent({new_event_time_sec, vg::VG_TimelineEventType::RagdollChestImpulse, vg::VG_Vec3(4.2f, 0.3f, 1.2f), vg::VG_RagdollBehavior::ImpactBrace, 0});
                new_event_time_sec += 1.5f;
            }
            ImGui::SameLine();
            if (ImGui::SmallButton("+ Ragdoll")) {
                timeline_events.addEvent({new_event_time_sec, vg::VG_TimelineEventType::RagdollBehavior, vg::VG_Vec3(0.0f), vg::VG_RagdollBehavior::Passive, 0});
                new_event_time_sec += 1.5f;
            }
            ImGui::SameLine();
            if (ImGui::SmallButton("+ Low-G")) {
                timeline_events.addEvent({new_event_time_sec, vg::VG_TimelineEventType::GravityChange, vg::VG_Vec3(0.0f, -2.5f, 0.0f), vg::VG_RagdollBehavior::StandBalance, 0});
                new_event_time_sec += 1.5f;
            }
            if (!timeline_events.m_events.empty()) {
                ImGui::SameLine();
                if (ImGui::SmallButton("Clear Evs")) {
                    timeline_events.clear();
                }
                for (vg::VG_Size ei = 0; ei < timeline_events.m_events.size(); ++ei) {
                    const auto& ev = timeline_events.m_events[ei];
                    const char* ename = (ev.m_type == vg::VG_TimelineEventType::RagdollChestImpulse) ? "Shove"
                                      : (ev.m_type == vg::VG_TimelineEventType::GravityChange) ? "Gravity"
                                      : (ev.m_target_behavior == vg::VG_RagdollBehavior::WalkCycle ? "Walk"
                                        : (ev.m_target_behavior == vg::VG_RagdollBehavior::ImpactBrace ? "Brace"
                                          : (ev.m_target_behavior == vg::VG_RagdollBehavior::Passive ? "Limp" : "Stand")));
                    ImGui::PushID(static_cast<int>(ei) + 8400);
                    ImGui::Text("%s@%.1fs%s", ename, ev.m_time_sec, ev.m_fired ? "*" : "");
                    ImGui::SameLine();
                    if (ImGui::SmallButton("x")) {
                        timeline_events.m_events.erase(timeline_events.m_events.begin() + static_cast<std::ptrdiff_t>(ei));
                        ImGui::PopID();
                        break;
                    }
                    if (ei + 1 < timeline_events.m_events.size()) ImGui::SameLine();
                    ImGui::PopID();
                }
            }

            ImGui::Separator();
            ImGui::Text("Cinematic Camera (%zu keyframes | %.2fs)", cam_track.keyframeCount(), cam_track.durationSec());
            ImGui::SetNextItemWidth(75.0f);
            ImGui::DragFloat("KF Time (s)", &cam_new_kf_time_sec, 0.1f, 0.0f, 120.0f, "%.1fs");
            ImGui::SameLine();
            ImGui::SetNextItemWidth(65.0f);
            ImGui::DragFloat("Roll", &cam_new_kf_roll_deg, 0.5f, -45.0f, 45.0f, "%.0f deg");
            ImGui::SameLine();
            if (ImGui::Button("+ Cam Keyframe")) {
                vg::VG_CameraKeyframe kf{};
                kf.m_time_sec = std::max(0.0f, cam_new_kf_time_sec);
                kf.m_position = {camera.position.x, camera.position.y, camera.position.z};
                kf.m_target = {camera.target.x, camera.target.y, camera.target.z};
                kf.m_fov_deg = camera.fovy;
                kf.m_roll_deg = cam_new_kf_roll_deg;
                cam_track.addKeyframe(kf);
                cam_new_kf_time_sec += 2.0f;
                cam_status_msg = "Keyframe anadido en t=" + std::to_string(kf.m_time_sec).substr(0, 4) + "s";
            }
            ImGui::SameLine();
            if (ImGui::Button(cam_track_playing ? "Stop Cam" : "Play Cam")) {
                if (!cam_track.empty()) {
                    cam_track_playing = !cam_track_playing;
                    if (cam_track_playing && cam_track_time_sec >= cam_track.endTimeSec()) {
                        cam_track_time_sec = cam_track.startTimeSec();
                    }
                }
            }
            ImGui::SameLine();
            ImGui::Checkbox("Loop", &cam_track_loop);
            ImGui::SameLine();
            ImGui::Checkbox("Show Path", &show_cam_track);
            ImGui::SameLine();
            if (ImGui::SmallButton("Save Cam")) {
                std::filesystem::create_directories("assets");
                if (vg::vg_saveCameraTrackJson("assets/camera_track.json", cam_track)) {
                    cam_status_msg = "Guardado: assets/camera_track.json";
                }
            }
            ImGui::SameLine();
            if (ImGui::SmallButton("Load Cam")) {
                if (vg::vg_loadCameraTrackJson("assets/camera_track.json", cam_track)) {
                    cam_track_time_sec = cam_track.startTimeSec();
                    cam_status_msg = "Cargado: assets/camera_track.json";
                }
            }

            if (!cam_track.empty()) {
                if (cam_track.durationSec() > 1e-4f) {
                    if (ImGui::SliderFloat("Cam Time", &cam_track_time_sec, cam_track.startTimeSec(), cam_track.endTimeSec(), "%.2fs")) {
                        cam_track_playing = false;
                        vg::VG_CameraSample s{};
                        if (cam_track.evaluate(cam_track_time_sec, s)) {
                            applyCameraSample(s);
                            syncOrbitFromCamera();
                        }
                    }
                }
                for (vg::VG_Size ki = 0; ki < cam_track.m_keyframes.size(); ++ki) {
                    ImGui::PushID(static_cast<int>(ki) + 7000);
                    char klabel[48];
                    std::snprintf(klabel, sizeof(klabel), "KF%zu (%.1fs)", ki, cam_track.m_keyframes[ki].m_time_sec);
                    if (ImGui::SmallButton(klabel)) {
                        cam_track_playing = false;
                        cam_track_time_sec = cam_track.m_keyframes[ki].m_time_sec;
                        vg::VG_CameraSample s{};
                        if (cam_track.evaluate(cam_track_time_sec, s)) {
                            applyCameraSample(s);
                            syncOrbitFromCamera();
                        }
                    }
                    ImGui::SameLine();
                    if (ImGui::SmallButton("x")) {
                        cam_track.removeKeyframe(ki);
                        ImGui::PopID();
                        break;
                    }
                    if (ki + 1 < cam_track.m_keyframes.size()) {
                        ImGui::SameLine();
                    }
                    ImGui::PopID();
                }
            }
            if (!cam_track.empty() || anim_clip.frameCount() > 0) {
                ImGui::SetNextItemWidth(70.0f);
                ImGui::Combo("Seq FPS", &seq_export_fps_idx, "30\0" "60\0");
                const int target_fps = (seq_export_fps_idx == 1) ? 60 : 30;
                ImGui::SameLine();
                if (!seq_exporting) {
                    if (ImGui::Button("Export HQ PNG Sequence")) {
                        namespace fs = std::filesystem;
                        fs::create_directories("exports");
                        char dir_buf[128];
                        for (int idx = 1; idx < 10000; ++idx) {
                            std::snprintf(dir_buf, sizeof(dir_buf), "exports/cinematic_%03d", idx);
                            if (!fs::exists(dir_buf)) break;
                        }
                        fs::create_directories(dir_buf);
                        seq_export_dir = dir_buf;
                        seq_export_fps = target_fps;
                        seq_export_frame = 0;
                        float dur = std::max(cam_track.durationSec(), anim_clip.durationSec());
                        if (dur <= 1e-4f) dur = 2.0f;
                        seq_export_total = std::max(1, static_cast<int>(std::ceil(dur * static_cast<float>(target_fps))));
                        seq_exporting = true;
                        cam_track_playing = false;
                        is_playing = false;
                        anim_playing_back = false;
                    }
                } else {
                    ImGui::TextColored(ImVec4(1.0f, 0.78f, 0.25f, 1.0f), "Exportando %d/%d...", seq_export_frame, seq_export_total);
                    ImGui::SameLine();
                    if (ImGui::SmallButton("Cancel")) {
                        seq_exporting = false;
                        cam_status_msg = "Exportacion cancelada";
                    }
                }
                if (!cam_status_msg.empty()) {
                    ImGui::SameLine();
                    ImGui::TextColored(ImVec4(0.45f, 0.90f, 1.0f, 1.0f), "%s", cam_status_msg.c_str());
                }
            }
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

            // Gizmo 3D (ImGuizmo) sobre la entidad seleccionada (desactivado en [POSSESS])
            bool gizmo_blocking = false;
            if (vg::VG_Entity* sel = possess_active ? nullptr : scene.findEntity(scene.m_selected_id)) {
                const bool is_rigid = (sel->m_rigid_index >= 0 && static_cast<vg::VG_Size>(sel->m_rigid_index) < rigid_bodies.size());
                const bool is_soft = (sel->m_particle_count > 0 && (sel->m_particle_begin + sel->m_particle_count) <= particles.size());

                if (is_rigid || is_soft) {
                    const float aspect = std::max(0.01f, vp_screen_size.x / std::max(1.0f, vp_screen_size.y));
                    const glm::mat4 view = glm::lookAt(
                        vg::VG_Vec3(camera.position.x, camera.position.y, camera.position.z),
                        vg::VG_Vec3(camera.target.x, camera.target.y, camera.target.z),
                        vg::VG_Vec3(camera.up.x, camera.up.y, camera.up.z)
                    );
                    const glm::mat4 proj = glm::perspective(glm::radians(camera.fovy), aspect, 0.05f, 200.0f);

                    vg::VG_Vec3 pos = scene.getEntityPosition(*sel, particles, rigid_bodies);
                    vg::VG_Quat rot(1.0f, 0.0f, 0.0f, 0.0f);
                    vg::VG_Vec3 scale(1.0f);
                    if (is_rigid) {
                        const vg::VG_Size r_idx = static_cast<vg::VG_Size>(sel->m_rigid_index);
                        rot = rigid_bodies.m_orientations[r_idx];
                        scale = rigid_bodies.m_half_extents[r_idx] * 2.0f;
                    }

                    const bool node_gizmo =
                        skeleton_edit_mode &&
                        !is_playing &&
                        is_soft &&
                        skel_tool == 0 &&
                        selected_node_idx >= static_cast<vg::VG_SignedIndex>(sel->m_particle_begin) &&
                        selected_node_idx < static_cast<vg::VG_SignedIndex>(sel->m_particle_begin + sel->m_particle_count);

                    if (node_gizmo) {
                        const vg::VG_Size n_idx = static_cast<vg::VG_Size>(selected_node_idx);
                        glm::mat4 node_model = glm::translate(glm::mat4(1.0f), particles.m_positions[n_idx]);
                        ImGuizmo::SetOrthographic(false);
                        ImGuizmo::SetDrawlist();
                        ImGuizmo::SetRect(vp_screen_pos.x, vp_screen_pos.y, vp_screen_size.x, vp_screen_size.y);
                        if (ImGuizmo::Manipulate(
                                glm::value_ptr(view),
                                glm::value_ptr(proj),
                                ImGuizmo::TRANSLATE,
                                ImGuizmo::WORLD,
                                glm::value_ptr(node_model)
                            )) {
                            const vg::VG_Vec3 np(node_model[3]);
                            particles.m_positions[n_idx] = np;
                            particles.m_prev_positions[n_idx] = np;
                            particles.m_velocities[n_idx] = vg::VG_Vec3(0.0f);
                            for (vg::VG_Index i = 0; i < sel->m_dist_count; ++i) {
                                vg::VG_DistanceConstraint& dc = solver.m_distance_constraints[sel->m_dist_begin + i];
                                if (dc.m_idx_a == n_idx || dc.m_idx_b == n_idx) {
                                    const vg::VG_Real nl = glm::length(particles.m_positions[dc.m_idx_a] - particles.m_positions[dc.m_idx_b]);
                                    dc.m_rest_length_m = nl;
                                    dc.m_initial_rest_length_m = nl;
                                    dc.m_broken = 0;
                                }
                            }
                        }
                    } else {
                        glm::mat4 model = glm::translate(glm::mat4(1.0f), pos) * glm::mat4_cast(rot) * glm::scale(glm::mat4(1.0f), scale);
                        glm::mat4 delta_mat(1.0f);

                        ImGuizmo::SetOrthographic(false);
                        ImGuizmo::SetDrawlist();
                        ImGuizmo::SetRect(vp_screen_pos.x, vp_screen_pos.y, vp_screen_size.x, vp_screen_size.y);

                        if (ImGuizmo::Manipulate(
                                glm::value_ptr(view),
                                glm::value_ptr(proj),
                                gizmo_op,
                                ImGuizmo::LOCAL,
                                glm::value_ptr(model),
                                glm::value_ptr(delta_mat)
                            )) {
                            vg::VG_Vec3 new_pos(model[3]);
                            vg::VG_Vec3 col0(model[0]), col1(model[1]), col2(model[2]);
                            const vg::VG_Vec3 new_scale(
                                std::max(0.05f, glm::length(col0)),
                                std::max(0.05f, glm::length(col1)),
                                std::max(0.05f, glm::length(col2))
                            );
                            glm::mat3 rot_m(col0 / new_scale.x, col1 / new_scale.y, col2 / new_scale.z);
                            const vg::VG_Quat new_rot = glm::normalize(glm::quat_cast(rot_m));

                            if (is_rigid) {
                                const vg::VG_Size r_idx = static_cast<vg::VG_Size>(sel->m_rigid_index);
                                rigid_bodies.wakeIsland(static_cast<vg::VG_Index>(r_idx));
                                rigid_bodies.m_positions[r_idx] = new_pos;
                                rigid_bodies.m_prev_positions[r_idx] = new_pos;
                                rigid_bodies.m_orientations[r_idx] = new_rot;
                                rigid_bodies.m_prev_orientations[r_idx] = new_rot;
                                rigid_bodies.m_linear_velocities[r_idx] = vg::VG_Vec3(0.0f);
                                rigid_bodies.m_angular_velocities[r_idx] = vg::VG_Vec3(0.0f);
                                if (gizmo_op == ImGuizmo::SCALE) {
                                    rigid_bodies.m_half_extents[r_idx] = glm::max(new_scale * 0.5f, vg::VG_Vec3(0.05f));
                                    sel->m_initial_half_extents = rigid_bodies.m_half_extents[r_idx];
                                    const vg::VG_Real mass = (rigid_bodies.m_inv_masses[r_idx] > 0.0f) ? (1.0f / rigid_bodies.m_inv_masses[r_idx]) : 0.0f;
                                    rigid_bodies.m_inv_inertias[r_idx] = vg::VG_RigidBodySystem::computeBoxInvInertia(mass, rigid_bodies.m_half_extents[r_idx]);
                                }
                            } else if (is_soft) {
                                // Usar delta_mat evita la explosión exponencial al rotar/escalar soft-bodies frame a frame
                                const vg::VG_Vec3 d_pos = new_pos - pos;
                                const vg::VG_Vec3 dc0(delta_mat[0]), dc1(delta_mat[1]), dc2(delta_mat[2]);
                                const vg::VG_Real l0 = glm::length(dc0), l1 = glm::length(dc1), l2 = glm::length(dc2);
                                const vg::VG_Vec3 d_scale(
                                    std::clamp(l0, 0.90f, 1.10f),
                                    std::clamp(l1, 0.90f, 1.10f),
                                    std::clamp(l2, 0.90f, 1.10f)
                                );
                                const vg::VG_Quat d_rot = (l0 > 1e-5f && l1 > 1e-5f && l2 > 1e-5f)
                                    ? glm::normalize(glm::quat_cast(glm::mat3(dc0 / l0, dc1 / l1, dc2 / l2)))
                                    : vg::VG_Quat(1.0f, 0.0f, 0.0f, 0.0f);

                                for (vg::VG_Index i = 0; i < sel->m_particle_count; ++i) {
                                    const vg::VG_Size p_idx = sel->m_particle_begin + i;
                                    if (gizmo_op == ImGuizmo::TRANSLATE) {
                                        particles.m_positions[p_idx] += d_pos;
                                    } else if (gizmo_op == ImGuizmo::ROTATE) {
                                        const vg::VG_Vec3 rel = particles.m_positions[p_idx] - pos;
                                        particles.m_positions[p_idx] = pos + d_rot * rel;
                                    } else if (gizmo_op == ImGuizmo::SCALE) {
                                        const vg::VG_Vec3 rel = particles.m_positions[p_idx] - pos;
                                        particles.m_positions[p_idx] = pos + rel * d_scale;
                                    }
                                    particles.m_prev_positions[p_idx] = particles.m_positions[p_idx];
                                    particles.m_velocities[p_idx] = vg::VG_Vec3(0.0f);
                                }

                                if (gizmo_op == ImGuizmo::SCALE) {
                                    // Recalcular rest_length y rest_volume tras escalar para no inyectar energía elástica
                                    for (vg::VG_Index i = 0; i < sel->m_dist_count; ++i) {
                                        vg::VG_DistanceConstraint& c = solver.m_distance_constraints[sel->m_dist_begin + i];
                                        const vg::VG_Real new_len = glm::length(particles.m_positions[c.m_idx_a] - particles.m_positions[c.m_idx_b]);
                                        c.m_initial_rest_length_m = new_len;
                                        c.m_rest_length_m = new_len;
                                        c.m_broken = 0;
                                    }
                                    for (vg::VG_Index i = 0; i < sel->m_vol_count; ++i) {
                                        vg::VG_VolumeConstraint& c = solver.m_volume_constraints[sel->m_vol_begin + i];
                                        const vg::VG_Vec3 e1 = particles.m_positions[c.m_idx_b] - particles.m_positions[c.m_idx_a];
                                        const vg::VG_Vec3 e2 = particles.m_positions[c.m_idx_c] - particles.m_positions[c.m_idx_a];
                                        const vg::VG_Vec3 e3 = particles.m_positions[c.m_idx_d] - particles.m_positions[c.m_idx_a];
                                        c.m_rest_volume_m3 = glm::dot(glm::cross(e1, e2), e3) / 6.0f;
                                    }
                                }
                            }
                        }
                    }

                    gizmo_blocking = ImGuizmo::IsOver() || ImGuizmo::IsUsing();
                }
            }

            // Gizmo 3D directo sobre extremidades del rig en [EDIT] para crear poses personalizadas facilmente
            if (!is_playing && !possess_active && !gizmo_blocking && scene.m_selected_id == vg::VG_INVALID_ENTITY_ID &&
                rig_preview.m_active && biomech_binding.m_active &&
                rig_preview.m_selected_bone >= 0 &&
                static_cast<vg::VG_Size>(rig_preview.m_selected_bone) < biomech_binding.m_bone_to_rigid.size()) {
                const vg::VG_Index rb_idx = biomech_binding.m_bone_to_rigid[static_cast<vg::VG_Size>(rig_preview.m_selected_bone)];
                if (rb_idx < rigid_bodies.size()) {
                    const float aspect = vp_screen_size.x / std::max(1.0f, vp_screen_size.y);
                    const glm::mat4 view = glm::lookAt(
                        vg::VG_Vec3(camera.position.x, camera.position.y, camera.position.z),
                        vg::VG_Vec3(camera.target.x, camera.target.y, camera.target.z),
                        vg::VG_Vec3(camera.up.x, camera.up.y, camera.up.z)
                    );
                    const glm::mat4 proj = glm::perspective(glm::radians(camera.fovy), aspect, 0.1f, 120.0f);
                    glm::mat4 b_mat =
                        glm::translate(glm::mat4(1.0f), rigid_bodies.m_positions[rb_idx]) *
                        glm::mat4_cast(rigid_bodies.m_orientations[rb_idx]);
                    ImGuizmo::SetOrthographic(false);
                    ImGuizmo::SetDrawlist();
                    ImGuizmo::SetRect(vp_screen_pos.x, vp_screen_pos.y, vp_screen_size.x, vp_screen_size.y);
                    const ImGuizmo::OPERATION bone_op = (gizmo_op == ImGuizmo::TRANSLATE) ? ImGuizmo::TRANSLATE : ImGuizmo::ROTATE;
                    if (ImGuizmo::Manipulate(
                            glm::value_ptr(view),
                            glm::value_ptr(proj),
                            bone_op,
                            ImGuizmo::WORLD,
                            glm::value_ptr(b_mat)
                        )) {
                        const vg::VG_Vec3 np(b_mat[3]);
                        const glm::mat3 rm(glm::normalize(vg::VG_Vec3(b_mat[0])), glm::normalize(vg::VG_Vec3(b_mat[1])), glm::normalize(vg::VG_Vec3(b_mat[2])));
                        const vg::VG_Quat nq = glm::normalize(glm::quat_cast(rm));
                        rigid_bodies.m_positions[rb_idx] = np;
                        rigid_bodies.m_prev_positions[rb_idx] = np;
                        rigid_bodies.m_orientations[rb_idx] = nq;
                        rigid_bodies.m_prev_orientations[rb_idx] = nq;
                        rigid_bodies.m_linear_velocities[rb_idx] = vg::VG_Vec3(0.0f);
                        rigid_bodies.m_angular_velocities[rb_idx] = vg::VG_Vec3(0.0f);
                    }
                    gizmo_blocking = ImGuizmo::IsOver() || ImGuizmo::IsUsing();
                }
            }

            if (ImGui::IsWindowHovered() || grabbed_rigid_idx >= 0 || grabbed_part_idx >= 0) {
                const Vector2 mp = GetMousePosition();
                const Vector2 local_mp{
                    (mp.x - vp_screen_pos.x) * (static_cast<float>(vp_width) / std::max(1.0f, vp_screen_size.x)),
                    (mp.y - vp_screen_pos.y) * (static_cast<float>(vp_height) / std::max(1.0f, vp_screen_size.y))
                };
                const Ray ray = GetScreenToWorldRayEx(local_mp, camera, vp_width, vp_height);
                const vg::VG_Vec3 ray_origin{ray.position.x, ray.position.y, ray.position.z};
                const vg::VG_Vec3 ray_dir = glm::normalize(vg::VG_Vec3{ray.direction.x, ray.direction.y, ray.direction.z});

                // 1. Clic izquierdo: herramientas Skeleton Editor o selección normal (desactivado en [POSSESS])
                if (!possess_active && !gizmo_blocking && ImGui::IsWindowHovered() && IsMouseButtonPressed(MOUSE_BUTTON_LEFT)) {
                    vg::VG_Entity* edit_ent = scene.findEntity(scene.m_selected_id);
                    const bool handle_skel_click =
                        skeleton_edit_mode &&
                        !is_playing &&
                        edit_ent != nullptr &&
                        edit_ent->m_particle_count > 0 &&
                        (edit_ent->m_particle_begin + edit_ent->m_particle_count) <= particles.size();

                    if (handle_skel_click) {
                        auto pickEntityNode = [&](vg::VG_Real max_dist) -> vg::VG_SignedIndex {
                            vg::VG_Real best_d = max_dist;
                            vg::VG_SignedIndex best_idx = -1;
                            for (vg::VG_Index i = 0; i < edit_ent->m_particle_count; ++i) {
                                const vg::VG_Index p_idx = edit_ent->m_particle_begin + i;
                                const vg::VG_Vec3 to_p = particles.m_positions[p_idx] - ray_origin;
                                const vg::VG_Real t = glm::dot(to_p, ray_dir);
                                if (t < 0.0f) continue;
                                const vg::VG_Real d = glm::length(particles.m_positions[p_idx] - (ray_origin + ray_dir * t));
                                if (d < best_d) {
                                    best_d = d;
                                    best_idx = static_cast<vg::VG_SignedIndex>(p_idx);
                                }
                            }
                            return best_idx;
                        };

                        if (skel_tool == 0) {
                            selected_node_idx = pickEntityNode(0.24f);
                        } else if (skel_tool == 1) {
                            const vg::VG_Vec3 center = scene.getEntityPosition(*edit_ent, particles, rigid_bodies);
                            const vg::VG_Vec3 cam_pos{camera.position.x, camera.position.y, camera.position.z};
                            const vg::VG_Vec3 plane_n = glm::normalize(cam_pos - center);
                            const vg::VG_Real denom = glm::dot(ray_dir, plane_n);
                            if (std::abs(denom) > 1e-4f) {
                                const vg::VG_Real t = glm::dot(center - ray_origin, plane_n) / denom;
                                if (t > 0.1f) {
                                    vg::VG_Vec3 new_pos = ray_origin + ray_dir * t;
                                    new_pos.y = std::max(solver.m_ground_y_m + 0.05f, new_pos.y);
                                    const vg::VG_SignedIndex prev_node = selected_node_idx;
                                    const vg::VG_Index ent_id = edit_ent->m_id;
                                    const vg::VG_SignedIndex added = scene.addNodeToEntity(ent_id, particles, solver, new_pos, 1.0f, 0.03f);
                                    if (added >= 0) {
                                        if (prev_node >= static_cast<vg::VG_SignedIndex>(edit_ent->m_particle_begin) &&
                                            prev_node < added) {
                                            scene.addBeamToEntity(ent_id, particles, solver, static_cast<vg::VG_Index>(prev_node), static_cast<vg::VG_Index>(added));
                                        }
                                        selected_node_idx = added;
                                    }
                                }
                            }
                        } else if (skel_tool == 2) {
                            const vg::VG_SignedIndex hit_node = pickEntityNode(0.24f);
                            if (hit_node >= 0) {
                                if (connect_node_a < 0) {
                                    connect_node_a = hit_node;
                                } else if (connect_node_a != hit_node) {
                                    scene.addBeamToEntity(
                                        edit_ent->m_id, particles, solver,
                                        static_cast<vg::VG_Index>(connect_node_a),
                                        static_cast<vg::VG_Index>(hit_node)
                                    );
                                    connect_node_a = -1;
                                }
                            }
                        } else if (skel_tool == 3) {
                            vg::VG_Real best_d = 0.15f;
                            vg::VG_SignedIndex best_beam = -1;
                            const vg::VG_Index d_end = edit_ent->m_dist_begin + edit_ent->m_dist_count;
                            for (vg::VG_Index i = edit_ent->m_dist_begin; i < d_end && i < solver.m_distance_constraints.size(); ++i) {
                                const vg::VG_DistanceConstraint& dc = solver.m_distance_constraints[i];
                                if (dc.m_broken != 0) continue;
                                const vg::VG_Vec3 a = particles.m_positions[dc.m_idx_a];
                                const vg::VG_Vec3 b = particles.m_positions[dc.m_idx_b];
                                const vg::VG_Vec3 ab = b - a;
                                const vg::VG_Vec3 ao = ray_origin - a;
                                const vg::VG_Real u_ab = glm::dot(ab, ab);
                                const vg::VG_Real u_rd = glm::dot(ray_dir, ab);
                                const vg::VG_Real u_ao_ab = glm::dot(ao, ab);
                                const vg::VG_Real u_ao_rd = glm::dot(ao, ray_dir);
                                const vg::VG_Real denom = u_ab - u_rd * u_rd;
                                vg::VG_Real s = 0.5f;
                                if (std::abs(denom) > 1e-6f) {
                                    s = std::clamp((u_ao_ab - u_rd * u_ao_rd) / denom, 0.0f, 1.0f);
                                }
                                const vg::VG_Vec3 pt_seg = a + ab * s;
                                const vg::VG_Real t = std::max(0.0f, glm::dot(pt_seg - ray_origin, ray_dir));
                                const vg::VG_Vec3 pt_ray = ray_origin + ray_dir * t;
                                const vg::VG_Real dist = glm::length(pt_seg - pt_ray);
                                if (dist < best_d) {
                                    best_d = dist;
                                    best_beam = static_cast<vg::VG_SignedIndex>(i);
                                }
                            }
                            if (best_beam >= 0) {
                                scene.removeBeamFromEntity(edit_ent->m_id, particles, solver, static_cast<vg::VG_Index>(best_beam));
                            }
                        }
                    } else {
                        vg::VG_Index hit_id = vg::VG_INVALID_ENTITY_ID;
                        if (raycastViewportEntities(scene, particles, rigid_bodies, ray, hit_id)) {
                            scene.m_selected_id = hit_id;
                        } else {
                            scene.m_selected_id = vg::VG_INVALID_ENTITY_ID;
                            if (!is_playing && rig_preview.m_active && biomech_binding.m_active) {
                                vg::VG_Real best_d = 0.14f;
                                vg::VG_SignedIndex best_bone = -1;
                                for (vg::VG_Size bi = 0; bi < biomech_binding.m_bone_to_rigid.size(); ++bi) {
                                    const vg::VG_Index rb = biomech_binding.m_bone_to_rigid[bi];
                                    if (rb >= rigid_bodies.size()) continue;
                                    const vg::VG_Vec3 bp = rigid_bodies.m_positions[rb];
                                    const vg::VG_Real t = glm::dot(bp - ray_origin, ray_dir);
                                    if (t < 0.0f) continue;
                                    const vg::VG_Real d = glm::length(bp - (ray_origin + ray_dir * t));
                                    const vg::VG_Real r = std::max(0.06f, glm::length(rigid_bodies.m_half_extents[rb]) * 0.72f);
                                    if (d < r && d < best_d) {
                                        best_d = d;
                                        best_bone = static_cast<vg::VG_SignedIndex>(bi);
                                    }
                                }
                                if (best_bone >= 0) {
                                    rig_preview.m_selected_bone = best_bone;
                                    if (gizmo_op == ImGuizmo::SCALE) gizmo_op = ImGuizmo::ROTATE;
                                }
                            }
                        }
                    }

                    // Solo agarrar/arrastrar cuerpos o vértices durante [PLAY]; en [EDIT] el clic selecciona y usa el Gizmo
                    if (is_playing && !handle_skel_click) {
                        // Intentar agarrar caja rígida pickable
                        vg::VG_Real best_t = 1e30f;
                        vg::VG_SignedIndex best_rigid = -1;
                        for (const vg::VG_Entity& e : scene.m_entities) {
                            if (!e.m_descriptor.hasFlag(vg::VG_BODY_FLAG_PICKABLE) ||
                                e.m_rigid_index < 0 ||
                                static_cast<vg::VG_Size>(e.m_rigid_index) >= rigid_bodies.size()) {
                                continue;
                            }
                            const vg::VG_Size r_idx = static_cast<vg::VG_Size>(e.m_rigid_index);
                            if (rigid_bodies.m_inv_masses[r_idx] <= 0.0f) {
                                continue;
                            }
                            const vg::VG_Quat q_inv = glm::conjugate(rigid_bodies.m_orientations[r_idx]);
                            const vg::VG_Vec3 lo = q_inv * (ray_origin - rigid_bodies.m_positions[r_idx]);
                            const vg::VG_Vec3 ld = q_inv * ray_dir;
                            const vg::VG_Vec3 he = rigid_bodies.m_half_extents[r_idx];
                            vg::VG_Real t_min = 0.0f;
                            vg::VG_Real t_max = best_t;
                            bool hit = true;
                            for (int axis = 0; axis < 3; ++axis) {
                                if (std::abs(ld[axis]) < 1e-6f) {
                                    if (lo[axis] < -he[axis] || lo[axis] > he[axis]) { hit = false; break; }
                                } else {
                                    const vg::VG_Real inv_d = 1.0f / ld[axis];
                                    vg::VG_Real t1 = (-he[axis] - lo[axis]) * inv_d;
                                    vg::VG_Real t2 = ( he[axis] - lo[axis]) * inv_d;
                                    if (t1 > t2) std::swap(t1, t2);
                                    t_min = std::max(t_min, t1);
                                    t_max = std::min(t_max, t2);
                                    if (t_min > t_max) { hit = false; break; }
                                }
                            }
                            if (hit && t_min < best_t) {
                                best_t = t_min;
                                best_rigid = e.m_rigid_index;
                                scene.m_selected_id = e.m_id;
                            }
                        }

                        if (best_rigid >= 0) {
                            const vg::VG_Size idx = static_cast<vg::VG_Size>(best_rigid);
                            const vg::VG_Vec3 hit_pt = ray_origin + ray_dir * best_t;
                            rigid_bodies.wakeIsland(static_cast<vg::VG_Index>(idx));
                            grabbed_rigid_idx = best_rigid;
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
                        } else {
                            // Intentar agarrar vértice/partícula de soft-body
                            vg::VG_Real best_dist = 0.28f;
                            vg::VG_SignedIndex best_p = -1;
                            vg::VG_Real best_depth = 0.0f;
                            for (vg::VG_Size i = 0; i < particles.size(); ++i) {
                                if (particles.m_inv_masses[i] <= 0.0f) continue;
                                const vg::VG_Vec3 to_p = particles.m_positions[i] - ray_origin;
                                const vg::VG_Real t = glm::dot(to_p, ray_dir);
                                if (t < 0.0f) continue;
                                const vg::VG_Real d = glm::length(particles.m_positions[i] - (ray_origin + ray_dir * t));
                                if (d < best_dist) {
                                    best_dist = d;
                                    best_p = static_cast<vg::VG_SignedIndex>(i);
                                    best_depth = t;
                                }
                            }
                            if (best_p >= 0) {
                                const vg::VG_Size p_idx = static_cast<vg::VG_Size>(best_p);
                                grabbed_part_idx = best_p;
                                grabbed_part_inv_mass = particles.m_inv_masses[p_idx];
                                grabbed_part_depth_m = best_depth;
                                grabbed_part_prev_pos = particles.m_positions[p_idx];
                                grab_target_pos = particles.m_positions[p_idx];
                            }
                        }
                    }
                }

                // 2. Arrastrar caja rígida (con soporte vertical real y despertar por isla)
                if (grabbed_rigid_idx >= 0 && IsMouseButtonDown(MOUSE_BUTTON_LEFT)) {
                    const vg::VG_Size idx = static_cast<vg::VG_Size>(grabbed_rigid_idx);
                    vg::VG_Vec3 target_pos = ray_origin + ray_dir * grabbed_rigid_depth_m + grabbed_rigid_offset;
                    const glm::mat3 rot = glm::mat3_cast(rigid_bodies.m_orientations[idx]);
                    const vg::VG_Vec3 he = rigid_bodies.m_half_extents[idx];
                    const vg::VG_Real support_y =
                        std::abs(rot[0].y) * he.x +
                        std::abs(rot[1].y) * he.y +
                        std::abs(rot[2].y) * he.z;
                    if (target_pos.y < solver.m_ground_y_m + support_y) {
                        target_pos.y = solver.m_ground_y_m + support_y;
                    }
                    grabbed_rigid_prev_pos = rigid_bodies.m_positions[idx];
                    rigid_bodies.m_positions[idx] = target_pos;
                    rigid_bodies.m_prev_positions[idx] = target_pos;
                    if (frame_dt_sec > 1e-5f) {
                        const vg::VG_Vec3 inst_vel = (target_pos - grabbed_rigid_prev_pos) / frame_dt_sec;
                        grabbed_rigid_vel = 0.5f * grabbed_rigid_vel + 0.5f * inst_vel;
                    }
                    rigid_bodies.m_linear_velocities[idx] = grabbed_rigid_vel;
                    rigid_bodies.wakeIsland(static_cast<vg::VG_Index>(idx), 0.02f);
                }

                if (grabbed_rigid_idx >= 0 && IsMouseButtonReleased(MOUSE_BUTTON_LEFT)) {
                    const vg::VG_Size idx = static_cast<vg::VG_Size>(grabbed_rigid_idx);
                    rigid_bodies.m_inv_masses[idx] = grabbed_rigid_inv_mass;
                    rigid_bodies.m_inv_inertias[idx] = grabbed_rigid_inv_inertia;
                    const vg::VG_Real speed = glm::length(grabbed_rigid_vel);
                    if (speed > 18.0f) grabbed_rigid_vel *= (18.0f / speed);
                    rigid_bodies.m_linear_velocities[idx] = grabbed_rigid_vel;
                    rigid_bodies.wakeBody(static_cast<vg::VG_Index>(idx));
                    grabbed_rigid_idx = -1;
                }

                // 3. Node Grabber estilo BeamNG (muelle amortiguado + [P] o clic central para anclar)
                if (grabbed_part_idx >= 0 && IsMouseButtonDown(MOUSE_BUTTON_LEFT)) {
                    const vg::VG_Size idx = static_cast<vg::VG_Size>(grabbed_part_idx);
                    grab_target_pos = ray_origin + ray_dir * grabbed_part_depth_m;
                    if (grab_target_pos.y < solver.m_ground_y_m + solver.m_particle_radius_m) {
                        grab_target_pos.y = solver.m_ground_y_m + solver.m_particle_radius_m;
                    }
                    const vg::VG_Vec3 pull = grab_target_pos - particles.m_positions[idx];
                    particles.m_velocities[idx] = particles.m_velocities[idx] * 0.85f + pull * (node_grab_stiffness * 35.0f);
                    const vg::VG_Real spd = glm::length(particles.m_velocities[idx]);
                    if (spd > 28.0f) {
                        particles.m_velocities[idx] *= (28.0f / spd);
                    }
                    if (!io.WantTextInput && (IsKeyPressed(KEY_P) || IsMouseButtonPressed(MOUSE_BUTTON_MIDDLE))) {
                        pinned_nodes.push_back(PinnedNode{static_cast<vg::VG_Index>(idx), grabbed_part_inv_mass});
                        particles.m_inv_masses[idx] = 0.0f;
                        particles.m_velocities[idx] = vg::VG_Vec3(0.0f);
                        grabbed_part_idx = -1;
                    }
                }

                if (grabbed_part_idx >= 0 && IsMouseButtonReleased(MOUSE_BUTTON_LEFT)) {
                    grabbed_part_idx = -1;
                }

                // 4. Cámara orbital (clic derecho + rueda + WASD; en [POSSESS] también clic izq y sin pan WASD)
                if (ImGui::IsWindowHovered()) {
                    const bool orbit_drag = IsMouseButtonDown(MOUSE_BUTTON_RIGHT) || (possess_active && IsMouseButtonDown(MOUSE_BUTTON_LEFT));
                    if (orbit_drag) {
                        const Vector2 md = GetMouseDelta();
                        cam_yaw_rad -= md.x * 0.008f;
                        cam_pitch_rad = std::clamp(cam_pitch_rad + md.y * 0.008f, -1.2f, 1.45f);
                    }
                    const vg::VG_Real wheel = GetMouseWheelMove();
                    if (wheel != 0.0f) {
                        if (possess_active) {
                            possess_cam_dist_m = std::clamp(possess_cam_dist_m - wheel * 0.6f, 1.4f, 18.0f);
                        } else {
                            cam_distance_m = std::clamp(cam_distance_m - wheel * 0.6f, 2.0f, 25.0f);
                        }
                    }
                    if (!io.WantTextInput && !possess_active) {
                        const vg::VG_Real pan_speed = 3.5f * frame_dt_sec;
                        const vg::VG_Vec3 forward_xz{-std::sin(cam_yaw_rad), 0.0f, -std::cos(cam_yaw_rad)};
                        const vg::VG_Vec3 right_xz{std::cos(cam_yaw_rad), 0.0f, -std::sin(cam_yaw_rad)};
                        if (IsKeyDown(KEY_W)) { camera.target.x += forward_xz.x * pan_speed; camera.target.z += forward_xz.z * pan_speed; }
                        if (IsKeyDown(KEY_S)) { camera.target.x -= forward_xz.x * pan_speed; camera.target.z -= forward_xz.z * pan_speed; }
                        if (IsKeyDown(KEY_D)) { camera.target.x += right_xz.x * pan_speed; camera.target.z += right_xz.z * pan_speed; }
                        if (IsKeyDown(KEY_A)) { camera.target.x -= right_xz.x * pan_speed; camera.target.z -= right_xz.z * pan_speed; }
                    }
                }
            }
        }
        ImGui::End();
        ImGui::PopStyleVar();

        // Tab contiguo a Viewport: Grafo de Estados / Motion Graph (Hito 19)
        if (!mg_dock_synced) {
            if (ImGuiWindow* vp_win = ImGui::FindWindowByName("Viewport")) {
                if (vp_win->DockId != 0) {
                    ImGui::SetNextWindowDockID(vp_win->DockId, ImGuiCond_FirstUseEver);
                    mg_dock_synced = true;
                }
            }
        }
        if (ImGui::Begin("Motion Graph")) {
            mg_is_focused = ImGui::IsWindowFocused(ImGuiFocusedFlags_RootAndChildWindows);

            if (mg_is_focused && !io.WantTextInput && IsKeyPressed(KEY_DELETE)) {
                if (mg_selected_tr_idx >= 0 && static_cast<vg::VG_Size>(mg_selected_tr_idx) < motion_graph.m_transitions.size()) {
                    motion_graph.removeTransition(static_cast<vg::VG_Size>(mg_selected_tr_idx));
                    mg_selected_tr_idx = -1;
                    mg_status_msg = "Transicion eliminada.";
                } else if (mg_selected_state_id != 0) {
                    deleteMotionGraphState(mg_selected_state_id);
                }
            }

            ImGui::Checkbox("Enable Graph", &motion_graph.m_enabled);
            ImGui::SameLine();
            ImGui::Checkbox("Follow Doll", &follow_camera);
            ImGui::SameLine();
            if (ImGui::Button("Play & Record Graph")) {
                if (motion_graph.m_states.empty()) {
                    mg_status_msg = "Anade al menos un estado antes de reproducir el grafo.";
                } else {
                    if (!biomech_binding.m_active) {
                        loadAnatomicalHumanShowcase();
                    }
                    if (has_play_snapshot) {
                        restorePlaySnapshot();
                    } else {
                        capturePlaySnapshot();
                    }
                    motion_graph.m_enabled = true;
                    motion_graph.resetRuntime();
                    anim_clip.clear();
                    playback_flesh_deltas.clear();
                    anim_time_sec = 0.0f;
                    anim_cursor = 0;
                    anim_playing_back = false;
                    anim_recording = true;
                    mg_auto_stop_rec = true;
                    is_playing = true;
                    mg_status_msg = "Grabando secuencia del grafo...";
                }
            }
            ImGui::SameLine();
            if (ImGui::Button("Square Patrol Demo")) {
                if (!biomech_binding.m_active) {
                    loadAnatomicalHumanShowcase();
                }
                motion_graph.buildSquarePatrolDemoGraph();
                motion_graph.m_enabled = true;
                follow_camera = true;
                mg_selected_state_id = motion_graph.m_entry_state_id;
                mg_selected_tr_idx = -1;
                mg_status_msg = "Demo Patrulla Cuadrada cargada (17s + Follow Doll). Pulsa 'Play & Record Graph'.";
            }
            ImGui::SameLine();
            ImGui::SetNextItemWidth(125.0f);
            ImGui::Combo("##MgPreset", &mg_add_preset_idx,
                "Stand\0Walk\0Jog\0Sneak\0Guard Walk\0Wave\0Turn 90\0Shove Hit\0Limp Ragdoll\0Sit\0Lie Down\0Jump\0Crouch Idle\0Cheer\0");
            ImGui::SameLine();
            if (ImGui::Button("+ Add State")) {
                const float x_off = 60.0f + static_cast<float>(motion_graph.m_states.size() % 4) * 215.0f;
                const float y_off = 70.0f + static_cast<float>(motion_graph.m_states.size() / 4) * 125.0f;
                mg_selected_state_id = motion_graph.addState(vg::vg_makeMotionPreset(mg_add_preset_idx, {x_off, y_off}));
                mg_selected_tr_idx = -1;
            }
            ImGui::SameLine();
            if (ImGui::Button("+ Capture Pose")) {
                capturePoseToMotionState(0);
            }
            ImGui::SameLine();
            ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.62f, 0.18f, 0.18f, 0.92f));
            ImGui::PushStyleColor(ImGuiCol_ButtonHovered, ImVec4(0.80f, 0.24f, 0.24f, 1.0f));
            ImGui::PushStyleColor(ImGuiCol_ButtonActive, ImVec4(0.50f, 0.12f, 0.12f, 1.0f));
            if (ImGui::Button("Delete State##MgToolbarDel")) {
                if (mg_selected_tr_idx >= 0 && static_cast<vg::VG_Size>(mg_selected_tr_idx) < motion_graph.m_transitions.size()) {
                    motion_graph.removeTransition(static_cast<vg::VG_Size>(mg_selected_tr_idx));
                    mg_selected_tr_idx = -1;
                    mg_status_msg = "Transicion eliminada.";
                } else if (mg_selected_state_id != 0) {
                    deleteMotionGraphState(mg_selected_state_id);
                }
            }
            ImGui::PopStyleColor(3);
            ImGui::SameLine();
            if (ImGui::SmallButton("Save")) {
                std::filesystem::create_directories("assets");
                if (vg::vg_saveMotionGraphJson("assets/motion_graph.vggraph", motion_graph)) {
                    mg_status_msg = "Guardado: assets/motion_graph.vggraph";
                }
            }
            ImGui::SameLine();
            if (ImGui::SmallButton("Load")) {
                if (vg::vg_loadMotionGraphJson("assets/motion_graph.vggraph", motion_graph)) {
                    mg_selected_state_id = motion_graph.m_entry_state_id;
                    mg_selected_tr_idx = -1;
                    mg_status_msg = "Cargado: assets/motion_graph.vggraph";
                }
            }
            ImGui::SameLine();
            if (ImGui::SmallButton("Reset")) {
                motion_graph.buildDefaultShowcaseGraph();
                mg_selected_state_id = motion_graph.m_entry_state_id;
                mg_selected_tr_idx = -1;
                mg_status_msg = "Grafo restaurado por defecto";
            }
            ImGui::SameLine();
            if (ImGui::SmallButton("Clear All")) {
                motion_graph.clear();
                mg_selected_state_id = 0;
                mg_selected_tr_idx = -1;
                mg_linking_from_id = 0;
                mg_ctx_state_id = 0;
                mg_status_msg = "Grafo vaciado. Usa '+ Add State' o '+ Capture Pose'.";
            }
            ImGui::SameLine();
            ImGui::TextDisabled("| Seq: %.1fs | %zu states, %zu trans",
                motion_graph.totalSequenceDurationSec(),
                motion_graph.m_states.size(),
                motion_graph.m_transitions.size());
            if (!mg_status_msg.empty()) {
                ImGui::TextColored(ImVec4(0.45f, 0.92f, 0.65f, 1.0f), "%s", mg_status_msg.c_str());
            }
            ImGui::Separator();

            const float total_w = ImGui::GetContentRegionAvail().x;
            const float canvas_w = std::max(260.0f, total_w * 0.66f);

            // Izquierda: Lienzo nodal interactivo (ImDrawList)
            ImGui::BeginChild("MgCanvas", ImVec2(canvas_w, 0.0f), true, ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse);
            {
                const ImVec2 canvas_p0 = ImGui::GetCursorScreenPos();
                const ImVec2 canvas_sz = ImGui::GetContentRegionAvail();
                const ImVec2 canvas_p1(canvas_p0.x + canvas_sz.x, canvas_p0.y + canvas_sz.y);
                ImDrawList* dl = ImGui::GetWindowDrawList();

                dl->AddRectFilled(canvas_p0, canvas_p1, IM_COL32(24, 27, 34, 255));
                const float grid_step = 36.0f;
                for (float x = std::fmod(mg_canvas_pan.x, grid_step); x < canvas_sz.x; x += grid_step) {
                    dl->AddLine(ImVec2(canvas_p0.x + x, canvas_p0.y), ImVec2(canvas_p0.x + x, canvas_p1.y), IM_COL32(42, 47, 58, 160));
                }
                for (float y = std::fmod(mg_canvas_pan.y, grid_step); y < canvas_sz.y; y += grid_step) {
                    dl->AddLine(ImVec2(canvas_p0.x, canvas_p0.y + y), ImVec2(canvas_p1.x, canvas_p0.y + y), IM_COL32(42, 47, 58, 160));
                }

                const ImVec2 origin(canvas_p0.x + mg_canvas_pan.x, canvas_p0.y + mg_canvas_pan.y);
                const ImVec2 node_sz(172.0f, 74.0f);

                auto nodeInPort = [&](const vg::VG_MotionState& st) -> ImVec2 {
                    return ImVec2(origin.x + st.m_editor_pos.x, origin.y + st.m_editor_pos.y + node_sz.y * 0.5f);
                };
                auto nodeOutPort = [&](const vg::VG_MotionState& st) -> ImVec2 {
                    return ImVec2(origin.x + st.m_editor_pos.x + node_sz.x, origin.y + st.m_editor_pos.y + node_sz.y * 0.5f);
                };

                // Pan con botón derecho o medio sobre el fondo
                if (ImGui::IsWindowHovered() && (ImGui::IsMouseDragging(ImGuiMouseButton_Right) || ImGui::IsMouseDragging(ImGuiMouseButton_Middle))) {
                    const ImVec2 delta = ImGui::GetIO().MouseDelta;
                    mg_canvas_pan.x += delta.x;
                    mg_canvas_pan.y += delta.y;
                }

                // 1. Dibujar transiciones (curvas Bézier con flecha y etiqueta de blend)
                const ImVec2 mouse_pos = ImGui::GetIO().MousePos;
                for (vg::VG_Size ti = 0; ti < motion_graph.m_transitions.size(); ++ti) {
                    const vg::VG_MotionTransition& tr = motion_graph.m_transitions[ti];
                    const vg::VG_MotionState* from_st = motion_graph.findState(tr.m_from_id);
                    const vg::VG_MotionState* to_st = motion_graph.findState(tr.m_to_id);
                    if (from_st == nullptr || to_st == nullptr) continue;

                    const ImVec2 p1 = nodeOutPort(*from_st);
                    const ImVec2 p2 = nodeInPort(*to_st);
                    const float cp = std::max(45.0f, std::abs(p2.x - p1.x) * 0.45f);
                    const ImVec2 c1(p1.x + cp, p1.y);
                    const ImVec2 c2(p2.x - cp, p2.y);

                    const bool is_sel = (static_cast<int32_t>(ti) == mg_selected_tr_idx);
                    const ImU32 col = is_sel ? IM_COL32(255, 215, 70, 255)
                        : (tr.m_condition == vg::VG_MotionCondition::AfterDuration ? IM_COL32(115, 195, 255, 220)
                          : (tr.m_condition == vg::VG_MotionCondition::Manual ? IM_COL32(180, 140, 255, 220) : IM_COL32(255, 130, 90, 220)));
                    dl->AddBezierCubic(p1, c1, c2, p2, col, is_sel ? 3.5f : 2.2f);

                    // Flecha en p2
                    const ImVec2 dir_v(p2.x - c2.x, p2.y - c2.y);
                    const float dlen = std::max(1e-4f, std::sqrt(dir_v.x * dir_v.x + dir_v.y * dir_v.y));
                    const ImVec2 u(dir_v.x / dlen, dir_v.y / dlen);
                    const ImVec2 perp(-u.y, u.x);
                    dl->AddTriangleFilled(
                        p2,
                        ImVec2(p2.x - u.x * 11.0f + perp.x * 5.0f, p2.y - u.y * 11.0f + perp.y * 5.0f),
                        ImVec2(p2.x - u.x * 11.0f - perp.x * 5.0f, p2.y - u.y * 11.0f - perp.y * 5.0f),
                        col
                    );

                    const ImVec2 mid(0.5f * (p1.x + p2.x), 0.5f * (p1.y + p2.y) - 10.0f);
                    char lbl[32];
                    std::snprintf(lbl, sizeof(lbl), "%.2fs", tr.m_blend_sec);
                    dl->AddText(mid, IM_COL32(220, 230, 245, 230), lbl);

                    // Selección de transición haciendo clic cerca del punto medio
                    const float dxm = mouse_pos.x - mid.x;
                    const float dym = mouse_pos.y - mid.y;
                    if (ImGui::IsWindowHovered() && ImGui::IsMouseClicked(ImGuiMouseButton_Left) && (dxm * dxm + dym * dym) < 225.0f) {
                        mg_selected_tr_idx = static_cast<int32_t>(ti);
                    }
                }

                // Línea temporal mientras se arrastra una nueva conexión desde un puerto de salida
                if (mg_linking_from_id != 0) {
                    if (const vg::VG_MotionState* from_st = motion_graph.findState(mg_linking_from_id)) {
                        const ImVec2 p1 = nodeOutPort(*from_st);
                        dl->AddBezierCubic(p1, ImVec2(p1.x + 50.0f, p1.y), ImVec2(mouse_pos.x - 50.0f, mouse_pos.y), mouse_pos, IM_COL32(255, 235, 100, 230), 2.5f);
                    }
                }

                // 2. Dibujar e interactuar con los nodos de estado
                vg::VG_Index pending_mg_delete_id = 0;
                bool open_mg_node_ctx = false;
                for (vg::VG_Size si = 0; si < motion_graph.m_states.size(); ++si) {
                    vg::VG_MotionState& st = motion_graph.m_states[si];
                    const ImVec2 np0(origin.x + st.m_editor_pos.x, origin.y + st.m_editor_pos.y);
                    const ImVec2 np1(np0.x + node_sz.x, np0.y + node_sz.y);

                    const bool is_sel = (st.m_id == mg_selected_state_id);
                    const bool is_entry = (st.m_id == motion_graph.m_entry_state_id);
                    const bool is_active = motion_graph.m_enabled && (st.m_id == motion_graph.m_current_state_id);

                    const ImU32 hdr_col = (st.m_behavior == vg::VG_RagdollBehavior::WalkCycle) ? IM_COL32(42, 105, 175, 255)
                        : (st.m_behavior == vg::VG_RagdollBehavior::StandBalance) ? IM_COL32(46, 130, 82, 255)
                        : (st.m_behavior == vg::VG_RagdollBehavior::ImpactBrace) ? IM_COL32(185, 105, 35, 255)
                        : IM_COL32(165, 52, 58, 255);
                    const ImU32 border_col = is_active ? IM_COL32(70, 245, 255, 255)
                        : (is_sel ? IM_COL32(255, 215, 70, 255)
                          : (is_entry ? IM_COL32(120, 230, 145, 230) : IM_COL32(85, 92, 110, 220)));

                    dl->AddRectFilled(np0, np1, IM_COL32(36, 40, 50, 245), 6.0f);
                    dl->AddRectFilled(np0, ImVec2(np1.x, np0.y + 22.0f), hdr_col, 6.0f, ImDrawFlags_RoundCornersTop);
                    dl->AddRect(np0, np1, border_col, 6.0f, 0, (is_active || is_sel) ? 2.5f : 1.3f);

                    // Cabecera + info del nodo (recortada antes del botón [x])
                    char title_buf[80];
                    std::snprintf(title_buf, sizeof(title_buf), "%s%s", is_entry ? "[*] " : "", st.m_name.c_str());
                    dl->PushClipRect(np0, ImVec2(np1.x - 23.0f, np0.y + 22.0f), true);
                    dl->AddText(ImVec2(np0.x + 8.0f, np0.y + 4.0f), IM_COL32(248, 250, 255, 255), title_buf);
                    dl->PopClipRect();

                    const char* bname = (st.m_behavior == vg::VG_RagdollBehavior::WalkCycle) ? "Walk"
                        : (st.m_behavior == vg::VG_RagdollBehavior::StandBalance) ? "Stand"
                        : (st.m_behavior == vg::VG_RagdollBehavior::ImpactBrace) ? "Brace" : "Passive";
                    char sub_buf[80];
                    if (st.m_loop) {
                        std::snprintf(sub_buf, sizeof(sub_buf), "%s | LOOP | %.2fm/s", bname, st.m_walk_speed_mps);
                    } else {
                        std::snprintf(sub_buf, sizeof(sub_buf), "%s | %.1fs | %.2fm/s", bname, st.m_duration_sec, st.m_walk_speed_mps);
                    }
                    dl->AddText(ImVec2(np0.x + 8.0f, np0.y + 28.0f), IM_COL32(195, 205, 222, 240), sub_buf);

                    if (st.m_pose_mods.m_crouch_m > 0.01f || st.m_pose_mods.m_upper_body_override > 0.05f || glm::length(st.m_entry_impulse) > 0.1f) {
                        char mod_buf[64];
                        std::snprintf(mod_buf, sizeof(mod_buf), "Crouch:%.2f UB:%.0f%%",
                            st.m_pose_mods.m_crouch_m, st.m_pose_mods.m_upper_body_override * 100.0f);
                        dl->AddText(ImVec2(np0.x + 8.0f, np0.y + 46.0f), IM_COL32(150, 215, 195, 220), mod_buf);
                    }

                    // Barra de progreso en vivo sobre el estado activo
                    if (is_active && st.m_duration_sec > 1e-3f) {
                        const float prog = std::clamp(motion_graph.m_state_time_sec / st.m_duration_sec, 0.0f, 1.0f);
                        dl->AddRectFilled(ImVec2(np0.x + 4.0f, np1.y - 7.0f), ImVec2(np1.x - 4.0f, np1.y - 3.0f), IM_COL32(20, 24, 30, 220), 2.0f);
                        dl->AddRectFilled(ImVec2(np0.x + 4.0f, np1.y - 7.0f), ImVec2(np0.x + 4.0f + (node_sz.x - 8.0f) * prog, np1.y - 3.0f), IM_COL32(70, 245, 255, 255), 2.0f);
                    }

                    // Puertos de entrada (izq) y salida (der)
                    const ImVec2 in_p = nodeInPort(st);
                    const ImVec2 out_p = nodeOutPort(st);
                    dl->AddCircleFilled(in_p, 6.0f, IM_COL32(140, 210, 255, 255));
                    dl->AddCircleFilled(out_p, 6.0f, IM_COL32(255, 195, 85, 255));

                    ImGui::PushID(static_cast<int>(st.m_id) + 50000);

                    // Botón [x] directo en la esquina superior derecha del nodo para eliminar estado
                    const ImVec2 del_p0(np1.x - 20.0f, np0.y + 2.0f);
                    const ImVec2 del_p1(del_p0.x + 18.0f, del_p0.y + 18.0f);
                    ImGui::SetCursorScreenPos(del_p0);
                    ImGui::InvisibleButton("del_node", ImVec2(18.0f, 18.0f));
                    const bool del_hov = ImGui::IsItemHovered();
                    if (del_hov) {
                        ImGui::SetTooltip("Eliminar estado '%s' [Supr]", st.m_name.c_str());
                    }
                    if (ImGui::IsItemClicked(ImGuiMouseButton_Left)) {
                        pending_mg_delete_id = st.m_id;
                    }
                    dl->AddRectFilled(del_p0, del_p1, del_hov ? IM_COL32(225, 62, 62, 250) : IM_COL32(18, 20, 26, 115), 4.0f);
                    const ImVec2 dcx(del_p0.x + 9.0f, del_p0.y + 9.0f);
                    const ImU32 x_col = del_hov ? IM_COL32(255, 255, 255, 255) : IM_COL32(230, 235, 245, 225);
                    dl->AddLine(ImVec2(dcx.x - 4.0f, dcx.y - 4.0f), ImVec2(dcx.x + 4.0f, dcx.y + 4.0f), x_col, 1.7f);
                    dl->AddLine(ImVec2(dcx.x + 4.0f, dcx.y - 4.0f), ImVec2(dcx.x - 4.0f, dcx.y + 4.0f), x_col, 1.7f);

                    // Botón invisible para puerto de salida (iniciar conexión)
                    ImGui::SetCursorScreenPos(ImVec2(out_p.x - 8.0f, out_p.y - 8.0f));
                    ImGui::InvisibleButton("out_port", ImVec2(16.0f, 16.0f));
                    if (ImGui::IsItemActive() && ImGui::IsMouseDragging(ImGuiMouseButton_Left, 2.0f)) {
                        mg_linking_from_id = st.m_id;
                    }

                    // Botón invisible del cuerpo del nodo (seleccionar + arrastrar + recibir conexión)
                    ImGui::SetCursorScreenPos(np0);
                    ImGui::InvisibleButton("node_body", ImVec2(node_sz.x - 10.0f, node_sz.y));
                    if (ImGui::IsItemClicked(ImGuiMouseButton_Left)) {
                        mg_selected_state_id = st.m_id;
                        mg_selected_tr_idx = -1;
                    }
                    if (ImGui::IsItemActive() && ImGui::IsMouseDragging(ImGuiMouseButton_Left) && mg_linking_from_id == 0) {
                        const ImVec2 d = ImGui::GetIO().MouseDelta;
                        st.m_editor_pos.x += d.x;
                        st.m_editor_pos.y += d.y;
                    }
                    const ImVec2 rclick_delta(
                        io.MousePos.x - io.MouseClickedPos[ImGuiMouseButton_Right].x,
                        io.MousePos.y - io.MouseClickedPos[ImGuiMouseButton_Right].y
                    );
                    if (ImGui::IsMouseHoveringRect(np0, np1) &&
                        ImGui::IsMouseReleased(ImGuiMouseButton_Right) &&
                        (rclick_delta.x * rclick_delta.x + rclick_delta.y * rclick_delta.y) < 25.0f) {
                        mg_selected_state_id = st.m_id;
                        mg_selected_tr_idx = -1;
                        mg_ctx_state_id = st.m_id;
                        open_mg_node_ctx = true;
                    }
                    if (mg_linking_from_id != 0 && mg_linking_from_id != st.m_id &&
                        ImGui::IsMouseReleased(ImGuiMouseButton_Left) &&
                        ImGui::IsMouseHoveringRect(np0, np1)) {
                        motion_graph.addTransition(mg_linking_from_id, st.m_id, vg::VG_MotionCondition::AfterDuration, 0.30f);
                        mg_linking_from_id = 0;
                    }
                    ImGui::PopID();
                }

                if (open_mg_node_ctx) {
                    ImGui::OpenPopup("MgNodeContextPopup");
                }
                if (ImGui::BeginPopup("MgNodeContextPopup")) {
                    if (const vg::VG_MotionState* cst = motion_graph.findState(mg_ctx_state_id)) {
                        ImGui::TextDisabled("%s (#%u)", cst->m_name.c_str(), cst->m_id);
                        ImGui::Separator();
                        if (ImGui::MenuItem("Set as Entry")) {
                            motion_graph.m_entry_state_id = cst->m_id;
                        }
                        if (ImGui::MenuItem("Duplicate State")) {
                            const vg::VG_Index nid = motion_graph.duplicateState(cst->m_id);
                            if (nid != 0) mg_selected_state_id = nid;
                        }
                        ImGui::Separator();
                        if (ImGui::MenuItem("Delete State", "Supr")) {
                            pending_mg_delete_id = cst->m_id;
                        }
                    }
                    ImGui::EndPopup();
                }

                if (pending_mg_delete_id != 0) {
                    deleteMotionGraphState(pending_mg_delete_id);
                }

                if (mg_linking_from_id != 0 && ImGui::IsMouseReleased(ImGuiMouseButton_Left)) {
                    mg_linking_from_id = 0;
                }

                if (motion_graph.m_states.empty()) {
                    dl->AddText(
                        ImVec2(canvas_p0.x + 24.0f, canvas_p0.y + canvas_sz.y * 0.45f),
                        IM_COL32(175, 190, 215, 225),
                        "Grafo vacio — usa '+ Add State' o '+ Capture Pose' para crear estados."
                    );
                }

                dl->AddText(ImVec2(canvas_p0.x + 10.0f, canvas_p1.y - 20.0f), IM_COL32(150, 160, 178, 210),
                    "Arrastra nodos | Puerto naranja -> otro nodo conecta | [x], Clic der. o [Supr] elimina estado | Arrastra clic der. mueve lienzo");
            }
            ImGui::EndChild();

            ImGui::SameLine();

            // Derecha: Inspector del Estado / Transición + Compositor de nuevos movimientos
            ImGui::BeginChild("MgInspector", ImVec2(0.0f, 0.0f), true);
            ImGui::PushItemWidth(-FLT_MIN);
            if (mg_selected_tr_idx >= 0 && static_cast<vg::VG_Size>(mg_selected_tr_idx) < motion_graph.m_transitions.size()) {
                const vg::VG_MotionTransition& sel_tr = motion_graph.m_transitions[static_cast<vg::VG_Size>(mg_selected_tr_idx)];
                const vg::VG_MotionState* tr_a = motion_graph.findState(sel_tr.m_from_id);
                const vg::VG_MotionState* tr_b = motion_graph.findState(sel_tr.m_to_id);
                ImGui::TextColored(ImVec4(1.0f, 0.86f, 0.35f, 1.0f), "Transition: %s -> %s",
                    tr_a ? tr_a->m_name.c_str() : "?", tr_b ? tr_b->m_name.c_str() : "?");
                if (ImGui::SmallButton("Delete Selected Transition [Supr]")) {
                    motion_graph.removeTransition(static_cast<vg::VG_Size>(mg_selected_tr_idx));
                    mg_selected_tr_idx = -1;
                    mg_status_msg = "Transicion eliminada.";
                }
                ImGui::Separator();
            }
            vg::VG_MotionState* sel = motion_graph.findState(mg_selected_state_id);
            if (sel != nullptr) {
                ImGui::Text("State #%u", sel->m_id);
                if (ImGui::SmallButton("Set Entry##Top")) {
                    motion_graph.m_entry_state_id = sel->m_id;
                }
                ImGui::SameLine();
                if (ImGui::SmallButton("Duplicate##Top")) {
                    const vg::VG_Index nid = motion_graph.duplicateState(sel->m_id);
                    if (nid != 0) {
                        mg_selected_state_id = nid;
                        sel = motion_graph.findState(mg_selected_state_id);
                    }
                }
                ImGui::SameLine();
                ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.66f, 0.18f, 0.18f, 0.95f));
                ImGui::PushStyleColor(ImGuiCol_ButtonHovered, ImVec4(0.84f, 0.24f, 0.24f, 1.0f));
                ImGui::PushStyleColor(ImGuiCol_ButtonActive, ImVec4(0.52f, 0.12f, 0.12f, 1.0f));
                const bool top_del_clicked = (sel != nullptr) && ImGui::SmallButton("Delete State##Top");
                ImGui::PopStyleColor(3);
                if (top_del_clicked) {
                    deleteMotionGraphState(sel->m_id);
                    sel = nullptr;
                }
                ImGui::Separator();
            }
            if (sel != nullptr) {
                char name_buf[64];
                std::snprintf(name_buf, sizeof(name_buf), "%s", sel->m_name.c_str());
                ImGui::TextDisabled("Name");
                if (ImGui::InputText("##MgStateName", name_buf, sizeof(name_buf))) {
                    sel->m_name = name_buf;
                }

                int beh_i = static_cast<int>(sel->m_behavior);
                ImGui::TextDisabled("Base Behavior");
                if (ImGui::Combo("##MgBeh", &beh_i, "Passive (Limp)\0Stand Balance\0Walk Cycle\0Impact Brace\0")) {
                    sel->m_behavior = static_cast<vg::VG_RagdollBehavior>(beh_i);
                }

                ImGui::TextDisabled("Duration (sec)");
                ImGui::DragFloat("##MgDur", &sel->m_duration_sec, 0.05f, 0.1f, 30.0f, "%.2fs");
                ImGui::Checkbox("Loop State", &sel->m_loop);

                ImGui::TextDisabled("Walk Speed (m/s)");
                ImGui::SliderFloat("##MgSpd", &sel->m_walk_speed_mps, -2.0f, 2.2f, "%.2f");
                ImGui::TextDisabled("Facing Yaw (deg)");
                ImGui::SliderFloat("##MgYaw", &sel->m_facing_yaw_deg, -180.0f, 180.0f, "%.0f deg");
                ImGui::TextDisabled("Motor Strength");
                ImGui::SliderFloat("##MgStr", &sel->m_motor_strength, 0.0f, 2.0f, "%.2f");

                if (ImGui::CollapsingHeader("Pose Modifiers (Custom Motion)", ImGuiTreeNodeFlags_DefaultOpen)) {
                    auto& pm = sel->m_pose_mods;
                    if (biomech_binding.m_active && ImGui::Button("Overwrite from Current Pose")) {
                        capturePoseToMotionState(sel->m_id);
                    }
                    ImGui::TextDisabled("Crouch Depth (m)");
                    ImGui::SliderFloat("##MgCrouch", &pm.m_crouch_m, 0.0f, 0.55f, "%.2f m");
                    ImGui::TextDisabled("Pelvis Height Offset (m)");
                    ImGui::SliderFloat("##MgPelY", &pm.m_pelvis_y_offset_m, -0.85f, 0.35f, "%.2f m");
                    ImGui::TextDisabled("Stride Scale");
                    ImGui::SliderFloat("##MgStride", &pm.m_stride_scale, 0.4f, 1.5f, "%.2fx");
                    ImGui::TextDisabled("Cadence Scale");
                    ImGui::SliderFloat("##MgCadence", &pm.m_cadence_scale, 0.5f, 1.6f, "%.2fx");
                    ImGui::TextDisabled("Torso Pitch / Roll (rad)");
                    ImGui::SliderFloat("##MgTP", &pm.m_torso_pitch_rad, -1.6f, 1.5f, "Pitch %.2f");
                    ImGui::SliderFloat("##MgTR", &pm.m_torso_roll_rad, -0.8f, 0.8f, "Roll %.2f");
                    ImGui::TextDisabled("Head Yaw (rad)");
                    ImGui::SliderFloat("##MgHY", &pm.m_head_yaw_rad, -0.9f, 0.9f, "%.2f");
                    ImGui::TextDisabled("Upper-Body Override (0=Gait, 1=Custom)");
                    ImGui::SliderFloat("##MgUBO", &pm.m_upper_body_override, 0.0f, 1.0f, "%.2f");
                    ImGui::TextDisabled("Arm L / R Pitch (rad)");
                    ImGui::SliderFloat("##MgALP", &pm.m_arm_l_pitch_rad, -2.9f, 1.4f, "L %.2f");
                    ImGui::SliderFloat("##MgARP", &pm.m_arm_r_pitch_rad, -2.9f, 1.4f, "R %.2f");
                    ImGui::TextDisabled("Elbow L / R Flex (rad)");
                    ImGui::SliderFloat("##MgELF", &pm.m_elbow_l_flex_rad, 0.0f, 2.2f, "L %.2f");
                    ImGui::SliderFloat("##MgERF", &pm.m_elbow_r_flex_rad, 0.0f, 2.2f, "R %.2f");
                    ImGui::TextDisabled("Hip L / R Flex (rad)");
                    ImGui::SliderFloat("##MgHLF", &pm.m_hip_l_flex_rad, -1.0f, 1.95f, "L %.2f");
                    ImGui::SliderFloat("##MgHRF", &pm.m_hip_r_flex_rad, -1.0f, 1.95f, "R %.2f");
                    ImGui::TextDisabled("Knee L / R Flex (rad)");
                    ImGui::SliderFloat("##MgKLF", &pm.m_knee_l_flex_rad, 0.0f, 2.15f, "L %.2f");
                    ImGui::SliderFloat("##MgKRF", &pm.m_knee_r_flex_rad, 0.0f, 2.15f, "R %.2f");
                    ImGui::TextDisabled("Wave Hand Oscillation (rad)");
                    ImGui::SliderFloat("##MgWave", &pm.m_wave_amp_rad, 0.0f, 0.9f, "%.2f");
                }

                if (ImGui::CollapsingHeader("Entry Impulse & Gravity")) {
                    ImGui::TextDisabled("Chest Entry Impulse (m/s)");
                    ImGui::DragFloat3("##MgImp", &sel->m_entry_impulse.x, 0.1f, -10.0f, 10.0f, "%.2f");
                    ImGui::Checkbox("Override Gravity", &sel->m_use_gravity_override);
                    if (sel->m_use_gravity_override) {
                        ImGui::TextDisabled("Gravity Y (m/s^2)");
                        ImGui::SliderFloat("##MgGravY", &sel->m_gravity_override.y, -20.0f, 0.0f, "%.2f");
                    }
                }

                // Crear un nuevo movimiento combinando este estado (piernas) + otro estado (torso/brazos)
                if (ImGui::CollapsingHeader("Derive / Blend New Motion", ImGuiTreeNodeFlags_DefaultOpen)) {
                    ImGui::TextWrapped("Combina locomocion de '%s' con tren superior de otro estado:", sel->m_name.c_str());
                    if (mg_blend_upper_idx >= static_cast<int>(motion_graph.m_states.size())) {
                        mg_blend_upper_idx = 0;
                    }
                    const char* cur_up_name = (!motion_graph.m_states.empty())
                        ? motion_graph.m_states[static_cast<vg::VG_Size>(mg_blend_upper_idx)].m_name.c_str()
                        : "(none)";
                    ImGui::TextDisabled("Upper-Body Source State");
                    if (ImGui::BeginCombo("##MgBlendSrc", cur_up_name)) {
                        for (vg::VG_Size k = 0; k < motion_graph.m_states.size(); ++k) {
                            const bool s = (static_cast<int>(k) == mg_blend_upper_idx);
                            if (ImGui::Selectable(motion_graph.m_states[k].m_name.c_str(), s)) {
                                mg_blend_upper_idx = static_cast<int>(k);
                            }
                        }
                        ImGui::EndCombo();
                    }
                    ImGui::TextDisabled("Upper-Body Blend Weight");
                    ImGui::SliderFloat("##MgBlendW", &mg_blend_weight, 0.0f, 1.0f, "%.2f");
                    if (ImGui::Button("Create Blended State")) {
                        if (!motion_graph.m_states.empty()) {
                            const vg::VG_Index up_id = motion_graph.m_states[static_cast<vg::VG_Size>(mg_blend_upper_idx)].m_id;
                            const vg::VG_Index nid = motion_graph.createDerivedBlendedState(sel->m_id, up_id, mg_blend_weight);
                            if (nid != 0) {
                                mg_selected_state_id = nid;
                                mg_status_msg = "Nuevo movimiento derivado creado.";
                            }
                        }
                    }
                }

                ImGui::Separator();
                if (ImGui::Button("Set Entry##Bottom")) {
                    motion_graph.m_entry_state_id = sel->m_id;
                }
                ImGui::SameLine();
                if (ImGui::Button("Duplicate##Bottom")) {
                    const vg::VG_Index nid = motion_graph.duplicateState(sel->m_id);
                    if (nid != 0) mg_selected_state_id = nid;
                }
                ImGui::SameLine();
                if (ImGui::Button("Delete State##Bottom")) {
                    deleteMotionGraphState(sel->m_id);
                }

                // Transiciones salientes del estado seleccionado
                if (vg::VG_MotionState* sel2 = motion_graph.findState(mg_selected_state_id)) {
                    ImGui::Separator();
                    ImGui::Text("Outgoing Transitions");
                    for (vg::VG_Size ti = 0; ti < motion_graph.m_transitions.size(); ++ti) {
                        vg::VG_MotionTransition& tr = motion_graph.m_transitions[ti];
                        if (tr.m_from_id != sel2->m_id) continue;
                        const vg::VG_MotionState* dst = motion_graph.findState(tr.m_to_id);
                        ImGui::PushID(static_cast<int>(ti) + 60000);
                        ImGui::Text("-> %s", dst ? dst->m_name.c_str() : "?");
                        int cond_i = static_cast<int>(tr.m_condition);
                        if (ImGui::Combo("##TrCond", &cond_i, "After Duration\0On Balance Lost\0On Impact\0Manual\0")) {
                            tr.m_condition = static_cast<vg::VG_MotionCondition>(cond_i);
                        }
                        ImGui::DragFloat("##TrBlend", &tr.m_blend_sec, 0.02f, 0.0f, 3.0f, "Blend %.2fs");
                        if (tr.m_condition == vg::VG_MotionCondition::OnBalanceLost || tr.m_condition == vg::VG_MotionCondition::OnImpact) {
                            ImGui::DragFloat("##TrThresh", &tr.m_threshold, 0.05f, 0.05f, 10.0f, "Thresh %.2f");
                        }
                        if (tr.m_condition == vg::VG_MotionCondition::Manual && ImGui::SmallButton("Trigger Now")) {
                            motion_graph.triggerManual(tr.m_to_id);
                        }
                        if (ImGui::SmallButton("Remove Transition")) {
                            motion_graph.removeTransition(ti);
                            mg_selected_tr_idx = -1;
                            ImGui::PopID();
                            break;
                        }
                        ImGui::Separator();
                        ImGui::PopID();
                    }
                }
            } else if (motion_graph.findState(mg_selected_state_id) == nullptr) {
                ImGui::TextDisabled("Selecciona un nodo en el lienzo o pulsa '+ Add State'.");
            }
            ImGui::PopItemWidth();
            ImGui::EndChild();
        } else {
            mg_is_focused = false;
        }
        ImGui::End();

        rlImGuiEnd();
        if (trigger_single_shot) {
            capture_recorder.captureSingleShot();
        }
        capture_recorder.updateAndCaptureFrame(frame_dt_sec);
        EndDrawing();

        if (visual_audit) {
            namespace fs = std::filesystem;
            fs::create_directories(visual_audit_dir);

            auto saveViewportPng = [&](const char* fname) {
                rlDrawRenderBatchActive();
                Image shot = LoadImageFromTexture(viewport_rt.texture);
                ImageFlipVertical(&shot);
                const std::string out_p = visual_audit_dir + "/" + fname;
                ExportImage(shot, out_p.c_str());
                UnloadImage(shot);
            };
            auto saveScreenPng = [&](const char* fname) {
                rlDrawRenderBatchActive();
                Image shot = LoadImageFromScreen();
                const std::string out_p = visual_audit_dir + "/" + fname;
                ExportImage(shot, out_p.c_str());
                UnloadImage(shot);
            };
            auto stepSimFrames = [&](int n_frames) {
                const vg::VG_Real sub_dt = fixed_dt_sec / static_cast<vg::VG_Real>(substeps);
                for (int fi = 0; fi < n_frames; ++fi) {
                    timeline_events.evaluate(timeline_sim_sec, rigid_bodies, biomech_binding, active_ragdoll, solver.m_gravity);
                    for (vg::VG_Index s = 0; s < substeps; ++s) {
                        if (drive_mode && vehicle_drive.m_entity_id == scene.m_selected_id) {
                            vg::VG_VehicleInput vi{};
                            vi.m_throttle = 1.0f;
                            vg::vg_stepVehicleDrive(vehicle_drive, particles, vi, solver.m_ground_y_m, sub_dt,
                                static_level_active ? &static_level_bvh : nullptr);
                        }
                        if (active_ragdoll.m_active && biomech_binding.m_active) {
                            active_ragdoll.step(
                                rigid_bodies, biomech_system, biomech_binding, solver.m_ground_y_m,
                                static_level_active ? &static_level_bvh : nullptr, sub_dt, solver.m_gravity
                            );
                        }
                        solver.step(particles, sub_dt, 1);
                        vg::vg_stepRigidBodiesWithConstraints(
                            rigid_bodies, solver.m_gravity, solver.m_ground_y_m, sub_dt, 1,
                            [&](vg::VG_RigidBodySystem& rb, vg::VG_Real h) {
                                if (active_ragdoll.m_active && biomech_binding.m_active) {
                                    active_ragdoll.solvePoseMotorsXPBD(rb, biomech_binding, h);
                                }
                                if (!biomech_system.empty()) {
                                    biomech_system.solve(rb, h);
                                }
                            }
                        );
                        if (static_level_active) {
                            vg::vg_solveRigidBodiesVsStaticBvh(rigid_bodies, static_level_bvh);
                        }
                        vg::vg_solveRigidParticleCollisions(rigid_bodies, particles, solver.m_particle_radius_m, 0.45f, sub_dt);
                    }
                    timeline_sim_sec += fixed_dt_sec;
                    ++physics_steps;
                }
            };
            auto aimCamOnPelvis = [&](const vg::VG_Vec3& rel_offset) {
                if (active_ragdoll.m_pelvis_bone >= 0 &&
                    static_cast<vg::VG_Size>(active_ragdoll.m_pelvis_bone) < biomech_binding.m_bone_to_rigid.size()) {
                    const vg::VG_Index prb = biomech_binding.m_bone_to_rigid[static_cast<vg::VG_Size>(active_ragdoll.m_pelvis_bone)];
                    if (prb < rigid_bodies.size()) {
                        const vg::VG_Vec3 pp = rigid_bodies.m_positions[prb];
                        camera.target = {pp.x, std::max(0.5f, pp.y - 0.05f), pp.z};
                        camera.position = {pp.x + rel_offset.x, pp.y + rel_offset.y, pp.z + rel_offset.z};
                        syncOrbitFromCamera();
                    }
                }
            };

            ++verify_frame;
            switch (verify_frame) {
                case 3:
                    stepSimFrames(45);
                    break;
                case 5:
                    saveScreenPng("01_initial_editor_scene.png");
                    loadAnatomicalHumanShowcase();
                    stepSimFrames(30);
                    break;
                case 7:
                    saveScreenPng("02_human_ecorche_stand.png");
                    anatomy_layers.m_skin_mode = 2;
                    break;
                case 9:
                    saveViewportPng("03_human_solid_skin.png");
                    anatomy_layers.m_skin_mode = 1;
                    break;
                case 11:
                    saveViewportPng("04_human_xray_skin.png");
                    anatomy_layers.m_skin_mode = 0;
                    active_ragdoll.m_behavior = vg::VG_RagdollBehavior::WalkCycle;
                    active_ragdoll.m_walk_speed_mps = 1.25f;
                    stepSimFrames(35);
                    aimCamOnPelvis({2.1f, 0.35f, 1.3f});
                    break;
                case 13:
                    saveViewportPng("05_human_walk_stride_a.png");
                    stepSimFrames(25);
                    aimCamOnPelvis({2.1f, 0.35f, 1.3f});
                    break;
                case 15:
                    saveViewportPng("06_human_walk_stride_b.png");
                    loadAnatomicalHumanShowcase();
                    active_ragdoll.m_behavior = vg::VG_RagdollBehavior::WalkCycle;
                    active_ragdoll.m_facing_yaw_rad = glm::radians(90.0f);
                    active_ragdoll.m_current_yaw_rad = glm::radians(90.0f);
                    active_ragdoll.m_walk_speed_mps = 1.5f;
                    stepSimFrames(60);
                    aimCamOnPelvis({1.2f, 0.40f, 2.2f});
                    break;
                case 17:
                    saveViewportPng("07_human_walk_yaw90.png");
                    loadAnatomicalHumanShowcase();
                    active_ragdoll.m_behavior = vg::VG_RagdollBehavior::WalkCycle;
                    stepSimFrames(25);
                    timeline_events.addEvent({timeline_sim_sec, vg::VG_TimelineEventType::RagdollChestImpulse, {5.5f, 0.4f, 1.5f}, vg::VG_RagdollBehavior::ImpactBrace, 0});
                    stepSimFrames(35);
                    aimCamOnPelvis({2.4f, 0.8f, 2.6f});
                    break;
                case 19:
                    saveViewportPng("08_human_shove_collapse.png");
                    loadAnatomicalHumanShowcase();
                    timeline_events.addEvent({0.0f, vg::VG_TimelineEventType::GravityChange, {0.0f, -2.5f, 0.0f}, vg::VG_RagdollBehavior::StandBalance, 0});
                    active_ragdoll.m_behavior = vg::VG_RagdollBehavior::StandBalance;
                    stepSimFrames(60);
                    aimCamOnPelvis({2.0f, 0.45f, 2.4f});
                    break;
                case 21:
                    saveViewportPng("09_human_low_gravity.png");
                    loadAnatomicalHumanShowcase();
                    loadStaticLevel("assets/demo_arena_level.glb");
                    active_ragdoll.m_behavior = vg::VG_RagdollBehavior::WalkCycle;
                    stepSimFrames(55);
                    aimCamOnPelvis({3.0f, 1.1f, 3.2f});
                    break;
                case 23:
                    saveViewportPng("10_human_arena_bvh.png");
                    unloadStaticLevel();
                    clearBiomechAndRigState();
                    scene.clear(particles, solver, rigid_bodies);
                    rig_preview.m_offset = vg::VG_Vec3(0.0f);
                    rig_preview.m_show_bones = false;
                    anatomy_layers.m_skin_mode = 2;
                    rig_preview.load("assets/humanoid_rig.glb", rig_preview_gpu);
                    if (rig_preview.m_active && rig_preview.m_asset.hasArmature()) {
                        vg::vg_buildBiomechRigFromArmature(rig_preview.m_asset.m_armature, rigid_bodies, biomech_system, biomech_binding, {0.0f, 0.02f, 0.0f}, 1);
                        active_ragdoll.init(rigid_bodies, biomech_binding);
                        active_ragdoll.m_behavior = vg::VG_RagdollBehavior::WalkCycle;
                    }
                    stepSimFrames(45);
                    aimCamOnPelvis({2.2f, 0.45f, 2.2f});
                    break;
                case 25:
                    saveViewportPng("11_tpose_humanoid_walk.png");
                    clearBiomechAndRigState();
                    drive_mode = false;
                    show_beams_nodes = false;
                    buildFlexbodyCrashScene(scene, particles, solver, rigid_bodies);
                    camera.target = {0.4f, 0.7f, 0.0f};
                    camera.position = {1.5f, 2.4f, 6.8f};
                    syncOrbitFromCamera();
                    stepSimFrames(35);
                    break;
                case 27:
                    saveViewportPng("12_flexbody_car_crash.png");
                    clearBiomechAndRigState();
                    show_beams_nodes = false;
                    buildCarVsCarCrashScene(scene, particles, solver, rigid_bodies);
                    camera.target = {0.0f, 0.7f, 0.0f};
                    camera.position = {1.8f, 2.6f, 7.6f};
                    syncOrbitFromCamera();
                    stepSimFrames(35);
                    break;
                case 29:
                    saveViewportPng("13_car_vs_car_crash.png");
                    clearBiomechAndRigState();
                    show_beams_nodes = false;
                    buildBeamNGArenaScene(scene, particles, solver, rigid_bodies);
                    if (const vg::VG_Entity* car = scene.findEntity(scene.m_selected_id)) {
                        vg::vg_initVehicleDrive(vehicle_drive, car->m_id, car->m_particle_begin, car->m_particle_count, particles);
                    }
                    drive_mode = true;
                    camera.target = {0.5f, 0.7f, 0.0f};
                    camera.position = {-3.5f, 3.2f, 8.5f};
                    syncOrbitFromCamera();
                    stepSimFrames(45);
                    break;
                case 31:
                    saveViewportPng("14_beamng_arena_drive.png");
                    loadAnatomicalHumanShowcase();
                    clearBiomechAndRigState();
                    drive_mode = false;
                    show_beams_nodes = true;
                    buildInitialEditorScene(scene, particles, solver, rigid_bodies);
                    camera.target = {0.2f, 1.0f, 0.0f};
                    camera.position = {4.2f, 2.8f, 5.8f};
                    syncOrbitFromCamera();
                    stepSimFrames(20);
                    break;
                case 33:
                    saveScreenPng("15_scene_switch_clean.png");
                    std::printf("[visual-audit] 15/15 PNGs saved to %s\n", visual_audit_dir.c_str());
                    std::fflush(stdout);
                    break;
                default:
                    break;
            }
            if (verify_frame >= 33) {
                break;
            }
        } else if (verify_flexbody) {
            ++verify_frame;
            if (verify_frame == 3) {
                std::filesystem::create_directories("captures");
                rlDrawRenderBatchActive();
                Image img = LoadImageFromScreen();
                ExportImage(img, "captures/verify_flexbody_start.png");
                UnloadImage(img);

                const vg::VG_Real sub_dt = fixed_dt_sec / static_cast<vg::VG_Real>(substeps);
                for (int step_i = 0; step_i < 35; ++step_i) {
                    for (vg::VG_Index s = 0; s < substeps; ++s) {
                        solver.step(particles, sub_dt, 1);
                        vg::vg_stepRigidBodies(rigid_bodies, solver.m_gravity, solver.m_ground_y_m, sub_dt, 1);
                        vg::vg_solveRigidParticleCollisions(rigid_bodies, particles, solver.m_particle_radius_m, 0.45f);
                    }
                    ++physics_steps;
                }
            } else if (verify_frame == 6) {
                std::filesystem::create_directories("captures");
                rlDrawRenderBatchActive();
                Image img = LoadImageFromScreen();
                ExportImage(img, "captures/verify_flexbody_impact.png");
                UnloadImage(img);

                vg::VG_Size total_verts = 0;
                vg::VG_Size total_tris = 0;
                for (const vg::VG_FlexbodyMesh& fb : scene.m_flexbodies) {
                    total_verts += fb.m_deformed_vertices.size();
                    total_tris += fb.m_indices.size() / 3;
                }
                vg::VG_Index broken_beams = 0;
                vg::VG_Real max_dent = 0.0f;
                for (const vg::VG_DistanceConstraint& dc : solver.m_distance_constraints) {
                    if (dc.m_broken != 0) {
                        ++broken_beams;
                    } else if (dc.m_initial_rest_length_m > 1e-6f) {
                        const vg::VG_Real d = std::abs(dc.m_rest_length_m - dc.m_initial_rest_length_m) / dc.m_initial_rest_length_m;
                        max_dent = std::max(max_dent, d);
                    }
                }
                std::printf("flexbodies=%zu verts=%zu tris=%zu broken_beams=%u max_dent=%.1f%%\n",
                    scene.m_flexbodies.size(), total_verts, total_tris, broken_beams, max_dent * 100.0f);
                std::fflush(stdout);
                break;
            }
        } else if (verify_car_vs_car) {
            ++verify_frame;
            if (verify_frame == 3) {
                // Reproducir session_016: arrastrar Car A de un lado a otro atravesando Car B en [PLAY]
                const vg::VG_Real sub_dt = fixed_dt_sec / static_cast<vg::VG_Real>(substeps);
                for (int step_i = 0; step_i < 60; ++step_i) {
                    if (!scene.m_entities.empty()) {
                        const vg::VG_Entity& ea = scene.m_entities[0];
                        const vg::VG_Real dx = (step_i < 20) ? 0.28f : ((step_i < 40) ? -0.32f : 0.24f);
                        for (vg::VG_Index i = 0; i < ea.m_particle_count; ++i) {
                            const vg::VG_Size pi = ea.m_particle_begin + i;
                            particles.m_positions[pi].x += dx;
                            particles.m_prev_positions[pi].x += dx;
                            particles.m_velocities[pi] = vg::VG_Vec3(0.0f);
                        }
                    }
                    for (vg::VG_Index s = 0; s < substeps; ++s) {
                        solver.step(particles, sub_dt, 1);
                        vg::vg_stepRigidBodies(rigid_bodies, solver.m_gravity, solver.m_ground_y_m, sub_dt, 1);
                        vg::vg_solveRigidParticleCollisions(rigid_bodies, particles, solver.m_particle_radius_m, 0.45f);
                    }
                    ++physics_steps;
                }
            } else if (verify_frame == 6) {
                std::filesystem::create_directories("captures");
                rlDrawRenderBatchActive();
                Image img = LoadImageFromScreen();
                ExportImage(img, "captures/verify_car_vs_car.png");
                UnloadImage(img);

                vg::VG_Real max_visible_tri_edge = 0.0f;
                vg::VG_Size torn_tris = 0;
                for (const vg::VG_FlexbodyMesh& fb : scene.m_flexbodies) {
                    for (vg::VG_Size i = 0; i + 2 < fb.m_indices.size(); i += 3) {
                        if (fb.isTriangleTorn(i)) {
                            ++torn_tris;
                            continue;
                        }
                        const vg::VG_Vec3& p0 = fb.m_deformed_vertices[fb.m_indices[i]];
                        const vg::VG_Vec3& p1 = fb.m_deformed_vertices[fb.m_indices[i + 1]];
                        const vg::VG_Vec3& p2 = fb.m_deformed_vertices[fb.m_indices[i + 2]];
                        max_visible_tri_edge = std::max(max_visible_tri_edge, glm::length(p1 - p0));
                        max_visible_tri_edge = std::max(max_visible_tri_edge, glm::length(p2 - p1));
                        max_visible_tri_edge = std::max(max_visible_tri_edge, glm::length(p0 - p2));
                    }
                }
                vg::VG_Index broken_beams = 0;
                vg::VG_Real max_dent = 0.0f;
                for (const vg::VG_DistanceConstraint& dc : solver.m_distance_constraints) {
                    if (dc.m_broken != 0) ++broken_beams;
                    else if (dc.m_initial_rest_length_m > 1e-6f) {
                        max_dent = std::max(max_dent, std::abs(dc.m_rest_length_m - dc.m_initial_rest_length_m) / dc.m_initial_rest_length_m);
                    }
                }
                std::printf("max_visible_tri_edge=%.3f torn_tris=%zu broken_beams=%u max_dent=%.1f%%\n",
                    max_visible_tri_edge, torn_tris, broken_beams, max_dent * 100.0f);
                std::fflush(stdout);
                break;
            }
        }
    }

    static_level_gpu.unload();
    rig_preview_gpu.unload();
    pbr_renderer.shutdown();
    UnloadRenderTexture(viewport_rt);
    rlImGuiShutdown();
    CloseWindow();
    return 0;
}
