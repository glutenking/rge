#pragma once

#include "renderer/vg_pbr_renderer.hpp"
#include "vg/vg_active_ragdoll.hpp"
#include "vg/vg_biomechanics.hpp"
#include "vg/vg_gltf_loader.hpp"
#include "vg/vg_input.hpp"
#include "vg/vg_motion_graph.hpp"
#include "vg/vg_particle_system.hpp"
#include "vg/vg_prefab.hpp"
#include "vg/vg_rigid_body.hpp"
#include "vg/vg_scene.hpp"
#include "vg/vg_scene_io.hpp"
#include "vg/vg_trigger_volume.hpp"
#include "vg/vg_types.hpp"
#include "vg/vg_xpbd_solver.hpp"

#include <glm/gtc/matrix_transform.hpp>
#include <imgui.h>

#include <algorithm>
#include <cfloat>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <filesystem>
#include <functional>
#include <string>
#include <vector>

namespace vg {

struct VG_GlbRigPreviewState {
    bool m_active = false;
    bool m_show_bones = true;
    VG_GlbAsset m_asset;
    VG_Vec3 m_offset{0.0f, 0.0f, 2.5f};
    VG_SignedIndex m_selected_bone = 0;
    float m_bone_rot_z_deg = 0.0f;
    float m_bone_rot_x_deg = 0.0f;
    std::vector<VG_Mat4> m_local_pose;
    std::vector<VG_Mat4> m_global_pose;
    std::vector<VG_Mat4> m_skin_mats;
    std::vector<VG_Vec3> m_skinned_pos;
    std::vector<VG_Vec3> m_skinned_nrm;

    void load(const std::string& path, VG_PbrAssetGpu& gpu) {
        if (vg_loadGlbAsset(path, m_asset)) {
            m_active = true;
            m_selected_bone = m_asset.hasArmature() ? 0 : -1;
            m_bone_rot_z_deg = 0.0f;
            m_bone_rot_x_deg = 0.0f;
            m_asset.m_armature.fillRestLocalPose(m_local_pose);
            gpu.uploadFromAsset(m_asset, true);
            updateSkinning(gpu);
        }
    }

    void updateSkinning(VG_PbrAssetGpu& gpu) {
        if (!m_active) return;
        if (m_asset.hasArmature()) {
            m_asset.m_armature.fillRestLocalPose(m_local_pose);
            if (m_selected_bone >= 0 && static_cast<VG_Size>(m_selected_bone) < m_local_pose.size()) {
                VG_Mat4 rot = glm::rotate(VG_Mat4(1.0f), glm::radians(m_bone_rot_z_deg), VG_Vec3(0.0f, 0.0f, 1.0f));
                rot = glm::rotate(rot, glm::radians(m_bone_rot_x_deg), VG_Vec3(1.0f, 0.0f, 0.0f));
                m_local_pose[static_cast<VG_Size>(m_selected_bone)] =
                    m_asset.m_armature.m_bones[static_cast<VG_Size>(m_selected_bone)].m_rest_local_matrix * rot;
            }
            m_asset.m_armature.computeGlobalTransforms(m_local_pose, m_global_pose);
            m_asset.m_armature.computeSkinMatrices(m_global_pose, m_skin_mats);
            vg_skinMeshCpu(m_asset.m_mesh, m_skin_mats, m_skinned_pos, m_skinned_nrm);
            gpu.updateDynamicVertices(m_skinned_pos, m_skinned_nrm);
        } else {
            m_skinned_pos = m_asset.m_mesh.m_positions;
            m_skinned_nrm = m_asset.m_mesh.m_normals;
            m_global_pose.clear();
        }
    }

    void clear() {
        m_active = false;
        m_selected_bone = 0;
        m_bone_rot_z_deg = 0.0f;
        m_bone_rot_x_deg = 0.0f;
        m_local_pose.clear();
        m_global_pose.clear();
        m_skin_mats.clear();
        m_skinned_pos.clear();
        m_skinned_nrm.clear();
    }
};

struct VG_InspectorPanelContext {
    VG_Scene& m_scene;
    VG_ParticleSystem& m_particles;
    VG_XpbdSolver& m_solver;
    VG_RigidBodySystem& m_rigid_bodies;
    VG_TriggerSystem& m_trigger_system;
    VG_Index& m_selected_trigger_id;
    const VG_MotionGraph& m_motion_graph;

    VG_GlbRigPreviewState& m_rig_preview;
    VG_PbrAssetGpu& m_rig_preview_gpu;
    VG_BiomechSystem& m_biomech_system;
    VG_BiomechRigBinding& m_biomech_binding;
    VG_FleshLayer& m_biomech_flesh;
    VG_ActiveRagdollController& m_active_ragdoll;
    VG_AnatomyLayerSettings& m_anatomy_layers;

    VG_PbrRenderSettings& m_pbr_cfg;
    VG_EnvironmentSettings& m_env_settings;
    float& m_sun_azimuth_deg;
    float& m_sun_elevation_deg;

    const VG_GlbAsset& m_static_level_asset;
    const VG_TriangleBvh& m_static_level_bvh;
    bool& m_static_level_active;
    bool& m_show_bvh_bounds;

    bool& m_skeleton_edit_mode;
    int32_t& m_skel_tool;
    VG_SignedIndex& m_selected_node_idx;
    VG_SignedIndex& m_connect_node_a;
    VG_Real& m_launch_speed_mps;

    bool& m_is_playing;
    bool& m_solid_shading;
    bool& m_show_flexbodies;
    bool& m_show_beams_nodes;
    bool& m_drive_mode;
    bool& m_follow_camera;
    bool& m_show_biomech_overlay;
    bool& m_show_biomech_hitboxes;
    bool& m_demo_muscle_wave;
    bool& m_has_play_snapshot;

    VG_Real& m_node_grab_stiffness;
    std::size_t m_pinned_node_count = 0;

    bool m_possess_active = false;
    VG_Index m_possess_entity_id = VG_INVALID_ENTITY_ID;
    VG_InputContext m_possess_context = VG_InputContext::Global;
    VG_Index m_vehicle_drive_entity_id = VG_INVALID_ENTITY_ID;

    std::function<std::string(const std::string&)> m_prefab_slug;
    std::function<void(const VG_Prefab&)> m_save_prefab;
    std::function<void()> m_exit_possess;
    std::function<void(VG_InputContext, VG_Index)> m_enter_possess;
    std::function<void()> m_unpin_all_nodes;
    std::function<void(VG_EnvironmentSettings&)> m_update_sun_from_angles;
    std::function<void()> m_unload_static_level;
    std::function<void(const std::string&)> m_load_static_level;
    std::function<void()> m_load_anatomical_human;
    std::function<void(VG_Index)> m_capture_pose_to_graph;
    std::function<void(uint32_t)> m_remove_grouped_bone_rigids;
};

inline void vg_drawInspectorPanel(VG_InspectorPanelContext& ctx) {
    if (ImGui::Begin("Inspector")) {
        ImGui::PushItemWidth(-FLT_MIN);
        if (VG_Entity* sel = ctx.m_scene.findEntity(ctx.m_scene.m_selected_id)) {
            char name_buf[128];
            std::snprintf(name_buf, sizeof(name_buf), "%s", sel->m_name.c_str());
            ImGui::TextDisabled("Name");
            if (ImGui::InputText("##Name", name_buf, sizeof(name_buf))) {
                sel->m_name = name_buf;
            }

            const bool is_rigid = (sel->m_rigid_index >= 0 && static_cast<VG_Size>(sel->m_rigid_index) < ctx.m_rigid_bodies.size());
            const bool is_soft = (sel->m_particle_count > 0);
            const bool is_static_body = (!is_soft && sel->m_descriptor.m_material.m_mass_kg <= 0.0f);
            ImGui::TextDisabled("ID: %u  |  Type: %s", sel->m_id, is_soft ? "SoftBody" : (is_static_body ? "Static" : "RigidBody"));
            if (!is_static_body || is_soft) {
                const bool is_this_possessed = ctx.m_possess_active && ctx.m_possess_entity_id == sel->m_id;
                if (is_this_possessed) {
                    if (ImGui::Button("Exit Possess [Esc]", ImVec2(-FLT_MIN, 0.0f))) {
                        if (ctx.m_exit_possess) ctx.m_exit_possess();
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
                        (ctx.m_drive_mode && ctx.m_vehicle_drive_entity_id == sel->m_id)
                    );
                    if (ImGui::Button(looks_like_vehicle ? "Possess Vehicle" : "Possess", ImVec2(-FLT_MIN, 0.0f))) {
                        if (ctx.m_enter_possess) {
                            ctx.m_enter_possess(looks_like_vehicle ? VG_InputContext::Vehicle : VG_InputContext::Object, sel->m_id);
                        }
                    }
                    if (is_soft && !looks_like_vehicle) {
                        if (ImGui::SmallButton("Possess as Vehicle")) {
                            if (ctx.m_enter_possess) {
                                ctx.m_enter_possess(VG_InputContext::Vehicle, sel->m_id);
                            }
                        }
                    }
                }
            }
            ImGui::Separator();

            // --- Transform ---
            if (ImGui::CollapsingHeader("Transform", ImGuiTreeNodeFlags_DefaultOpen)) {
                VG_Vec3 pos = ctx.m_scene.getEntityPosition(*sel, ctx.m_particles, ctx.m_rigid_bodies);
                VG_Vec3 new_pos = pos;
                ImGui::TextDisabled("Position (X / Y / Z)");
                if (ImGui::DragFloat3("##TransformPos", &new_pos.x, 0.05f)) {
                    const VG_Vec3 delta = new_pos - pos;
                    if (is_rigid) {
                        const VG_Size r_idx = static_cast<VG_Size>(sel->m_rigid_index);
                        ctx.m_rigid_bodies.wakeIsland(static_cast<VG_Index>(r_idx));
                        ctx.m_rigid_bodies.m_positions[r_idx] = new_pos;
                        ctx.m_rigid_bodies.m_prev_positions[r_idx] = new_pos;
                    } else if (is_soft) {
                        for (VG_Index i = 0; i < sel->m_particle_count; ++i) {
                            const VG_Size p_idx = sel->m_particle_begin + i;
                            ctx.m_particles.m_positions[p_idx] += delta;
                            ctx.m_particles.m_prev_positions[p_idx] += delta;
                        }
                    }
                }

                if (is_rigid) {
                    const VG_Size r_idx = static_cast<VG_Size>(sel->m_rigid_index);
                    VG_Vec3 he = ctx.m_rigid_bodies.m_half_extents[r_idx];
                    ImGui::TextDisabled("Half Extents (X / Y / Z)");
                    if (ImGui::DragFloat3("##HalfExtents", &he.x, 0.02f, 0.1f, 5.0f)) {
                        ctx.m_rigid_bodies.m_half_extents[r_idx] = glm::max(he, VG_Vec3(0.05f));
                        sel->m_initial_half_extents = ctx.m_rigid_bodies.m_half_extents[r_idx];
                        const VG_Real mass = (ctx.m_rigid_bodies.m_inv_masses[r_idx] > 0.0f) ? (1.0f / ctx.m_rigid_bodies.m_inv_masses[r_idx]) : 0.0f;
                        ctx.m_rigid_bodies.m_inv_inertias[r_idx] = VG_RigidBodySystem::computeBoxInvInertia(mass, ctx.m_rigid_bodies.m_half_extents[r_idx]);
                        ctx.m_rigid_bodies.wakeBody(static_cast<VG_Index>(r_idx));
                    }
                }
            }

            // --- Physics Flags & State ---
            if (ImGui::CollapsingHeader("Behavior & Flags", ImGuiTreeNodeFlags_DefaultOpen)) {
                auto flagCheckbox = [&](const char* label, VG_BodyFlags flag) {
                    bool val = sel->m_descriptor.hasFlag(flag);
                    if (ImGui::Checkbox(label, &val)) {
                        sel->m_descriptor.setFlag(flag, val);
                    }
                };
                flagCheckbox("Gravity", VG_BODY_FLAG_GRAVITY);
                flagCheckbox("Can Sleep", VG_BODY_FLAG_CAN_SLEEP);
                flagCheckbox("Wake With Island", VG_BODY_FLAG_WAKE_WITH_ISLAND);
                flagCheckbox("Pickable", VG_BODY_FLAG_PICKABLE);

                if (is_rigid) {
                    const VG_Size r_idx = static_cast<VG_Size>(sel->m_rigid_index);
                    const bool sleeping = (ctx.m_rigid_bodies.m_is_sleeping[r_idx] != 0);
                    ImGui::Text("State: %s", sleeping ? "SLEEPING" : "AWAKE");
                    ImGui::SameLine();
                    if (ImGui::Button(sleeping ? "Wake Up" : "Sleep Now")) {
                        if (sleeping) {
                            ctx.m_rigid_bodies.wakeIsland(static_cast<VG_Index>(r_idx));
                        } else {
                            ctx.m_rigid_bodies.m_is_sleeping[r_idx] = 1;
                            ctx.m_rigid_bodies.m_linear_velocities[r_idx] = VG_Vec3(0.0f);
                            ctx.m_rigid_bodies.m_angular_velocities[r_idx] = VG_Vec3(0.0f);
                        }
                    }
                }
            }

            // --- Material Presets & Tuning ---
            if (ImGui::CollapsingHeader("Material (XPBD)", ImGuiTreeNodeFlags_DefaultOpen)) {
                auto applyEntityMaterial = [&]() {
                    VG_BodyMaterial& m = sel->m_descriptor.m_material;
                    if (is_rigid) {
                        const VG_Size r_idx = static_cast<VG_Size>(sel->m_rigid_index);
                        if (m.m_mass_kg > 0.0f) {
                            ctx.m_rigid_bodies.m_inv_masses[r_idx] = 1.0f / m.m_mass_kg;
                            const VG_Vec3 sz = ctx.m_rigid_bodies.m_half_extents[r_idx] * 2.0f;
                            const VG_Real f = m.m_mass_kg / 12.0f;
                            ctx.m_rigid_bodies.m_inv_inertias[r_idx] = VG_Vec3(
                                1.0f / (f * (sz.y * sz.y + sz.z * sz.z)),
                                1.0f / (f * (sz.x * sz.x + sz.z * sz.z)),
                                1.0f / (f * (sz.x * sz.x + sz.y * sz.y))
                            );
                            sel->m_descriptor.m_type = VG_BodyType::RigidBody;
                        } else {
                            ctx.m_rigid_bodies.m_inv_masses[r_idx] = 0.0f;
                            ctx.m_rigid_bodies.m_inv_inertias[r_idx] = VG_Vec3(0.0f);
                            ctx.m_rigid_bodies.m_linear_velocities[r_idx] = VG_Vec3(0.0f);
                            ctx.m_rigid_bodies.m_angular_velocities[r_idx] = VG_Vec3(0.0f);
                            sel->m_descriptor.m_type = VG_BodyType::Static;
                        }
                        ctx.m_rigid_bodies.wakeBody(static_cast<VG_Index>(r_idx));
                    } else if (is_soft) {
                        const VG_Real inv_m = (m.m_mass_kg > 0.0f) ? (static_cast<VG_Real>(sel->m_particle_count) / m.m_mass_kg) : 0.0f;
                        for (VG_Index i = 0; i < sel->m_particle_count; ++i) {
                            const VG_Size p_idx = sel->m_particle_begin + i;
                            ctx.m_particles.m_inv_masses[p_idx] = inv_m;
                            ctx.m_particles.m_frictions[p_idx] = m.m_dynamic_friction * 0.06f;
                        }
                        for (VG_Index i = 0; i < sel->m_dist_count; ++i) {
                            VG_DistanceConstraint& dc = ctx.m_solver.m_distance_constraints[sel->m_dist_begin + i];
                            dc.m_compliance = m.m_distance_compliance;
                            dc.m_yield_strain = m.m_yield_strain;
                            dc.m_plasticity_rate = m.m_plasticity_rate;
                            dc.m_max_plastic_strain = m.m_max_plastic_strain;
                            dc.m_break_strain = m.m_break_strain;
                        }
                        for (VG_Index i = 0; i < sel->m_vol_count; ++i) {
                            ctx.m_solver.m_volume_constraints[sel->m_vol_begin + i].m_compliance = m.m_volume_compliance;
                        }
                    }
                };

                if (ImGui::Button("Jelly"))  { sel->m_descriptor.m_material = vg_materialJelly();  applyEntityMaterial(); }
                ImGui::SameLine();
                if (ImGui::Button("Rubber")) { sel->m_descriptor.m_material = vg_materialRubber(); applyEntityMaterial(); }
                ImGui::SameLine();
                if (ImGui::Button("Wood"))   { sel->m_descriptor.m_material = vg_materialWood();   applyEntityMaterial(); }
                ImGui::SameLine();
                if (ImGui::Button("Metal"))  { sel->m_descriptor.m_material = vg_materialMetal();  applyEntityMaterial(); }
                if (ImGui::Button("Crash Metal")) { sel->m_descriptor.m_material = vg_materialCrashMetal(); applyEntityMaterial(); }
                if (is_rigid) {
                    ImGui::SameLine();
                    if (ImGui::Button("Static")) { sel->m_descriptor.m_material = vg_materialStatic(); applyEntityMaterial(); }
                }

                VG_BodyMaterial& m = sel->m_descriptor.m_material;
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

                    VG_Index intact = 0;
                    VG_Index broken = 0;
                    VG_Real max_dent = 0.0f;
                    for (VG_Index i = 0; i < sel->m_dist_count; ++i) {
                        const VG_DistanceConstraint& dc = ctx.m_solver.m_distance_constraints[sel->m_dist_begin + i];
                        if (dc.m_broken != 0) {
                            ++broken;
                        } else {
                            ++intact;
                            if (dc.m_initial_rest_length_m > 1e-6f) {
                                const VG_Real p = std::abs(dc.m_rest_length_m - dc.m_initial_rest_length_m) / dc.m_initial_rest_length_m;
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
                        const VG_Skeleton exported = vg_extractSkeletonFromEntity(
                            sel->m_name,
                            sel->m_mesh_path,
                            ctx.m_particles,
                            ctx.m_solver,
                            sel->m_particle_begin,
                            sel->m_particle_count,
                            sel->m_dist_begin,
                            sel->m_dist_count,
                            sel->m_body_id
                        );
                        vg_saveSkeletonJson("assets/" + slug + ".vgskel", exported);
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
                    VG_Prefab pf = vg_makePrefabFromEntity(*sel);
                    if (pf.m_kind == VG_PrefabKind::Skeleton && pf.m_skeleton_path.empty()) {
                        const std::string slug = ctx.m_prefab_slug ? ctx.m_prefab_slug(pf.m_name) : std::string("prefab");
                        pf.m_skeleton_path = "assets/prefabs/" + slug + ".vgskel";
                        const VG_Skeleton exported = vg_extractSkeletonFromEntity(
                            sel->m_name, sel->m_mesh_path, ctx.m_particles, ctx.m_solver,
                            sel->m_particle_begin, sel->m_particle_count,
                            sel->m_dist_begin, sel->m_dist_count, sel->m_body_id
                        );
                        std::filesystem::create_directories("assets/prefabs");
                        vg_saveSkeletonJson(pf.m_skeleton_path, exported);
                    }
                    if (ctx.m_save_prefab) ctx.m_save_prefab(pf);
                }
            }

            // --- Skeleton Editor (Node-Beam) ---
            if (is_soft && ImGui::CollapsingHeader("Skeleton Editor (Node-Beam)", ImGuiTreeNodeFlags_DefaultOpen)) {
                if (ImGui::Checkbox("Edit Skeleton", &ctx.m_skeleton_edit_mode)) {
                    if (ctx.m_skeleton_edit_mode && ctx.m_is_playing) {
                        ctx.m_is_playing = false;
                    }
                    ctx.m_connect_node_a = -1;
                }
                if (ctx.m_skeleton_edit_mode) {
                    if (ImGui::SmallButton(ctx.m_skel_tool == 0 ? "[Select/Move]" : "Select/Move")) { ctx.m_skel_tool = 0; ctx.m_connect_node_a = -1; }
                    ImGui::SameLine();
                    if (ImGui::SmallButton(ctx.m_skel_tool == 1 ? "[Add Node]" : "Add Node")) { ctx.m_skel_tool = 1; ctx.m_connect_node_a = -1; }
                    if (ImGui::SmallButton(ctx.m_skel_tool == 2 ? "[Connect]" : "Connect")) { ctx.m_skel_tool = 2; ctx.m_connect_node_a = -1; }
                    ImGui::SameLine();
                    if (ImGui::SmallButton(ctx.m_skel_tool == 3 ? "[Delete Beam]" : "Delete Beam")) { ctx.m_skel_tool = 3; ctx.m_connect_node_a = -1; }

                    if (ctx.m_selected_node_idx >= static_cast<VG_SignedIndex>(sel->m_particle_begin) &&
                        ctx.m_selected_node_idx < static_cast<VG_SignedIndex>(sel->m_particle_begin + sel->m_particle_count)) {
                        const VG_Size n_idx = static_cast<VG_Size>(ctx.m_selected_node_idx);
                        VG_Vec3 np = ctx.m_particles.m_positions[n_idx];
                        ImGui::TextDisabled("Node #%d Pos", static_cast<int>(n_idx - sel->m_particle_begin));
                        if (ImGui::DragFloat3("##SkelNodePos", &np.x, 0.02f)) {
                            ctx.m_particles.m_positions[n_idx] = np;
                            ctx.m_particles.m_prev_positions[n_idx] = np;
                            ctx.m_particles.m_velocities[n_idx] = VG_Vec3(0.0f);
                            for (VG_Index i = 0; i < sel->m_dist_count; ++i) {
                                VG_DistanceConstraint& dc = ctx.m_solver.m_distance_constraints[sel->m_dist_begin + i];
                                if (dc.m_idx_a == n_idx || dc.m_idx_b == n_idx) {
                                    const VG_Real nl = glm::length(ctx.m_particles.m_positions[dc.m_idx_a] - ctx.m_particles.m_positions[dc.m_idx_b]);
                                    dc.m_rest_length_m = nl;
                                    dc.m_initial_rest_length_m = nl;
                                    dc.m_broken = 0;
                                }
                            }
                        }
                        VG_Real n_mass = (ctx.m_particles.m_inv_masses[n_idx] > 0.0f) ? (1.0f / ctx.m_particles.m_inv_masses[n_idx]) : 0.0f;
                        ImGui::TextDisabled("Node Mass (0 = pinned)");
                        if (ImGui::DragFloat("##SkelNodeMass", &n_mass, 0.05f, 0.0f, 50.0f, "%.2f")) {
                            ctx.m_particles.m_inv_masses[n_idx] = (n_mass > 0.0f) ? (1.0f / n_mass) : 0.0f;
                        }
                    } else {
                        ImGui::TextWrapped("Haz clic en un nodo del Viewport para editarlo.");
                    }
                }
                if (sel->m_flexbody_index >= 0) {
                    if (ImGui::Button("Re-bind Flexbody")) {
                        ctx.m_scene.rebindEntityFlexbody(sel->m_id, ctx.m_particles);
                    }
                }
            }

            // --- Impulse / Launch ---
            if (ImGui::CollapsingHeader("Impulse / Launch", ImGuiTreeNodeFlags_DefaultOpen)) {
                ImGui::TextDisabled("Launch Speed (m/s)");
                ImGui::DragFloat("##LaunchSpeed", &ctx.m_launch_speed_mps, 0.25f, 0.5f, 60.0f, "%.1f");
                auto applyLaunch = [&](VG_Real vx) {
                    if (is_rigid) {
                        const VG_Size r_idx = static_cast<VG_Size>(sel->m_rigid_index);
                        if (ctx.m_rigid_bodies.m_inv_masses[r_idx] > 0.0f) {
                            ctx.m_rigid_bodies.wakeIsland(static_cast<VG_Index>(r_idx));
                            ctx.m_rigid_bodies.m_linear_velocities[r_idx] = VG_Vec3(vx, 0.0f, 0.0f);
                        }
                    } else if (is_soft) {
                        for (VG_Index i = 0; i < sel->m_particle_count; ++i) {
                            const VG_Size p_idx = sel->m_particle_begin + i;
                            if (ctx.m_particles.m_inv_masses[p_idx] > 0.0f) {
                                ctx.m_particles.m_velocities[p_idx] = VG_Vec3(vx, 0.0f, 0.0f);
                            }
                        }
                    }
                };
                if (ImGui::Button("Launch +X")) { applyLaunch(ctx.m_launch_speed_mps); }
                ImGui::SameLine();
                if (ImGui::Button("Launch -X")) { applyLaunch(-ctx.m_launch_speed_mps); }
            }
            ImGui::Separator();
        } else if (VG_TriggerVolume* trig = (ctx.m_selected_trigger_id != 0 ? ctx.m_trigger_system.findTrigger(ctx.m_selected_trigger_id) : nullptr)) {
            char name_buf[128];
            std::snprintf(name_buf, sizeof(name_buf), "%s", trig->m_name.c_str());
            ImGui::TextDisabled("Name");
            if (ImGui::InputText("##TrigName", name_buf, sizeof(name_buf))) {
                trig->m_name = name_buf;
            }
            ImGui::TextDisabled("ID: %u  |  Type: TriggerVolume", trig->m_id);
            if (trig->m_any_inside) {
                ImGui::TextColored(ImVec4(0.30f, 0.95f, 0.45f, 1.0f), "Overlapping: ACTIVE (%zu)", trig->m_curr_count);
            } else {
                ImGui::TextDisabled("Overlapping: idle");
            }
            if (trig->m_one_shot && trig->m_triggered_once) {
                ImGui::SameLine();
                ImGui::TextColored(ImVec4(1.0f, 0.78f, 0.30f, 1.0f), "[Fired]");
            }

            ImGui::Checkbox("Enabled##Trig", &trig->m_enabled);
            ImGui::SameLine();
            ImGui::Checkbox("One-Shot##Trig", &trig->m_one_shot);

            const char* shape_items[] = {"Box", "Sphere"};
            int shape_idx = static_cast<int>(trig->m_shape);
            ImGui::TextDisabled("Shape");
            if (ImGui::Combo("##TrigShape", &shape_idx, shape_items, 2)) {
                trig->m_shape = static_cast<VG_TriggerShape>(shape_idx);
            }

            ImGui::TextDisabled("Position");
            ImGui::DragFloat3("##TrigPos", &trig->m_position.x, 0.05f);

            VG_Vec3 euler_deg = glm::degrees(glm::eulerAngles(trig->m_orientation));
            ImGui::TextDisabled("Rotation (deg)");
            if (ImGui::DragFloat3("##TrigRot", &euler_deg.x, 0.5f)) {
                trig->m_orientation = glm::normalize(VG_Quat(glm::radians(euler_deg)));
            }

            if (trig->m_shape == VG_TriggerShape::Box) {
                ImGui::TextDisabled("Half Extents (m)");
                if (ImGui::DragFloat3("##TrigHalfExt", &trig->m_half_extents.x, 0.05f, 0.05f, 50.0f)) {
                    trig->m_half_extents = glm::max(trig->m_half_extents, VG_Vec3(0.05f));
                }
            } else {
                ImGui::TextDisabled("Radius (m)");
                if (ImGui::DragFloat("##TrigRadius", &trig->m_radius_m, 0.05f, 0.05f, 50.0f)) {
                    trig->m_radius_m = std::max(0.05f, trig->m_radius_m);
                }
            }

            const char* fire_items[] = {"OnEnter", "OnStay", "OnExit"};
            int fire_idx = static_cast<int>(trig->m_fire_on);
            ImGui::TextDisabled("Fire On");
            if (ImGui::Combo("##TrigFireOn", &fire_idx, fire_items, 3)) {
                trig->m_fire_on = static_cast<VG_TriggerEventType>(fire_idx);
            }

            const char* action_items[] = {"None", "Impulse", "GravityChange", "MotionGraphTransition"};
            int action_idx = static_cast<int>(trig->m_action);
            ImGui::TextDisabled("Action");
            if (ImGui::Combo("##TrigAction", &action_idx, action_items, 4)) {
                trig->m_action = static_cast<VG_TriggerAction>(action_idx);
            }

            if (trig->m_action == VG_TriggerAction::Impulse) {
                ImGui::TextDisabled("Impulse Velocity (m/s)");
                ImGui::DragFloat3("##TrigImpulse", &trig->m_vector.x, 0.1f);
            } else if (trig->m_action == VG_TriggerAction::GravityChange) {
                ImGui::TextDisabled("Target Gravity (m/s^2)");
                ImGui::DragFloat3("##TrigGravity", &trig->m_vector.x, 0.1f);
            } else if (trig->m_action == VG_TriggerAction::MotionGraphTransition) {
                ImGui::TextDisabled("Target MotionGraph State");
                std::string preview = "(None)";
                for (const VG_MotionState& st : ctx.m_motion_graph.m_states) {
                    if (st.m_id == trig->m_target_state_id) {
                        preview = st.m_name + " (#" + std::to_string(st.m_id) + ")";
                        break;
                    }
                }
                if (ImGui::BeginCombo("##TrigTargetState", preview.c_str())) {
                    if (ImGui::Selectable("(None)", trig->m_target_state_id == 0)) {
                        trig->m_target_state_id = 0;
                    }
                    for (const VG_MotionState& st : ctx.m_motion_graph.m_states) {
                        const bool is_cur = (st.m_id == trig->m_target_state_id);
                        std::string label = st.m_name + " (#" + std::to_string(st.m_id) + ")";
                        if (ImGui::Selectable(label.c_str(), is_cur)) {
                            trig->m_target_state_id = st.m_id;
                        }
                        if (is_cur) {
                            ImGui::SetItemDefaultFocus();
                        }
                    }
                    ImGui::EndCombo();
                }
            }

            ImGui::Spacing();
            if (ImGui::Button("Delete Trigger", ImVec2(-FLT_MIN, 0.0f))) {
                const VG_Index del_id = trig->m_id;
                ctx.m_trigger_system.removeTrigger(del_id);
                ctx.m_selected_trigger_id = 0;
                ctx.m_has_play_snapshot = false;
            }
            ImGui::Separator();
        } else {
            ImGui::TextWrapped("Selecciona una entidad en Hierarchy o Viewport.");
            ImGui::Separator();
        }

        if (ImGui::CollapsingHeader("Global Solver", ImGuiTreeNodeFlags_DefaultOpen)) {
            ImGui::TextDisabled("Gravity Y");
            ImGui::DragFloat("##GravityY", &ctx.m_solver.m_gravity.y, 0.1f, -30.0f, 30.0f);
            ImGui::TextDisabled("Damping");
            ImGui::DragFloat("##Damping", &ctx.m_solver.m_damping, 0.0001f, 0.90f, 1.0f, "%.4f");
            ImGui::TextDisabled("Particle Radius");
            ImGui::DragFloat("##ParticleRadius", &ctx.m_solver.m_particle_radius_m, 0.005f, 0.02f, 0.30f);
            ImGui::Checkbox("Sphere Collisions", &ctx.m_solver.m_enable_sphere_collisions);
            ImGui::Checkbox("Solid Flat Shading", &ctx.m_solid_shading);
            ImGui::Checkbox("Show Flexbodies", &ctx.m_show_flexbodies);
            ImGui::Checkbox("Show Beams / Nodes", &ctx.m_show_beams_nodes);
            ImGui::Checkbox("Drive Selected Car (VG_InputMap)", &ctx.m_drive_mode);
            ImGui::Checkbox("Follow Camera", &ctx.m_follow_camera);
            ImGui::TextDisabled("Node Grab Strength (Play, [P] pin)");
            ImGui::SliderFloat("##NodeGrabStr", &ctx.m_node_grab_stiffness, 0.05f, 1.0f, "%.2f");
            if (ctx.m_pinned_node_count > 0) {
                char unpin_label[64];
                std::snprintf(unpin_label, sizeof(unpin_label), "Unpin All (%zu)", ctx.m_pinned_node_count);
                if (ImGui::Button(unpin_label)) {
                    if (ctx.m_unpin_all_nodes) ctx.m_unpin_all_nodes();
                }
            }
            ImGui::Text("step(): %.3f ms", ctx.m_solver.m_last_step_ms);
        }
        if (ImGui::CollapsingHeader("Environment & PBR Lighting")) {
            ImGui::Checkbox("PBR Cook-Torrance + ACES", &ctx.m_pbr_cfg.m_enabled);
            ImGui::Checkbox("Soft Shadows (2048 PCF)", &ctx.m_pbr_cfg.m_shadows_enabled);
            ImGui::Checkbox("Draw Sky Dome", &ctx.m_env_settings.m_draw_sky_dome);
            if (ImGui::SmallButton("Daylight")) {
                ctx.m_env_settings = vg_envDaylight();
                ctx.m_sun_azimuth_deg = 42.0f;
                ctx.m_sun_elevation_deg = 52.0f;
            }
            ImGui::SameLine();
            if (ImGui::SmallButton("Sunset")) {
                ctx.m_env_settings = vg_envSunset();
                ctx.m_sun_azimuth_deg = 32.0f;
                ctx.m_sun_elevation_deg = 16.0f;
            }
            ImGui::SameLine();
            if (ImGui::SmallButton("Night")) {
                ctx.m_env_settings = vg_envNightStudio();
                ctx.m_sun_azimuth_deg = 132.0f;
                ctx.m_sun_elevation_deg = 58.0f;
            }
            bool sun_moved = false;
            ImGui::TextDisabled("Sun Azimuth (deg)");
            sun_moved |= ImGui::SliderFloat("##SunAzimuth", &ctx.m_sun_azimuth_deg, -180.0f, 180.0f, "%.0f deg");
            ImGui::TextDisabled("Sun Elevation (deg)");
            sun_moved |= ImGui::SliderFloat("##SunElevation", &ctx.m_sun_elevation_deg, 6.0f, 85.0f, "%.0f deg");
            if (sun_moved && ctx.m_update_sun_from_angles) {
                ctx.m_update_sun_from_angles(ctx.m_env_settings);
            }
            ImGui::TextDisabled("Sun Intensity");
            ImGui::SliderFloat("##SunIntensity", &ctx.m_env_settings.m_sun_intensity, 0.2f, 2.5f, "%.2f");
            ImGui::TextDisabled("Exposure (ACES)");
            ImGui::SliderFloat("##ExposureACES", &ctx.m_pbr_cfg.m_exposure, 0.4f, 2.4f, "%.2f");
            ImGui::TextDisabled("Normal Map Depth");
            ImGui::SliderFloat("##NormalDepth", &ctx.m_pbr_cfg.m_normal_strength, 0.0f, 2.0f, "%.2f");
            ImGui::TextDisabled("Subsurface Scattering (SSS)");
            ImGui::SliderFloat("##SubsurfaceSSS", &ctx.m_pbr_cfg.m_sss_strength, 0.0f, 2.0f, "%.2f");
            ImGui::TextDisabled("Studio Rim Light");
            ImGui::SliderFloat("##StudioRim", &ctx.m_pbr_cfg.m_rim_strength, 0.0f, 1.0f, "%.2f");
            ImGui::TextDisabled("Ambient Sky IBL");
            ImGui::SliderFloat("##AmbientIBL", &ctx.m_pbr_cfg.m_ambient_strength, 0.05f, 1.5f, "%.2f");
            ImGui::TextDisabled("Sky Zenith Color");
            ImGui::ColorEdit3("##SkyZenith", &ctx.m_env_settings.m_sky_zenith_rgb.x);
            ImGui::TextDisabled("Sky Horizon Color");
            ImGui::ColorEdit3("##SkyHorizon", &ctx.m_env_settings.m_sky_horizon_rgb.x);
            ImGui::Checkbox("Warm Fill Point Light", &ctx.m_pbr_cfg.m_point_light_enabled);
            if (ctx.m_pbr_cfg.m_point_light_enabled) {
                ImGui::TextDisabled("Point Light Position");
                ImGui::DragFloat3("##PointLightPos", &ctx.m_pbr_cfg.m_point_light_pos.x, 0.1f);
                ImGui::TextDisabled("Point Light Intensity");
                ImGui::SliderFloat("##PointIntensity", &ctx.m_pbr_cfg.m_point_light_intensity, 0.0f, 40.0f, "%.1f");
            }
            ImGui::Separator();
            if (ctx.m_static_level_active) {
                ImGui::TextWrapped("Level: %s", ctx.m_static_level_asset.m_source_path.c_str());
                ImGui::Text("BVH Tris: %zu | Nodes: %zu", ctx.m_static_level_bvh.triangleCount(), ctx.m_static_level_bvh.nodeCount());
                ImGui::Checkbox("Show BVH Leaf Bounds", &ctx.m_show_bvh_bounds);
                if (ImGui::Button("Unload Static Level")) {
                    if (ctx.m_unload_static_level) ctx.m_unload_static_level();
                }
            } else {
                ImGui::TextDisabled("No static level loaded");
                if (ImGui::Button("Load Demo Arena Level")) {
                    if (ctx.m_load_static_level) ctx.m_load_static_level("assets/demo_arena_level.glb");
                }
            }
            if (!ctx.m_rig_preview.m_active) {
                if (ImGui::Button("Load Anatomical Human (Full 3D)")) {
                    if (ctx.m_load_anatomical_human) ctx.m_load_anatomical_human();
                }
            }
        }
        if (ctx.m_rig_preview.m_active && ImGui::CollapsingHeader("Blender GLB Rig & PBR", ImGuiTreeNodeFlags_DefaultOpen)) {
            ImGui::TextWrapped("Asset: %s", ctx.m_rig_preview.m_asset.m_source_path.c_str());
            ImGui::TextWrapped("Verts: %zu | Tris: %zu | Submeshes: %zu",
                ctx.m_rig_preview.m_asset.m_mesh.m_positions.size(),
                ctx.m_rig_preview.m_asset.m_mesh.m_indices.size() / 3,
                ctx.m_rig_preview.m_asset.m_mesh.m_submeshes.size());
            ImGui::TextWrapped("Bones: %zu | Mats: %zu | Imgs: %zu",
                ctx.m_rig_preview.m_asset.m_armature.boneCount(),
                ctx.m_rig_preview.m_asset.m_materials.size(),
                ctx.m_rig_preview.m_asset.m_images.size());
            ImGui::Checkbox("Show Armature Bones", &ctx.m_rig_preview.m_show_bones);
            ImGui::TextDisabled("Preview Offset");
            ImGui::DragFloat3("##RigOffset", &ctx.m_rig_preview.m_offset.x, 0.05f);
            if (ImGui::Button("Save Rig Prefab")) {
                VG_Prefab pf;
                pf.m_kind = VG_PrefabKind::CharacterRig;
                pf.m_name = std::filesystem::path(ctx.m_rig_preview.m_asset.m_source_path).stem().string();
                if (pf.m_name.empty()) pf.m_name = "Character";
                pf.m_mesh_path = ctx.m_rig_preview.m_asset.m_source_path;
                pf.m_input_context = VG_InputContext::OnFoot;
                pf.m_ragdoll_behavior = ctx.m_active_ragdoll.m_behavior;
                pf.m_walk_speed_mps = ctx.m_active_ragdoll.m_walk_speed_mps;
                pf.m_motor_strength = ctx.m_active_ragdoll.m_motor_strength;
                if (ctx.m_save_prefab) ctx.m_save_prefab(pf);
            }

            if (ctx.m_rig_preview.m_asset.hasArmature()) {
                ImGui::Separator();
                ImGui::TextDisabled("Select Bone (Test FK + Skinning)");
                if (ImGui::BeginListBox("##RigBones", ImVec2(-FLT_MIN, 110.0f))) {
                    for (VG_Size b = 0; b < ctx.m_rig_preview.m_asset.m_armature.boneCount(); ++b) {
                        const auto& bone = ctx.m_rig_preview.m_asset.m_armature.m_bones[b];
                        const bool is_sel = (static_cast<VG_SignedIndex>(b) == ctx.m_rig_preview.m_selected_bone);
                        char label[128];
                        std::snprintf(label, sizeof(label), "[%zu] %s (len %.2fm)", b, bone.m_name.c_str(), bone.m_length_m);
                        if (ImGui::Selectable(label, is_sel)) {
                            ctx.m_rig_preview.m_selected_bone = static_cast<VG_SignedIndex>(b);
                            ctx.m_rig_preview.m_bone_rot_z_deg = 0.0f;
                            ctx.m_rig_preview.m_bone_rot_x_deg = 0.0f;
                            ctx.m_rig_preview.updateSkinning(ctx.m_rig_preview_gpu);
                        }
                    }
                    ImGui::EndListBox();
                }
                bool pose_changed = false;
                ImGui::TextDisabled("Bone Rot Z (deg)");
                pose_changed |= ImGui::SliderFloat("##BoneRotZ", &ctx.m_rig_preview.m_bone_rot_z_deg, -135.0f, 135.0f);
                ImGui::TextDisabled("Bone Rot X (deg)");
                pose_changed |= ImGui::SliderFloat("##BoneRotX", &ctx.m_rig_preview.m_bone_rot_x_deg, -135.0f, 135.0f);
                if (pose_changed) {
                    ctx.m_rig_preview.updateSkinning(ctx.m_rig_preview_gpu);
                }
                if (ImGui::Button("Reset Pose")) {
                    ctx.m_rig_preview.m_bone_rot_z_deg = 0.0f;
                    ctx.m_rig_preview.m_bone_rot_x_deg = 0.0f;
                    if (ctx.m_biomech_binding.m_active && ctx.m_active_ragdoll.m_active) {
                        for (VG_Size bi = 0; bi < ctx.m_biomech_binding.m_bone_to_rigid.size() && bi < ctx.m_active_ragdoll.m_rest_orientations.size(); ++bi) {
                            const VG_Index rb = ctx.m_biomech_binding.m_bone_to_rigid[bi];
                            if (rb < ctx.m_rigid_bodies.size()) {
                                ctx.m_rigid_bodies.m_orientations[rb] = ctx.m_active_ragdoll.m_rest_orientations[bi];
                                ctx.m_rigid_bodies.m_prev_orientations[rb] = ctx.m_active_ragdoll.m_rest_orientations[bi];
                                ctx.m_rigid_bodies.m_angular_velocities[rb] = VG_Vec3(0.0f);
                            }
                        }
                    }
                    ctx.m_rig_preview.updateSkinning(ctx.m_rig_preview_gpu);
                }
                ImGui::SameLine();
                if (ctx.m_biomech_binding.m_active && ImGui::Button("Capture Pose -> Graph")) {
                    if (ctx.m_capture_pose_to_graph) ctx.m_capture_pose_to_graph(0);
                }
            }
            if (ImGui::Button("Close Rig Preview")) {
                if (ctx.m_biomech_binding.m_active && ctx.m_remove_grouped_bone_rigids) {
                    ctx.m_remove_grouped_bone_rigids(ctx.m_biomech_binding.m_no_collide_group);
                }
                ctx.m_rig_preview.clear();
                ctx.m_rig_preview_gpu.unload();
                ctx.m_biomech_system.clear();
                ctx.m_biomech_binding.clear();
                ctx.m_biomech_flesh.clear();
                ctx.m_active_ragdoll.clear();
                ctx.m_demo_muscle_wave = false;
            }
            if (ctx.m_rig_preview.m_asset.hasArmature()) {
                ImGui::Separator();
                ImGui::TextWrapped("XPBD Biomechanics (Bones, Muscles, Tendons & Ligaments)");
                ImGui::TextWrapped("Bones: %zu | Joints: %zu | Ligaments: %zu",
                    ctx.m_biomech_binding.m_bone_to_rigid.size(),
                    ctx.m_biomech_system.m_joints.size(),
                    ctx.m_biomech_system.m_ligaments.size());
                ImGui::TextWrapped("Muscles: %zu | Dedicated Tendons: %zu",
                    ctx.m_biomech_system.m_muscles.size(),
                    ctx.m_biomech_system.m_tendons.size());
                ImGui::TextDisabled("Skin Layer");
                ImGui::Combo("##SkinLayer", &ctx.m_anatomy_layers.m_skin_mode, "Hidden (Ecorche)\0X-Ray Wireframe\0Solid PBR Skin\0");
                ImGui::Checkbox("3D Ivory Bones", &ctx.m_anatomy_layers.m_show_bones);
                ImGui::Checkbox("3D Volumetric Muscles", &ctx.m_anatomy_layers.m_show_muscles);
                ImGui::Checkbox("3D Collagen Tendons", &ctx.m_anatomy_layers.m_show_tendons);
                ImGui::Checkbox("3D Joint Ligaments", &ctx.m_anatomy_layers.m_show_ligaments);
                ImGui::Checkbox("Show XPBD Physics Fibers", &ctx.m_anatomy_layers.m_show_physics_fibers);
                ImGui::Checkbox("Debug Lines Overlay", &ctx.m_show_biomech_overlay);
                ImGui::Checkbox("Show Bone Hitboxes", &ctx.m_show_biomech_hitboxes);
                ImGui::Checkbox("Auto Demo Flex Wave (in Play)", &ctx.m_demo_muscle_wave);
                ImGui::Checkbox("Soft Tissue / Flesh Simulation", &ctx.m_biomech_flesh.m_enabled);
                if (ctx.m_biomech_flesh.m_enabled) {
                    ImGui::TextDisabled("Flesh Stiffness");
                    ImGui::SliderFloat("##FleshStiffness", &ctx.m_biomech_flesh.m_stiffness, 60.0f, 500.0f, "%.0f");
                    ImGui::TextDisabled("Muscle Bulge (m)");
                    ImGui::SliderFloat("##MuscleBulge", &ctx.m_biomech_flesh.m_bulge_amplitude_m, 0.0f, 0.03f, "%.3f");
                }
                if (ImGui::Button("Spawn Biomech Ragdoll")) {
                    if (ctx.m_biomech_binding.m_active && ctx.m_remove_grouped_bone_rigids) {
                        ctx.m_remove_grouped_bone_rigids(ctx.m_biomech_binding.m_no_collide_group);
                    }
                    ctx.m_biomech_system.clear();
                    ctx.m_biomech_binding.clear();
                    const VG_Vec3 spawn_pos = ctx.m_rig_preview.m_offset + VG_Vec3(0.0f, 0.05f, 0.0f);
                    vg_buildBiomechRigFromArmature(
                        ctx.m_rig_preview.m_asset.m_armature,
                        ctx.m_rigid_bodies,
                        ctx.m_biomech_system,
                        ctx.m_biomech_binding,
                        spawn_pos,
                        1
                    );
                    ctx.m_biomech_binding.syncGlobalPoseFromRigids(ctx.m_rigid_bodies, ctx.m_rig_preview.m_global_pose);
                    ctx.m_rig_preview.m_asset.m_armature.computeSkinMatrices(ctx.m_rig_preview.m_global_pose, ctx.m_rig_preview.m_skin_mats);
                    vg_skinMeshCpu(ctx.m_rig_preview.m_asset.m_mesh, ctx.m_rig_preview.m_skin_mats, ctx.m_rig_preview.m_skinned_pos, ctx.m_rig_preview.m_skinned_nrm);
                    ctx.m_biomech_flesh.initFromMesh(ctx.m_rig_preview.m_asset.m_mesh, ctx.m_rig_preview.m_asset.m_armature, ctx.m_rig_preview.m_skinned_pos);
                    ctx.m_active_ragdoll.init(ctx.m_rigid_bodies, ctx.m_biomech_binding);
                    ctx.m_active_ragdoll.m_behavior = VG_RagdollBehavior::StandBalance;
                    ctx.m_has_play_snapshot = false;
                }
                if (ctx.m_biomech_binding.m_active) {
                    auto applyRagdollPush = [&](const VG_Vec3& imp, VG_Real balance_drop) {
                        const VG_Size chest_bone = (ctx.m_active_ragdoll.m_chest_bone >= 0)
                            ? static_cast<VG_Size>(ctx.m_active_ragdoll.m_chest_bone)
                            : std::min<VG_Size>(2, ctx.m_biomech_binding.m_bone_to_rigid.size() - 1);
                        const VG_Index rb_idx = ctx.m_biomech_binding.m_bone_to_rigid[chest_bone];
                        if (rb_idx < ctx.m_rigid_bodies.size()) {
                            ctx.m_rigid_bodies.wakeAll();
                            ctx.m_rigid_bodies.m_linear_velocities[rb_idx] += imp;
                            if (ctx.m_active_ragdoll.m_pelvis_bone >= 0 &&
                                static_cast<VG_Size>(ctx.m_active_ragdoll.m_pelvis_bone) < ctx.m_biomech_binding.m_bone_to_rigid.size()) {
                                const VG_Index prb = ctx.m_biomech_binding.m_bone_to_rigid[static_cast<VG_Size>(ctx.m_active_ragdoll.m_pelvis_bone)];
                                if (prb < ctx.m_rigid_bodies.size()) {
                                    ctx.m_rigid_bodies.m_linear_velocities[prb] += imp * 0.45f;
                                }
                            }
                            const VG_Real imp_len = glm::length(imp);
                            ctx.m_active_ragdoll.notifyImpact(imp, std::clamp(imp_len / 4.5f, 0.25f, 1.0f));
                            ctx.m_active_ragdoll.m_balance_health = std::max(0.0f, ctx.m_active_ragdoll.m_balance_health - balance_drop);
                        }
                    };
                    ImGui::SameLine();
                    if (ImGui::Button("Push Chest")) {
                        applyRagdollPush(VG_Vec3(3.8f, 0.4f, 1.5f), 0.55f);
                    }
                    const VG_Quat q_char_yaw = glm::angleAxis(ctx.m_active_ragdoll.m_current_yaw_rad, VG_Vec3(0.0f, 1.0f, 0.0f));
                    if (ImGui::SmallButton("Push Front")) {
                        applyRagdollPush(q_char_yaw * VG_Vec3(0.0f, 0.25f, -2.8f), 0.25f);
                    }
                    ImGui::SameLine();
                    if (ImGui::SmallButton("Push Side")) {
                        applyRagdollPush(q_char_yaw * VG_Vec3(2.8f, 0.25f, 0.0f), 0.25f);
                    }
                    ImGui::SameLine();
                    if (ImGui::SmallButton("Push Back")) {
                        applyRagdollPush(q_char_yaw * VG_Vec3(0.0f, 0.25f, 2.8f), 0.25f);
                    }

                    if (ctx.m_active_ragdoll.m_active) {
                        ImGui::Separator();
                        ImGui::TextDisabled("Active Ragdoll (Euphoria Balance & Gait)");
                        ImGui::TextDisabled(
                            "Hit React: %.2f | Fall Reach: %.2f | Arm Reach: %.2f",
                            ctx.m_active_ragdoll.m_hit_reaction.m_intensity,
                            ctx.m_active_ragdoll.m_fall_reach.m_weight,
                            ctx.m_active_ragdoll.m_arm_reach.m_weight
                        );
                        const bool possessing_char = (ctx.m_possess_active && ctx.m_possess_context == VG_InputContext::OnFoot);
                        if (possessing_char) {
                            if (ImGui::Button("Exit Possess [Esc]", ImVec2(-FLT_MIN, 0.0f))) {
                                if (ctx.m_exit_possess) ctx.m_exit_possess();
                            }
                        } else if (ImGui::Button("Possess Character", ImVec2(-FLT_MIN, 0.0f))) {
                            if (ctx.m_enter_possess) ctx.m_enter_possess(VG_InputContext::OnFoot, VG_INVALID_ENTITY_ID);
                        }
                        int beh_idx = static_cast<int>(ctx.m_active_ragdoll.m_behavior);
                        if (ImGui::Combo("##RagdollBehavior", &beh_idx, "Passive (Limp)\0Stand & Balance\0Walk Cycle\0Impact Brace\0")) {
                            ctx.m_active_ragdoll.m_behavior = static_cast<VG_RagdollBehavior>(beh_idx);
                            if (ctx.m_active_ragdoll.m_behavior != VG_RagdollBehavior::Passive) {
                                ctx.m_rigid_bodies.wakeAll();
                            }
                        }
                        ImGui::TextDisabled("Balance Integrity");
                        ImGui::ProgressBar(ctx.m_active_ragdoll.m_balance_health, ImVec2(-FLT_MIN, 0.0f));
                        ImGui::TextDisabled("Motor Strength");
                        ImGui::SliderFloat("##MotorStrength", &ctx.m_active_ragdoll.m_motor_strength, 0.0f, 2.0f, "%.2f");
                        ImGui::TextDisabled("Walk Speed (m/s)");
                        ImGui::SliderFloat("##WalkSpeed", &ctx.m_active_ragdoll.m_walk_speed_mps, 0.3f, 2.4f, "%.2f");
                        float yaw_deg = glm::degrees(ctx.m_active_ragdoll.m_facing_yaw_rad);
                        ImGui::TextDisabled("Facing Heading (deg)");
                        if (ImGui::SliderFloat("##WalkYaw", &yaw_deg, -180.0f, 180.0f, "%.0f deg")) {
                            ctx.m_active_ragdoll.m_facing_yaw_rad = glm::radians(yaw_deg);
                        }
                        ImGui::Checkbox("Auto Balance Recovery", &ctx.m_active_ragdoll.m_auto_recover);
                    }
                    if (!ctx.m_biomech_system.m_muscles.empty()) {
                        ImGui::TextDisabled("Active Muscle Presets");
                        if (ImGui::SmallButton("Relax")) ctx.m_biomech_system.relaxAllMuscles();
                        ImGui::SameLine();
                        if (ImGui::SmallButton("Core Brace")) {
                            ctx.m_biomech_system.relaxAllMuscles();
                            ctx.m_biomech_system.setMuscleActivationByKeyword("abdominals", 0.85f);
                            ctx.m_biomech_system.setMuscleActivationByKeyword("erector", 0.85f);
                            ctx.m_biomech_system.setMuscleActivationByKeyword("neck", 0.6f);
                            ctx.m_biomech_system.setMuscleActivationByKeyword("trapezius", 0.6f);
                        }
                        ImGui::SameLine();
                        if (ImGui::SmallButton("Flex Arms")) {
                            ctx.m_biomech_system.relaxAllMuscles();
                            ctx.m_biomech_system.setMuscleActivationByKeyword("biceps", 1.0f);
                            ctx.m_biomech_system.setMuscleActivationByKeyword("deltoid", 0.75f);
                        }
                        if (ImGui::SmallButton("Bend Knees")) {
                            ctx.m_biomech_system.relaxAllMuscles();
                            ctx.m_biomech_system.setMuscleActivationByKeyword("hamstring", 0.95f);
                            ctx.m_biomech_system.setMuscleActivationByKeyword("hipflexor", 0.65f);
                        }
                        ImGui::SameLine();
                        if (ImGui::SmallButton("Full Tense")) {
                            ctx.m_biomech_system.setAllMuscleActivation(0.90f);
                        }
                        if (ImGui::BeginChild("MuscleSliders", ImVec2(-FLT_MIN, 150.0f), true)) {
                            ImGui::PushItemWidth(-FLT_MIN);
                            for (VG_Size mi = 0; mi < ctx.m_biomech_system.m_muscles.size(); ++mi) {
                                ImGui::PushID(static_cast<int>(mi) + 9100);
                                ImGui::TextWrapped("%s", ctx.m_biomech_system.m_muscles[mi].m_name.c_str());
                                ImGui::SliderFloat("##MusAct",
                                    &ctx.m_biomech_system.m_muscles[mi].m_activation, 0.0f, 1.0f, "%.2f");
                                ImGui::PopID();
                            }
                            ImGui::PopItemWidth();
                        }
                        ImGui::EndChild();
                    }
                }
            }
            if (!ctx.m_rig_preview.m_asset.m_materials.empty()) {
                ImGui::Separator();
                ImGui::TextDisabled("PBR Materials");
                for (VG_Size m = 0; m < ctx.m_rig_preview.m_asset.m_materials.size(); ++m) {
                    const auto& mat = ctx.m_rig_preview.m_asset.m_materials[m];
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
}

} // namespace vg
