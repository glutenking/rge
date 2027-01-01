#pragma once

#include "vg/vg_active_ragdoll.hpp"
#include "vg/vg_animation_clip.hpp"
#include "vg/vg_biomechanics.hpp"
#include "vg/vg_camera_track.hpp"
#include "vg/vg_glb_exporter.hpp"
#include "vg/vg_gltf_loader.hpp"
#include "vg/vg_particle_system.hpp"
#include "vg/vg_rigid_body.hpp"
#include "vg/vg_scene.hpp"
#include "vg/vg_types.hpp"

#include <imgui.h>
#include <raylib.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <filesystem>
#include <functional>
#include <string>
#include <vector>

namespace vg {

struct VG_TimelinePanelContext {
    VG_Scene& m_scene;
    VG_ParticleSystem& m_particles;
    VG_RigidBodySystem& m_rigid_bodies;
    VG_BiomechRigBinding& m_biomech_binding;
    VG_BiomechSystem& m_biomech_system;
    VG_ActiveRagdollController& m_active_ragdoll;
    const VG_GlbAsset& m_rig_preview_asset;
    bool m_rig_preview_active = false;

    VG_AnimationClip& m_anim_clip;
    bool& m_anim_recording;
    bool& m_anim_playing_back;
    bool& m_anim_record_flesh;
    int32_t& m_anim_cursor;
    VG_Real& m_anim_time_sec;
    std::vector<VG_Vec3>& m_playback_flesh_deltas;
    bool& m_is_playing;
    uint64_t m_physics_steps = 0;
    std::string& m_export_status_msg;

    VG_TimelineEventTrack& m_timeline_events;
    float& m_timeline_sim_sec;
    float& m_new_event_time_sec;

    Camera3D& m_camera;
    VG_CameraTrack& m_cam_track;
    bool& m_cam_track_playing;
    bool& m_cam_track_loop;
    bool& m_show_cam_track;
    float& m_cam_track_time_sec;
    float& m_cam_new_kf_time_sec;
    float& m_cam_new_kf_roll_deg;
    std::string& m_cam_status_msg;

    bool& m_seq_exporting;
    int& m_seq_export_fps_idx;
    int& m_seq_export_fps;
    int& m_seq_export_frame;
    int& m_seq_export_total;
    std::string& m_seq_export_dir;

    std::function<void(const VG_CameraSample&)> m_apply_camera_sample;
    std::function<void()> m_sync_orbit_from_camera;

    bool& m_anim_record_cam_track;
    int32_t& m_anim_trim_in;
    int32_t& m_anim_trim_out;
    bool m_possess_active = false;
    std::string m_record_hotkey_label;
    std::function<void()> m_toggle_recording;
    std::function<void()> m_possess_and_record;
};

inline void vg_drawTimelinePanel(VG_TimelinePanelContext& ctx) {
    if (ImGui::Begin("Timeline")) {
        const std::string rec_label = std::string(ctx.m_anim_recording ? "Stop Rec [" : "Rec Keyframes [") + ctx.m_record_hotkey_label + "]";
        if (ImGui::Button(rec_label.c_str())) {
            if (ctx.m_toggle_recording) ctx.m_toggle_recording();
        }
        ImGui::SameLine();
        const bool possess_rec_on = ctx.m_possess_active && ctx.m_anim_recording;
        if (possess_rec_on) ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.75f, 0.15f, 0.15f, 1.0f));
        if (ImGui::Button("Possess & Record")) {
            if (ctx.m_possess_and_record) ctx.m_possess_and_record();
        }
        if (possess_rec_on) ImGui::PopStyleColor();
        ImGui::SameLine();
        if (ImGui::Button(ctx.m_anim_playing_back ? "Stop Playback" : "Playback")) {
            if (ctx.m_anim_clip.frameCount() > 0) {
                ctx.m_anim_recording = false;
                ctx.m_anim_playing_back = !ctx.m_anim_playing_back;
                if (ctx.m_anim_playing_back) {
                    ctx.m_is_playing = false;
                }
            }
        }
        ImGui::SameLine();
        if (ImGui::Button("Clear Clip")) {
            ctx.m_anim_recording = false;
            ctx.m_anim_playing_back = false;
            ctx.m_anim_clip.clear();
            ctx.m_playback_flesh_deltas.clear();
            ctx.m_anim_cursor = 0;
            ctx.m_anim_time_sec = 0.0f;
        }
        ImGui::SameLine();
        ImGui::Checkbox("Flesh Deltas", &ctx.m_anim_record_flesh);
        ImGui::SameLine();
        ImGui::Checkbox("Rec Cam Track", &ctx.m_anim_record_cam_track);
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
                        if (ctx.m_anim_clip.importJson(rel)) {
                            ctx.m_anim_recording = false;
                            ctx.m_anim_playing_back = false;
                            ctx.m_is_playing = false;
                            ctx.m_anim_cursor = 0;
                            ctx.m_anim_clip.applyFrame(
                                0, ctx.m_scene, ctx.m_particles, ctx.m_rigid_bodies,
                                &ctx.m_biomech_binding, &ctx.m_biomech_system,
                                &ctx.m_active_ragdoll, &ctx.m_playback_flesh_deltas
                            );
                            ctx.m_export_status_msg = "Importado: " + rel;
                        } else {
                            ctx.m_export_status_msg = "Error al leer: " + rel;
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
        if (ctx.m_anim_clip.hasBiomechFrames()) {
            ImGui::Text("  |  Step: %llu  |  Frames: %zu  |  Biomech: %zu bones, %zu muscles",
                static_cast<unsigned long long>(ctx.m_physics_steps),
                ctx.m_anim_clip.frameCount(),
                ctx.m_anim_clip.m_biomech_meta.m_bone_names.size(),
                ctx.m_anim_clip.m_biomech_meta.m_muscle_names.size());
        } else {
            ImGui::Text("  |  Step: %llu  |  Frames: %zu",
                static_cast<unsigned long long>(ctx.m_physics_steps),
                ctx.m_anim_clip.frameCount());
        }

        if (ctx.m_anim_clip.frameCount() > 0) {
            const int32_t max_frame = static_cast<int32_t>(ctx.m_anim_clip.frameCount()) - 1;
            if (ImGui::SliderInt("Scrub Frame", &ctx.m_anim_cursor, 0, max_frame)) {
                ctx.m_anim_recording = false;
                ctx.m_anim_playing_back = false;
                ctx.m_is_playing = false;
                ctx.m_anim_clip.applyFrame(
                    static_cast<VG_Size>(ctx.m_anim_cursor),
                    ctx.m_scene, ctx.m_particles, ctx.m_rigid_bodies,
                    &ctx.m_biomech_binding, &ctx.m_biomech_system,
                    &ctx.m_active_ragdoll, &ctx.m_playback_flesh_deltas
                );
            }

            ctx.m_anim_trim_in = std::clamp(ctx.m_anim_trim_in, 0, max_frame);
            ctx.m_anim_trim_out = std::clamp(ctx.m_anim_trim_out, 0, max_frame);
            if (ImGui::SmallButton("Set In")) ctx.m_anim_trim_in = std::clamp(ctx.m_anim_cursor, 0, max_frame);
            ImGui::SameLine();
            if (ImGui::SmallButton("Set Out")) ctx.m_anim_trim_out = std::clamp(ctx.m_anim_cursor, 0, max_frame);
            ImGui::SameLine();
            ImGui::SetNextItemWidth(70.0f);
            ImGui::DragInt("In", &ctx.m_anim_trim_in, 1.0f, 0, max_frame);
            ImGui::SameLine();
            ImGui::SetNextItemWidth(70.0f);
            ImGui::DragInt("Out", &ctx.m_anim_trim_out, 1.0f, 0, max_frame);
            ImGui::SameLine();
            if (ImGui::SmallButton("Trim Clip")) {
                const int32_t t_in = std::clamp(ctx.m_anim_trim_in, 0, max_frame);
                const int32_t t_out = std::clamp(ctx.m_anim_trim_out, 0, max_frame);
                if (ctx.m_anim_clip.trim(static_cast<VG_Size>(t_in), static_cast<VG_Size>(t_out))) {
                    const int32_t new_max = static_cast<int32_t>(ctx.m_anim_clip.frameCount()) - 1;
                    ctx.m_anim_cursor = 0;
                    ctx.m_anim_trim_in = 0;
                    ctx.m_anim_trim_out = std::max(0, new_max);
                    ctx.m_anim_clip.applyFrame(
                        0, ctx.m_scene, ctx.m_particles, ctx.m_rigid_bodies,
                        &ctx.m_biomech_binding, &ctx.m_biomech_system,
                        &ctx.m_active_ragdoll, &ctx.m_playback_flesh_deltas
                    );
                    ctx.m_export_status_msg = "Clip recortado: " + std::to_string(new_max + 1) + " frames";
                } else {
                    ctx.m_export_status_msg = "Recorte invalido (In > Out)";
                }
            }

            const bool can_export_glb = ctx.m_rig_preview_active && ctx.m_rig_preview_asset.hasArmature() && ctx.m_anim_clip.hasBiomechFrames();
            ImGui::BeginDisabled(!can_export_glb);
            if (ImGui::Button("Export .glb (Animated)")) {
                namespace fs = std::filesystem;
                fs::create_directories("exports");
                char path_buf[128];
                for (int idx = 1; idx < 10000; ++idx) {
                    std::snprintf(path_buf, sizeof(path_buf), "exports/clysm_biomech_%03d.glb", idx);
                    if (!fs::exists(path_buf)) break;
                }
                if (vg_exportBiomechGlb(path_buf, ctx.m_rig_preview_asset, ctx.m_anim_clip)) {
                    const auto kb = fs::file_size(path_buf) / 1024u;
                    ctx.m_export_status_msg = std::string("Exportado: ") + path_buf +
                        " (" + std::to_string(kb) + " KB, " +
                        std::to_string(ctx.m_rig_preview_asset.m_armature.boneCount()) + " bones, " +
                        std::to_string(ctx.m_anim_clip.biomechFrameCount()) + " frames)";
                } else {
                    ctx.m_export_status_msg = "Error al exportar .glb biomecanico";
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
                if (ctx.m_anim_clip.exportJson(path_buf, true, ctx.m_anim_record_flesh)) {
                    ctx.m_export_status_msg = std::string("Exportado: ") + path_buf;
                }
            }
            ImGui::SameLine();
            if (ImGui::Button("Export CSV")) {
                std::filesystem::create_directories("exports");
                if (ctx.m_anim_clip.exportCsv("exports/clysm_anim.csv")) {
                    ctx.m_export_status_msg = "Exportado: exports/clysm_anim.csv";
                }
            }
            if (!ctx.m_export_status_msg.empty()) {
                ImGui::SameLine();
                ImGui::TextColored(ImVec4(0.45f, 0.95f, 0.55f, 1.0f), "%s", ctx.m_export_status_msg.c_str());
            }
        } else {
            ImGui::TextDisabled("Pulsa 'Rec Keyframes' para grabar la simulacion en RAM.");
        }

        ImGui::Separator();
        ImGui::Text("Choreography Events (t=%.2fs | %zu events)", ctx.m_timeline_sim_sec, ctx.m_timeline_events.m_events.size());
        ImGui::SetNextItemWidth(75.0f);
        ImGui::DragFloat("Ev Time", &ctx.m_new_event_time_sec, 0.1f, 0.0f, 60.0f, "%.1fs");
        ImGui::SameLine();
        if (ImGui::SmallButton("+ Walk")) {
            ctx.m_timeline_events.addEvent({ctx.m_new_event_time_sec, VG_TimelineEventType::RagdollBehavior, VG_Vec3(0.0f), VG_RagdollBehavior::WalkCycle, 0});
            ctx.m_new_event_time_sec += 1.5f;
        }
        ImGui::SameLine();
        if (ImGui::SmallButton("+ Shove")) {
            ctx.m_timeline_events.addEvent({ctx.m_new_event_time_sec, VG_TimelineEventType::RagdollChestImpulse, VG_Vec3(4.2f, 0.3f, 1.2f), VG_RagdollBehavior::ImpactBrace, 0});
            ctx.m_new_event_time_sec += 1.5f;
        }
        ImGui::SameLine();
        if (ImGui::SmallButton("+ Ragdoll")) {
            ctx.m_timeline_events.addEvent({ctx.m_new_event_time_sec, VG_TimelineEventType::RagdollBehavior, VG_Vec3(0.0f), VG_RagdollBehavior::Passive, 0});
            ctx.m_new_event_time_sec += 1.5f;
        }
        ImGui::SameLine();
        if (ImGui::SmallButton("+ Low-G")) {
            ctx.m_timeline_events.addEvent({ctx.m_new_event_time_sec, VG_TimelineEventType::GravityChange, VG_Vec3(0.0f, -2.5f, 0.0f), VG_RagdollBehavior::StandBalance, 0});
            ctx.m_new_event_time_sec += 1.5f;
        }
        if (!ctx.m_timeline_events.m_events.empty()) {
            ImGui::SameLine();
            if (ImGui::SmallButton("Clear Evs")) {
                ctx.m_timeline_events.clear();
            }
            for (VG_Size ei = 0; ei < ctx.m_timeline_events.m_events.size(); ++ei) {
                const auto& ev = ctx.m_timeline_events.m_events[ei];
                const char* ename = (ev.m_type == VG_TimelineEventType::RagdollChestImpulse) ? "Shove"
                                  : (ev.m_type == VG_TimelineEventType::GravityChange) ? "Gravity"
                                  : (ev.m_target_behavior == VG_RagdollBehavior::WalkCycle ? "Walk"
                                    : (ev.m_target_behavior == VG_RagdollBehavior::ImpactBrace ? "Brace"
                                      : (ev.m_target_behavior == VG_RagdollBehavior::Passive ? "Limp" : "Stand")));
                ImGui::PushID(static_cast<int>(ei) + 8400);
                ImGui::Text("%s@%.1fs%s", ename, ev.m_time_sec, ev.m_fired ? "*" : "");
                ImGui::SameLine();
                if (ImGui::SmallButton("x")) {
                    ctx.m_timeline_events.m_events.erase(ctx.m_timeline_events.m_events.begin() + static_cast<std::ptrdiff_t>(ei));
                    ImGui::PopID();
                    break;
                }
                if (ei + 1 < ctx.m_timeline_events.m_events.size()) ImGui::SameLine();
                ImGui::PopID();
            }
        }

        ImGui::Separator();
        ImGui::Text("Cinematic Camera (%zu keyframes | %.2fs)", ctx.m_cam_track.keyframeCount(), ctx.m_cam_track.durationSec());
        ImGui::SetNextItemWidth(75.0f);
        ImGui::DragFloat("KF Time (s)", &ctx.m_cam_new_kf_time_sec, 0.1f, 0.0f, 120.0f, "%.1fs");
        ImGui::SameLine();
        ImGui::SetNextItemWidth(65.0f);
        ImGui::DragFloat("Roll", &ctx.m_cam_new_kf_roll_deg, 0.5f, -45.0f, 45.0f, "%.0f deg");
        ImGui::SameLine();
        if (ImGui::Button("+ Cam Keyframe")) {
            VG_CameraKeyframe kf{};
            kf.m_time_sec = std::max(0.0f, ctx.m_cam_new_kf_time_sec);
            kf.m_position = {ctx.m_camera.position.x, ctx.m_camera.position.y, ctx.m_camera.position.z};
            kf.m_target = {ctx.m_camera.target.x, ctx.m_camera.target.y, ctx.m_camera.target.z};
            kf.m_fov_deg = ctx.m_camera.fovy;
            kf.m_roll_deg = ctx.m_cam_new_kf_roll_deg;
            ctx.m_cam_track.addKeyframe(kf);
            ctx.m_cam_new_kf_time_sec += 2.0f;
            ctx.m_cam_status_msg = "Keyframe anadido en t=" + std::to_string(kf.m_time_sec).substr(0, 4) + "s";
        }
        ImGui::SameLine();
        if (ImGui::Button(ctx.m_cam_track_playing ? "Stop Cam" : "Play Cam")) {
            if (!ctx.m_cam_track.empty()) {
                ctx.m_cam_track_playing = !ctx.m_cam_track_playing;
                if (ctx.m_cam_track_playing && ctx.m_cam_track_time_sec >= ctx.m_cam_track.endTimeSec()) {
                    ctx.m_cam_track_time_sec = ctx.m_cam_track.startTimeSec();
                }
            }
        }
        ImGui::SameLine();
        ImGui::Checkbox("Loop", &ctx.m_cam_track_loop);
        ImGui::SameLine();
        ImGui::Checkbox("Show Path", &ctx.m_show_cam_track);
        ImGui::SameLine();
        if (ImGui::SmallButton("Save Cam")) {
            std::filesystem::create_directories("assets");
            if (vg_saveCameraTrackJson("assets/camera_track.json", ctx.m_cam_track)) {
                ctx.m_cam_status_msg = "Guardado: assets/camera_track.json";
            }
        }
        ImGui::SameLine();
        if (ImGui::SmallButton("Load Cam")) {
            if (vg_loadCameraTrackJson("assets/camera_track.json", ctx.m_cam_track)) {
                ctx.m_cam_track_time_sec = ctx.m_cam_track.startTimeSec();
                ctx.m_cam_status_msg = "Cargado: assets/camera_track.json";
            }
        }

        if (!ctx.m_cam_track.empty()) {
            if (ctx.m_cam_track.durationSec() > 1e-4f) {
                if (ImGui::SliderFloat("Cam Time", &ctx.m_cam_track_time_sec, ctx.m_cam_track.startTimeSec(), ctx.m_cam_track.endTimeSec(), "%.2fs")) {
                    ctx.m_cam_track_playing = false;
                    VG_CameraSample s{};
                    if (ctx.m_cam_track.evaluate(ctx.m_cam_track_time_sec, s)) {
                        if (ctx.m_apply_camera_sample) ctx.m_apply_camera_sample(s);
                        if (ctx.m_sync_orbit_from_camera) ctx.m_sync_orbit_from_camera();
                    }
                }
            }
            for (VG_Size ki = 0; ki < ctx.m_cam_track.m_keyframes.size(); ++ki) {
                ImGui::PushID(static_cast<int>(ki) + 7000);
                char klabel[48];
                std::snprintf(klabel, sizeof(klabel), "KF%zu (%.1fs)", ki, ctx.m_cam_track.m_keyframes[ki].m_time_sec);
                if (ImGui::SmallButton(klabel)) {
                    ctx.m_cam_track_playing = false;
                    ctx.m_cam_track_time_sec = ctx.m_cam_track.m_keyframes[ki].m_time_sec;
                    VG_CameraSample s{};
                    if (ctx.m_cam_track.evaluate(ctx.m_cam_track_time_sec, s)) {
                        if (ctx.m_apply_camera_sample) ctx.m_apply_camera_sample(s);
                        if (ctx.m_sync_orbit_from_camera) ctx.m_sync_orbit_from_camera();
                    }
                }
                ImGui::SameLine();
                if (ImGui::SmallButton("x")) {
                    ctx.m_cam_track.removeKeyframe(ki);
                    ImGui::PopID();
                    break;
                }
                if (ki + 1 < ctx.m_cam_track.m_keyframes.size()) {
                    ImGui::SameLine();
                }
                ImGui::PopID();
            }
        }
        if (!ctx.m_cam_track.empty() || ctx.m_anim_clip.frameCount() > 0) {
            ImGui::SetNextItemWidth(70.0f);
            ImGui::Combo("Seq FPS", &ctx.m_seq_export_fps_idx, "30\0" "60\0");
            const int target_fps = (ctx.m_seq_export_fps_idx == 1) ? 60 : 30;
            ImGui::SameLine();
            if (!ctx.m_seq_exporting) {
                if (ImGui::Button("Export HQ PNG Sequence")) {
                    namespace fs = std::filesystem;
                    fs::create_directories("exports");
                    char dir_buf[128];
                    for (int idx = 1; idx < 10000; ++idx) {
                        std::snprintf(dir_buf, sizeof(dir_buf), "exports/cinematic_%03d", idx);
                        if (!fs::exists(dir_buf)) break;
                    }
                    fs::create_directories(dir_buf);
                    ctx.m_seq_export_dir = dir_buf;
                    ctx.m_seq_export_fps = target_fps;
                    ctx.m_seq_export_frame = 0;
                    float dur = std::max(ctx.m_cam_track.durationSec(), ctx.m_anim_clip.durationSec());
                    if (dur <= 1e-4f) dur = 2.0f;
                    ctx.m_seq_export_total = std::max(1, static_cast<int>(std::ceil(dur * static_cast<float>(target_fps))));
                    ctx.m_seq_exporting = true;
                    ctx.m_cam_track_playing = false;
                    ctx.m_is_playing = false;
                    ctx.m_anim_playing_back = false;
                }
            } else {
                ImGui::TextColored(ImVec4(1.0f, 0.78f, 0.25f, 1.0f), "Exportando %d/%d...", ctx.m_seq_export_frame, ctx.m_seq_export_total);
                ImGui::SameLine();
                if (ImGui::SmallButton("Cancel")) {
                    ctx.m_seq_exporting = false;
                    ctx.m_cam_status_msg = "Exportacion cancelada";
                }
            }
            if (!ctx.m_cam_status_msg.empty()) {
                ImGui::SameLine();
                ImGui::TextColored(ImVec4(0.45f, 0.90f, 1.0f, 1.0f), "%s", ctx.m_cam_status_msg.c_str());
            }
        }
    }
    ImGui::End();
}

} // namespace vg
