#pragma once

#include "vg/vg_active_ragdoll.hpp"
#include "vg/vg_animation_clip.hpp"
#include "vg/vg_motion_graph.hpp"
#include "vg/vg_types.hpp"

#include <imgui.h>
#include <imgui_internal.h>
#include <raylib.h>

#include <algorithm>
#include <cfloat>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <filesystem>
#include <functional>
#include <string>
#include <vector>

namespace vg {

struct VG_MotionGraphPanelState {
    VG_Index m_selected_state_id = 0;
    int32_t m_selected_tr_idx = -1;
    VG_Index m_linking_from_id = 0;
    ImVec2 m_canvas_pan{0.0f, 0.0f};
    int m_add_preset_idx = 1;
    int m_blend_upper_idx = 0;
    float m_blend_weight = 0.85f;
    bool m_auto_stop_rec = false;
    bool m_dock_synced = false;
    bool m_is_focused = false;
    VG_Index m_ctx_state_id = 0;
    std::string m_status_msg;
};

inline bool vg_deleteMotionGraphState(VG_MotionGraph& graph, VG_MotionGraphPanelState& state, VG_Index del_id) {
    if (del_id == 0) return false;
    std::string removed_name;
    if (const VG_MotionState* st = graph.findState(del_id)) {
        removed_name = st->m_name;
    }
    if (!graph.removeState(del_id)) {
        return false;
    }
    if (state.m_linking_from_id == del_id) {
        state.m_linking_from_id = 0;
    }
    if (state.m_ctx_state_id == del_id) {
        state.m_ctx_state_id = 0;
    }
    if (state.m_selected_state_id == del_id || graph.findState(state.m_selected_state_id) == nullptr) {
        state.m_selected_state_id = graph.m_entry_state_id;
    }
    state.m_selected_tr_idx = -1;
    if (state.m_blend_upper_idx >= static_cast<int>(graph.m_states.size())) {
        state.m_blend_upper_idx = 0;
    }
    state.m_status_msg = "Estado eliminado: '" + removed_name + "'";
    return true;
}

struct VG_MotionGraphPanelContext {
    VG_MotionGraph& m_motion_graph;
    VG_MotionGraphPanelState& m_state;
    bool m_biomech_binding_active = false;
    bool& m_follow_camera;
    bool m_has_play_snapshot = false;
    bool& m_is_playing;
    VG_AnimationClip& m_anim_clip;
    std::vector<VG_Vec3>& m_playback_flesh_deltas;
    VG_Real& m_anim_time_sec;
    int32_t& m_anim_cursor;
    bool& m_anim_playing_back;
    bool& m_anim_recording;
    std::function<void()> m_load_anatomical_human;
    std::function<void()> m_capture_play_snapshot;
    std::function<void()> m_restore_play_snapshot;
    std::function<void(VG_Index)> m_capture_pose_to_graph;
};

inline void vg_drawMotionGraphPanel(VG_MotionGraphPanelContext& ctx) {
    VG_MotionGraph& motion_graph = ctx.m_motion_graph;
    VG_MotionGraphPanelState& mg = ctx.m_state;
    const ImGuiIO& io = ImGui::GetIO();

    // Tab contiguo a Viewport: Grafo de Estados / Motion Graph (Hito 19)
    if (!mg.m_dock_synced) {
        if (ImGuiWindow* vp_win = ImGui::FindWindowByName("Viewport")) {
            if (vp_win->DockId != 0) {
                ImGui::SetNextWindowDockID(vp_win->DockId, ImGuiCond_FirstUseEver);
                mg.m_dock_synced = true;
            }
        }
    }
    if (ImGui::Begin("Motion Graph")) {
        mg.m_is_focused = ImGui::IsWindowFocused(ImGuiFocusedFlags_RootAndChildWindows);

        if (mg.m_is_focused && !io.WantTextInput && IsKeyPressed(KEY_DELETE)) {
            if (mg.m_selected_tr_idx >= 0 && static_cast<VG_Size>(mg.m_selected_tr_idx) < motion_graph.m_transitions.size()) {
                motion_graph.removeTransition(static_cast<VG_Size>(mg.m_selected_tr_idx));
                mg.m_selected_tr_idx = -1;
                mg.m_status_msg = "Transicion eliminada.";
            } else if (mg.m_selected_state_id != 0) {
                vg_deleteMotionGraphState(motion_graph, mg, mg.m_selected_state_id);
            }
        }

        ImGui::Checkbox("Enable Graph", &motion_graph.m_enabled);
        ImGui::SameLine();
        ImGui::Checkbox("Follow Doll", &ctx.m_follow_camera);
        ImGui::SameLine();
        if (ImGui::Button("Play & Record Graph")) {
            if (motion_graph.m_states.empty()) {
                mg.m_status_msg = "Anade al menos un estado antes de reproducir el grafo.";
            } else {
                if (!ctx.m_biomech_binding_active && ctx.m_load_anatomical_human) {
                    ctx.m_load_anatomical_human();
                }
                if (ctx.m_has_play_snapshot) {
                    if (ctx.m_restore_play_snapshot) ctx.m_restore_play_snapshot();
                } else {
                    if (ctx.m_capture_play_snapshot) ctx.m_capture_play_snapshot();
                }
                motion_graph.m_enabled = true;
                motion_graph.resetRuntime();
                ctx.m_anim_clip.clear();
                ctx.m_playback_flesh_deltas.clear();
                ctx.m_anim_time_sec = 0.0f;
                ctx.m_anim_cursor = 0;
                ctx.m_anim_playing_back = false;
                ctx.m_anim_recording = true;
                mg.m_auto_stop_rec = true;
                ctx.m_is_playing = true;
                mg.m_status_msg = "Grabando secuencia del grafo...";
            }
        }
        ImGui::SameLine();
        if (ImGui::Button("Square Patrol Demo")) {
            if (!ctx.m_biomech_binding_active && ctx.m_load_anatomical_human) {
                ctx.m_load_anatomical_human();
            }
            motion_graph.buildSquarePatrolDemoGraph();
            motion_graph.m_enabled = true;
            ctx.m_follow_camera = true;
            mg.m_selected_state_id = motion_graph.m_entry_state_id;
            mg.m_selected_tr_idx = -1;
            mg.m_status_msg = "Demo Patrulla Cuadrada cargada (17s + Follow Doll). Pulsa 'Play & Record Graph'.";
        }
        ImGui::SameLine();
        ImGui::SetNextItemWidth(125.0f);
        ImGui::Combo("##MgPreset", &mg.m_add_preset_idx,
            "Stand\0Walk\0Jog\0Sneak\0Guard Walk\0Wave\0Turn 90\0Shove Hit\0Limp Ragdoll\0Sit\0Lie Down\0Jump\0Crouch Idle\0Cheer\0");
        ImGui::SameLine();
        if (ImGui::Button("+ Add State")) {
            const float x_off = 60.0f + static_cast<float>(motion_graph.m_states.size() % 4) * 215.0f;
            const float y_off = 70.0f + static_cast<float>(motion_graph.m_states.size() / 4) * 125.0f;
            mg.m_selected_state_id = motion_graph.addState(vg_makeMotionPreset(mg.m_add_preset_idx, {x_off, y_off}));
            mg.m_selected_tr_idx = -1;
        }
        ImGui::SameLine();
        if (ImGui::Button("+ Capture Pose")) {
            if (ctx.m_capture_pose_to_graph) ctx.m_capture_pose_to_graph(0);
        }
        ImGui::SameLine();
        ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.62f, 0.18f, 0.18f, 0.92f));
        ImGui::PushStyleColor(ImGuiCol_ButtonHovered, ImVec4(0.80f, 0.24f, 0.24f, 1.0f));
        ImGui::PushStyleColor(ImGuiCol_ButtonActive, ImVec4(0.50f, 0.12f, 0.12f, 1.0f));
        if (ImGui::Button("Delete State##MgToolbarDel")) {
            if (mg.m_selected_tr_idx >= 0 && static_cast<VG_Size>(mg.m_selected_tr_idx) < motion_graph.m_transitions.size()) {
                motion_graph.removeTransition(static_cast<VG_Size>(mg.m_selected_tr_idx));
                mg.m_selected_tr_idx = -1;
                mg.m_status_msg = "Transicion eliminada.";
            } else if (mg.m_selected_state_id != 0) {
                vg_deleteMotionGraphState(motion_graph, mg, mg.m_selected_state_id);
            }
        }
        ImGui::PopStyleColor(3);
        ImGui::SameLine();
        if (ImGui::SmallButton("Save")) {
            std::filesystem::create_directories("assets");
            if (vg_saveMotionGraphJson("assets/motion_graph.vggraph", motion_graph)) {
                mg.m_status_msg = "Guardado: assets/motion_graph.vggraph";
            }
        }
        ImGui::SameLine();
        if (ImGui::SmallButton("Load")) {
            if (vg_loadMotionGraphJson("assets/motion_graph.vggraph", motion_graph)) {
                mg.m_selected_state_id = motion_graph.m_entry_state_id;
                mg.m_selected_tr_idx = -1;
                mg.m_status_msg = "Cargado: assets/motion_graph.vggraph";
            }
        }
        ImGui::SameLine();
        if (ImGui::SmallButton("Reset")) {
            motion_graph.buildDefaultShowcaseGraph();
            mg.m_selected_state_id = motion_graph.m_entry_state_id;
            mg.m_selected_tr_idx = -1;
            mg.m_status_msg = "Grafo restaurado por defecto";
        }
        ImGui::SameLine();
        if (ImGui::SmallButton("Clear All")) {
            motion_graph.clear();
            mg.m_selected_state_id = 0;
            mg.m_selected_tr_idx = -1;
            mg.m_linking_from_id = 0;
            mg.m_ctx_state_id = 0;
            mg.m_status_msg = "Grafo vaciado. Usa '+ Add State' o '+ Capture Pose'.";
        }
        ImGui::SameLine();
        ImGui::TextDisabled("| Seq: %.1fs | %zu states, %zu trans",
            motion_graph.totalSequenceDurationSec(),
            motion_graph.m_states.size(),
            motion_graph.m_transitions.size());
        if (!mg.m_status_msg.empty()) {
            ImGui::TextColored(ImVec4(0.45f, 0.92f, 0.65f, 1.0f), "%s", mg.m_status_msg.c_str());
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
            for (float x = std::fmod(mg.m_canvas_pan.x, grid_step); x < canvas_sz.x; x += grid_step) {
                dl->AddLine(ImVec2(canvas_p0.x + x, canvas_p0.y), ImVec2(canvas_p0.x + x, canvas_p1.y), IM_COL32(42, 47, 58, 160));
            }
            for (float y = std::fmod(mg.m_canvas_pan.y, grid_step); y < canvas_sz.y; y += grid_step) {
                dl->AddLine(ImVec2(canvas_p0.x, canvas_p0.y + y), ImVec2(canvas_p1.x, canvas_p0.y + y), IM_COL32(42, 47, 58, 160));
            }

            const ImVec2 origin(canvas_p0.x + mg.m_canvas_pan.x, canvas_p0.y + mg.m_canvas_pan.y);
            const ImVec2 node_sz(172.0f, 74.0f);

            auto nodeInPort = [&](const VG_MotionState& st) -> ImVec2 {
                return ImVec2(origin.x + st.m_editor_pos.x, origin.y + st.m_editor_pos.y + node_sz.y * 0.5f);
            };
            auto nodeOutPort = [&](const VG_MotionState& st) -> ImVec2 {
                return ImVec2(origin.x + st.m_editor_pos.x + node_sz.x, origin.y + st.m_editor_pos.y + node_sz.y * 0.5f);
            };

            // Pan con botón derecho o medio sobre el fondo
            if (ImGui::IsWindowHovered() && (ImGui::IsMouseDragging(ImGuiMouseButton_Right) || ImGui::IsMouseDragging(ImGuiMouseButton_Middle))) {
                const ImVec2 delta = io.MouseDelta;
                mg.m_canvas_pan.x += delta.x;
                mg.m_canvas_pan.y += delta.y;
            }

            // 1. Dibujar transiciones (curvas Bézier con flecha y etiqueta de blend)
            const ImVec2 mouse_pos = io.MousePos;
            for (VG_Size ti = 0; ti < motion_graph.m_transitions.size(); ++ti) {
                const VG_MotionTransition& tr = motion_graph.m_transitions[ti];
                const VG_MotionState* from_st = motion_graph.findState(tr.m_from_id);
                const VG_MotionState* to_st = motion_graph.findState(tr.m_to_id);
                if (from_st == nullptr || to_st == nullptr) continue;

                const ImVec2 p1 = nodeOutPort(*from_st);
                const ImVec2 p2 = nodeInPort(*to_st);
                const float cp = std::max(45.0f, std::abs(p2.x - p1.x) * 0.45f);
                const ImVec2 c1(p1.x + cp, p1.y);
                const ImVec2 c2(p2.x - cp, p2.y);

                const bool is_sel = (static_cast<int32_t>(ti) == mg.m_selected_tr_idx);
                const ImU32 col = is_sel ? IM_COL32(255, 215, 70, 255)
                    : (tr.m_condition == VG_MotionCondition::AfterDuration ? IM_COL32(115, 195, 255, 220)
                      : (tr.m_condition == VG_MotionCondition::Manual ? IM_COL32(180, 140, 255, 220) : IM_COL32(255, 130, 90, 220)));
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
                    mg.m_selected_tr_idx = static_cast<int32_t>(ti);
                }
            }

            // Línea temporal mientras se arrastra una nueva conexión desde un puerto de salida
            if (mg.m_linking_from_id != 0) {
                if (const VG_MotionState* from_st = motion_graph.findState(mg.m_linking_from_id)) {
                    const ImVec2 p1 = nodeOutPort(*from_st);
                    dl->AddBezierCubic(p1, ImVec2(p1.x + 50.0f, p1.y), ImVec2(mouse_pos.x - 50.0f, mouse_pos.y), mouse_pos, IM_COL32(255, 235, 100, 230), 2.5f);
                }
            }

            // 2. Dibujar e interactuar con los nodos de estado
            VG_Index pending_mg_delete_id = 0;
            bool open_mg_node_ctx = false;
            for (VG_Size si = 0; si < motion_graph.m_states.size(); ++si) {
                VG_MotionState& st = motion_graph.m_states[si];
                const ImVec2 np0(origin.x + st.m_editor_pos.x, origin.y + st.m_editor_pos.y);
                const ImVec2 np1(np0.x + node_sz.x, np0.y + node_sz.y);

                const bool is_sel = (st.m_id == mg.m_selected_state_id);
                const bool is_entry = (st.m_id == motion_graph.m_entry_state_id);
                const bool is_active = motion_graph.m_enabled && (st.m_id == motion_graph.m_current_state_id);

                const ImU32 hdr_col = (st.m_behavior == VG_RagdollBehavior::WalkCycle) ? IM_COL32(42, 105, 175, 255)
                    : (st.m_behavior == VG_RagdollBehavior::StandBalance) ? IM_COL32(46, 130, 82, 255)
                    : (st.m_behavior == VG_RagdollBehavior::ImpactBrace) ? IM_COL32(185, 105, 35, 255)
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

                const char* bname = (st.m_behavior == VG_RagdollBehavior::WalkCycle) ? "Walk"
                    : (st.m_behavior == VG_RagdollBehavior::StandBalance) ? "Stand"
                    : (st.m_behavior == VG_RagdollBehavior::ImpactBrace) ? "Brace" : "Passive";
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
                    mg.m_linking_from_id = st.m_id;
                }

                // Botón invisible del cuerpo del nodo (seleccionar + arrastrar + recibir conexión)
                ImGui::SetCursorScreenPos(np0);
                ImGui::InvisibleButton("node_body", ImVec2(node_sz.x - 10.0f, node_sz.y));
                if (ImGui::IsItemClicked(ImGuiMouseButton_Left)) {
                    mg.m_selected_state_id = st.m_id;
                    mg.m_selected_tr_idx = -1;
                }
                if (ImGui::IsItemActive() && ImGui::IsMouseDragging(ImGuiMouseButton_Left) && mg.m_linking_from_id == 0) {
                    const ImVec2 d = io.MouseDelta;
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
                    mg.m_selected_state_id = st.m_id;
                    mg.m_selected_tr_idx = -1;
                    mg.m_ctx_state_id = st.m_id;
                    open_mg_node_ctx = true;
                }
                if (mg.m_linking_from_id != 0 && mg.m_linking_from_id != st.m_id &&
                    ImGui::IsMouseReleased(ImGuiMouseButton_Left) &&
                    ImGui::IsMouseHoveringRect(np0, np1)) {
                    motion_graph.addTransition(mg.m_linking_from_id, st.m_id, VG_MotionCondition::AfterDuration, 0.30f);
                    mg.m_linking_from_id = 0;
                }
                ImGui::PopID();
            }

            if (open_mg_node_ctx) {
                ImGui::OpenPopup("MgNodeContextPopup");
            }
            if (ImGui::BeginPopup("MgNodeContextPopup")) {
                if (const VG_MotionState* cst = motion_graph.findState(mg.m_ctx_state_id)) {
                    ImGui::TextDisabled("%s (#%u)", cst->m_name.c_str(), cst->m_id);
                    ImGui::Separator();
                    if (ImGui::MenuItem("Set as Entry")) {
                        motion_graph.m_entry_state_id = cst->m_id;
                    }
                    if (ImGui::MenuItem("Duplicate State")) {
                        const VG_Index nid = motion_graph.duplicateState(cst->m_id);
                        if (nid != 0) mg.m_selected_state_id = nid;
                    }
                    ImGui::Separator();
                    if (ImGui::MenuItem("Delete State", "Supr")) {
                        pending_mg_delete_id = cst->m_id;
                    }
                }
                ImGui::EndPopup();
            }

            if (pending_mg_delete_id != 0) {
                vg_deleteMotionGraphState(motion_graph, mg, pending_mg_delete_id);
            }

            if (mg.m_linking_from_id != 0 && ImGui::IsMouseReleased(ImGuiMouseButton_Left)) {
                mg.m_linking_from_id = 0;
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
        if (mg.m_selected_tr_idx >= 0 && static_cast<VG_Size>(mg.m_selected_tr_idx) < motion_graph.m_transitions.size()) {
            const VG_MotionTransition& sel_tr = motion_graph.m_transitions[static_cast<VG_Size>(mg.m_selected_tr_idx)];
            const VG_MotionState* tr_a = motion_graph.findState(sel_tr.m_from_id);
            const VG_MotionState* tr_b = motion_graph.findState(sel_tr.m_to_id);
            ImGui::TextColored(ImVec4(1.0f, 0.86f, 0.35f, 1.0f), "Transition: %s -> %s",
                tr_a ? tr_a->m_name.c_str() : "?", tr_b ? tr_b->m_name.c_str() : "?");
            if (ImGui::SmallButton("Delete Selected Transition [Supr]")) {
                motion_graph.removeTransition(static_cast<VG_Size>(mg.m_selected_tr_idx));
                mg.m_selected_tr_idx = -1;
                mg.m_status_msg = "Transicion eliminada.";
            }
            ImGui::Separator();
        }
        VG_MotionState* sel = motion_graph.findState(mg.m_selected_state_id);
        if (sel != nullptr) {
            ImGui::Text("State #%u", sel->m_id);
            if (ImGui::SmallButton("Set Entry##Top")) {
                motion_graph.m_entry_state_id = sel->m_id;
            }
            ImGui::SameLine();
            if (ImGui::SmallButton("Duplicate##Top")) {
                const VG_Index nid = motion_graph.duplicateState(sel->m_id);
                if (nid != 0) {
                    mg.m_selected_state_id = nid;
                    sel = motion_graph.findState(mg.m_selected_state_id);
                }
            }
            ImGui::SameLine();
            ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.66f, 0.18f, 0.18f, 0.95f));
            ImGui::PushStyleColor(ImGuiCol_ButtonHovered, ImVec4(0.84f, 0.24f, 0.24f, 1.0f));
            ImGui::PushStyleColor(ImGuiCol_ButtonActive, ImVec4(0.52f, 0.12f, 0.12f, 1.0f));
            const bool top_del_clicked = (sel != nullptr) && ImGui::SmallButton("Delete State##Top");
            ImGui::PopStyleColor(3);
            if (top_del_clicked) {
                vg_deleteMotionGraphState(motion_graph, mg, sel->m_id);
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
                sel->m_behavior = static_cast<VG_RagdollBehavior>(beh_i);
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
                if (ctx.m_biomech_binding_active && ImGui::Button("Overwrite from Current Pose")) {
                    if (ctx.m_capture_pose_to_graph) ctx.m_capture_pose_to_graph(sel->m_id);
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
                if (mg.m_blend_upper_idx >= static_cast<int>(motion_graph.m_states.size())) {
                    mg.m_blend_upper_idx = 0;
                }
                const char* cur_up_name = (!motion_graph.m_states.empty())
                    ? motion_graph.m_states[static_cast<VG_Size>(mg.m_blend_upper_idx)].m_name.c_str()
                    : "(none)";
                ImGui::TextDisabled("Upper-Body Source State");
                if (ImGui::BeginCombo("##MgBlendSrc", cur_up_name)) {
                    for (VG_Size k = 0; k < motion_graph.m_states.size(); ++k) {
                        const bool s = (static_cast<int>(k) == mg.m_blend_upper_idx);
                        if (ImGui::Selectable(motion_graph.m_states[k].m_name.c_str(), s)) {
                            mg.m_blend_upper_idx = static_cast<int>(k);
                        }
                    }
                    ImGui::EndCombo();
                }
                ImGui::TextDisabled("Upper-Body Blend Weight");
                ImGui::SliderFloat("##MgBlendW", &mg.m_blend_weight, 0.0f, 1.0f, "%.2f");
                if (ImGui::Button("Create Blended State")) {
                    if (!motion_graph.m_states.empty()) {
                        const VG_Index up_id = motion_graph.m_states[static_cast<VG_Size>(mg.m_blend_upper_idx)].m_id;
                        const VG_Index nid = motion_graph.createDerivedBlendedState(sel->m_id, up_id, mg.m_blend_weight);
                        if (nid != 0) {
                            mg.m_selected_state_id = nid;
                            mg.m_status_msg = "Nuevo movimiento derivado creado.";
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
                const VG_Index nid = motion_graph.duplicateState(sel->m_id);
                if (nid != 0) mg.m_selected_state_id = nid;
            }
            ImGui::SameLine();
            if (ImGui::Button("Delete State##Bottom")) {
                vg_deleteMotionGraphState(motion_graph, mg, sel->m_id);
            }

            // Transiciones salientes del estado seleccionado
            if (VG_MotionState* sel2 = motion_graph.findState(mg.m_selected_state_id)) {
                ImGui::Separator();
                ImGui::Text("Outgoing Transitions");
                for (VG_Size ti = 0; ti < motion_graph.m_transitions.size(); ++ti) {
                    VG_MotionTransition& tr = motion_graph.m_transitions[ti];
                    if (tr.m_from_id != sel2->m_id) continue;
                    const VG_MotionState* dst = motion_graph.findState(tr.m_to_id);
                    ImGui::PushID(static_cast<int>(ti) + 60000);
                    ImGui::Text("-> %s", dst ? dst->m_name.c_str() : "?");
                    int cond_i = static_cast<int>(tr.m_condition);
                    if (ImGui::Combo("##TrCond", &cond_i, "After Duration\0On Balance Lost\0On Impact\0Manual\0")) {
                        tr.m_condition = static_cast<VG_MotionCondition>(cond_i);
                    }
                    ImGui::DragFloat("##TrBlend", &tr.m_blend_sec, 0.02f, 0.0f, 3.0f, "Blend %.2fs");
                    if (tr.m_condition == VG_MotionCondition::OnBalanceLost || tr.m_condition == VG_MotionCondition::OnImpact) {
                        ImGui::DragFloat("##TrThresh", &tr.m_threshold, 0.05f, 0.05f, 10.0f, "Thresh %.2f");
                    }
                    if (tr.m_condition == VG_MotionCondition::Manual && ImGui::SmallButton("Trigger Now")) {
                        motion_graph.triggerManual(tr.m_to_id);
                    }
                    if (ImGui::SmallButton("Remove Transition")) {
                        motion_graph.removeTransition(ti);
                        mg.m_selected_tr_idx = -1;
                        ImGui::PopID();
                        break;
                    }
                    ImGui::Separator();
                    ImGui::PopID();
                }
            }
        } else if (motion_graph.findState(mg.m_selected_state_id) == nullptr) {
            ImGui::TextDisabled("Selecciona un nodo en el lienzo o pulsa '+ Add State'.");
        }
        ImGui::PopItemWidth();
        ImGui::EndChild();
    } else {
        mg.m_is_focused = false;
    }
    ImGui::End();
}

} // namespace vg
