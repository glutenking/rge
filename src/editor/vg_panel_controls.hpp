#pragma once

#include "editor/vg_raylib_input.hpp"
#include "vg/vg_input.hpp"
#include "vg/vg_types.hpp"

#include <imgui.h>

#include <cstdint>
#include <filesystem>
#include <string>

namespace vg {

struct VG_ControlsPanelState {
    bool m_open_modal = false;
    int32_t m_rebinding_action = -1;
    int32_t m_rebinding_slot = 0; // 0=Primary, 1=Secondary, 2=Gamepad
    std::string m_status_msg;
};

inline void vg_applyRebind(int32_t slot, VG_InputMap& input_map, VG_InputAction action, VG_KeyCode key) noexcept {
    if (slot == 2) {
        input_map.setGamepadKey(action, key);
    } else if (slot == 1) {
        input_map.setSecondaryKey(action, key);
    } else {
        input_map.setPrimaryKey(action, key);
    }
}

inline void vg_updateControlsRebind(VG_ControlsPanelState& state, VG_InputMap& input_map) {
    if (state.m_rebinding_action < 0) {
        return;
    }

    const VG_KeyCode captured = vg_capturePressedRaylibKey();
    if (captured == VG_KeyCode::None) {
        return;
    }

    const auto target_action = static_cast<VG_InputAction>(state.m_rebinding_action);
    if (captured == VG_KeyCode::Escape) {
        state.m_status_msg = "Rebind canceled.";
    } else if (captured == VG_KeyCode::Backspace) {
        vg_applyRebind(state.m_rebinding_slot, input_map, target_action, VG_KeyCode::None);
        state.m_status_msg = std::string("Cleared binding for ") + vg_inputActionLabel(target_action) + ".";
    } else {
        vg_applyRebind(state.m_rebinding_slot, input_map, target_action, captured);
        state.m_status_msg = std::string("Bound ") + vg_inputActionLabel(target_action) + " -> " + vg_keyCodeName(captured) + ".";
    }
    state.m_rebinding_action = -1;
}

inline void vg_drawControlsModal(
    VG_ControlsPanelState& state,
    VG_InputMap& input_map,
    const std::filesystem::path& config_path
) {
    if (state.m_open_modal) {
        ImGui::OpenPopup("Controls / Keybindings");
        state.m_open_modal = false;
    }
    if (!ImGui::BeginPopupModal("Controls / Keybindings", nullptr, ImGuiWindowFlags_AlwaysAutoResize)) {
        return;
    }

    if (state.m_rebinding_action >= 0) {
        ImGui::TextColored(
            ImVec4(1.0f, 0.85f, 0.25f, 1.0f),
            "Press any key for '%s' (%s)...  [Esc: Cancel | Backspace: Clear]",
            vg_inputActionLabel(static_cast<VG_InputAction>(state.m_rebinding_action)),
            state.m_rebinding_slot == 2 ? "Gamepad" : (state.m_rebinding_slot == 1 ? "Secondary" : "Primary")
        );
    } else {
        ImGui::TextDisabled("Click a binding button and press a key. File: %s", config_path.string().c_str());
    }
    if (!state.m_status_msg.empty()) {
        ImGui::TextColored(ImVec4(0.55f, 0.90f, 0.65f, 1.0f), "%s", state.m_status_msg.c_str());
    }
    if (input_map.isGamepadConnected()) {
        ImGui::TextColored(ImVec4(0.55f, 0.90f, 0.65f, 1.0f), "Gamepad 0: connected");
    } else {
        ImGui::TextDisabled("Gamepad 0: not connected");
    }
    ImGui::Separator();

    if (ImGui::BeginTabBar("InputContextTabs")) {
        for (VG_Size c = 0; c < VG_INPUT_CONTEXT_COUNT; ++c) {
            const auto ctx = static_cast<VG_InputContext>(c);
            if (ImGui::BeginTabItem(vg_inputContextName(ctx))) {
                if (ImGui::BeginTable("BindingsTable", 4, ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg | ImGuiTableFlags_SizingFixedFit)) {
                    ImGui::TableSetupColumn("Action");
                    ImGui::TableSetupColumn("Primary");
                    ImGui::TableSetupColumn("Secondary");
                    ImGui::TableSetupColumn("Gamepad");
                    ImGui::TableHeadersRow();
                    for (VG_Size a = 0; a < VG_INPUT_ACTION_COUNT; ++a) {
                        const auto action = static_cast<VG_InputAction>(a);
                        if (vg_inputActionContext(action) != ctx) {
                            continue;
                        }
                        const VG_ActionBinding binding = input_map.getBinding(action);
                        ImGui::TableNextRow();
                        ImGui::TableNextColumn();
                        ImGui::TextUnformatted(vg_inputActionLabel(action));

                        ImGui::TableNextColumn();
                        const bool waiting_p = (state.m_rebinding_action == static_cast<int32_t>(a) && state.m_rebinding_slot == 0);
                        std::string btn_p = waiting_p ? "[Press Key...]" : std::string(vg_keyCodeName(binding.m_primary));
                        btn_p += "##p_" + std::to_string(a);
                        if (ImGui::Button(btn_p.c_str(), ImVec2(130.0f, 0.0f))) {
                            state.m_rebinding_action = static_cast<int32_t>(a);
                            state.m_rebinding_slot = 0;
                        }

                        ImGui::TableNextColumn();
                        const bool waiting_s = (state.m_rebinding_action == static_cast<int32_t>(a) && state.m_rebinding_slot == 1);
                        std::string btn_s = waiting_s ? "[Press Key...]" : std::string(vg_keyCodeName(binding.m_secondary));
                        btn_s += "##s_" + std::to_string(a);
                        if (ImGui::Button(btn_s.c_str(), ImVec2(130.0f, 0.0f))) {
                            state.m_rebinding_action = static_cast<int32_t>(a);
                            state.m_rebinding_slot = 1;
                        }

                        ImGui::TableNextColumn();
                        const bool waiting_g = (state.m_rebinding_action == static_cast<int32_t>(a) && state.m_rebinding_slot == 2);
                        std::string btn_g = waiting_g ? "[Press Button...]" : std::string(vg_keyCodeName(binding.m_gamepad));
                        btn_g += "##g_" + std::to_string(a);
                        if (ImGui::Button(btn_g.c_str(), ImVec2(150.0f, 0.0f))) {
                            state.m_rebinding_action = static_cast<int32_t>(a);
                            state.m_rebinding_slot = 2;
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
        if (input_map.saveToJson(config_path)) {
            state.m_status_msg = "Saved to config/input_bindings.json";
        } else {
            state.m_status_msg = "ERROR: Failed to save config/input_bindings.json";
        }
    }
    ImGui::SameLine();
    if (ImGui::Button("Reload")) {
        if (input_map.loadFromJson(config_path)) {
            state.m_status_msg = "Loaded from config/input_bindings.json";
        } else {
            state.m_status_msg = "File missing/invalid; restored defaults.";
        }
        state.m_rebinding_action = -1;
    }
    ImGui::SameLine();
    if (ImGui::Button("Reset Defaults")) {
        input_map.resetToDefaults();
        state.m_rebinding_action = -1;
        state.m_status_msg = "Restored default bindings.";
    }
    ImGui::SameLine();
    if (ImGui::Button("Close")) {
        state.m_rebinding_action = -1;
        ImGui::CloseCurrentPopup();
    }
    ImGui::EndPopup();
}

} // namespace vg
