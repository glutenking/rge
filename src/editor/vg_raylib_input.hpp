#pragma once

#include "vg/vg_input.hpp"

#include <raylib.h>

namespace vg {

inline VG_KeyCode vg_raylibKeyToVG(int raylib_key) noexcept {
    switch (raylib_key) {
        case KEY_A: return VG_KeyCode::A;
        case KEY_B: return VG_KeyCode::B;
        case KEY_C: return VG_KeyCode::C;
        case KEY_D: return VG_KeyCode::D;
        case KEY_E: return VG_KeyCode::E;
        case KEY_F: return VG_KeyCode::F;
        case KEY_G: return VG_KeyCode::G;
        case KEY_H: return VG_KeyCode::H;
        case KEY_I: return VG_KeyCode::I;
        case KEY_J: return VG_KeyCode::J;
        case KEY_K: return VG_KeyCode::K;
        case KEY_L: return VG_KeyCode::L;
        case KEY_M: return VG_KeyCode::M;
        case KEY_N: return VG_KeyCode::N;
        case KEY_O: return VG_KeyCode::O;
        case KEY_P: return VG_KeyCode::P;
        case KEY_Q: return VG_KeyCode::Q;
        case KEY_R: return VG_KeyCode::R;
        case KEY_S: return VG_KeyCode::S;
        case KEY_T: return VG_KeyCode::T;
        case KEY_U: return VG_KeyCode::U;
        case KEY_V: return VG_KeyCode::V;
        case KEY_W: return VG_KeyCode::W;
        case KEY_X: return VG_KeyCode::X;
        case KEY_Y: return VG_KeyCode::Y;
        case KEY_Z: return VG_KeyCode::Z;
        case KEY_ZERO: return VG_KeyCode::Num0;
        case KEY_ONE: return VG_KeyCode::Num1;
        case KEY_TWO: return VG_KeyCode::Num2;
        case KEY_THREE: return VG_KeyCode::Num3;
        case KEY_FOUR: return VG_KeyCode::Num4;
        case KEY_FIVE: return VG_KeyCode::Num5;
        case KEY_SIX: return VG_KeyCode::Num6;
        case KEY_SEVEN: return VG_KeyCode::Num7;
        case KEY_EIGHT: return VG_KeyCode::Num8;
        case KEY_NINE: return VG_KeyCode::Num9;
        case KEY_UP: return VG_KeyCode::Up;
        case KEY_DOWN: return VG_KeyCode::Down;
        case KEY_LEFT: return VG_KeyCode::Left;
        case KEY_RIGHT: return VG_KeyCode::Right;
        case KEY_SPACE: return VG_KeyCode::Space;
        case KEY_ENTER: return VG_KeyCode::Enter;
        case KEY_ESCAPE: return VG_KeyCode::Escape;
        case KEY_TAB: return VG_KeyCode::Tab;
        case KEY_BACKSPACE: return VG_KeyCode::Backspace;
        case KEY_DELETE: return VG_KeyCode::Delete;
        case KEY_INSERT: return VG_KeyCode::Insert;
        case KEY_HOME: return VG_KeyCode::Home;
        case KEY_END: return VG_KeyCode::End;
        case KEY_PAGE_UP: return VG_KeyCode::PageUp;
        case KEY_PAGE_DOWN: return VG_KeyCode::PageDown;
        case KEY_LEFT_SHIFT: return VG_KeyCode::LeftShift;
        case KEY_RIGHT_SHIFT: return VG_KeyCode::RightShift;
        case KEY_LEFT_CONTROL: return VG_KeyCode::LeftControl;
        case KEY_RIGHT_CONTROL: return VG_KeyCode::RightControl;
        case KEY_LEFT_ALT: return VG_KeyCode::LeftAlt;
        case KEY_RIGHT_ALT: return VG_KeyCode::RightAlt;
        case KEY_F1: return VG_KeyCode::F1;
        case KEY_F2: return VG_KeyCode::F2;
        case KEY_F3: return VG_KeyCode::F3;
        case KEY_F4: return VG_KeyCode::F4;
        case KEY_F5: return VG_KeyCode::F5;
        case KEY_F6: return VG_KeyCode::F6;
        case KEY_F7: return VG_KeyCode::F7;
        case KEY_F8: return VG_KeyCode::F8;
        case KEY_F9: return VG_KeyCode::F9;
        case KEY_F10: return VG_KeyCode::F10;
        case KEY_F11: return VG_KeyCode::F11;
        case KEY_F12: return VG_KeyCode::F12;
        default: return VG_KeyCode::None;
    }
}

inline int vg_vgKeyToRaylib(VG_KeyCode key) noexcept {
    switch (key) {
        case VG_KeyCode::A: return KEY_A;
        case VG_KeyCode::B: return KEY_B;
        case VG_KeyCode::C: return KEY_C;
        case VG_KeyCode::D: return KEY_D;
        case VG_KeyCode::E: return KEY_E;
        case VG_KeyCode::F: return KEY_F;
        case VG_KeyCode::G: return KEY_G;
        case VG_KeyCode::H: return KEY_H;
        case VG_KeyCode::I: return KEY_I;
        case VG_KeyCode::J: return KEY_J;
        case VG_KeyCode::K: return KEY_K;
        case VG_KeyCode::L: return KEY_L;
        case VG_KeyCode::M: return KEY_M;
        case VG_KeyCode::N: return KEY_N;
        case VG_KeyCode::O: return KEY_O;
        case VG_KeyCode::P: return KEY_P;
        case VG_KeyCode::Q: return KEY_Q;
        case VG_KeyCode::R: return KEY_R;
        case VG_KeyCode::S: return KEY_S;
        case VG_KeyCode::T: return KEY_T;
        case VG_KeyCode::U: return KEY_U;
        case VG_KeyCode::V: return KEY_V;
        case VG_KeyCode::W: return KEY_W;
        case VG_KeyCode::X: return KEY_X;
        case VG_KeyCode::Y: return KEY_Y;
        case VG_KeyCode::Z: return KEY_Z;
        case VG_KeyCode::Num0: return KEY_ZERO;
        case VG_KeyCode::Num1: return KEY_ONE;
        case VG_KeyCode::Num2: return KEY_TWO;
        case VG_KeyCode::Num3: return KEY_THREE;
        case VG_KeyCode::Num4: return KEY_FOUR;
        case VG_KeyCode::Num5: return KEY_FIVE;
        case VG_KeyCode::Num6: return KEY_SIX;
        case VG_KeyCode::Num7: return KEY_SEVEN;
        case VG_KeyCode::Num8: return KEY_EIGHT;
        case VG_KeyCode::Num9: return KEY_NINE;
        case VG_KeyCode::Up: return KEY_UP;
        case VG_KeyCode::Down: return KEY_DOWN;
        case VG_KeyCode::Left: return KEY_LEFT;
        case VG_KeyCode::Right: return KEY_RIGHT;
        case VG_KeyCode::Space: return KEY_SPACE;
        case VG_KeyCode::Enter: return KEY_ENTER;
        case VG_KeyCode::Escape: return KEY_ESCAPE;
        case VG_KeyCode::Tab: return KEY_TAB;
        case VG_KeyCode::Backspace: return KEY_BACKSPACE;
        case VG_KeyCode::Delete: return KEY_DELETE;
        case VG_KeyCode::Insert: return KEY_INSERT;
        case VG_KeyCode::Home: return KEY_HOME;
        case VG_KeyCode::End: return KEY_END;
        case VG_KeyCode::PageUp: return KEY_PAGE_UP;
        case VG_KeyCode::PageDown: return KEY_PAGE_DOWN;
        case VG_KeyCode::LeftShift: return KEY_LEFT_SHIFT;
        case VG_KeyCode::RightShift: return KEY_RIGHT_SHIFT;
        case VG_KeyCode::LeftControl: return KEY_LEFT_CONTROL;
        case VG_KeyCode::RightControl: return KEY_RIGHT_CONTROL;
        case VG_KeyCode::LeftAlt: return KEY_LEFT_ALT;
        case VG_KeyCode::RightAlt: return KEY_RIGHT_ALT;
        case VG_KeyCode::F1: return KEY_F1;
        case VG_KeyCode::F2: return KEY_F2;
        case VG_KeyCode::F3: return KEY_F3;
        case VG_KeyCode::F4: return KEY_F4;
        case VG_KeyCode::F5: return KEY_F5;
        case VG_KeyCode::F6: return KEY_F6;
        case VG_KeyCode::F7: return KEY_F7;
        case VG_KeyCode::F8: return KEY_F8;
        case VG_KeyCode::F9: return KEY_F9;
        case VG_KeyCode::F10: return KEY_F10;
        case VG_KeyCode::F11: return KEY_F11;
        case VG_KeyCode::F12: return KEY_F12;
        default: return KEY_NULL;
    }
}

// Botón de mando VG -> GAMEPAD_BUTTON_* de Raylib (-1 si no es un botón de mando).
inline int vg_vgKeyToRaylibGamepad(VG_KeyCode key) noexcept {
    switch (key) {
        case VG_KeyCode::GamepadSouth: return GAMEPAD_BUTTON_RIGHT_FACE_DOWN;
        case VG_KeyCode::GamepadEast: return GAMEPAD_BUTTON_RIGHT_FACE_RIGHT;
        case VG_KeyCode::GamepadWest: return GAMEPAD_BUTTON_RIGHT_FACE_LEFT;
        case VG_KeyCode::GamepadNorth: return GAMEPAD_BUTTON_RIGHT_FACE_UP;
        case VG_KeyCode::GamepadLB: return GAMEPAD_BUTTON_LEFT_TRIGGER_1;
        case VG_KeyCode::GamepadRB: return GAMEPAD_BUTTON_RIGHT_TRIGGER_1;
        case VG_KeyCode::GamepadLT: return GAMEPAD_BUTTON_LEFT_TRIGGER_2;
        case VG_KeyCode::GamepadRT: return GAMEPAD_BUTTON_RIGHT_TRIGGER_2;
        case VG_KeyCode::GamepadBack: return GAMEPAD_BUTTON_MIDDLE_LEFT;
        case VG_KeyCode::GamepadStart: return GAMEPAD_BUTTON_MIDDLE_RIGHT;
        case VG_KeyCode::GamepadL3: return GAMEPAD_BUTTON_LEFT_THUMB;
        case VG_KeyCode::GamepadR3: return GAMEPAD_BUTTON_RIGHT_THUMB;
        case VG_KeyCode::GamepadDpadUp: return GAMEPAD_BUTTON_LEFT_FACE_UP;
        case VG_KeyCode::GamepadDpadDown: return GAMEPAD_BUTTON_LEFT_FACE_DOWN;
        case VG_KeyCode::GamepadDpadLeft: return GAMEPAD_BUTTON_LEFT_FACE_LEFT;
        case VG_KeyCode::GamepadDpadRight: return GAMEPAD_BUTTON_LEFT_FACE_RIGHT;
        default: return -1;
    }
}

// Alimenta un VG_InputMap desde el estado actual de Raylib (cero asignaciones dinámicas).
inline void vg_pollRaylibInput(VG_InputMap& input_map) noexcept {
    input_map.clearRawKeys();
    for (VG_Size i = 1; i < VG_KEY_CODE_COUNT; ++i) {
        const auto key = static_cast<VG_KeyCode>(i);
        const int rl_key = vg_vgKeyToRaylib(key);
        if (rl_key != KEY_NULL) {
            input_map.setKeyState(key, IsKeyDown(rl_key));
        }
    }
    input_map.setKeyState(VG_KeyCode::MouseLeft, IsMouseButtonDown(MOUSE_BUTTON_LEFT));
    input_map.setKeyState(VG_KeyCode::MouseRight, IsMouseButtonDown(MOUSE_BUTTON_RIGHT));
    input_map.setKeyState(VG_KeyCode::MouseMiddle, IsMouseButtonDown(MOUSE_BUTTON_MIDDLE));
    input_map.setKeyState(VG_KeyCode::MouseX1, IsMouseButtonDown(MOUSE_BUTTON_SIDE));
    input_map.setKeyState(VG_KeyCode::MouseX2, IsMouseButtonDown(MOUSE_BUTTON_EXTRA));

    const bool pad = IsGamepadAvailable(0);
    input_map.setGamepadConnected(pad);
    if (pad) {
        for (VG_Size i = 1; i < VG_KEY_CODE_COUNT; ++i) {
            const auto key = static_cast<VG_KeyCode>(i);
            const int rl_btn = vg_vgKeyToRaylibGamepad(key);
            if (rl_btn >= 0) {
                input_map.setKeyState(key, IsGamepadButtonDown(0, rl_btn));
            }
        }
        // Sticks: Y invertido para que arriba sea +1.
        input_map.setGamepadAxis(VG_GamepadAxis::LeftX, GetGamepadAxisMovement(0, GAMEPAD_AXIS_LEFT_X));
        input_map.setGamepadAxis(VG_GamepadAxis::LeftY, -GetGamepadAxisMovement(0, GAMEPAD_AXIS_LEFT_Y));
        input_map.setGamepadAxis(VG_GamepadAxis::RightX, GetGamepadAxisMovement(0, GAMEPAD_AXIS_RIGHT_X));
        input_map.setGamepadAxis(VG_GamepadAxis::RightY, -GetGamepadAxisMovement(0, GAMEPAD_AXIS_RIGHT_Y));
        // Gatillos: [-1, 1] -> [0, 1].
        const float lt = (GetGamepadAxisMovement(0, GAMEPAD_AXIS_LEFT_TRIGGER) + 1.0f) * 0.5f;
        const float rt = (GetGamepadAxisMovement(0, GAMEPAD_AXIS_RIGHT_TRIGGER) + 1.0f) * 0.5f;
        input_map.setGamepadAxis(VG_GamepadAxis::LeftTrigger, lt);
        input_map.setGamepadAxis(VG_GamepadAxis::RightTrigger, rt);
        if (lt > 0.5f) {
            input_map.setKeyState(VG_KeyCode::GamepadLT, true);
        }
        if (rt > 0.5f) {
            input_map.setKeyState(VG_KeyCode::GamepadRT, true);
        }
    }

    const Vector2 md = GetMouseDelta();
    input_map.setPointerDelta(VG_Vec2(md.x, md.y));
    input_map.setScrollDelta(GetMouseWheelMove());
    input_map.update();
}

// Captura la primera tecla pulsada en el frame actual para el modal de remapeo.
inline VG_KeyCode vg_capturePressedRaylibKey() noexcept {
    for (VG_Size i = 1; i < VG_KEY_CODE_COUNT; ++i) {
        const auto key = static_cast<VG_KeyCode>(i);
        const int rl_key = vg_vgKeyToRaylib(key);
        if (rl_key != KEY_NULL && IsKeyPressed(rl_key)) {
            return key;
        }
    }
    if (IsGamepadAvailable(0)) {
        for (VG_Size i = 1; i < VG_KEY_CODE_COUNT; ++i) {
            const auto key = static_cast<VG_KeyCode>(i);
            const int rl_btn = vg_vgKeyToRaylibGamepad(key);
            if (rl_btn >= 0 && IsGamepadButtonPressed(0, rl_btn)) {
                return key;
            }
        }
    }
    return VG_KeyCode::None;
}

} // namespace vg
