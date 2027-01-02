#pragma once

#include "vg/vg_types.hpp"

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <string>
#include <string_view>

namespace vg {

// Códigos de tecla/botón independientes de plataforma y librería gráfica.
enum class VG_KeyCode : uint16_t {
    None = 0,

    // Letras
    A, B, C, D, E, F, G, H, I, J, K, L, M,
    N, O, P, Q, R, S, T, U, V, W, X, Y, Z,

    // Dígitos
    Num0, Num1, Num2, Num3, Num4, Num5, Num6, Num7, Num8, Num9,

    // Navegación / flechas
    Up, Down, Left, Right,

    // Teclas comunes
    Space, Enter, Escape, Tab, Backspace, Delete, Insert,
    Home, End, PageUp, PageDown,

    // Modificadores
    LeftShift, RightShift, LeftControl, RightControl, LeftAlt, RightAlt,

    // Función
    F1, F2, F3, F4, F5, F6, F7, F8, F9, F10, F11, F12,

    // Botones de ratón
    MouseLeft, MouseRight, MouseMiddle, MouseX1, MouseX2,

    // Mando (layout Xbox: South=A, East=B, West=X, North=Y)
    GamepadSouth, GamepadEast, GamepadWest, GamepadNorth,
    GamepadLB, GamepadRB, GamepadLT, GamepadRT,
    GamepadBack, GamepadStart, GamepadL3, GamepadR3,
    GamepadDpadUp, GamepadDpadDown, GamepadDpadLeft, GamepadDpadRight,

    Count
};

// Ejes analógicos del mando.
enum class VG_GamepadAxis : uint8_t { LeftX = 0, LeftY, RightX, RightY, LeftTrigger, RightTrigger, Count };

constexpr VG_Size VG_GAMEPAD_AXIS_COUNT = static_cast<VG_Size>(VG_GamepadAxis::Count);

// Contextos de entrada para aislar acciones según la entidad controlada.
enum class VG_InputContext : uint8_t {
    Global = 0,
    OnFoot,
    Vehicle,
    Object,
    Count
};

// Acciones abstractas del motor.
enum class VG_InputAction : uint8_t {
    // Global
    PlayPause = 0,
    PossessToggle,
    Reset,
    RecordToggle,

    // OnFoot
    MoveForward,
    MoveBackward,
    MoveLeft,
    MoveRight,
    Jump,
    Crouch,
    Sprint,
    Interact,
    Grab,
    Throw,

    // Vehicle
    Throttle,
    BrakeReverse,
    SteerLeft,
    SteerRight,
    Handbrake,
    Horn,

    // Object
    ObjMoveForward,
    ObjMoveBackward,
    ObjMoveLeft,
    ObjMoveRight,
    ObjMoveUp,
    ObjMoveDown,
    ObjImpulse,

    Count
};

struct VG_ActionBinding {
    VG_KeyCode m_primary = VG_KeyCode::None;
    VG_KeyCode m_secondary = VG_KeyCode::None;
    VG_KeyCode m_gamepad = VG_KeyCode::None;
};

constexpr VG_Size VG_KEY_CODE_COUNT = static_cast<VG_Size>(VG_KeyCode::Count);
constexpr VG_Size VG_INPUT_CONTEXT_COUNT = static_cast<VG_Size>(VG_InputContext::Count);
constexpr VG_Size VG_INPUT_ACTION_COUNT = static_cast<VG_Size>(VG_InputAction::Count);

inline constexpr const char* vg_keyCodeName(VG_KeyCode key) noexcept {
    switch (key) {
        case VG_KeyCode::None: return "None";
        case VG_KeyCode::A: return "A";
        case VG_KeyCode::B: return "B";
        case VG_KeyCode::C: return "C";
        case VG_KeyCode::D: return "D";
        case VG_KeyCode::E: return "E";
        case VG_KeyCode::F: return "F";
        case VG_KeyCode::G: return "G";
        case VG_KeyCode::H: return "H";
        case VG_KeyCode::I: return "I";
        case VG_KeyCode::J: return "J";
        case VG_KeyCode::K: return "K";
        case VG_KeyCode::L: return "L";
        case VG_KeyCode::M: return "M";
        case VG_KeyCode::N: return "N";
        case VG_KeyCode::O: return "O";
        case VG_KeyCode::P: return "P";
        case VG_KeyCode::Q: return "Q";
        case VG_KeyCode::R: return "R";
        case VG_KeyCode::S: return "S";
        case VG_KeyCode::T: return "T";
        case VG_KeyCode::U: return "U";
        case VG_KeyCode::V: return "V";
        case VG_KeyCode::W: return "W";
        case VG_KeyCode::X: return "X";
        case VG_KeyCode::Y: return "Y";
        case VG_KeyCode::Z: return "Z";
        case VG_KeyCode::Num0: return "0";
        case VG_KeyCode::Num1: return "1";
        case VG_KeyCode::Num2: return "2";
        case VG_KeyCode::Num3: return "3";
        case VG_KeyCode::Num4: return "4";
        case VG_KeyCode::Num5: return "5";
        case VG_KeyCode::Num6: return "6";
        case VG_KeyCode::Num7: return "7";
        case VG_KeyCode::Num8: return "8";
        case VG_KeyCode::Num9: return "9";
        case VG_KeyCode::Up: return "Up";
        case VG_KeyCode::Down: return "Down";
        case VG_KeyCode::Left: return "Left";
        case VG_KeyCode::Right: return "Right";
        case VG_KeyCode::Space: return "Space";
        case VG_KeyCode::Enter: return "Enter";
        case VG_KeyCode::Escape: return "Escape";
        case VG_KeyCode::Tab: return "Tab";
        case VG_KeyCode::Backspace: return "Backspace";
        case VG_KeyCode::Delete: return "Delete";
        case VG_KeyCode::Insert: return "Insert";
        case VG_KeyCode::Home: return "Home";
        case VG_KeyCode::End: return "End";
        case VG_KeyCode::PageUp: return "PageUp";
        case VG_KeyCode::PageDown: return "PageDown";
        case VG_KeyCode::LeftShift: return "LeftShift";
        case VG_KeyCode::RightShift: return "RightShift";
        case VG_KeyCode::LeftControl: return "LeftControl";
        case VG_KeyCode::RightControl: return "RightControl";
        case VG_KeyCode::LeftAlt: return "LeftAlt";
        case VG_KeyCode::RightAlt: return "RightAlt";
        case VG_KeyCode::F1: return "F1";
        case VG_KeyCode::F2: return "F2";
        case VG_KeyCode::F3: return "F3";
        case VG_KeyCode::F4: return "F4";
        case VG_KeyCode::F5: return "F5";
        case VG_KeyCode::F6: return "F6";
        case VG_KeyCode::F7: return "F7";
        case VG_KeyCode::F8: return "F8";
        case VG_KeyCode::F9: return "F9";
        case VG_KeyCode::F10: return "F10";
        case VG_KeyCode::F11: return "F11";
        case VG_KeyCode::F12: return "F12";
        case VG_KeyCode::MouseLeft: return "MouseLeft";
        case VG_KeyCode::MouseRight: return "MouseRight";
        case VG_KeyCode::MouseMiddle: return "MouseMiddle";
        case VG_KeyCode::MouseX1: return "MouseX1";
        case VG_KeyCode::MouseX2: return "MouseX2";
        case VG_KeyCode::GamepadSouth: return "GamepadSouth";
        case VG_KeyCode::GamepadEast: return "GamepadEast";
        case VG_KeyCode::GamepadWest: return "GamepadWest";
        case VG_KeyCode::GamepadNorth: return "GamepadNorth";
        case VG_KeyCode::GamepadLB: return "GamepadLB";
        case VG_KeyCode::GamepadRB: return "GamepadRB";
        case VG_KeyCode::GamepadLT: return "GamepadLT";
        case VG_KeyCode::GamepadRT: return "GamepadRT";
        case VG_KeyCode::GamepadBack: return "GamepadBack";
        case VG_KeyCode::GamepadStart: return "GamepadStart";
        case VG_KeyCode::GamepadL3: return "GamepadL3";
        case VG_KeyCode::GamepadR3: return "GamepadR3";
        case VG_KeyCode::GamepadDpadUp: return "GamepadDpadUp";
        case VG_KeyCode::GamepadDpadDown: return "GamepadDpadDown";
        case VG_KeyCode::GamepadDpadLeft: return "GamepadDpadLeft";
        case VG_KeyCode::GamepadDpadRight: return "GamepadDpadRight";
        case VG_KeyCode::Count: break;
    }
    return "None";
}

inline VG_KeyCode vg_keyCodeFromName(std::string_view name) noexcept {
    for (VG_Size i = 0; i < VG_KEY_CODE_COUNT; ++i) {
        const auto code = static_cast<VG_KeyCode>(i);
        if (name == vg_keyCodeName(code)) {
            return code;
        }
    }
    return VG_KeyCode::None;
}

inline constexpr const char* vg_inputContextName(VG_InputContext ctx) noexcept {
    switch (ctx) {
        case VG_InputContext::Global: return "Global";
        case VG_InputContext::OnFoot: return "OnFoot";
        case VG_InputContext::Vehicle: return "Vehicle";
        case VG_InputContext::Object: return "Object";
        case VG_InputContext::Count: break;
    }
    return "Global";
}

inline VG_InputContext vg_inputContextFromName(std::string_view name) noexcept {
    for (VG_Size i = 0; i < VG_INPUT_CONTEXT_COUNT; ++i) {
        const auto ctx = static_cast<VG_InputContext>(i);
        if (name == vg_inputContextName(ctx)) {
            return ctx;
        }
    }
    return VG_InputContext::Global;
}

inline constexpr const char* vg_inputActionName(VG_InputAction action) noexcept {
    switch (action) {
        case VG_InputAction::PlayPause: return "PlayPause";
        case VG_InputAction::PossessToggle: return "PossessToggle";
        case VG_InputAction::Reset: return "Reset";
        case VG_InputAction::RecordToggle: return "RecordToggle";
        case VG_InputAction::MoveForward: return "MoveForward";
        case VG_InputAction::MoveBackward: return "MoveBackward";
        case VG_InputAction::MoveLeft: return "MoveLeft";
        case VG_InputAction::MoveRight: return "MoveRight";
        case VG_InputAction::Jump: return "Jump";
        case VG_InputAction::Crouch: return "Crouch";
        case VG_InputAction::Sprint: return "Sprint";
        case VG_InputAction::Interact: return "Interact";
        case VG_InputAction::Grab: return "Grab";
        case VG_InputAction::Throw: return "Throw";
        case VG_InputAction::Throttle: return "Throttle";
        case VG_InputAction::BrakeReverse: return "BrakeReverse";
        case VG_InputAction::SteerLeft: return "SteerLeft";
        case VG_InputAction::SteerRight: return "SteerRight";
        case VG_InputAction::Handbrake: return "Handbrake";
        case VG_InputAction::Horn: return "Horn";
        case VG_InputAction::ObjMoveForward: return "ObjMoveForward";
        case VG_InputAction::ObjMoveBackward: return "ObjMoveBackward";
        case VG_InputAction::ObjMoveLeft: return "ObjMoveLeft";
        case VG_InputAction::ObjMoveRight: return "ObjMoveRight";
        case VG_InputAction::ObjMoveUp: return "ObjMoveUp";
        case VG_InputAction::ObjMoveDown: return "ObjMoveDown";
        case VG_InputAction::ObjImpulse: return "ObjImpulse";
        case VG_InputAction::Count: break;
    }
    return "Unknown";
}

inline constexpr const char* vg_inputActionLabel(VG_InputAction action) noexcept {
    switch (action) {
        case VG_InputAction::PlayPause: return "Play / Pause";
        case VG_InputAction::PossessToggle: return "Toggle Possess";
        case VG_InputAction::Reset: return "Reset Scene";
        case VG_InputAction::RecordToggle: return "Toggle Record";
        case VG_InputAction::MoveForward: return "Move Forward";
        case VG_InputAction::MoveBackward: return "Move Backward";
        case VG_InputAction::MoveLeft: return "Move Left";
        case VG_InputAction::MoveRight: return "Move Right";
        case VG_InputAction::Jump: return "Jump";
        case VG_InputAction::Crouch: return "Crouch";
        case VG_InputAction::Sprint: return "Sprint";
        case VG_InputAction::Interact: return "Interact";
        case VG_InputAction::Grab: return "Grab";
        case VG_InputAction::Throw: return "Throw";
        case VG_InputAction::Throttle: return "Throttle";
        case VG_InputAction::BrakeReverse: return "Brake / Reverse";
        case VG_InputAction::SteerLeft: return "Steer Left";
        case VG_InputAction::SteerRight: return "Steer Right";
        case VG_InputAction::Handbrake: return "Handbrake";
        case VG_InputAction::Horn: return "Horn";
        case VG_InputAction::ObjMoveForward: return "Push Forward";
        case VG_InputAction::ObjMoveBackward: return "Push Backward";
        case VG_InputAction::ObjMoveLeft: return "Push Left";
        case VG_InputAction::ObjMoveRight: return "Push Right";
        case VG_InputAction::ObjMoveUp: return "Push Up";
        case VG_InputAction::ObjMoveDown: return "Push Down";
        case VG_InputAction::ObjImpulse: return "Apply Impulse";
        case VG_InputAction::Count: break;
    }
    return "Unknown";
}

inline constexpr VG_InputContext vg_inputActionContext(VG_InputAction action) noexcept {
    switch (action) {
        case VG_InputAction::PlayPause:
        case VG_InputAction::PossessToggle:
        case VG_InputAction::Reset:
        case VG_InputAction::RecordToggle:
            return VG_InputContext::Global;
        case VG_InputAction::MoveForward:
        case VG_InputAction::MoveBackward:
        case VG_InputAction::MoveLeft:
        case VG_InputAction::MoveRight:
        case VG_InputAction::Jump:
        case VG_InputAction::Crouch:
        case VG_InputAction::Sprint:
        case VG_InputAction::Interact:
        case VG_InputAction::Grab:
        case VG_InputAction::Throw:
            return VG_InputContext::OnFoot;
        case VG_InputAction::Throttle:
        case VG_InputAction::BrakeReverse:
        case VG_InputAction::SteerLeft:
        case VG_InputAction::SteerRight:
        case VG_InputAction::Handbrake:
        case VG_InputAction::Horn:
            return VG_InputContext::Vehicle;
        case VG_InputAction::ObjMoveForward:
        case VG_InputAction::ObjMoveBackward:
        case VG_InputAction::ObjMoveLeft:
        case VG_InputAction::ObjMoveRight:
        case VG_InputAction::ObjMoveUp:
        case VG_InputAction::ObjMoveDown:
        case VG_InputAction::ObjImpulse:
            return VG_InputContext::Object;
        case VG_InputAction::Count:
            break;
    }
    return VG_InputContext::Global;
}

inline VG_InputAction vg_inputActionFromName(std::string_view name) noexcept {
    for (VG_Size i = 0; i < VG_INPUT_ACTION_COUNT; ++i) {
        const auto action = static_cast<VG_InputAction>(i);
        if (name == vg_inputActionName(action)) {
            return action;
        }
    }
    return VG_InputAction::Count;
}

namespace detail {

inline void vg_jsonSkipWs(std::string_view s, VG_Size& pos) noexcept {
    while (pos < s.size() && (s[pos] == ' ' || s[pos] == '\t' || s[pos] == '\r' || s[pos] == '\n')) {
        ++pos;
    }
}

inline bool vg_jsonParseString(std::string_view s, VG_Size& pos, std::string& out) {
    vg_jsonSkipWs(s, pos);
    if (pos >= s.size() || s[pos] != '"') {
        return false;
    }
    ++pos;
    out.clear();
    while (pos < s.size()) {
        const char ch = s[pos++];
        if (ch == '"') {
            return true;
        }
        if (ch == '\\' && pos < s.size()) {
            const char esc = s[pos++];
            switch (esc) {
                case '"': out.push_back('"'); break;
                case '\\': out.push_back('\\'); break;
                case 'n': out.push_back('\n'); break;
                case 'r': out.push_back('\r'); break;
                case 't': out.push_back('\t'); break;
                default: out.push_back(esc); break;
            }
        } else {
            out.push_back(ch);
        }
    }
    return false;
}

inline std::string vg_jsonEscape(std::string_view s) {
    std::string out;
    out.reserve(s.size());
    for (char ch : s) {
        if (ch == '"' || ch == '\\') {
            out.push_back('\\');
        }
        out.push_back(ch);
    }
    return out;
}

} // namespace detail

// Mapa de acciones y ejes con memoria fija (cero asignaciones dinámicas en update()).
class VG_InputMap {
public:
    VG_InputMap() noexcept {
        resetToDefaults();
    }

    void resetToDefaults() noexcept {
        m_bindings.fill(VG_ActionBinding{});

        // Global
        setBinding(VG_InputAction::PlayPause, VG_KeyCode::Space, VG_KeyCode::None);
        setBinding(VG_InputAction::PossessToggle, VG_KeyCode::F6, VG_KeyCode::None);
        setBinding(VG_InputAction::Reset, VG_KeyCode::F5, VG_KeyCode::None);
        setBinding(VG_InputAction::RecordToggle, VG_KeyCode::F8, VG_KeyCode::None);

        // OnFoot
        setBinding(VG_InputAction::MoveForward, VG_KeyCode::W, VG_KeyCode::Up);
        setBinding(VG_InputAction::MoveBackward, VG_KeyCode::S, VG_KeyCode::Down);
        setBinding(VG_InputAction::MoveLeft, VG_KeyCode::A, VG_KeyCode::Left);
        setBinding(VG_InputAction::MoveRight, VG_KeyCode::D, VG_KeyCode::Right);
        setBinding(VG_InputAction::Jump, VG_KeyCode::Space, VG_KeyCode::None);
        setBinding(VG_InputAction::Crouch, VG_KeyCode::LeftControl, VG_KeyCode::C);
        setBinding(VG_InputAction::Sprint, VG_KeyCode::LeftShift, VG_KeyCode::None);
        setBinding(VG_InputAction::Interact, VG_KeyCode::F, VG_KeyCode::None);

        // Vehicle
        setBinding(VG_InputAction::Throttle, VG_KeyCode::W, VG_KeyCode::Up);
        setBinding(VG_InputAction::BrakeReverse, VG_KeyCode::S, VG_KeyCode::Down);
        setBinding(VG_InputAction::SteerLeft, VG_KeyCode::A, VG_KeyCode::Left);
        setBinding(VG_InputAction::SteerRight, VG_KeyCode::D, VG_KeyCode::Right);
        setBinding(VG_InputAction::Handbrake, VG_KeyCode::B, VG_KeyCode::Space);
        setBinding(VG_InputAction::Horn, VG_KeyCode::H, VG_KeyCode::None);

        // Object
        setBinding(VG_InputAction::ObjMoveForward, VG_KeyCode::W, VG_KeyCode::Up);
        setBinding(VG_InputAction::ObjMoveBackward, VG_KeyCode::S, VG_KeyCode::Down);
        setBinding(VG_InputAction::ObjMoveLeft, VG_KeyCode::A, VG_KeyCode::Left);
        setBinding(VG_InputAction::ObjMoveRight, VG_KeyCode::D, VG_KeyCode::Right);
        setBinding(VG_InputAction::ObjMoveUp, VG_KeyCode::Q, VG_KeyCode::PageUp);
        setBinding(VG_InputAction::ObjMoveDown, VG_KeyCode::Z, VG_KeyCode::PageDown);
        setBinding(VG_InputAction::ObjImpulse, VG_KeyCode::Space, VG_KeyCode::None);

        // OnFoot: interacciones de gameplay
        setBinding(VG_InputAction::Grab, VG_KeyCode::E, VG_KeyCode::None, VG_KeyCode::GamepadWest);
        setBinding(VG_InputAction::Throw, VG_KeyCode::Q, VG_KeyCode::None, VG_KeyCode::GamepadRB);

        // Defaults de mando
        setGamepadKey(VG_InputAction::Jump, VG_KeyCode::GamepadSouth);
        setGamepadKey(VG_InputAction::Crouch, VG_KeyCode::GamepadEast);
        setGamepadKey(VG_InputAction::Sprint, VG_KeyCode::GamepadL3);
        setGamepadKey(VG_InputAction::Interact, VG_KeyCode::GamepadNorth);
        setGamepadKey(VG_InputAction::Handbrake, VG_KeyCode::GamepadEast);
        setGamepadKey(VG_InputAction::Horn, VG_KeyCode::GamepadL3);
        setGamepadKey(VG_InputAction::ObjImpulse, VG_KeyCode::GamepadSouth);
        setGamepadKey(VG_InputAction::RecordToggle, VG_KeyCode::GamepadBack);
        setGamepadKey(VG_InputAction::PossessToggle, VG_KeyCode::GamepadStart);
    }

    void setBinding(
        VG_InputAction action, VG_KeyCode primary, VG_KeyCode secondary = VG_KeyCode::None
    ) noexcept {
        const VG_Size idx = static_cast<VG_Size>(action);
        if (idx >= VG_INPUT_ACTION_COUNT) {
            return;
        }
        m_bindings[idx].m_primary = primary;
        m_bindings[idx].m_secondary = secondary;
    }

    void setBinding(
        VG_InputAction action, VG_KeyCode primary, VG_KeyCode secondary, VG_KeyCode gamepad
    ) noexcept {
        const VG_Size idx = static_cast<VG_Size>(action);
        if (idx >= VG_INPUT_ACTION_COUNT) {
            return;
        }
        m_bindings[idx].m_primary = primary;
        m_bindings[idx].m_secondary = secondary;
        m_bindings[idx].m_gamepad = gamepad;
    }

    void setGamepadKey(VG_InputAction action, VG_KeyCode key) noexcept {
        const VG_Size idx = static_cast<VG_Size>(action);
        if (idx >= VG_INPUT_ACTION_COUNT) {
            return;
        }
        m_bindings[idx].m_gamepad = key;
    }

    void setPrimaryKey(VG_InputAction action, VG_KeyCode key) noexcept {
        const VG_Size idx = static_cast<VG_Size>(action);
        if (idx >= VG_INPUT_ACTION_COUNT) {
            return;
        }
        m_bindings[idx].m_primary = key;
    }

    void setSecondaryKey(VG_InputAction action, VG_KeyCode key) noexcept {
        const VG_Size idx = static_cast<VG_Size>(action);
        if (idx >= VG_INPUT_ACTION_COUNT) {
            return;
        }
        m_bindings[idx].m_secondary = key;
    }

    VG_ActionBinding getBinding(VG_InputAction action) const noexcept {
        const VG_Size idx = static_cast<VG_Size>(action);
        if (idx >= VG_INPUT_ACTION_COUNT) {
            return VG_ActionBinding{};
        }
        return m_bindings[idx];
    }

    void setContext(VG_InputContext ctx) noexcept {
        if (static_cast<VG_Size>(ctx) < VG_INPUT_CONTEXT_COUNT) {
            m_active_context = ctx;
        }
    }

    VG_InputContext getContext() const noexcept {
        return m_active_context;
    }

    void clearRawKeys() noexcept {
        m_curr_keys.fill(0);
        m_gamepad_axes.fill(0.0f);
    }

    void setGamepadConnected(bool connected) noexcept {
        m_gamepad_connected = connected;
    }

    bool isGamepadConnected() const noexcept {
        return m_gamepad_connected;
    }

    void setGamepadDeadzone(VG_Real deadzone) noexcept {
        m_gamepad_deadzone = std::clamp(deadzone, 0.0f, 0.95f);
    }

    void setGamepadAxis(VG_GamepadAxis axis, VG_Real value) noexcept {
        const VG_Size idx = static_cast<VG_Size>(axis);
        if (idx >= VG_GAMEPAD_AXIS_COUNT) {
            return;
        }
        m_gamepad_axes[idx] = value;
    }

    // Sticks: deadzone reescalada en [-1, 1]. Gatillos: clamp [0, 1].
    VG_Real getGamepadAxis(VG_GamepadAxis axis) const noexcept {
        const VG_Size idx = static_cast<VG_Size>(axis);
        if (idx >= VG_GAMEPAD_AXIS_COUNT) {
            return 0.0f;
        }
        const VG_Real raw = m_gamepad_axes[idx];
        if (axis == VG_GamepadAxis::LeftTrigger || axis == VG_GamepadAxis::RightTrigger) {
            return std::clamp(raw, 0.0f, 1.0f);
        }
        const VG_Real mag = std::min(std::fabs(raw), 1.0f);
        if (mag <= m_gamepad_deadzone) {
            return 0.0f;
        }
        const VG_Real scaled = (mag - m_gamepad_deadzone) / (1.0f - m_gamepad_deadzone);
        return raw < 0.0f ? -scaled : scaled;
    }

    void clearAllStates() noexcept {
        m_curr_keys.fill(0);
        m_prev_keys.fill(0);
        m_curr_actions.fill(0);
        m_prev_actions.fill(0);
        m_gamepad_axes.fill(0.0f);
        m_pointer_delta = VG_Vec2(0.0f, 0.0f);
        m_scroll_delta = 0.0f;
    }

    void setKeyState(VG_KeyCode key, bool down) noexcept {
        const VG_Size idx = static_cast<VG_Size>(key);
        if (idx == 0 || idx >= VG_KEY_CODE_COUNT) {
            return;
        }
        m_curr_keys[idx] = down ? 1u : 0u;
    }

    void setPointerDelta(VG_Vec2 delta) noexcept {
        m_pointer_delta = delta;
    }

    VG_Vec2 pointerDelta() const noexcept {
        return m_pointer_delta;
    }

    void setScrollDelta(VG_Real delta) noexcept {
        m_scroll_delta = delta;
    }

    VG_Real scrollDelta() const noexcept {
        return m_scroll_delta;
    }

    // Actualiza estados de acciones usando exclusivamente buffers fijos (cero asignaciones dinámicas).
    void update() noexcept {
        m_prev_actions = m_curr_actions;
        for (VG_Size i = 0; i < VG_INPUT_ACTION_COUNT; ++i) {
            const auto action = static_cast<VG_InputAction>(i);
            const VG_InputContext action_ctx = vg_inputActionContext(action);
            const bool context_active = (action_ctx == VG_InputContext::Global) || (action_ctx == m_active_context);
            if (!context_active) {
                m_curr_actions[i] = 0u;
                continue;
            }
            const VG_ActionBinding& b = m_bindings[i];
            const VG_Size p = static_cast<VG_Size>(b.m_primary);
            const VG_Size s = static_cast<VG_Size>(b.m_secondary);
            const VG_Size g = static_cast<VG_Size>(b.m_gamepad);
            const bool p_down = (p > 0 && p < VG_KEY_CODE_COUNT && m_curr_keys[p] != 0u);
            const bool s_down = (s > 0 && s < VG_KEY_CODE_COUNT && m_curr_keys[s] != 0u);
            const bool g_down = (g > 0 && g < VG_KEY_CODE_COUNT && m_curr_keys[g] != 0u);
            m_curr_actions[i] = (p_down || s_down || g_down) ? 1u : 0u;
        }
        m_prev_keys = m_curr_keys;
    }

    bool isDown(VG_InputAction action) const noexcept {
        const VG_Size idx = static_cast<VG_Size>(action);
        return idx < VG_INPUT_ACTION_COUNT && m_curr_actions[idx] != 0u;
    }

    bool wasPressed(VG_InputAction action) const noexcept {
        const VG_Size idx = static_cast<VG_Size>(action);
        return idx < VG_INPUT_ACTION_COUNT && m_curr_actions[idx] != 0u && m_prev_actions[idx] == 0u;
    }

    bool wasReleased(VG_InputAction action) const noexcept {
        const VG_Size idx = static_cast<VG_Size>(action);
        return idx < VG_INPUT_ACTION_COUNT && m_curr_actions[idx] == 0u && m_prev_actions[idx] != 0u;
    }

    bool isKeyDown(VG_KeyCode key) const noexcept {
        const VG_Size idx = static_cast<VG_Size>(key);
        return idx > 0 && idx < VG_KEY_CODE_COUNT && m_curr_keys[idx] != 0u;
    }

    bool wasKeyPressed(VG_KeyCode key) const noexcept {
        const VG_Size idx = static_cast<VG_Size>(key);
        return idx > 0 && idx < VG_KEY_CODE_COUNT && m_curr_keys[idx] != 0u && m_prev_keys[idx] == 0u;
    }

    VG_Real getAxis(VG_InputAction negative, VG_InputAction positive) const noexcept {
        const VG_Real pos = isDown(positive) ? 1.0f : 0.0f;
        const VG_Real neg = isDown(negative) ? 1.0f : 0.0f;
        return pos - neg;
    }

    // Teclado + stick izquierdo (Y+ = adelante), clamp [-1, 1].
    VG_Vec2 getMoveAxis2D() const noexcept {
        VG_Vec2 kb(0.0f, 0.0f);
        switch (m_active_context) {
            case VG_InputContext::OnFoot:
                kb = VG_Vec2(
                    getAxis(VG_InputAction::MoveLeft, VG_InputAction::MoveRight),
                    getAxis(VG_InputAction::MoveBackward, VG_InputAction::MoveForward)
                );
                break;
            case VG_InputContext::Vehicle:
                kb = VG_Vec2(
                    getAxis(VG_InputAction::SteerLeft, VG_InputAction::SteerRight),
                    getAxis(VG_InputAction::BrakeReverse, VG_InputAction::Throttle)
                );
                break;
            case VG_InputContext::Object:
                kb = VG_Vec2(
                    getAxis(VG_InputAction::ObjMoveLeft, VG_InputAction::ObjMoveRight),
                    getAxis(VG_InputAction::ObjMoveBackward, VG_InputAction::ObjMoveForward)
                );
                break;
            case VG_InputContext::Global:
            case VG_InputContext::Count:
                return VG_Vec2(0.0f, 0.0f);
        }
        return VG_Vec2(
            std::clamp(kb.x + getGamepadAxis(VG_GamepadAxis::LeftX), -1.0f, 1.0f),
            std::clamp(kb.y + getGamepadAxis(VG_GamepadAxis::LeftY), -1.0f, 1.0f)
        );
    }

    VG_Vec2 getLookAxis2D() const noexcept {
        return VG_Vec2(getGamepadAxis(VG_GamepadAxis::RightX), getGamepadAxis(VG_GamepadAxis::RightY));
    }

    bool saveToJson(const std::filesystem::path& path) const {
        if (path.has_parent_path()) {
            std::error_code ec;
            std::filesystem::create_directories(path.parent_path(), ec);
        }
        std::ofstream out(path, std::ios::binary | std::ios::trunc);
        if (!out.is_open()) {
            return false;
        }
        out << "{\n";
        out << "  \"version\": 1,\n";
        out << "  \"bindings\": {\n";
        for (VG_Size i = 0; i < VG_INPUT_ACTION_COUNT; ++i) {
            const auto action = static_cast<VG_InputAction>(i);
            const VG_ActionBinding& b = m_bindings[i];
            out << "    \"" << detail::vg_jsonEscape(vg_inputActionName(action)) << "\": {"
                << " \"context\": \"" << vg_inputContextName(vg_inputActionContext(action)) << "\","
                << " \"primary\": \"" << vg_keyCodeName(b.m_primary) << "\","
                << " \"secondary\": \"" << vg_keyCodeName(b.m_secondary) << "\","
                << " \"gamepad\": \"" << vg_keyCodeName(b.m_gamepad) << "\" }";
            if (i + 1 < VG_INPUT_ACTION_COUNT) {
                out << ",";
            }
            out << "\n";
        }
        out << "  }\n";
        out << "}\n";
        return out.good();
    }

    // Carga desde JSON; ante archivo ausente o inválido hace fallback a valores por defecto y devuelve false.
    bool loadFromJson(const std::filesystem::path& path) {
        resetToDefaults();
        std::ifstream in(path, std::ios::binary);
        if (!in.is_open()) {
            return false;
        }
        std::ostringstream ss;
        ss << in.rdbuf();
        const std::string content = ss.str();
        if (content.empty()) {
            return false;
        }

        const std::string_view sv(content);
        VG_Size pos = sv.find("\"bindings\"");
        if (pos == std::string_view::npos) {
            resetToDefaults();
            return false;
        }
        pos = sv.find('{', pos);
        if (pos == std::string_view::npos) {
            resetToDefaults();
            return false;
        }
        ++pos;

        VG_Size parsed_actions = 0;
        std::string action_name;
        std::string field_name;
        std::string field_val;
        while (pos < sv.size()) {
            detail::vg_jsonSkipWs(sv, pos);
            if (pos >= sv.size()) {
                resetToDefaults();
                return false;
            }
            if (sv[pos] == '}') {
                break;
            }
            if (sv[pos] == ',') {
                ++pos;
                continue;
            }
            if (!detail::vg_jsonParseString(sv, pos, action_name)) {
                resetToDefaults();
                return false;
            }
            detail::vg_jsonSkipWs(sv, pos);
            if (pos >= sv.size() || sv[pos] != ':') {
                resetToDefaults();
                return false;
            }
            ++pos;
            detail::vg_jsonSkipWs(sv, pos);
            if (pos >= sv.size() || sv[pos] != '{') {
                resetToDefaults();
                return false;
            }
            ++pos;

            const VG_InputAction action = vg_inputActionFromName(action_name);
            VG_ActionBinding binding = (action != VG_InputAction::Count) ? getBinding(action) : VG_ActionBinding{};
            bool has_primary = false;
            bool has_secondary = false;
            bool has_gamepad = false;

            while (pos < sv.size()) {
                detail::vg_jsonSkipWs(sv, pos);
                if (pos >= sv.size()) {
                    resetToDefaults();
                    return false;
                }
                if (sv[pos] == '}') {
                    ++pos;
                    break;
                }
                if (sv[pos] == ',') {
                    ++pos;
                    continue;
                }
                if (!detail::vg_jsonParseString(sv, pos, field_name)) {
                    resetToDefaults();
                    return false;
                }
                detail::vg_jsonSkipWs(sv, pos);
                if (pos >= sv.size() || sv[pos] != ':') {
                    resetToDefaults();
                    return false;
                }
                ++pos;
                if (!detail::vg_jsonParseString(sv, pos, field_val)) {
                    resetToDefaults();
                    return false;
                }
                if (field_name == "primary") {
                    binding.m_primary = vg_keyCodeFromName(field_val);
                    has_primary = true;
                } else if (field_name == "secondary") {
                    binding.m_secondary = vg_keyCodeFromName(field_val);
                    has_secondary = true;
                } else if (field_name == "gamepad") {
                    binding.m_gamepad = vg_keyCodeFromName(field_val);
                    has_gamepad = true;
                }
            }

            if (action != VG_InputAction::Count && (has_primary || has_secondary || has_gamepad)) {
                setBinding(action, binding.m_primary, binding.m_secondary, binding.m_gamepad);
                ++parsed_actions;
            }
        }

        if (parsed_actions == 0) {
            resetToDefaults();
            return false;
        }
        return true;
    }

private:
    std::array<VG_ActionBinding, VG_INPUT_ACTION_COUNT> m_bindings{};
    std::array<uint8_t, VG_KEY_CODE_COUNT> m_curr_keys{};
    std::array<uint8_t, VG_KEY_CODE_COUNT> m_prev_keys{};
    std::array<uint8_t, VG_INPUT_ACTION_COUNT> m_curr_actions{};
    std::array<uint8_t, VG_INPUT_ACTION_COUNT> m_prev_actions{};
    VG_InputContext m_active_context = VG_InputContext::Global;
    VG_Vec2 m_pointer_delta{0.0f, 0.0f};
    VG_Real m_scroll_delta = 0.0f;
    bool m_gamepad_connected = false;
    std::array<VG_Real, VG_GAMEPAD_AXIS_COUNT> m_gamepad_axes{};
    VG_Real m_gamepad_deadzone = 0.15f;
};

} // namespace vg
