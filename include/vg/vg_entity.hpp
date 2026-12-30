#pragma once

#include "vg/vg_types.hpp"

#include <cstdint>

namespace vg {

// Tipo de comportamiento físico de una entidad en motorvg.
enum class VG_BodyType : uint8_t {
    Static = 0,
    Particle = 1,
    SoftBody = 2,
    RigidBody = 3
};

// Flags combinables (bitmask) para controlar el comportamiento de cualquier entidad.
enum VG_BodyFlags : uint32_t {
    VG_BODY_FLAG_NONE                 = 0u,
    VG_BODY_FLAG_GRAVITY              = 1u << 0,
    VG_BODY_FLAG_CAN_SLEEP            = 1u << 1,
    VG_BODY_FLAG_WAKE_WITH_ISLAND     = 1u << 2,
    VG_BODY_FLAG_COLLIDE_GROUND       = 1u << 3,
    VG_BODY_FLAG_COLLIDE_PARTICLES    = 1u << 4,
    VG_BODY_FLAG_COLLIDE_RIGIDS       = 1u << 5,
    VG_BODY_FLAG_PICKABLE             = 1u << 6,
    VG_BODY_FLAG_DEFAULT              =
        VG_BODY_FLAG_GRAVITY |
        VG_BODY_FLAG_CAN_SLEEP |
        VG_BODY_FLAG_WAKE_WITH_ISLAND |
        VG_BODY_FLAG_COLLIDE_GROUND |
        VG_BODY_FLAG_COLLIDE_PARTICLES |
        VG_BODY_FLAG_COLLIDE_RIGIDS |
        VG_BODY_FLAG_PICKABLE
};

// Descriptor completo de propiedades físicas reutilizable por partículas, soft-bodies y cuerpos rígidos.
struct VG_BodyMaterial {
    VG_Real m_mass_kg = 1.0f;
    VG_Real m_stiffness = 0.8f;               // Factor general [0 = muy blando, 1 = rígido]
    VG_Real m_distance_compliance = 0.0008f;  // XPBD alpha para aristas/resortes
    VG_Real m_volume_compliance = 0.00005f;   // XPBD alpha para tetraedros/volumen
    VG_Real m_restitution = 0.35f;            // Rebote [0 = inelástico, 1 = elástico]
    VG_Real m_static_friction = 0.70f;
    VG_Real m_dynamic_friction = 0.50f;
    VG_Real m_linear_damping = 0.9995f;
    VG_Real m_angular_damping = 0.985f;
    VG_Real m_sleep_linear_threshold = 0.025f;
    VG_Real m_sleep_angular_threshold = 0.060f;
    VG_Real m_sleep_time_sec = 0.25f;
    VG_Real m_yield_strain = 0.0f;            // <= 0 desactiva plasticidad en vigas
    VG_Real m_plasticity_rate = 0.5f;         // [0..1] fracción absorbida por substep
    VG_Real m_max_plastic_strain = 0.55f;     // límite de deformación permanente
    VG_Real m_break_strain = 0.0f;            // <= 0 desactiva fractura/rotura
};

struct VG_BodyDescriptor {
    VG_BodyType m_type = VG_BodyType::RigidBody;
    uint32_t m_flags = VG_BODY_FLAG_DEFAULT;
    VG_BodyMaterial m_material{};
    VG_Index m_collision_group = 0;
    VG_Index m_island_group = 0;

    bool hasFlag(VG_BodyFlags flag) const {
        return (m_flags & static_cast<uint32_t>(flag)) != 0u;
    }

    void setFlag(VG_BodyFlags flag, bool enabled) {
        if (enabled) {
            m_flags |= static_cast<uint32_t>(flag);
        } else {
            m_flags &= ~static_cast<uint32_t>(flag);
        }
    }
};

// Presets listos para usar en cualquier entidad nueva.
inline VG_BodyMaterial vg_materialJelly() {
    VG_BodyMaterial m{};
    m.m_mass_kg = 1.0f;
    m.m_stiffness = 0.15f;
    m.m_distance_compliance = 0.0020f;
    m.m_volume_compliance = 0.00050f;
    m.m_restitution = 0.45f;
    m.m_static_friction = 0.55f;
    m.m_dynamic_friction = 0.35f;
    m.m_linear_damping = 0.9999f;
    return m;
}

inline VG_BodyMaterial vg_materialRubber() {
    VG_BodyMaterial m{};
    m.m_mass_kg = 1.5f;
    m.m_stiffness = 0.55f;
    m.m_distance_compliance = 0.0008f;
    m.m_volume_compliance = 0.00005f;
    m.m_restitution = 0.55f;
    m.m_static_friction = 0.80f;
    m.m_dynamic_friction = 0.60f;
    m.m_linear_damping = 0.9998f;
    return m;
}

inline VG_BodyMaterial vg_materialWood() {
    VG_BodyMaterial m{};
    m.m_mass_kg = 2.5f;
    m.m_stiffness = 0.92f;
    m.m_distance_compliance = 0.00005f;
    m.m_volume_compliance = 0.00001f;
    m.m_restitution = 0.25f;
    m.m_static_friction = 0.70f;
    m.m_dynamic_friction = 0.48f;
    m.m_linear_damping = 0.9995f;
    return m;
}

inline VG_BodyMaterial vg_materialMetal() {
    VG_BodyMaterial m{};
    m.m_mass_kg = 6.0f;
    m.m_stiffness = 0.99f;
    m.m_distance_compliance = 0.000005f;
    m.m_volume_compliance = 0.000001f;
    m.m_restitution = 0.20f;
    m.m_static_friction = 0.60f;
    m.m_dynamic_friction = 0.40f;
    m.m_linear_damping = 0.9995f;
    return m;
}

inline VG_BodyMaterial vg_materialCrashMetal() {
    VG_BodyMaterial m{};
    m.m_mass_kg = 12.0f;
    m.m_stiffness = 0.94f;
    m.m_distance_compliance = 0.00004f;
    m.m_volume_compliance = 0.0f;
    m.m_restitution = 0.15f;
    m.m_static_friction = 0.65f;
    m.m_dynamic_friction = 0.45f;
    m.m_linear_damping = 0.9995f;
    m.m_yield_strain = 0.035f;
    m.m_plasticity_rate = 0.65f;
    m.m_max_plastic_strain = 0.60f;
    m.m_break_strain = 0.42f;
    return m;
}

inline VG_BodyMaterial vg_materialStatic() {
    VG_BodyMaterial m{};
    m.m_mass_kg = 0.0f;
    m.m_stiffness = 1.0f;
    m.m_distance_compliance = 0.0f;
    m.m_volume_compliance = 0.0f;
    m.m_restitution = 0.20f;
    return m;
}

} // namespace vg
