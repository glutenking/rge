#pragma once

#include "vg/vg_active_ragdoll.hpp"
#include "vg/vg_entity.hpp"
#include "vg/vg_input.hpp"
#include "vg/vg_scene.hpp"
#include "vg/vg_skeleton.hpp"
#include "vg/vg_types.hpp"

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <locale>
#include <sstream>
#include <string>

namespace vg {

// Tipo de contenido de un .vgprefab (determina cómo se instancia).
enum class VG_PrefabKind : uint8_t {
    RigidBox = 0,
    SoftBox,
    SoftMesh,
    BeamFrame,
    Skeleton,
    CharacterRig
};

inline const char* vg_prefabKindName(VG_PrefabKind kind) noexcept {
    switch (kind) {
        case VG_PrefabKind::RigidBox: return "RigidBox";
        case VG_PrefabKind::SoftBox: return "SoftBox";
        case VG_PrefabKind::SoftMesh: return "SoftMesh";
        case VG_PrefabKind::BeamFrame: return "BeamFrame";
        case VG_PrefabKind::Skeleton: return "Skeleton";
        case VG_PrefabKind::CharacterRig: return "CharacterRig";
    }
    return "RigidBox";
}

inline bool vg_prefabKindFromName(const std::string& name, VG_PrefabKind& out_kind) noexcept {
    for (uint8_t i = 0; i <= static_cast<uint8_t>(VG_PrefabKind::CharacterRig); ++i) {
        const auto k = static_cast<VG_PrefabKind>(i);
        if (name == vg_prefabKindName(k)) {
            out_kind = k;
            return true;
        }
    }
    return false;
}

// Plantilla reutilizable (entidad física o personaje con rig) serializable como .vgprefab.
struct VG_Prefab {
    std::string m_name;
    VG_PrefabKind m_kind = VG_PrefabKind::RigidBox;
    VG_BodyType m_body_type = VG_BodyType::RigidBody;
    uint32_t m_flags = VG_BODY_FLAG_DEFAULT;
    VG_BodyMaterial m_material{};

    VG_Vec3 m_half_extents{0.5f};
    VG_Quat m_orientation{1.0f, 0.0f, 0.0f, 0.0f};
    std::string m_mesh_path;      // .obj/.glb (SoftMesh, Skeleton visual) o .glb/.gltf (CharacterRig)
    std::string m_skeleton_path;  // .vgskel
    VG_Real m_mesh_scale = 1.0f;
    struct { VG_Index x = 0, y = 0, z = 0; } m_beam_grid;

    // Perfil de posesión / rig
    VG_InputContext m_input_context = VG_InputContext::Object;
    VG_RagdollBehavior m_ragdoll_behavior = VG_RagdollBehavior::StandBalance;
    VG_Real m_walk_speed_mps = 1.25f;
    VG_Real m_motor_strength = 1.0f;
};

// Deduce el tipo de prefab a partir de una entidad de escena.
inline VG_Prefab vg_makePrefabFromEntity(const VG_Entity& e) {
    VG_Prefab p;
    p.m_name = e.m_name.empty() ? "Prefab" : e.m_name;
    p.m_body_type = e.m_descriptor.m_type;
    p.m_flags = e.m_descriptor.m_flags;
    p.m_material = e.m_descriptor.m_material;
    p.m_half_extents = e.m_initial_half_extents;
    p.m_orientation = e.m_initial_orientation;
    p.m_mesh_path = e.m_mesh_path;
    p.m_skeleton_path = e.m_skeleton_path;
    p.m_mesh_scale = e.m_mesh_scale;
    p.m_beam_grid.x = e.m_beam_grid_x;
    p.m_beam_grid.y = e.m_beam_grid_y;
    p.m_beam_grid.z = e.m_beam_grid_z;
    p.m_input_context = VG_InputContext::Object;

    const bool has_grid = e.m_beam_grid_x >= 2 && e.m_beam_grid_y >= 2 && e.m_beam_grid_z >= 2;
    if (!e.m_skeleton_path.empty() || e.m_flexbody_index >= 0) {
        p.m_kind = VG_PrefabKind::Skeleton;
    } else if (has_grid) {
        p.m_kind = VG_PrefabKind::BeamFrame;
    } else if (e.m_descriptor.m_type == VG_BodyType::SoftBody) {
        if (!e.m_mesh_path.empty()) {
            p.m_kind = VG_PrefabKind::SoftMesh;
        } else if (e.m_particle_count == 8 && e.m_vol_count == 5) {
            p.m_kind = VG_PrefabKind::SoftBox;
        } else {
            p.m_kind = VG_PrefabKind::Skeleton;
        }
    } else {
        p.m_kind = VG_PrefabKind::RigidBox;
    }
    return p;
}

inline bool vg_savePrefabJson(const std::string& path, const VG_Prefab& prefab) {
    const std::filesystem::path fs_path(path);
    if (fs_path.has_parent_path()) {
        std::error_code ec;
        std::filesystem::create_directories(fs_path.parent_path(), ec);
    }
    std::ofstream out(fs_path, std::ios::binary | std::ios::trunc);
    if (!out.is_open()) {
        return false;
    }
    out.imbue(std::locale::classic());
    out << std::setprecision(9);

    auto sf = [](VG_Real v) -> VG_Real { return std::isfinite(v) ? v : 0.0f; };
    const VG_BodyMaterial& m = prefab.m_material;
    const VG_Quat& q = prefab.m_orientation;

    out << "{\n";
    out << "  \"version\": 1,\n";
    out << "  \"kind\": \"" << vg_prefabKindName(prefab.m_kind) << "\",\n";
    out << "  \"name\": \"" << detail::skel_io::escapeJson(prefab.m_name) << "\",\n";
    out << "  \"body_type\": " << static_cast<int>(prefab.m_body_type) << ",\n";
    out << "  \"flags\": " << prefab.m_flags << ",\n";
    out << "  \"input_context\": \"" << vg_inputContextName(prefab.m_input_context) << "\",\n";
    out << "  \"half_extents\": [" << sf(prefab.m_half_extents.x) << ", " << sf(prefab.m_half_extents.y)
        << ", " << sf(prefab.m_half_extents.z) << "],\n";
    out << "  \"rot\": [" << sf(q.x) << ", " << sf(q.y) << ", " << sf(q.z) << ", " << sf(q.w) << "],\n";
    out << "  \"mesh\": \"" << detail::skel_io::escapeJson(prefab.m_mesh_path) << "\",\n";
    out << "  \"skeleton\": \"" << detail::skel_io::escapeJson(prefab.m_skeleton_path) << "\",\n";
    out << "  \"mesh_scale\": " << sf(prefab.m_mesh_scale) << ",\n";
    out << "  \"beam_grid\": [" << prefab.m_beam_grid.x << ", " << prefab.m_beam_grid.y << ", "
        << prefab.m_beam_grid.z << "],\n";
    out << "  \"mass\": " << sf(m.m_mass_kg) << ",\n";
    out << "  \"stiffness\": " << sf(m.m_stiffness) << ",\n";
    out << "  \"dist_comp\": " << sf(m.m_distance_compliance) << ",\n";
    out << "  \"vol_comp\": " << sf(m.m_volume_compliance) << ",\n";
    out << "  \"restitution\": " << sf(m.m_restitution) << ",\n";
    out << "  \"static_fric\": " << sf(m.m_static_friction) << ",\n";
    out << "  \"dynamic_fric\": " << sf(m.m_dynamic_friction) << ",\n";
    out << "  \"linear_damping\": " << sf(m.m_linear_damping) << ",\n";
    out << "  \"angular_damping\": " << sf(m.m_angular_damping) << ",\n";
    out << "  \"yield_strain\": " << sf(m.m_yield_strain) << ",\n";
    out << "  \"plasticity_rate\": " << sf(m.m_plasticity_rate) << ",\n";
    out << "  \"max_plastic_strain\": " << sf(m.m_max_plastic_strain) << ",\n";
    out << "  \"break_strain\": " << sf(m.m_break_strain) << ",\n";
    out << "  \"ragdoll_behavior\": " << static_cast<int>(prefab.m_ragdoll_behavior) << ",\n";
    out << "  \"walk_speed_mps\": " << sf(prefab.m_walk_speed_mps) << ",\n";
    out << "  \"motor_strength\": " << sf(prefab.m_motor_strength) << "\n";
    out << "}\n";
    return out.good();
}

// Carga defensiva: parsea en un temporal y solo hace commit en out_prefab si kind y name son válidos.
inline bool vg_loadPrefabJson(const std::string& path, VG_Prefab& out_prefab) {
    std::ifstream in(std::filesystem::path(path), std::ios::binary);
    if (!in.is_open()) {
        return false;
    }
    std::ostringstream ss;
    ss << in.rdbuf();
    const std::string content = ss.str();

    const size_t first = content.find_first_not_of(" \t\r\n");
    const size_t last = content.find_last_not_of(" \t\r\n");
    if (first == std::string::npos || content[first] != '{' || content[last] != '}') {
        return false;
    }

    namespace io = detail::skel_io;
    VG_Prefab p;
    if (!vg_prefabKindFromName(io::extractString(content, "kind"), p.m_kind)) {
        return false;
    }
    p.m_name = io::extractString(content, "name");
    if (p.m_name.empty()) {
        return false;
    }

    VG_Index u = 0;
    if (io::extractUint(content, "body_type", u) && u <= static_cast<VG_Index>(VG_BodyType::RigidBody)) {
        p.m_body_type = static_cast<VG_BodyType>(u);
    }
    if (io::extractUint(content, "flags", u)) {
        p.m_flags = u;
    }
    p.m_input_context = vg_inputContextFromName(io::extractString(content, "input_context"));
    if (io::extractUint(content, "ragdoll_behavior", u) &&
        u <= static_cast<VG_Index>(VG_RagdollBehavior::ImpactBrace)) {
        p.m_ragdoll_behavior = static_cast<VG_RagdollBehavior>(u);
    }
    p.m_walk_speed_mps = std::clamp(io::extractFloat(content, "walk_speed_mps", 1.25f), 0.0f, 10.0f);
    p.m_motor_strength = std::clamp(io::extractFloat(content, "motor_strength", 1.0f), 0.0f, 2.0f);

    p.m_half_extents = glm::max(glm::abs(io::extractVec3(content, "half_extents", VG_Vec3(0.5f))), VG_Vec3(0.01f));

    // Cuaternión [x, y, z, w] (mismo formato que vg_scene_io)
    {
        size_t pos = io::findTopLevelKeyColon(content, "rot");
        if (pos != std::string::npos) {
            while (pos < content.size() && std::isspace(static_cast<unsigned char>(content[pos]))) ++pos;
            if (pos < content.size() && content[pos] == '[') {
                ++pos;
                float vals[4] = {0.0f, 0.0f, 0.0f, 1.0f};
                bool ok = true;
                for (int k = 0; k < 4 && ok; ++k) {
                    while (pos < content.size() &&
                           (std::isspace(static_cast<unsigned char>(content[pos])) || content[pos] == ',')) ++pos;
                    const char* ptr = content.c_str() + pos;
                    char* endp = nullptr;
                    errno = 0;
                    const float v = std::strtof(ptr, &endp);
                    if (endp == ptr || errno == ERANGE || !std::isfinite(v)) {
                        ok = false;
                    } else {
                        vals[k] = v;
                        pos = static_cast<size_t>(endp - content.c_str());
                    }
                }
                if (ok) {
                    p.m_orientation = detail::vg_safeNormalizeQuat(VG_Quat(vals[3], vals[0], vals[1], vals[2]));
                }
            }
        }
    }

    p.m_mesh_path = io::extractString(content, "mesh");
    p.m_skeleton_path = io::extractString(content, "skeleton");
    p.m_mesh_scale = io::extractFloat(content, "mesh_scale", 1.0f);
    if (p.m_mesh_scale <= 1e-4f) p.m_mesh_scale = 1.0f;

    const VG_Vec3 bg = io::extractVec3(content, "beam_grid", VG_Vec3(0.0f));
    if (bg.x >= 2.0f && bg.y >= 2.0f && bg.z >= 2.0f) {
        p.m_beam_grid.x = static_cast<VG_Index>(bg.x + 0.5f);
        p.m_beam_grid.y = static_cast<VG_Index>(bg.y + 0.5f);
        p.m_beam_grid.z = static_cast<VG_Index>(bg.z + 0.5f);
    }

    VG_BodyMaterial& m = p.m_material;
    m.m_mass_kg = std::max(0.0f, io::extractFloat(content, "mass", 1.5f));
    m.m_stiffness = std::clamp(io::extractFloat(content, "stiffness", 0.8f), 0.0f, 1.0f);
    m.m_distance_compliance = std::max(0.0f, io::extractFloat(content, "dist_comp", 0.0008f));
    m.m_volume_compliance = std::max(0.0f, io::extractFloat(content, "vol_comp", 0.00005f));
    m.m_restitution = std::clamp(io::extractFloat(content, "restitution", 0.35f), 0.0f, 1.0f);
    m.m_static_friction = std::max(0.0f, io::extractFloat(content, "static_fric", 0.70f));
    m.m_dynamic_friction = std::max(0.0f, io::extractFloat(content, "dynamic_fric", 0.50f));
    m.m_linear_damping = std::clamp(io::extractFloat(content, "linear_damping", 0.9995f), 0.0f, 1.0f);
    m.m_angular_damping = std::clamp(io::extractFloat(content, "angular_damping", 0.985f), 0.0f, 1.0f);
    m.m_yield_strain = std::max(0.0f, io::extractFloat(content, "yield_strain", 0.0f));
    m.m_plasticity_rate = std::clamp(io::extractFloat(content, "plasticity_rate", 0.5f), 0.0f, 1.0f);
    m.m_max_plastic_strain = std::clamp(io::extractFloat(content, "max_plastic_strain", 0.55f), 0.0f, 0.90f);
    m.m_break_strain = std::max(0.0f, io::extractFloat(content, "break_strain", 0.0f));

    out_prefab = std::move(p);
    return true;
}

// Instancia un prefab físico en la escena. Devuelve VG_INVALID_ENTITY_ID si falla.
// CharacterRig NO se instancia aquí (lo hace el editor con loadCharacterRig()).
inline VG_Index vg_spawnPrefabInScene(
    const VG_Prefab& prefab,
    const VG_Vec3& spawn_pos,
    VG_Scene& scene,
    VG_ParticleSystem& particles,
    VG_XpbdSolver& solver,
    VG_RigidBodySystem& rigid_bodies
) {
    VG_Index new_id = VG_INVALID_ENTITY_ID;
    const VG_Real scale = (prefab.m_mesh_scale > 1e-4f) ? prefab.m_mesh_scale : 1.0f;

    switch (prefab.m_kind) {
        case VG_PrefabKind::RigidBox: {
            VG_BodyMaterial mat = prefab.m_material;
            if (prefab.m_body_type == VG_BodyType::Static) mat.m_mass_kg = 0.0f;
            new_id = scene.addRigidBox(rigid_bodies, prefab.m_name, spawn_pos, prefab.m_half_extents, mat, prefab.m_orientation);
            break;
        }
        case VG_PrefabKind::SoftBox:
            new_id = scene.addSoftCube(particles, solver, prefab.m_name, spawn_pos, prefab.m_half_extents.x * 2.0f, prefab.m_material);
            break;
        case VG_PrefabKind::SoftMesh: {
            VG_ObjMesh mesh;
            if (!prefab.m_mesh_path.empty() && vg_loadMesh(prefab.m_mesh_path, mesh)) {
                new_id = scene.addSoftMesh(particles, solver, prefab.m_name, mesh, prefab.m_mesh_path, spawn_pos, scale, prefab.m_material);
            }
            break;
        }
        case VG_PrefabKind::BeamFrame:
            if (prefab.m_beam_grid.x >= 2 && prefab.m_beam_grid.y >= 2 && prefab.m_beam_grid.z >= 2) {
                new_id = scene.addBeamFrame(
                    particles, solver, prefab.m_name, spawn_pos, prefab.m_half_extents * 2.0f,
                    prefab.m_beam_grid.x, prefab.m_beam_grid.y, prefab.m_beam_grid.z, prefab.m_material
                );
            }
            break;
        case VG_PrefabKind::Skeleton: {
            VG_Skeleton skel;
            if (!prefab.m_skeleton_path.empty() && vg_loadSkeletonJson(prefab.m_skeleton_path, skel)) {
                skel.m_name = prefab.m_name;
                new_id = scene.addSkeleton(particles, solver, skel, spawn_pos, scale, VG_Vec3(0.0f), prefab.m_skeleton_path);
            }
            break;
        }
        case VG_PrefabKind::CharacterRig:
            return VG_INVALID_ENTITY_ID;
    }

    if (VG_Entity* created = scene.findEntity(new_id)) {
        created->m_descriptor.m_flags = prefab.m_flags;
    }
    return new_id;
}

} // namespace vg
