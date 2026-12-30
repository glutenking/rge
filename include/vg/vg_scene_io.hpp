#pragma once

#include "vg/vg_entity.hpp"
#include "vg/vg_obj_loader.hpp"
#include "vg/vg_scene.hpp"
#include "vg/vg_types.hpp"

#include <cstdio>
#include <fstream>
#include <sstream>
#include <string>

namespace vg {

// Serialización mínima JSON para escenas de motorvg (sin dependencias externas).
inline bool vg_saveSceneJson(
    const std::string& path,
    const VG_Scene& scene,
    const VG_ParticleSystem& particles,
    const VG_RigidBodySystem& rigid_bodies
) {
    std::ofstream out(path);
    if (!out.is_open()) {
        return false;
    }

    out << "{\n  \"entities\": [\n";
    for (VG_Size i = 0; i < scene.m_entities.size(); ++i) {
        const VG_Entity& e = scene.m_entities[i];
        const VG_Vec3 pos = scene.getEntityPosition(e, particles, rigid_bodies);
        const VG_BodyMaterial& m = e.m_descriptor.m_material;

        out << "    {\n";
        out << "      \"name\": \"" << e.m_name << "\",\n";
        out << "      \"type\": " << static_cast<int>(e.m_descriptor.m_type) << ",\n";
        out << "      \"flags\": " << e.m_descriptor.m_flags << ",\n";
        out << "      \"pos\": [" << pos.x << ", " << pos.y << ", " << pos.z << "],\n";
        out << "      \"half_extents\": [" << e.m_initial_half_extents.x << ", "
            << e.m_initial_half_extents.y << ", " << e.m_initial_half_extents.z << "],\n";
        out << "      \"mass\": " << m.m_mass_kg << ",\n";
        out << "      \"dist_comp\": " << m.m_distance_compliance << ",\n";
        out << "      \"vol_comp\": " << m.m_volume_compliance << ",\n";
        out << "      \"restitution\": " << m.m_restitution << ",\n";
        out << "      \"static_fric\": " << m.m_static_friction << ",\n";
        out << "      \"dynamic_fric\": " << m.m_dynamic_friction << ",\n";
        out << "      \"yield_strain\": " << m.m_yield_strain << ",\n";
        out << "      \"plasticity_rate\": " << m.m_plasticity_rate << ",\n";
        out << "      \"max_plastic_strain\": " << m.m_max_plastic_strain << ",\n";
        out << "      \"break_strain\": " << m.m_break_strain << ",\n";
        out << "      \"mesh\": \"" << e.m_mesh_path << "\"\n";
        out << "    }" << (i + 1 < scene.m_entities.size() ? "," : "") << "\n";
    }
    out << "  ]\n}\n";
    return true;
}

inline std::string vg_extractJsonString(const std::string& block, const char* key) {
    const std::string pattern = std::string("\"") + key + "\": \"";
    const size_t start = block.find(pattern);
    if (start == std::string::npos) return "";
    const size_t val_start = start + pattern.size();
    const size_t end = block.find('"', val_start);
    if (end == std::string::npos) return "";
    return block.substr(val_start, end - val_start);
}

inline VG_Real vg_extractJsonFloat(const std::string& block, const char* key, VG_Real fallback) {
    const std::string pattern = std::string("\"") + key + "\": ";
    const size_t start = block.find(pattern);
    if (start == std::string::npos) return fallback;
    try {
        return std::stof(block.substr(start + pattern.size()));
    } catch (...) {
        return fallback;
    }
}

inline uint32_t vg_extractJsonUint(const std::string& block, const char* key, uint32_t fallback) {
    const std::string pattern = std::string("\"") + key + "\": ";
    const size_t start = block.find(pattern);
    if (start == std::string::npos) return fallback;
    try {
        return static_cast<uint32_t>(std::stoul(block.substr(start + pattern.size())));
    } catch (...) {
        return fallback;
    }
}

inline VG_Vec3 vg_extractJsonVec3(const std::string& block, const char* key, const VG_Vec3& fallback) {
    const std::string pattern = std::string("\"") + key + "\": [";
    const size_t start = block.find(pattern);
    if (start == std::string::npos) return fallback;
    const size_t end = block.find(']', start + pattern.size());
    if (end == std::string::npos) return fallback;

    std::string inner = block.substr(start + pattern.size(), end - (start + pattern.size()));
    for (char& ch : inner) {
        if (ch == ',') ch = ' ';
    }
    std::istringstream iss(inner);
    VG_Vec3 v = fallback;
    iss >> v.x >> v.y >> v.z;
    return v;
}

inline bool vg_loadSceneJson(
    const std::string& path,
    VG_Scene& scene,
    VG_ParticleSystem& particles,
    VG_XpbdSolver& solver,
    VG_RigidBodySystem& rigid_bodies
) {
    std::ifstream in(path);
    if (!in.is_open()) {
        return false;
    }

    std::ostringstream ss;
    ss << in.rdbuf();
    const std::string content = ss.str();

    scene.clear(particles, solver, rigid_bodies);

    size_t cursor = content.find("\"entities\"");
    if (cursor == std::string::npos) {
        return false;
    }

    while (true) {
        const size_t obj_start = content.find('{', cursor);
        if (obj_start == std::string::npos) break;
        const size_t obj_end = content.find('}', obj_start);
        if (obj_end == std::string::npos) break;

        const std::string block = content.substr(obj_start, obj_end - obj_start + 1);
        cursor = obj_end + 1;

        const std::string name = vg_extractJsonString(block, "name");
        const int type_int = static_cast<int>(vg_extractJsonUint(block, "type", 3));
        const uint32_t flags = vg_extractJsonUint(block, "flags", VG_BODY_FLAG_DEFAULT);
        const VG_Vec3 pos = vg_extractJsonVec3(block, "pos", VG_Vec3(0.0f, 1.5f, 0.0f));
        const VG_Vec3 he = vg_extractJsonVec3(block, "half_extents", VG_Vec3(0.4f));
        const std::string mesh_path = vg_extractJsonString(block, "mesh");

        VG_BodyMaterial mat{};
        mat.m_mass_kg = vg_extractJsonFloat(block, "mass", 1.5f);
        mat.m_distance_compliance = vg_extractJsonFloat(block, "dist_comp", 0.0008f);
        mat.m_volume_compliance = vg_extractJsonFloat(block, "vol_comp", 0.00005f);
        mat.m_restitution = vg_extractJsonFloat(block, "restitution", 0.35f);
        mat.m_static_friction = vg_extractJsonFloat(block, "static_fric", 0.70f);
        mat.m_dynamic_friction = vg_extractJsonFloat(block, "dynamic_fric", 0.50f);
        mat.m_yield_strain = vg_extractJsonFloat(block, "yield_strain", 0.0f);
        mat.m_plasticity_rate = vg_extractJsonFloat(block, "plasticity_rate", 0.5f);
        mat.m_max_plastic_strain = vg_extractJsonFloat(block, "max_plastic_strain", 0.55f);
        mat.m_break_strain = vg_extractJsonFloat(block, "break_strain", 0.0f);

        VG_Index new_id = VG_INVALID_ENTITY_ID;
        if (!mesh_path.empty()) {
            VG_ObjMesh mesh;
            if (vg_loadObj(mesh_path, mesh)) {
                VG_Entity e;
                e.m_id = static_cast<VG_Index>(scene.m_entities.size() + 1);
                e.m_name = name.empty() ? "Mesh" : name;
                e.m_descriptor.m_type = VG_BodyType::SoftBody;
                e.m_descriptor.m_flags = flags;
                e.m_descriptor.m_material = mat;
                e.m_initial_position = pos;
                e.m_initial_half_extents = he;
                e.m_mesh_path = mesh_path;
                e.m_body_id = e.m_id;
                e.m_particle_begin = static_cast<VG_Index>(particles.size());
                e.m_dist_begin = static_cast<VG_Index>(solver.m_distance_constraints.size());
                e.m_vol_begin = static_cast<VG_Index>(solver.m_volume_constraints.size());
                vg_addObjToSolver(mesh, particles, solver, pos, 1.0f, mat.m_distance_compliance, e.m_body_id, 1.0f, 0.02f, true, mat.m_volume_compliance);
                e.m_particle_count = static_cast<VG_Index>(particles.size()) - e.m_particle_begin;
                e.m_dist_count = static_cast<VG_Index>(solver.m_distance_constraints.size()) - e.m_dist_begin;
                e.m_vol_count = static_cast<VG_Index>(solver.m_volume_constraints.size()) - e.m_vol_begin;
                solver.buildDistanceColorGroups(particles.size());
                scene.m_entities.push_back(e);
                new_id = e.m_id;
            }
        } else if (type_int == static_cast<int>(VG_BodyType::SoftBody)) {
            new_id = scene.addSoftCube(particles, solver, name.empty() ? "SoftCube" : name, pos, he.x * 2.0f, mat);
        } else {
            new_id = scene.addRigidBox(rigid_bodies, name.empty() ? "RigidBox" : name, pos, he, mat);
        }

        if (VG_Entity* created = scene.findEntity(new_id)) {
            created->m_descriptor.m_flags = flags;
        }
    }

    return true;
}

} // namespace vg
