#pragma once

#include "vg/vg_entity.hpp"
#include "vg/vg_gltf_loader.hpp"
#include "vg/vg_obj_loader.hpp"
#include "vg/vg_scene.hpp"
#include "vg/vg_skeleton.hpp"
#include "vg/vg_types.hpp"

#include <algorithm>
#include <cctype>
#include <cerrno>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <locale>
#include <sstream>
#include <string>
#include <unordered_map>
#include <vector>

namespace vg {

// Serialización JSON robusta para escenas de motorvg (sin dependencias externas).
// Reutiliza escape/parsing quote-aware de vg_skeleton.hpp, preserva orientaciones, esqueletos,
// beam frames y mallas .glb/.obj, y nunca borra la escena actual si el JSON está corrupto.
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
    out.imbue(std::locale::classic());
    out << std::setprecision(9);

    auto sanitizeF = [](VG_Real v) -> VG_Real { return std::isfinite(v) ? v : 0.0f; };

    out << "{\n  \"entities\": [\n";
    for (VG_Size i = 0; i < scene.m_entities.size(); ++i) {
        const VG_Entity& e = scene.m_entities[i];
        const VG_Vec3 pos = scene.getEntityPosition(e, particles, rigid_bodies);
        VG_Quat rot = e.m_initial_orientation;
        if (e.m_rigid_index >= 0 && static_cast<VG_Size>(e.m_rigid_index) < rigid_bodies.size()) {
            rot = rigid_bodies.m_orientations[static_cast<VG_Size>(e.m_rigid_index)];
        }
        const VG_BodyMaterial& m = e.m_descriptor.m_material;

        out << "    {\n";
        out << "      \"id\": " << e.m_id << ",\n";
        out << "      \"parent_id\": " << (e.m_parent_id == VG_INVALID_ENTITY_ID ? -1 : static_cast<int64_t>(e.m_parent_id)) << ",\n";
        out << "      \"name\": \"" << detail::skel_io::escapeJson(e.m_name) << "\",\n";
        out << "      \"type\": " << static_cast<int>(e.m_descriptor.m_type) << ",\n";
        out << "      \"flags\": " << e.m_descriptor.m_flags << ",\n";
        out << "      \"active\": " << (e.m_active ? "true" : "false") << ",\n";
        out << "      \"pos\": [" << sanitizeF(pos.x) << ", " << sanitizeF(pos.y) << ", " << sanitizeF(pos.z) << "],\n";
        out << "      \"rot\": [" << sanitizeF(rot.x) << ", " << sanitizeF(rot.y) << ", " << sanitizeF(rot.z) << ", " << sanitizeF(rot.w) << "],\n";
        out << "      \"half_extents\": [" << sanitizeF(e.m_initial_half_extents.x) << ", "
            << sanitizeF(e.m_initial_half_extents.y) << ", " << sanitizeF(e.m_initial_half_extents.z) << "],\n";
        if (e.m_beam_grid_x >= 2 && e.m_beam_grid_y >= 2 && e.m_beam_grid_z >= 2) {
            out << "      \"beam_grid\": [" << e.m_beam_grid_x << ", " << e.m_beam_grid_y << ", " << e.m_beam_grid_z << "],\n";
        }
        out << "      \"mass\": " << sanitizeF(m.m_mass_kg) << ",\n";
        out << "      \"dist_comp\": " << sanitizeF(m.m_distance_compliance) << ",\n";
        out << "      \"vol_comp\": " << sanitizeF(m.m_volume_compliance) << ",\n";
        out << "      \"restitution\": " << sanitizeF(m.m_restitution) << ",\n";
        out << "      \"static_fric\": " << sanitizeF(m.m_static_friction) << ",\n";
        out << "      \"dynamic_fric\": " << sanitizeF(m.m_dynamic_friction) << ",\n";
        out << "      \"yield_strain\": " << sanitizeF(m.m_yield_strain) << ",\n";
        out << "      \"plasticity_rate\": " << sanitizeF(m.m_plasticity_rate) << ",\n";
        out << "      \"max_plastic_strain\": " << sanitizeF(m.m_max_plastic_strain) << ",\n";
        out << "      \"break_strain\": " << sanitizeF(m.m_break_strain) << ",\n";
        out << "      \"mesh_scale\": " << sanitizeF(e.m_mesh_scale) << ",\n";
        out << "      \"mesh\": \"" << detail::skel_io::escapeJson(e.m_mesh_path) << "\",\n";
        out << "      \"skeleton\": \"" << detail::skel_io::escapeJson(e.m_skeleton_path) << "\"\n";
        out << "    }" << (i + 1 < scene.m_entities.size() ? "," : "") << "\n";
    }
    out << "  ]\n}\n";
    return out.good();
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

    std::string entities_sec;
    if (!detail::skel_io::extractArraySection(content, "entities", entities_sec)) {
        return false; // No borrar la escena previa si el JSON está vacío o corrupto
    }

    struct ParsedEntity {
        int64_t m_orig_id = -1;
        int64_t m_orig_parent_id = -1;
        std::string m_name;
        uint32_t m_type = static_cast<uint32_t>(VG_BodyType::RigidBody);
        uint32_t m_flags = VG_BODY_FLAG_DEFAULT;
        bool m_active = true;
        VG_Vec3 m_pos{0.0f, 1.5f, 0.0f};
        VG_Quat m_rot{1.0f, 0.0f, 0.0f, 0.0f};
        VG_Vec3 m_he{0.4f};
        VG_Index m_bx = 0, m_by = 0, m_bz = 0;
        VG_Real m_mesh_scale = 1.0f;
        std::string m_mesh_path;
        std::string m_skel_path;
        VG_BodyMaterial m_mat{};
    };

    auto readQuat = [](const std::string& block, const char* key, const VG_Quat& fb) -> VG_Quat {
        size_t pos = detail::skel_io::findTopLevelKeyColon(block, key);
        if (pos == std::string::npos) return fb;
        while (pos < block.size() && std::isspace(static_cast<unsigned char>(block[pos]))) ++pos;
        if (pos >= block.size() || block[pos] != '[') return fb;
        ++pos;
        float vals[4] = {0.0f, 0.0f, 0.0f, 1.0f};
        for (int k = 0; k < 4; ++k) {
            while (pos < block.size() && (std::isspace(static_cast<unsigned char>(block[pos])) || block[pos] == ',')) ++pos;
            const char* ptr = block.c_str() + pos;
            char* endp = nullptr;
            errno = 0;
            const float v = std::strtof(ptr, &endp);
            if (endp == ptr || errno == ERANGE || !std::isfinite(v)) return fb;
            vals[k] = v;
            pos = static_cast<size_t>(endp - block.c_str());
        }
        return detail::vg_safeNormalizeQuat(VG_Quat(vals[3], vals[0], vals[1], vals[2]));
    };

    auto readInt = [](const std::string& block, const char* key, int64_t fb) -> int64_t {
        size_t pos = detail::skel_io::findTopLevelKeyColon(block, key);
        if (pos == std::string::npos) return fb;
        while (pos < block.size() && std::isspace(static_cast<unsigned char>(block[pos]))) ++pos;
        const char* ptr = block.c_str() + pos;
        char* endp = nullptr;
        errno = 0;
        const long long v = std::strtoll(ptr, &endp, 10);
        if (endp == ptr || errno == ERANGE) return fb;
        return static_cast<int64_t>(v);
    };

    std::vector<ParsedEntity> parsed;
    detail::skel_io::forEachObjectInArray(entities_sec, [&](const std::string& block) {
        ParsedEntity pe{};
        pe.m_orig_id = readInt(block, "id", -1);
        pe.m_orig_parent_id = readInt(block, "parent_id", -1);
        pe.m_name = detail::skel_io::extractString(block, "name");
        detail::skel_io::extractUint(block, "type", pe.m_type);
        detail::skel_io::extractUint(block, "flags", pe.m_flags);
        pe.m_pos = detail::skel_io::extractVec3(block, "pos", VG_Vec3(0.0f, 1.5f, 0.0f));
        pe.m_rot = readQuat(block, "rot", VG_Quat(1.0f, 0.0f, 0.0f, 0.0f));
        pe.m_he = glm::max(glm::abs(detail::skel_io::extractVec3(block, "half_extents", VG_Vec3(0.4f))), VG_Vec3(0.01f));
        pe.m_mesh_scale = detail::skel_io::extractFloat(block, "mesh_scale", 1.0f);
        if (pe.m_mesh_scale <= 1e-4f) pe.m_mesh_scale = 1.0f;
        pe.m_mesh_path = detail::skel_io::extractString(block, "mesh");
        pe.m_skel_path = detail::skel_io::extractString(block, "skeleton");

        const VG_Vec3 bg = detail::skel_io::extractVec3(block, "beam_grid", VG_Vec3(0.0f));
        if (bg.x >= 2.0f && bg.y >= 2.0f && bg.z >= 2.0f) {
            pe.m_bx = static_cast<VG_Index>(bg.x + 0.5f);
            pe.m_by = static_cast<VG_Index>(bg.y + 0.5f);
            pe.m_bz = static_cast<VG_Index>(bg.z + 0.5f);
        }

        const size_t act_pos = detail::skel_io::findTopLevelKeyColon(block, "active");
        if (act_pos != std::string::npos) {
            size_t p = act_pos;
            while (p < block.size() && std::isspace(static_cast<unsigned char>(block[p]))) ++p;
            if (block.compare(p, 5, "false") == 0) pe.m_active = false;
        }

        pe.m_mat.m_mass_kg = std::max(0.0f, detail::skel_io::extractFloat(block, "mass", 1.5f));
        pe.m_mat.m_distance_compliance = std::max(0.0f, detail::skel_io::extractFloat(block, "dist_comp", 0.0008f));
        pe.m_mat.m_volume_compliance = std::max(0.0f, detail::skel_io::extractFloat(block, "vol_comp", 0.00005f));
        pe.m_mat.m_restitution = std::clamp(detail::skel_io::extractFloat(block, "restitution", 0.35f), 0.0f, 1.0f);
        pe.m_mat.m_static_friction = std::max(0.0f, detail::skel_io::extractFloat(block, "static_fric", 0.70f));
        pe.m_mat.m_dynamic_friction = std::max(0.0f, detail::skel_io::extractFloat(block, "dynamic_fric", 0.50f));
        pe.m_mat.m_yield_strain = std::max(0.0f, detail::skel_io::extractFloat(block, "yield_strain", 0.0f));
        pe.m_mat.m_plasticity_rate = std::clamp(detail::skel_io::extractFloat(block, "plasticity_rate", 0.5f), 0.0f, 1.0f);
        pe.m_mat.m_max_plastic_strain = std::clamp(detail::skel_io::extractFloat(block, "max_plastic_strain", 0.55f), 0.0f, 0.90f);
        pe.m_mat.m_break_strain = std::max(0.0f, detail::skel_io::extractFloat(block, "break_strain", 0.0f));

        parsed.push_back(std::move(pe));
    });

    scene.clear(particles, solver, rigid_bodies);
    std::unordered_map<int64_t, VG_Index> id_remap;
    std::vector<std::pair<VG_Index, int64_t>> pending_parents;

    for (const ParsedEntity& pe : parsed) {
        VG_Index new_id = VG_INVALID_ENTITY_ID;
        if (!pe.m_skel_path.empty()) {
            VG_Skeleton skel;
            if (vg_loadSkeletonJson(pe.m_skel_path, skel)) {
                if (!pe.m_name.empty()) skel.m_name = pe.m_name;
                new_id = scene.addSkeleton(particles, solver, skel, pe.m_pos, pe.m_mesh_scale, VG_Vec3(0.0f), pe.m_skel_path);
            }
        } else if (!pe.m_mesh_path.empty()) {
            VG_ObjMesh mesh;
            if (vg_loadMesh(pe.m_mesh_path, mesh)) {
                new_id = scene.addSoftMesh(
                    particles, solver, pe.m_name.empty() ? "Mesh" : pe.m_name,
                    mesh, pe.m_mesh_path, pe.m_pos, pe.m_mesh_scale, pe.m_mat
                );
            }
        } else if (pe.m_bx >= 2 && pe.m_by >= 2 && pe.m_bz >= 2) {
            new_id = scene.addBeamFrame(
                particles, solver, pe.m_name.empty() ? "BeamFrame" : pe.m_name,
                pe.m_pos, pe.m_he * 2.0f, pe.m_bx, pe.m_by, pe.m_bz, pe.m_mat
            );
        } else if (pe.m_type == static_cast<uint32_t>(VG_BodyType::SoftBody)) {
            new_id = scene.addSoftCube(particles, solver, pe.m_name.empty() ? "SoftCube" : pe.m_name, pe.m_pos, pe.m_he.x * 2.0f, pe.m_mat);
        } else {
            VG_BodyMaterial eff_mat = pe.m_mat;
            if (pe.m_type == static_cast<uint32_t>(VG_BodyType::Static)) {
                eff_mat.m_mass_kg = 0.0f;
            }
            new_id = scene.addRigidBox(rigid_bodies, pe.m_name.empty() ? "RigidBox" : pe.m_name, pe.m_pos, pe.m_he, eff_mat, pe.m_rot);
        }

        if (VG_Entity* created = scene.findEntity(new_id)) {
            created->m_descriptor.m_flags = pe.m_flags;
            created->m_active = pe.m_active;
            if (pe.m_orig_id >= 0) id_remap[pe.m_orig_id] = new_id;
            if (pe.m_orig_parent_id >= 0) pending_parents.emplace_back(new_id, pe.m_orig_parent_id);
        }
    }

    for (const auto& pp : pending_parents) {
        auto it = id_remap.find(pp.second);
        if (it != id_remap.end()) {
            if (VG_Entity* child = scene.findEntity(pp.first)) {
                child->m_parent_id = it->second;
            }
        }
    }

    return true;
}

} // namespace vg
