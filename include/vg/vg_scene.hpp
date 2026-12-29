#pragma once

#include "vg/vg_entity.hpp"
#include "vg/vg_particle_system.hpp"
#include "vg/vg_rigid_body.hpp"
#include "vg/vg_types.hpp"
#include "vg/vg_xpbd_solver.hpp"

#include <string>
#include <vector>

namespace vg {

constexpr VG_Index VG_INVALID_ENTITY_ID = UINT32_MAX;

struct VG_Entity {
    VG_Index m_id = VG_INVALID_ENTITY_ID;
    VG_Index m_parent_id = VG_INVALID_ENTITY_ID;
    std::string m_name;
    VG_BodyDescriptor m_descriptor{};
    bool m_active = true;

    // Estado inicial para Reset / Serialización
    VG_Vec3 m_initial_position{0.0f};
    VG_Vec3 m_initial_half_extents{0.5f};
    VG_Quat m_initial_orientation{1.0f, 0.0f, 0.0f, 0.0f};
    std::string m_mesh_path;

    // Enlaces al estado físico en ejecución (SoA)
    VG_SignedIndex m_rigid_index = -1;
    VG_Index m_particle_begin = 0;
    VG_Index m_particle_count = 0;
    VG_Index m_dist_begin = 0;
    VG_Index m_dist_count = 0;
    VG_Index m_vol_begin = 0;
    VG_Index m_vol_count = 0;
    VG_Index m_body_id = 0;
};

// Escena ligera con jerarquía de entidades conectadas a los contenedores SoA de vg_engine.
class VG_Scene {
public:
    std::vector<VG_Entity> m_entities;
    VG_Index m_selected_id = VG_INVALID_ENTITY_ID;

    void clear(VG_ParticleSystem& particles, VG_XpbdSolver& solver, VG_RigidBodySystem& rigid_bodies) {
        m_entities.clear();
        m_selected_id = VG_INVALID_ENTITY_ID;
        m_next_entity_id = 1;
        m_next_body_id = 1;
        particles.clear();
        solver.clearConstraints();
        rigid_bodies.clear();
    }

    VG_Entity* findEntity(VG_Index id) {
        for (VG_Entity& e : m_entities) {
            if (e.m_id == id) {
                return &e;
            }
        }
        return nullptr;
    }

    const VG_Entity* findEntity(VG_Index id) const {
        for (const VG_Entity& e : m_entities) {
            if (e.m_id == id) {
                return &e;
            }
        }
        return nullptr;
    }

    VG_Index addRigidBox(
        VG_RigidBodySystem& rigid_bodies,
        const std::string& name,
        const VG_Vec3& position,
        const VG_Vec3& half_extents,
        const VG_BodyMaterial& material = vg_materialWood(),
        const VG_Quat& orientation = VG_Quat(1.0f, 0.0f, 0.0f, 0.0f),
        VG_Index parent_id = VG_INVALID_ENTITY_ID
    ) {
        VG_Entity e;
        e.m_id = m_next_entity_id++;
        e.m_parent_id = parent_id;
        e.m_name = name;
        e.m_descriptor.m_type = (material.m_mass_kg > 0.0f) ? VG_BodyType::RigidBody : VG_BodyType::Static;
        e.m_descriptor.m_material = material;
        e.m_initial_position = position;
        e.m_initial_half_extents = half_extents;
        e.m_initial_orientation = glm::normalize(orientation);
        e.m_rigid_index = static_cast<VG_SignedIndex>(
            rigid_bodies.addBox(position, half_extents, material.m_mass_kg, e.m_initial_orientation)
        );
        e.m_body_id = m_next_body_id++;

        m_entities.push_back(e);
        return e.m_id;
    }

    VG_Index addSoftCube(
        VG_ParticleSystem& particles,
        VG_XpbdSolver& solver,
        const std::string& name,
        const VG_Vec3& center,
        VG_Real size_m,
        const VG_BodyMaterial& material = vg_materialRubber(),
        VG_Index parent_id = VG_INVALID_ENTITY_ID
    ) {
        VG_Entity e;
        e.m_id = m_next_entity_id++;
        e.m_parent_id = parent_id;
        e.m_name = name;
        e.m_descriptor.m_type = VG_BodyType::SoftBody;
        e.m_descriptor.m_material = material;
        e.m_initial_position = center;
        e.m_initial_half_extents = VG_Vec3(size_m * 0.5f);
        e.m_body_id = m_next_body_id++;

        e.m_particle_begin = static_cast<VG_Index>(particles.size());
        e.m_dist_begin = static_cast<VG_Index>(solver.m_distance_constraints.size());
        e.m_vol_begin = static_cast<VG_Index>(solver.m_volume_constraints.size());

        const VG_Vec3 origin = center - VG_Vec3(size_m * 0.5f);
        const VG_Real inv_mass = (material.m_mass_kg > 0.0f) ? (8.0f / material.m_mass_kg) : 0.0f;

        for (int z = 0; z < 2; ++z) {
            for (int y = 0; y < 2; ++y) {
                for (int x = 0; x < 2; ++x) {
                    const VG_Index idx = particles.addParticle(
                        origin + VG_Vec3(x * size_m, y * size_m, z * size_m),
                        inv_mass,
                        VG_Vec3(0.0f),
                        0.03f
                    );
                    solver.setParticleBodyId(idx, e.m_body_id);
                }
            }
        }
        e.m_particle_count = 8;

        for (VG_Index i = 0; i < 8; ++i) {
            for (VG_Index j = i + 1; j < 8; ++j) {
                solver.addDistanceConstraint(
                    particles,
                    e.m_particle_begin + i,
                    e.m_particle_begin + j,
                    material.m_distance_compliance
                );
            }
        }
        e.m_dist_count = static_cast<VG_Index>(solver.m_distance_constraints.size()) - e.m_dist_begin;

        const VG_Index tets[5][4] = {
            {0, 1, 2, 4}, {3, 1, 4, 2}, {5, 1, 4, 7}, {6, 2, 4, 7}, {7, 1, 2, 4}
        };
        for (const auto& t : tets) {
            solver.addVolumeConstraint(
                particles,
                e.m_particle_begin + t[0],
                e.m_particle_begin + t[1],
                e.m_particle_begin + t[2],
                e.m_particle_begin + t[3],
                material.m_volume_compliance
            );
        }
        e.m_vol_count = static_cast<VG_Index>(solver.m_volume_constraints.size()) - e.m_vol_begin;

        const VG_Index tris[12][3] = {
            {0, 2, 1}, {1, 2, 3}, {4, 5, 6}, {5, 7, 6},
            {0, 1, 4}, {1, 5, 4}, {2, 6, 3}, {3, 6, 7},
            {0, 4, 2}, {2, 4, 6}, {1, 3, 5}, {3, 7, 5}
        };
        for (const auto& tr : tris) {
            solver.addSurfaceTriangle(
                e.m_particle_begin + tr[0],
                e.m_particle_begin + tr[1],
                e.m_particle_begin + tr[2],
                e.m_body_id
            );
        }

        solver.buildDistanceColorGroups(particles.size());
        m_entities.push_back(e);
        return e.m_id;
    }

    VG_Vec3 getEntityPosition(
        const VG_Entity& e,
        const VG_ParticleSystem& particles,
        const VG_RigidBodySystem& rigid_bodies
    ) const {
        if (e.m_rigid_index >= 0 && static_cast<VG_Size>(e.m_rigid_index) < rigid_bodies.size()) {
            return rigid_bodies.m_positions[static_cast<VG_Size>(e.m_rigid_index)];
        }
        if (e.m_particle_count > 0 && (e.m_particle_begin + e.m_particle_count) <= particles.size()) {
            VG_Vec3 sum(0.0f);
            for (VG_Index i = 0; i < e.m_particle_count; ++i) {
                sum += particles.m_positions[e.m_particle_begin + i];
            }
            return sum / static_cast<VG_Real>(e.m_particle_count);
        }
        return e.m_initial_position;
    }

private:
    VG_Index m_next_entity_id = 1;
    VG_Index m_next_body_id = 1;
};

} // namespace vg
