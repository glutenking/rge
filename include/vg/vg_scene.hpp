#pragma once

#include "vg/vg_entity.hpp"
#include "vg/vg_flexbody.hpp"
#include "vg/vg_obj_loader.hpp"
#include "vg/vg_particle_system.hpp"
#include "vg/vg_rigid_body.hpp"
#include "vg/vg_skeleton.hpp"
#include "vg/vg_types.hpp"
#include "vg/vg_xpbd_solver.hpp"

#include <algorithm>
#include <string>
#include <unordered_set>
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
    std::string m_skeleton_path;
    VG_SignedIndex m_flexbody_index = -1;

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
    std::vector<VG_FlexbodyMesh> m_flexbodies;
    VG_Index m_selected_id = VG_INVALID_ENTITY_ID;

    void clear(VG_ParticleSystem& particles, VG_XpbdSolver& solver, VG_RigidBodySystem& rigid_bodies) {
        m_entities.clear();
        m_flexbodies.clear();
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
                    material.m_distance_compliance,
                    material.m_yield_strain,
                    material.m_plasticity_rate,
                    material.m_max_plastic_strain,
                    material.m_break_strain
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

    // Esqueleto Node-Beam triangulado (sin VolumeConstraint) ideal para chasis/estructuras deformables estilo BeamNG.
    VG_Index addBeamFrame(
        VG_ParticleSystem& particles,
        VG_XpbdSolver& solver,
        const std::string& name,
        const VG_Vec3& center,
        const VG_Vec3& size_m,
        VG_Index nx,
        VG_Index ny,
        VG_Index nz,
        const VG_BodyMaterial& material = vg_materialCrashMetal(),
        const VG_Vec3& initial_velocity = VG_Vec3(0.0f),
        VG_Index parent_id = VG_INVALID_ENTITY_ID
    ) {
        nx = std::max<VG_Index>(2, nx);
        ny = std::max<VG_Index>(2, ny);
        nz = std::max<VG_Index>(2, nz);

        VG_Entity e;
        e.m_id = m_next_entity_id++;
        e.m_parent_id = parent_id;
        e.m_name = name;
        e.m_descriptor.m_type = VG_BodyType::SoftBody;
        e.m_descriptor.m_material = material;
        e.m_initial_position = center;
        e.m_initial_half_extents = size_m * 0.5f;
        e.m_body_id = m_next_body_id++;

        e.m_particle_begin = static_cast<VG_Index>(particles.size());
        e.m_dist_begin = static_cast<VG_Index>(solver.m_distance_constraints.size());
        e.m_vol_begin = static_cast<VG_Index>(solver.m_volume_constraints.size());

        const VG_Index total_nodes = nx * ny * nz;
        const VG_Real inv_mass = (material.m_mass_kg > 0.0f)
            ? (static_cast<VG_Real>(total_nodes) / material.m_mass_kg)
            : 0.0f;
        const VG_Vec3 origin = center - size_m * 0.5f;
        const VG_Vec3 step_m{
            size_m.x / static_cast<VG_Real>(nx - 1),
            size_m.y / static_cast<VG_Real>(ny - 1),
            size_m.z / static_cast<VG_Real>(nz - 1)
        };

        auto nodeIdx = [&](VG_Index ix, VG_Index iy, VG_Index iz) -> VG_Index {
            return e.m_particle_begin + (iz * ny + iy) * nx + ix;
        };

        for (VG_Index iz = 0; iz < nz; ++iz) {
            for (VG_Index iy = 0; iy < ny; ++iy) {
                for (VG_Index ix = 0; ix < nx; ++ix) {
                    const VG_Vec3 pos = origin + VG_Vec3(
                        static_cast<VG_Real>(ix) * step_m.x,
                        static_cast<VG_Real>(iy) * step_m.y,
                        static_cast<VG_Real>(iz) * step_m.z
                    );
                    const VG_Index idx = particles.addParticle(
                        pos,
                        inv_mass,
                        initial_velocity,
                        material.m_dynamic_friction * 0.06f
                    );
                    solver.setParticleBodyId(idx, e.m_body_id);
                }
            }
        }
        e.m_particle_count = total_nodes;

        std::unordered_set<uint64_t> unique_edges;
        unique_edges.reserve(static_cast<VG_Size>(nx * ny * nz) * 16u);
        auto addBeam = [&](VG_Index a, VG_Index b) {
            const VG_Index lo = std::min(a, b);
            const VG_Index hi = std::max(a, b);
            const uint64_t key = (static_cast<uint64_t>(lo) << 32) | static_cast<uint64_t>(hi);
            if (unique_edges.insert(key).second) {
                solver.addDistanceConstraint(
                    particles,
                    lo,
                    hi,
                    material.m_distance_compliance,
                    material.m_yield_strain,
                    material.m_plasticity_rate,
                    material.m_max_plastic_strain,
                    material.m_break_strain
                );
            }
        };

        for (VG_Index cz = 0; cz < nz - 1; ++cz) {
            for (VG_Index cy = 0; cy < ny - 1; ++cy) {
                for (VG_Index cx = 0; cx < nx - 1; ++cx) {
                    const VG_Index cell[8] = {
                        nodeIdx(cx,     cy,     cz),
                        nodeIdx(cx + 1, cy,     cz),
                        nodeIdx(cx,     cy + 1, cz),
                        nodeIdx(cx + 1, cy + 1, cz),
                        nodeIdx(cx,     cy,     cz + 1),
                        nodeIdx(cx + 1, cy,     cz + 1),
                        nodeIdx(cx,     cy + 1, cz + 1),
                        nodeIdx(cx + 1, cy + 1, cz + 1)
                    };
                    for (VG_Index i = 0; i < 8; ++i) {
                        for (VG_Index j = i + 1; j < 8; ++j) {
                            addBeam(cell[i], cell[j]);
                        }
                    }
                }
            }
        }
        e.m_dist_count = static_cast<VG_Index>(solver.m_distance_constraints.size()) - e.m_dist_begin;
        e.m_vol_count = 0;

        auto addQuad = [&](VG_Index a, VG_Index b, VG_Index c, VG_Index d) {
            solver.addSurfaceTriangle(a, b, c, e.m_body_id);
            solver.addSurfaceTriangle(a, c, d, e.m_body_id);
        };
        // Caras -Z y +Z
        for (VG_Index iy = 0; iy < ny - 1; ++iy) {
            for (VG_Index ix = 0; ix < nx - 1; ++ix) {
                addQuad(nodeIdx(ix, iy, 0), nodeIdx(ix, iy + 1, 0), nodeIdx(ix + 1, iy + 1, 0), nodeIdx(ix + 1, iy, 0));
                addQuad(nodeIdx(ix, iy, nz - 1), nodeIdx(ix + 1, iy, nz - 1), nodeIdx(ix + 1, iy + 1, nz - 1), nodeIdx(ix, iy + 1, nz - 1));
            }
        }
        // Caras -Y y +Y
        for (VG_Index iz = 0; iz < nz - 1; ++iz) {
            for (VG_Index ix = 0; ix < nx - 1; ++ix) {
                addQuad(nodeIdx(ix, 0, iz), nodeIdx(ix + 1, 0, iz), nodeIdx(ix + 1, 0, iz + 1), nodeIdx(ix, 0, iz + 1));
                addQuad(nodeIdx(ix, ny - 1, iz), nodeIdx(ix, ny - 1, iz + 1), nodeIdx(ix + 1, ny - 1, iz + 1), nodeIdx(ix + 1, ny - 1, iz));
            }
        }
        // Caras -X y +X
        for (VG_Index iz = 0; iz < nz - 1; ++iz) {
            for (VG_Index iy = 0; iy < ny - 1; ++iy) {
                addQuad(nodeIdx(0, iy, iz), nodeIdx(0, iy, iz + 1), nodeIdx(0, iy + 1, iz + 1), nodeIdx(0, iy + 1, iz));
                addQuad(nodeIdx(nx - 1, iy, iz), nodeIdx(nx - 1, iy + 1, iz), nodeIdx(nx - 1, iy + 1, iz + 1), nodeIdx(nx - 1, iy, iz + 1));
            }
        }

        solver.buildDistanceColorGroups(particles.size());
        m_entities.push_back(e);
        return e.m_id;
    }

    // Carga un esqueleto Node-Beam (.vgskel) y opcionalmente vincula su malla visual Flexbody (.obj).
    VG_Index addSkeleton(
        VG_ParticleSystem& particles,
        VG_XpbdSolver& solver,
        const VG_Skeleton& skel,
        const VG_Vec3& offset,
        VG_Real scale = 1.0f,
        const VG_Vec3& initial_velocity = VG_Vec3(0.0f),
        const std::string& skeleton_path = "",
        VG_Index parent_id = VG_INVALID_ENTITY_ID
    ) {
        if (skel.m_nodes.empty()) {
            return VG_INVALID_ENTITY_ID;
        }

        VG_Entity e;
        e.m_id = m_next_entity_id++;
        e.m_parent_id = parent_id;
        e.m_name = skel.m_name.empty() ? "Skeleton" : skel.m_name;
        e.m_mesh_path = skel.m_visual_mesh_path;
        e.m_skeleton_path = skeleton_path;
        e.m_descriptor.m_type = VG_BodyType::SoftBody;
        e.m_descriptor.m_material = vg_materialCrashMetal();
        e.m_body_id = m_next_body_id++;

        e.m_particle_begin = static_cast<VG_Index>(particles.size());
        e.m_dist_begin = static_cast<VG_Index>(solver.m_distance_constraints.size());
        e.m_vol_begin = static_cast<VG_Index>(solver.m_volume_constraints.size());

        VG_Vec3 mn = offset + skel.m_nodes[0].m_pos * scale;
        VG_Vec3 mx = mn;
        VG_Real total_mass = 0.0f;

        for (const VG_SkeletonNode& n : skel.m_nodes) {
            const VG_Vec3 pos = offset + n.m_pos * scale;
            mn = glm::min(mn, pos);
            mx = glm::max(mx, pos);
            const VG_Real inv_mass = (n.m_mass_kg > 0.0f) ? (1.0f / n.m_mass_kg) : 0.0f;
            total_mass += std::max(0.0f, n.m_mass_kg);
            const VG_Index idx = particles.addParticle(pos, inv_mass, initial_velocity, n.m_friction);
            solver.setParticleBodyId(idx, e.m_body_id);
        }
        e.m_particle_count = static_cast<VG_Index>(skel.m_nodes.size());
        e.m_initial_position = 0.5f * (mn + mx);
        e.m_initial_half_extents = 0.5f * (mx - mn);
        e.m_descriptor.m_material.m_mass_kg = total_mass;

        const VG_Size node_count = skel.m_nodes.size();
        for (const VG_SkeletonBeam& b : skel.m_beams) {
            if (b.m_a >= node_count || b.m_b >= node_count || b.m_a == b.m_b) {
                continue;
            }
            solver.addDistanceConstraint(
                particles,
                e.m_particle_begin + b.m_a,
                e.m_particle_begin + b.m_b,
                b.m_compliance,
                b.m_yield_strain,
                b.m_plasticity_rate,
                b.m_max_plastic_strain,
                b.m_break_strain
            );
        }
        e.m_dist_count = static_cast<VG_Index>(solver.m_distance_constraints.size()) - e.m_dist_begin;
        e.m_vol_count = 0;

        for (const VG_SkeletonTriangle& t : skel.m_triangles) {
            if (t.m_a >= node_count || t.m_b >= node_count || t.m_c >= node_count) {
                continue;
            }
            solver.addSurfaceTriangle(
                e.m_particle_begin + t.m_a,
                e.m_particle_begin + t.m_b,
                e.m_particle_begin + t.m_c,
                e.m_body_id
            );
        }

        solver.buildDistanceColorGroups(particles.size());

        if (!skel.m_visual_mesh_path.empty()) {
            VG_ObjMesh visual_mesh;
            if (vg_loadObj(skel.m_visual_mesh_path, visual_mesh)) {
                VG_FlexbodyMesh fb;
                fb.m_name = e.m_name;
                fb.m_mesh_path = skel.m_visual_mesh_path;
                fb.m_entity_id = e.m_id;
                fb.bindToNodes(visual_mesh, offset, scale, particles, e.m_particle_begin, e.m_particle_count);
                e.m_flexbody_index = static_cast<VG_SignedIndex>(m_flexbodies.size());
                m_flexbodies.push_back(std::move(fb));
            }
        }

        m_entities.push_back(e);
        return e.m_id;
    }

    bool attachFlexbodyToEntity(
        VG_Index entity_id,
        const VG_ObjMesh& mesh,
        const std::string& mesh_path,
        const VG_Vec3& mesh_offset,
        VG_Real mesh_scale,
        const VG_ParticleSystem& particles
    ) {
        VG_Entity* e = findEntity(entity_id);
        if (e == nullptr || e->m_particle_count == 0) {
            return false;
        }
        VG_FlexbodyMesh fb;
        fb.m_name = e->m_name;
        fb.m_mesh_path = mesh_path;
        fb.m_entity_id = e->m_id;
        fb.bindToNodes(mesh, mesh_offset, mesh_scale, particles, e->m_particle_begin, e->m_particle_count);

        e->m_mesh_path = mesh_path;
        if (e->m_flexbody_index >= 0 && static_cast<VG_Size>(e->m_flexbody_index) < m_flexbodies.size()) {
            m_flexbodies[static_cast<VG_Size>(e->m_flexbody_index)] = std::move(fb);
        } else {
            e->m_flexbody_index = static_cast<VG_SignedIndex>(m_flexbodies.size());
            m_flexbodies.push_back(std::move(fb));
        }
        return true;
    }

    void updateFlexbodies(const VG_ParticleSystem& particles) {
        for (VG_FlexbodyMesh& fb : m_flexbodies) {
            fb.updateDeformedVertices(particles);
        }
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
