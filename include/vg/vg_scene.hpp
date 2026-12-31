#pragma once

#include "vg/vg_entity.hpp"
#include "vg/vg_flexbody.hpp"
#include "vg/vg_gltf_loader.hpp"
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
    VG_Real m_mesh_scale = 1.0f;
    VG_Index m_beam_grid_x = 0;
    VG_Index m_beam_grid_y = 0;
    VG_Index m_beam_grid_z = 0;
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
        const VG_Vec3 safe_he = glm::max(glm::abs(half_extents), VG_Vec3(1e-4f));
        const VG_Real q_len_sq = glm::dot(orientation, orientation);
        const VG_Quat safe_q = (std::isfinite(q_len_sq) && q_len_sq > 1e-12f)
            ? (orientation / std::sqrt(q_len_sq))
            : VG_Quat(1.0f, 0.0f, 0.0f, 0.0f);
        e.m_initial_position = position;
        e.m_initial_half_extents = safe_he;
        e.m_initial_orientation = safe_q;
        e.m_rigid_index = static_cast<VG_SignedIndex>(
            rigid_bodies.addBox(position, safe_he, material.m_mass_kg, safe_q)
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

        const VG_Real safe_size = std::max(0.02f, std::abs(size_m));
        const VG_Vec3 origin = center - VG_Vec3(safe_size * 0.5f);
        const VG_Real inv_mass = (material.m_mass_kg > 0.0f) ? (8.0f / material.m_mass_kg) : 0.0f;
        const VG_Real part_fric = std::clamp(material.m_dynamic_friction * 0.06f, 0.0f, 1.0f);

        for (int z = 0; z < 2; ++z) {
            for (int y = 0; y < 2; ++y) {
                for (int x = 0; x < 2; ++x) {
                    const VG_Index idx = particles.addParticle(
                        origin + VG_Vec3(x * safe_size, y * safe_size, z * safe_size),
                        inv_mass,
                        VG_Vec3(0.0f),
                        part_fric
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

        // Descomposición correcta en 5 tetraedros disjuntos que cubren los 8 vértices del cubo
        const VG_Index tets[5][4] = {
            {0, 1, 2, 4}, {3, 1, 7, 2}, {5, 1, 4, 7}, {6, 2, 7, 4}, {7, 1, 4, 2}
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

    VG_Index addSoftMesh(
        VG_ParticleSystem& particles,
        VG_XpbdSolver& solver,
        const std::string& name,
        const VG_ObjMesh& mesh,
        const std::string& mesh_path,
        const VG_Vec3& position,
        VG_Real scale = 1.0f,
        const VG_BodyMaterial& material = vg_materialRubber(),
        VG_Index parent_id = VG_INVALID_ENTITY_ID
    ) {
        if (mesh.m_vertices.empty()) {
            return VG_INVALID_ENTITY_ID;
        }
        VG_Entity e;
        e.m_id = m_next_entity_id++;
        e.m_parent_id = parent_id;
        e.m_name = name.empty() ? "Mesh" : name;
        e.m_mesh_path = mesh_path;
        e.m_mesh_scale = scale;
        e.m_descriptor.m_type = VG_BodyType::SoftBody;
        e.m_descriptor.m_material = material;
        e.m_initial_position = position;
        e.m_body_id = m_next_body_id++;

        VG_Vec3 mn = mesh.m_vertices[0] * scale;
        VG_Vec3 mx = mn;
        for (const VG_Vec3& v : mesh.m_vertices) {
            const VG_Vec3 sv = v * scale;
            mn = glm::min(mn, sv);
            mx = glm::max(mx, sv);
        }
        e.m_initial_half_extents = glm::max(0.5f * (mx - mn), VG_Vec3(0.05f));

        e.m_particle_begin = static_cast<VG_Index>(particles.size());
        e.m_dist_begin = static_cast<VG_Index>(solver.m_distance_constraints.size());
        e.m_vol_begin = static_cast<VG_Index>(solver.m_volume_constraints.size());

        const VG_Real inv_mass = (material.m_mass_kg > 0.0f)
            ? (static_cast<VG_Real>(mesh.m_vertices.size()) / material.m_mass_kg)
            : 0.0f;
        const VG_Real part_fric = std::clamp(material.m_dynamic_friction * 0.06f, 0.0f, 1.0f);
        vg_addObjToSolver(
            mesh, particles, solver, position, scale,
            material.m_distance_compliance, e.m_body_id,
            inv_mass, part_fric, true, material.m_volume_compliance
        );
        e.m_particle_count = static_cast<VG_Index>(particles.size()) - e.m_particle_begin;
        e.m_dist_count = static_cast<VG_Index>(solver.m_distance_constraints.size()) - e.m_dist_begin;
        e.m_vol_count = static_cast<VG_Index>(solver.m_volume_constraints.size()) - e.m_vol_begin;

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
        nx = std::clamp<VG_Index>(nx, 2, 16);
        ny = std::clamp<VG_Index>(ny, 2, 16);
        nz = std::clamp<VG_Index>(nz, 2, 16);
        const VG_Vec3 safe_size = glm::max(glm::abs(size_m), VG_Vec3(0.05f));

        VG_Entity e;
        e.m_id = m_next_entity_id++;
        e.m_parent_id = parent_id;
        e.m_name = name;
        e.m_descriptor.m_type = VG_BodyType::SoftBody;
        e.m_descriptor.m_material = material;
        e.m_initial_position = center;
        e.m_initial_half_extents = safe_size * 0.5f;
        e.m_beam_grid_x = nx;
        e.m_beam_grid_y = ny;
        e.m_beam_grid_z = nz;
        e.m_body_id = m_next_body_id++;

        e.m_particle_begin = static_cast<VG_Index>(particles.size());
        e.m_dist_begin = static_cast<VG_Index>(solver.m_distance_constraints.size());
        e.m_vol_begin = static_cast<VG_Index>(solver.m_volume_constraints.size());

        const VG_Index total_nodes = nx * ny * nz;
        const VG_Real inv_mass = (material.m_mass_kg > 0.0f)
            ? (static_cast<VG_Real>(total_nodes) / material.m_mass_kg)
            : 0.0f;
        const VG_Vec3 origin = center - safe_size * 0.5f;
        const VG_Vec3 step_m{
            safe_size.x / static_cast<VG_Real>(nx - 1),
            safe_size.y / static_cast<VG_Real>(ny - 1),
            safe_size.z / static_cast<VG_Real>(nz - 1)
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
        e.m_mesh_scale = scale;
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
            if (t.m_a == t.m_b || t.m_b == t.m_c || t.m_a == t.m_c) {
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
            if (vg_loadMesh(skel.m_visual_mesh_path, visual_mesh)) {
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

    // Crea un esqueleto mínimo editable (tetraedro base de 4 nodos y 6 vigas).
    VG_Index addEmptySkeleton(
        VG_ParticleSystem& particles,
        VG_XpbdSolver& solver,
        const std::string& name,
        const VG_Vec3& center,
        const VG_BodyMaterial& material = vg_materialCrashMetal()
    ) {
        VG_Skeleton skel;
        skel.m_name = name;
        const VG_Real r = 0.45f;
        const VG_Real m = (material.m_mass_kg > 0.0f) ? (material.m_mass_kg / 4.0f) : 0.0f;
        skel.m_nodes = {
            {{-r, -r, -r}, m, material.m_dynamic_friction * 0.06f},
            {{ r, -r, -r}, m, material.m_dynamic_friction * 0.06f},
            {{ 0.0f, -r,  r}, m, material.m_dynamic_friction * 0.06f},
            {{ 0.0f,  r, 0.0f}, m, material.m_dynamic_friction * 0.06f}
        };
        const VG_Index pairs[6][2] = {{0,1},{1,2},{2,0},{0,3},{1,3},{2,3}};
        for (const auto& p : pairs) {
            VG_SkeletonBeam b{};
            b.m_a = p[0];
            b.m_b = p[1];
            b.m_compliance = material.m_distance_compliance;
            b.m_yield_strain = material.m_yield_strain;
            b.m_plasticity_rate = material.m_plasticity_rate;
            b.m_max_plastic_strain = material.m_max_plastic_strain;
            b.m_break_strain = material.m_break_strain;
            b.m_group = "chassis";
            skel.m_beams.push_back(b);
        }
        return addSkeleton(particles, solver, skel, center);
    }

    // Inserta un nuevo nodo dentro de una entidad Node-Beam reindexando de forma segura los buffers SoA.
    VG_SignedIndex addNodeToEntity(
        VG_Index entity_id,
        VG_ParticleSystem& particles,
        VG_XpbdSolver& solver,
        const VG_Vec3& world_pos,
        VG_Real mass_kg = 1.0f,
        VG_Real friction = 0.03f
    ) {
        VG_Entity* e = findEntity(entity_id);
        if (e == nullptr || e->m_rigid_index >= 0) {
            return -1;
        }
        const VG_Index insert_idx = e->m_particle_begin + e->m_particle_count;
        if (insert_idx > particles.size()) {
            return -1;
        }

        const VG_Real inv_mass = (mass_kg > 0.0f) ? (1.0f / mass_kg) : 0.0f;
        particles.m_positions.insert(particles.m_positions.begin() + insert_idx, world_pos);
        particles.m_prev_positions.insert(particles.m_prev_positions.begin() + insert_idx, world_pos);
        particles.m_velocities.insert(particles.m_velocities.begin() + insert_idx, VG_Vec3(0.0f));
        particles.m_inv_masses.insert(particles.m_inv_masses.begin() + insert_idx, inv_mass);
        particles.m_frictions.insert(particles.m_frictions.begin() + insert_idx, friction);

        if (solver.m_particle_body_ids.size() < insert_idx) {
            solver.m_particle_body_ids.resize(insert_idx, UINT32_MAX);
        }
        solver.m_particle_body_ids.insert(solver.m_particle_body_ids.begin() + insert_idx, e->m_body_id);

        for (VG_Entity& other : m_entities) {
            if (other.m_id == entity_id) {
                ++other.m_particle_count;
            } else if (other.m_particle_begin >= insert_idx && other.m_rigid_index < 0) {
                ++other.m_particle_begin;
            }
        }
        for (VG_DistanceConstraint& dc : solver.m_distance_constraints) {
            if (dc.m_idx_a >= insert_idx) ++dc.m_idx_a;
            if (dc.m_idx_b >= insert_idx) ++dc.m_idx_b;
        }
        for (VG_VolumeConstraint& vc : solver.m_volume_constraints) {
            if (vc.m_idx_a >= insert_idx) ++vc.m_idx_a;
            if (vc.m_idx_b >= insert_idx) ++vc.m_idx_b;
            if (vc.m_idx_c >= insert_idx) ++vc.m_idx_c;
            if (vc.m_idx_d >= insert_idx) ++vc.m_idx_d;
        }
        for (VG_SurfaceTriangle& tri : solver.m_surface_triangles) {
            if (tri.m_idx_a >= insert_idx) ++tri.m_idx_a;
            if (tri.m_idx_b >= insert_idx) ++tri.m_idx_b;
            if (tri.m_idx_c >= insert_idx) ++tri.m_idx_c;
        }
        for (VG_FlexbodyMesh& fb : m_flexbodies) {
            for (VG_Index& n : fb.m_bind_n0) { if (n >= insert_idx) ++n; }
            for (VG_Index& n : fb.m_bind_n1) { if (n >= insert_idx) ++n; }
            for (VG_Index& n : fb.m_bind_n2) { if (n >= insert_idx) ++n; }
            for (VG_Index& n : fb.m_bind_n3) { if (n >= insert_idx) ++n; }
        }

        solver.buildDistanceColorGroups(particles.size());
        return static_cast<VG_SignedIndex>(insert_idx);
    }

    // Conecta dos nodos pertenecientes a la misma entidad con una viga XPBD (evitando duplicados).
    bool addBeamToEntity(
        VG_Index entity_id,
        const VG_ParticleSystem& particles,
        VG_XpbdSolver& solver,
        VG_Index global_a,
        VG_Index global_b
    ) {
        VG_Entity* e = findEntity(entity_id);
        if (e == nullptr || global_a == global_b || e->m_particle_count < 2) {
            return false;
        }
        const VG_Size p_end_s = static_cast<VG_Size>(e->m_particle_begin) + static_cast<VG_Size>(e->m_particle_count);
        if (p_end_s > particles.size() ||
            global_a < e->m_particle_begin || static_cast<VG_Size>(global_a) >= p_end_s ||
            global_b < e->m_particle_begin || static_cast<VG_Size>(global_b) >= p_end_s) {
            return false;
        }

        const VG_Index d_end = e->m_dist_begin + e->m_dist_count;
        for (VG_Index i = e->m_dist_begin; i < d_end && i < solver.m_distance_constraints.size(); ++i) {
            const VG_DistanceConstraint& dc = solver.m_distance_constraints[i];
            if ((dc.m_idx_a == global_a && dc.m_idx_b == global_b) ||
                (dc.m_idx_a == global_b && dc.m_idx_b == global_a)) {
                return false;
            }
        }

        const VG_BodyMaterial& m = e->m_descriptor.m_material;
        const VG_Real rest_len = glm::length(particles.m_positions[global_a] - particles.m_positions[global_b]);
        if (!std::isfinite(rest_len) || rest_len <= 1e-6f) {
            return false;
        }
        const VG_DistanceConstraint new_dc{
            global_a,
            global_b,
            rest_len,
            rest_len,
            m.m_distance_compliance,
            0.0f,
            m.m_yield_strain,
            m.m_plasticity_rate,
            m.m_max_plastic_strain,
            m.m_break_strain,
            0
        };

        const VG_Index insert_pos = std::min<VG_Index>(d_end, static_cast<VG_Index>(solver.m_distance_constraints.size()));
        solver.m_distance_constraints.insert(solver.m_distance_constraints.begin() + insert_pos, new_dc);

        for (VG_Entity& other : m_entities) {
            if (other.m_id == entity_id) {
                ++other.m_dist_count;
            } else if (other.m_dist_begin >= insert_pos && other.m_rigid_index < 0) {
                ++other.m_dist_begin;
            }
        }

        solver.buildDistanceColorGroups(particles.size());
        return true;
    }

    // Elimina una viga por índice global perteneciente a la entidad indicada.
    bool removeBeamFromEntity(
        VG_Index entity_id,
        const VG_ParticleSystem& particles,
        VG_XpbdSolver& solver,
        VG_Index global_beam_idx
    ) {
        VG_Entity* e = findEntity(entity_id);
        if (e == nullptr || e->m_dist_count == 0) {
            return false;
        }
        const VG_Index d_end = e->m_dist_begin + e->m_dist_count;
        if (global_beam_idx < e->m_dist_begin ||
            global_beam_idx >= d_end ||
            global_beam_idx >= solver.m_distance_constraints.size()) {
            return false;
        }

        solver.m_distance_constraints.erase(solver.m_distance_constraints.begin() + global_beam_idx);
        for (VG_Entity& other : m_entities) {
            if (other.m_id == entity_id) {
                --other.m_dist_count;
            } else if (other.m_dist_begin > global_beam_idx && other.m_rigid_index < 0) {
                --other.m_dist_begin;
            }
        }

        solver.buildDistanceColorGroups(particles.size());
        return true;
    }

    // Recalcula el binding Flexbody usando las posiciones actuales de los nodos de la entidad.
    bool rebindEntityFlexbody(VG_Index entity_id, const VG_ParticleSystem& particles) {
        VG_Entity* e = findEntity(entity_id);
        if (e == nullptr || e->m_flexbody_index < 0 || e->m_mesh_path.empty() ||
            static_cast<VG_Size>(e->m_flexbody_index) >= m_flexbodies.size() ||
            e->m_particle_count == 0 ||
            static_cast<VG_Size>(e->m_particle_begin) + static_cast<VG_Size>(e->m_particle_count) > particles.size()) {
            return false;
        }
        VG_ObjMesh mesh;
        if (!vg_loadMesh(e->m_mesh_path, mesh) || mesh.m_vertices.empty()) {
            return false;
        }

        const VG_Real scale = (std::isfinite(e->m_mesh_scale) && std::abs(e->m_mesh_scale) > 1e-4f) ? e->m_mesh_scale : 1.0f;
        VG_Vec3 mesh_mn = mesh.m_vertices[0] * scale, mesh_mx = mesh_mn;
        for (const VG_Vec3& v : mesh.m_vertices) {
            const VG_Vec3 sv = v * scale;
            mesh_mn = glm::min(mesh_mn, sv);
            mesh_mx = glm::max(mesh_mx, sv);
        }
        VG_Vec3 node_mn = particles.m_positions[e->m_particle_begin];
        VG_Vec3 node_mx = node_mn;
        for (VG_Index i = 1; i < e->m_particle_count; ++i) {
            const VG_Vec3 p = particles.m_positions[e->m_particle_begin + i];
            node_mn = glm::min(node_mn, p);
            node_mx = glm::max(node_mx, p);
        }
        const VG_Vec3 offset = 0.5f * (node_mn + node_mx) - 0.5f * (mesh_mn + mesh_mx);
        m_flexbodies[static_cast<VG_Size>(e->m_flexbody_index)].bindToNodes(
            mesh, offset, scale, particles, e->m_particle_begin, e->m_particle_count
        );
        return true;
    }

    // Elimina una entidad (rígida o soft-body/esqueleto) reindexando de forma segura los buffers SoA y restricciones.
    bool removeEntity(
        VG_Index entity_id,
        VG_ParticleSystem& particles,
        VG_XpbdSolver& solver,
        VG_RigidBodySystem& rigid_bodies,
        VG_SignedIndex* out_removed_rigid_idx = nullptr
    ) {
        if (out_removed_rigid_idx != nullptr) *out_removed_rigid_idx = -1;
        auto it = std::find_if(m_entities.begin(), m_entities.end(), [entity_id](const VG_Entity& ent) {
            return ent.m_id == entity_id;
        });
        if (it == m_entities.end()) return false;

        const VG_Entity removed = *it;
        m_entities.erase(it);

        // Re-emparentar hijos directos al abuelo para no dejar huérfanos
        for (VG_Entity& other : m_entities) {
            if (other.m_parent_id == entity_id) {
                other.m_parent_id = removed.m_parent_id;
            }
        }
        if (m_selected_id == entity_id) {
            m_selected_id = VG_INVALID_ENTITY_ID;
        }

        // 1. Si era cuerpo rígido: eliminar de VG_RigidBodySystem y ajustar m_rigid_index
        if (removed.m_rigid_index >= 0 && static_cast<VG_Size>(removed.m_rigid_index) < rigid_bodies.size()) {
            const VG_Index r_idx = static_cast<VG_Index>(removed.m_rigid_index);
            rigid_bodies.removeBody(r_idx);
            if (out_removed_rigid_idx != nullptr) {
                *out_removed_rigid_idx = removed.m_rigid_index;
            }
            for (VG_Entity& other : m_entities) {
                if (other.m_rigid_index > removed.m_rigid_index) {
                    --other.m_rigid_index;
                }
            }
        }

        // 2. Si tenía flexbody asociado: eliminarlo y ajustar m_flexbody_index
        if (removed.m_flexbody_index >= 0 && static_cast<VG_Size>(removed.m_flexbody_index) < m_flexbodies.size()) {
            m_flexbodies.erase(m_flexbodies.begin() + static_cast<std::ptrdiff_t>(removed.m_flexbody_index));
            for (VG_Entity& other : m_entities) {
                if (other.m_flexbody_index > removed.m_flexbody_index) {
                    --other.m_flexbody_index;
                }
            }
        }

        // 3. Si tenía partículas/soft-body: purgar partículas, restricciones y reindexar
        if (removed.m_particle_count > 0 &&
            removed.m_particle_begin + removed.m_particle_count <= particles.size()) {
            const VG_Index p_beg = removed.m_particle_begin;
            const VG_Index p_cnt = removed.m_particle_count;
            const VG_Index p_end = p_beg + p_cnt;

            const auto b_off = static_cast<std::ptrdiff_t>(p_beg);
            const auto e_off = static_cast<std::ptrdiff_t>(p_end);
            particles.m_positions.erase(particles.m_positions.begin() + b_off, particles.m_positions.begin() + e_off);
            particles.m_prev_positions.erase(particles.m_prev_positions.begin() + b_off, particles.m_prev_positions.begin() + e_off);
            particles.m_velocities.erase(particles.m_velocities.begin() + b_off, particles.m_velocities.begin() + e_off);
            particles.m_inv_masses.erase(particles.m_inv_masses.begin() + b_off, particles.m_inv_masses.begin() + e_off);
            particles.m_frictions.erase(particles.m_frictions.begin() + b_off, particles.m_frictions.begin() + e_off);
            if (p_end <= solver.m_particle_body_ids.size()) {
                solver.m_particle_body_ids.erase(
                    solver.m_particle_body_ids.begin() + b_off,
                    solver.m_particle_body_ids.begin() + e_off
                );
            }

            auto inRemoved = [p_beg, p_end](VG_Index idx) { return idx >= p_beg && idx < p_end; };
            auto shiftIdx = [p_end, p_cnt](VG_Index& idx) { if (idx >= p_end) idx -= p_cnt; };

            // Filtrar y reindexar restricciones de distancia
            std::vector<VG_DistanceConstraint> kept_dist;
            kept_dist.reserve(solver.m_distance_constraints.size());
            for (VG_DistanceConstraint dc : solver.m_distance_constraints) {
                if (inRemoved(dc.m_idx_a) || inRemoved(dc.m_idx_b)) continue;
                shiftIdx(dc.m_idx_a);
                shiftIdx(dc.m_idx_b);
                kept_dist.push_back(dc);
            }
            solver.m_distance_constraints = std::move(kept_dist);

            // Filtrar y reindexar restricciones de volumen
            std::vector<VG_VolumeConstraint> kept_vol;
            kept_vol.reserve(solver.m_volume_constraints.size());
            for (VG_VolumeConstraint vc : solver.m_volume_constraints) {
                if (inRemoved(vc.m_idx_a) || inRemoved(vc.m_idx_b) || inRemoved(vc.m_idx_c) || inRemoved(vc.m_idx_d)) continue;
                shiftIdx(vc.m_idx_a); shiftIdx(vc.m_idx_b); shiftIdx(vc.m_idx_c); shiftIdx(vc.m_idx_d);
                kept_vol.push_back(vc);
            }
            solver.m_volume_constraints = std::move(kept_vol);

            // Filtrar y reindexar triángulos de colisión
            std::vector<VG_SurfaceTriangle> kept_tris;
            kept_tris.reserve(solver.m_surface_triangles.size());
            for (VG_SurfaceTriangle tri : solver.m_surface_triangles) {
                if (inRemoved(tri.m_idx_a) || inRemoved(tri.m_idx_b) || inRemoved(tri.m_idx_c)) continue;
                shiftIdx(tri.m_idx_a); shiftIdx(tri.m_idx_b); shiftIdx(tri.m_idx_c);
                kept_tris.push_back(tri);
            }
            solver.m_surface_triangles = std::move(kept_tris);

            // Ajustar rangos de partículas/restricciones en entidades restantes
            for (VG_Entity& other : m_entities) {
                if (other.m_particle_count > 0 && other.m_particle_begin >= p_end) {
                    other.m_particle_begin -= p_cnt;
                }
                if (other.m_dist_count > 0 && other.m_dist_begin > removed.m_dist_begin) {
                    other.m_dist_begin = (other.m_dist_begin >= removed.m_dist_count)
                        ? (other.m_dist_begin - removed.m_dist_count) : 0;
                }
                if (other.m_vol_count > 0 && other.m_vol_begin > removed.m_vol_begin) {
                    other.m_vol_begin = (other.m_vol_begin >= removed.m_vol_count)
                        ? (other.m_vol_begin - removed.m_vol_count) : 0;
                }
            }

            // Reindexar bindings de flexbodies restantes
            for (VG_FlexbodyMesh& fb : m_flexbodies) {
                for (VG_Index& idx : fb.m_bind_n0) shiftIdx(idx);
                for (VG_Index& idx : fb.m_bind_n1) shiftIdx(idx);
                for (VG_Index& idx : fb.m_bind_n2) shiftIdx(idx);
                for (VG_Index& idx : fb.m_bind_n3) shiftIdx(idx);
            }

            solver.buildDistanceColorGroups(particles.size());
        }

        return true;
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
