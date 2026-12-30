#include "vg/vg_entity.hpp"
#include "vg/vg_flexbody.hpp"
#include "vg/vg_obj_loader.hpp"
#include "vg/vg_particle_system.hpp"
#include "vg/vg_rigid_body.hpp"
#include "vg/vg_scene.hpp"
#include "vg/vg_skeleton.hpp"
#include "vg/vg_types.hpp"
#include "vg/vg_xpbd_solver.hpp"

#include <cmath>
#include <cstdio>
#include <filesystem>

namespace {

int g_failures = 0;

void check(bool condition, const char* test_name, const char* detail = "") {
    if (condition) {
        std::printf("[PASS] %s\n", test_name);
    } else {
        std::printf("[FAIL] %s %s\n", test_name, detail);
        ++g_failures;
    }
}

void testRigidZeroDriftOnGround() {
    vg::VG_RigidBodySystem bodies;
    bodies.reserve(4);
    bodies.addBox({0.0f, 0.50f, 0.0f}, {0.5f, 0.5f, 0.5f}, 2.0f);

    const vg::VG_Vec3 gravity{0.0f, -9.81f, 0.0f};
    for (int i = 0; i < 120; ++i) {
        vg::vg_stepRigidBodies(bodies, gravity, 0.0f, vg::VG_DEFAULT_FIXED_DT_SEC, vg::VG_DEFAULT_SUBSTEPS);
    }

    const vg::VG_Vec3 settled_pos = bodies.m_positions[0];
    const bool asleep = (bodies.m_is_sleeping[0] != 0);

    for (int i = 0; i < 120; ++i) {
        vg::vg_stepRigidBodies(bodies, gravity, 0.0f, vg::VG_DEFAULT_FIXED_DT_SEC, vg::VG_DEFAULT_SUBSTEPS);
    }

    const vg::VG_Real drift = glm::length(bodies.m_positions[0] - settled_pos);
    check(asleep && drift < 1e-6f, "rigid_zero_drift_on_ground", "(body did not sleep or drifted)");
}

void testRigidOverlapNoExplosion() {
    vg::VG_RigidBodySystem bodies;
    bodies.reserve(4);
    // Dos cajas solapadas intencionalmente 30 cm al nacer
    bodies.addBox({0.0f, 2.0f, 0.0f}, {0.5f, 0.5f, 0.5f}, 2.0f);
    bodies.addBox({0.3f, 2.0f, 0.0f}, {0.5f, 0.5f, 0.5f}, 2.0f);

    const vg::VG_Vec3 gravity{0.0f, -9.81f, 0.0f};
    vg::VG_Real max_speed = 0.0f;
    for (int i = 0; i < 30; ++i) {
        vg::vg_stepRigidBodies(bodies, gravity, 0.0f, vg::VG_DEFAULT_FIXED_DT_SEC, vg::VG_DEFAULT_SUBSTEPS);
        for (vg::VG_Size b = 0; b < bodies.size(); ++b) {
            const vg::VG_Real s = glm::length(bodies.m_linear_velocities[b]);
            if (s > max_speed) {
                max_speed = s;
            }
        }
    }

    check(max_speed < 10.0f, "rigid_overlap_no_explosion", "(split-impulse failed to prevent explosion)");
}

void testWakeIslandSelective() {
    vg::VG_RigidBodySystem bodies;
    bodies.reserve(4);
    // Torre de 2 cajas en contacto + 1 caja apartada
    const vg::VG_Index bottom = bodies.addBox({0.0f, 0.5f, 0.0f}, {0.5f, 0.5f, 0.5f}, 2.0f);
    const vg::VG_Index top = bodies.addBox({0.0f, 1.5f, 0.0f}, {0.5f, 0.5f, 0.5f}, 2.0f);
    const vg::VG_Index isolated = bodies.addBox({5.0f, 0.5f, 0.0f}, {0.5f, 0.5f, 0.5f}, 2.0f);

    for (vg::VG_Size i = 0; i < bodies.size(); ++i) {
        bodies.m_is_sleeping[i] = 1;
    }

    bodies.wakeIsland(bottom);
    const bool ok =
        bodies.m_is_sleeping[bottom] == 0 &&
        bodies.m_is_sleeping[top] == 0 &&
        bodies.m_is_sleeping[isolated] == 1;
    check(ok, "wake_island_selective", "(isolated box woke up or stack stayed asleep)");
}

void testSoftBodyVolumePreservation() {
    vg::VG_ParticleSystem particles;
    particles.reserve(16);
    vg::VG_XpbdSolver solver;
    solver.initBroadphase(16);
    solver.reserveConstraints(64);
    solver.m_enable_sphere_collisions = false;

    const vg::VG_Real s = 1.0f;
    for (int z = 0; z < 2; ++z) {
        for (int y = 0; y < 2; ++y) {
            for (int x = 0; x < 2; ++x) {
                particles.addParticle({x * s, 1.0f + y * s, z * s}, 1.0f, vg::VG_Vec3(0.0f), 0.02f);
            }
        }
    }
    for (vg::VG_Index i = 0; i < 8; ++i) {
        for (vg::VG_Index j = i + 1; j < 8; ++j) {
            solver.addDistanceConstraint(particles, i, j, 0.0005f);
        }
    }
    const vg::VG_Index tets[5][4] = {
        {0, 1, 2, 4}, {3, 1, 4, 2}, {5, 1, 4, 7}, {6, 2, 4, 7}, {7, 1, 2, 4}
    };
    for (const auto& t : tets) {
        solver.addVolumeConstraint(particles, t[0], t[1], t[2], t[3], 0.00005f);
    }

    for (int step = 0; step < 180; ++step) {
        solver.step(particles, vg::VG_DEFAULT_FIXED_DT_SEC, vg::VG_DEFAULT_SUBSTEPS);
    }

    vg::VG_Real max_y = 0.0f;
    for (vg::VG_Size i = 0; i < particles.size(); ++i) {
        if (particles.m_positions[i].y > max_y) {
            max_y = particles.m_positions[i].y;
        }
    }
    check(max_y > 0.7f, "soft_body_volume_preservation", "(cube collapsed below 0.7m)");
}

void testEntityDescriptorFlags() {
    vg::VG_BodyDescriptor desc;
    desc.m_type = vg::VG_BodyType::SoftBody;
    desc.m_material = vg::vg_materialJelly();
    desc.setFlag(vg::VG_BODY_FLAG_CAN_SLEEP, false);

    const bool ok =
        desc.m_type == vg::VG_BodyType::SoftBody &&
        !desc.hasFlag(vg::VG_BODY_FLAG_CAN_SLEEP) &&
        desc.hasFlag(vg::VG_BODY_FLAG_WAKE_WITH_ISLAND);
    check(ok, "entity_descriptor_flags");
}

void testBeamPlasticityPermanentDent() {
    vg::VG_ParticleSystem particles;
    particles.reserve(4);
    vg::VG_XpbdSolver solver;
    solver.initBroadphase(4);
    solver.reserveConstraints(4);
    solver.m_gravity = vg::VG_Vec3(0.0f);
    solver.m_enable_sphere_collisions = false;

    const vg::VG_Index a = particles.addParticle({0.0f, 1.0f, 0.0f}, 0.0f);
    const vg::VG_Index b = particles.addParticle({1.0f, 1.0f, 0.0f}, 1.0f);
    solver.addDistanceConstraint(particles, a, b, 0.0f, 0.05f, 0.8f, 0.55f, 0.0f);

    // Estirar la viga a 1.25 m (strain = 25% > yield 5%)
    particles.m_positions[b] = {1.25f, 1.0f, 0.0f};
    particles.m_prev_positions[b] = particles.m_positions[b];

    for (int i = 0; i < 10; ++i) {
        solver.step(particles, vg::VG_DEFAULT_FIXED_DT_SEC, vg::VG_DEFAULT_SUBSTEPS);
    }

    const vg::VG_DistanceConstraint& c = solver.m_distance_constraints[0];
    const bool ok = (c.m_broken == 0) && (c.m_rest_length_m > 1.05f);
    check(ok, "beam_plasticity_permanent_dent", "(rest length did not plastically deform or beam broke)");
}

void testBeamFractureOnOverload() {
    vg::VG_ParticleSystem particles;
    particles.reserve(4);
    vg::VG_XpbdSolver solver;
    solver.initBroadphase(4);
    solver.reserveConstraints(4);
    solver.m_gravity = vg::VG_Vec3(0.0f);
    solver.m_enable_sphere_collisions = false;

    const vg::VG_Index a = particles.addParticle({0.0f, 1.0f, 0.0f}, 0.0f);
    const vg::VG_Index b = particles.addParticle({1.0f, 1.0f, 0.0f}, 1.0f);
    solver.addDistanceConstraint(particles, a, b, 0.0f, 0.0f, 0.0f, 0.55f, 0.25f);

    // Sobrecargar a 1.40 m (strain = 40% >= break 25%)
    particles.m_positions[b] = {1.40f, 1.0f, 0.0f};
    particles.m_prev_positions[b] = particles.m_positions[b];

    solver.step(particles, vg::VG_DEFAULT_FIXED_DT_SEC, 1);

    const vg::VG_DistanceConstraint& c = solver.m_distance_constraints[0];
    const vg::VG_Real dist_after = glm::length(particles.m_positions[b] - particles.m_positions[a]);
    const bool ok = (c.m_broken == 1) && (dist_after > 1.35f);
    check(ok, "beam_fracture_on_overload", "(beam did not break or still pulled nodes together)");
}

void testCrashFrameImpact() {
    vg::VG_Scene scene;
    vg::VG_ParticleSystem particles;
    particles.reserve(64);
    vg::VG_RigidBodySystem rigid_bodies;
    rigid_bodies.reserve(8);
    vg::VG_XpbdSolver solver;
    solver.initBroadphase(64);
    solver.reserveConstraints(256);
    solver.m_enable_sphere_collisions = false;

    scene.addRigidBox(rigid_bodies, "Wall", {2.0f, 1.0f, 0.0f}, {0.45f, 1.0f, 1.4f}, vg::vg_materialStatic());
    const vg::VG_Index frame_id = scene.addBeamFrame(
        particles,
        solver,
        "Chassis",
        {-0.5f, 0.85f, 0.0f},
        {1.8f, 0.7f, 0.9f},
        3, 2, 2,
        vg::vg_materialCrashMetal(),
        {12.0f, 0.0f, 0.0f}
    );

    const vg::VG_Real sub_dt = vg::VG_DEFAULT_FIXED_DT_SEC / static_cast<vg::VG_Real>(vg::VG_DEFAULT_SUBSTEPS);
    for (int frame = 0; frame < 90; ++frame) {
        for (vg::VG_Index s = 0; s < vg::VG_DEFAULT_SUBSTEPS; ++s) {
            solver.step(particles, sub_dt, 1);
            vg::vg_stepRigidBodies(rigid_bodies, solver.m_gravity, solver.m_ground_y_m, sub_dt, 1);
            vg::vg_solveRigidParticleCollisions(rigid_bodies, particles, solver.m_particle_radius_m, 0.45f);
        }
    }

    bool no_nan = true;
    bool stayed_outside_wall = true;
    for (vg::VG_Size i = 0; i < particles.size(); ++i) {
        const vg::VG_Vec3 p = particles.m_positions[i];
        if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) {
            no_nan = false;
        }
        if (p.x >= 2.2f) {
            stayed_outside_wall = false;
        }
    }

    vg::VG_Real max_dent = 0.0f;
    if (const vg::VG_Entity* frame = scene.findEntity(frame_id)) {
        for (vg::VG_Index i = 0; i < frame->m_dist_count; ++i) {
            const vg::VG_DistanceConstraint& dc = solver.m_distance_constraints[frame->m_dist_begin + i];
            if (dc.m_initial_rest_length_m > 1e-6f) {
                const vg::VG_Real dent = std::abs(dc.m_rest_length_m - dc.m_initial_rest_length_m) / dc.m_initial_rest_length_m;
                if (dent > max_dent) {
                    max_dent = dent;
                }
            }
        }
    }

    const bool ok = no_nan && stayed_outside_wall && (max_dent > 0.02f);
    if (!ok) {
        std::printf("  [diag] no_nan=%d stayed_outside_wall=%d max_dent=%.4f\n",
            no_nan ? 1 : 0, stayed_outside_wall ? 1 : 0, max_dent);
    }
    check(ok, "crash_frame_impact", "(NaN, wall tunneling, or no permanent dent)");
}

vg::VG_ObjMesh makeUnitCubeObj() {
    vg::VG_ObjMesh mesh;
    mesh.m_vertices = {
        {-0.5f, -0.5f, -0.5f}, { 0.5f, -0.5f, -0.5f},
        { 0.5f,  0.5f, -0.5f}, {-0.5f,  0.5f, -0.5f},
        {-0.5f, -0.5f,  0.5f}, { 0.5f, -0.5f,  0.5f},
        { 0.5f,  0.5f,  0.5f}, {-0.5f,  0.5f,  0.5f}
    };
    mesh.m_indices = {
        0, 2, 1, 0, 3, 2, 4, 5, 6, 4, 6, 7,
        0, 1, 5, 0, 5, 4, 3, 7, 6, 3, 6, 2,
        0, 4, 7, 0, 7, 3, 1, 2, 6, 1, 6, 5
    };
    return mesh;
}

void testSkeletonSaveLoadRoundtrip() {
    const vg::VG_ObjMesh cube = makeUnitCubeObj();
    const vg::VG_Skeleton src = vg::vg_generateSkeletonFromObj(
        cube, 2, 2, 2, vg::vg_materialCrashMetal(), "UnitSkel", "assets/cube.obj"
    );

    const std::string tmp_path = "assets/_tmp_unit_test.vgskel";
    std::filesystem::create_directories("assets");
    const bool saved = vg::vg_saveSkeletonJson(tmp_path, src);

    vg::VG_Skeleton loaded;
    const bool read_ok = saved && vg::vg_loadSkeletonJson(tmp_path, loaded);
    std::error_code ec;
    std::filesystem::remove(tmp_path, ec);

    bool ok = read_ok &&
        loaded.m_name == "UnitSkel" &&
        loaded.m_visual_mesh_path == "assets/cube.obj" &&
        loaded.m_nodes.size() == src.m_nodes.size() &&
        loaded.m_beams.size() == src.m_beams.size() &&
        loaded.m_triangles.size() == src.m_triangles.size();
    if (ok && !loaded.m_beams.empty()) {
        ok = std::abs(loaded.m_beams[0].m_yield_strain - src.m_beams[0].m_yield_strain) < 1e-4f &&
             std::abs(loaded.m_beams[0].m_break_strain - src.m_beams[0].m_break_strain) < 1e-4f;
    }
    check(ok, "skeleton_save_load_roundtrip", "(mismatch after JSON roundtrip)");
}

void testFlexbodyRigidTransformExact() {
    const vg::VG_ObjMesh cube = makeUnitCubeObj();
    const vg::VG_Skeleton skel = vg::vg_generateSkeletonFromObj(
        cube, 2, 2, 2, vg::vg_materialCrashMetal(), "RigTest"
    );

    vg::VG_Scene scene;
    vg::VG_ParticleSystem particles;
    vg::VG_XpbdSolver solver;
    solver.initBroadphase(32);
    scene.addSkeleton(particles, solver, skel, vg::VG_Vec3(0.0f));

    vg::VG_FlexbodyMesh fb;
    fb.bindToNodes(cube, vg::VG_Vec3(0.0f), 1.0f, particles, 0, static_cast<vg::VG_Index>(particles.size()));

    const vg::VG_Vec3 tr{1.5f, 2.0f, -0.5f};
    const vg::VG_Quat rot = glm::angleAxis(glm::radians(90.0f), vg::VG_Vec3(0.0f, 1.0f, 0.0f));
    for (vg::VG_Size i = 0; i < particles.size(); ++i) {
        particles.m_positions[i] = rot * particles.m_positions[i] + tr;
    }

    fb.updateDeformedVertices(particles);

    vg::VG_Real max_err = 0.0f;
    for (vg::VG_Size i = 0; i < fb.m_rest_vertices.size(); ++i) {
        const vg::VG_Vec3 expected = rot * fb.m_rest_vertices[i] + tr;
        max_err = std::max(max_err, glm::length(fb.m_deformed_vertices[i] - expected));
    }
    check(max_err < 1e-4f, "flexbody_rigid_transform_exact", "(affine skinning drift on rigid transform)");
}

void testFlexbodyFollowsPlasticDent() {
    vg::VG_Skeleton skel;
    vg::VG_ObjMesh visual_mesh;
    if (!vg::vg_loadSkeletonJson("assets/crash_car.vgskel", skel) ||
        !vg::vg_loadObj("assets/sedan_body.obj", visual_mesh)) {
        visual_mesh = makeUnitCubeObj();
        skel = vg::vg_generateSkeletonFromObj(visual_mesh, 3, 2, 2, vg::vg_materialCrashMetal(), "Fallback");
    }

    vg::VG_Scene scene;
    vg::VG_ParticleSystem particles;
    vg::VG_XpbdSolver solver;
    solver.initBroadphase(64);
    const vg::VG_Index ent_id = scene.addSkeleton(particles, solver, skel, vg::VG_Vec3(0.0f));
    const vg::VG_Entity* ent = scene.findEntity(ent_id);

    vg::VG_FlexbodyMesh fb;
    fb.bindToNodes(visual_mesh, vg::VG_Vec3(0.0f), 1.0f, particles, ent->m_particle_begin, ent->m_particle_count);

    vg::VG_Real rest_max_x = -1e30f;
    for (const vg::VG_Vec3& v : fb.m_rest_vertices) {
        rest_max_x = std::max(rest_max_x, v.x);
    }

    // Comprimir los nodos delanteros un 30% en X
    for (vg::VG_Index i = 0; i < ent->m_particle_count; ++i) {
        vg::VG_Vec3& p = particles.m_positions[ent->m_particle_begin + i];
        if (p.x > 0.0f) {
            p.x *= 0.70f;
        }
    }
    fb.updateDeformedVertices(particles);

    bool no_nan = true;
    vg::VG_Real def_max_x = -1e30f;
    for (const vg::VG_Vec3& v : fb.m_deformed_vertices) {
        if (!std::isfinite(v.x) || !std::isfinite(v.y) || !std::isfinite(v.z)) {
            no_nan = false;
        }
        def_max_x = std::max(def_max_x, v.x);
    }

    const bool ok = no_nan && ((rest_max_x - def_max_x) > 0.15f);
    check(ok, "flexbody_follows_plastic_dent", "(visual mesh did not compress with front nodes)");
}

void testWallEjectionPreventsTunneling() {
    vg::VG_RigidBodySystem bodies;
    bodies.addBox({2.0f, 1.0f, 0.0f}, {0.5f, 1.0f, 1.0f}, 0.0f); // Muro estático [1.5, 2.5]

    vg::VG_ParticleSystem particles;
    particles.addParticle({2.3f, 1.0f, 0.0f}, 1.0f, {15.0f, 0.0f, 0.0f});
    // La partícula venía desde -X (1.4 m) y cruzó profundamente dentro del muro hasta 2.3 m
    particles.m_prev_positions[0] = {1.4f, 1.0f, 0.0f};

    vg::vg_solveRigidParticleCollisions(bodies, particles, 0.08f, 0.45f);
    // Debe ser expulsada hacia -X (<= 1.45), nunca hacia la cara trasera (+X)
    const bool ok = (particles.m_positions[0].x <= 1.45f);
    check(ok, "wall_ejection_prevents_tunneling", "(particle ejected through back face of wall)");
}

void testSkeletonEditAddRemoveNodeBeam() {
    vg::VG_Scene scene;
    vg::VG_ParticleSystem particles;
    vg::VG_XpbdSolver solver;
    solver.initBroadphase(64);
    solver.m_enable_sphere_collisions = false;

    const vg::VG_Index id1 = scene.addEmptySkeleton(particles, solver, "Skel1", {0.0f, 1.0f, 0.0f});
    const vg::VG_Index id2 = scene.addEmptySkeleton(particles, solver, "Skel2", {2.0f, 1.0f, 0.0f});

    const vg::VG_SignedIndex new_node = scene.addNodeToEntity(id1, particles, solver, {0.5f, 1.8f, 0.0f}, 1.0f, 0.03f);
    const bool added_beam = (new_node >= 0) && scene.addBeamToEntity(id1, particles, solver, 0, static_cast<vg::VG_Index>(new_node));
    const vg::VG_Entity* e1 = scene.findEntity(id1);
    const vg::VG_Entity* e2 = scene.findEntity(id2);
    const vg::VG_Index beams_before_rm = e1->m_dist_count;
    const bool removed_beam = scene.removeBeamFromEntity(id1, particles, solver, e1->m_dist_begin);

    for (int i = 0; i < 15; ++i) {
        solver.step(particles, vg::VG_DEFAULT_FIXED_DT_SEC, vg::VG_DEFAULT_SUBSTEPS);
    }

    bool no_nan = true;
    for (vg::VG_Size i = 0; i < particles.size(); ++i) {
        const vg::VG_Vec3 p = particles.m_positions[i];
        if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) {
            no_nan = false;
        }
    }

    const bool ok =
        added_beam &&
        removed_beam &&
        e1->m_particle_count == 5 &&
        e1->m_dist_count == beams_before_rm - 1 &&
        e2->m_particle_begin == 5 &&
        no_nan;
    check(ok, "skeleton_edit_add_remove_node_beam", "(SoA reindex error or NaN after editing)");
}

} // namespace

int main() {
    std::printf("[motorvg] Ejecutando tests unitarios headless...\n");
    testRigidZeroDriftOnGround();
    testRigidOverlapNoExplosion();
    testWakeIslandSelective();
    testSoftBodyVolumePreservation();
    testEntityDescriptorFlags();
    testBeamPlasticityPermanentDent();
    testBeamFractureOnOverload();
    testCrashFrameImpact();
    testSkeletonSaveLoadRoundtrip();
    testFlexbodyRigidTransformExact();
    testFlexbodyFollowsPlasticDent();
    testWallEjectionPreventsTunneling();
    testSkeletonEditAddRemoveNodeBeam();

    if (g_failures == 0) {
        std::printf("[motorvg] TODOS LOS TESTS PASARON (13/13)\n");
        return 0;
    }
    std::printf("[motorvg] FALLARON %d TESTS\n", g_failures);
    return 1;
}
