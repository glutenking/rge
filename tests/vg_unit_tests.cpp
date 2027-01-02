#include "vg/vg_active_ragdoll.hpp"
#include "vg/vg_animation_clip.hpp"
#include "vg/vg_asset_importer.hpp"
#include "vg/vg_biomechanics.hpp"
#include "vg/vg_camera_track.hpp"
#include "vg/vg_entity.hpp"
#include "vg/vg_flexbody.hpp"
#include "vg/vg_glb_exporter.hpp"
#include "vg/vg_gltf_loader.hpp"
#include "vg/vg_input.hpp"
#include "vg/vg_job_system.hpp"
#include "vg/vg_motion_graph.hpp"
#include "vg/vg_obj_loader.hpp"
#include "vg/vg_object_grabber.hpp"
#include "vg/vg_particle_system.hpp"
#include "vg/vg_prefab.hpp"
#include "vg/vg_rigid_body.hpp"
#include "vg/vg_scene.hpp"
#include "vg/vg_scene_io.hpp"
#include "vg/vg_skeleton.hpp"
#include "vg/vg_spatial_hash_grid.hpp"
#include "vg/vg_spring_arm.hpp"
#include "vg/vg_triangle_bvh.hpp"
#include "vg/vg_trigger_volume.hpp"
#include "vg/vg_types.hpp"
#include "vg/vg_vehicle.hpp"
#include "vg/vg_xpbd_solver.hpp"

#include <cmath>
#include <cstdio>
#include <filesystem>
#include <limits>
#include <string>
#include <vector>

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
        {0, 1, 2, 4}, {3, 1, 7, 2}, {5, 1, 4, 7}, {6, 2, 4, 7}, {7, 1, 2, 4}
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
    particles.reserve(8);
    vg::VG_XpbdSolver solver;
    solver.initBroadphase(8);
    solver.reserveConstraints(8);
    solver.m_gravity = vg::VG_Vec3(0.0f);
    solver.m_enable_sphere_collisions = false;

    // 1. CompresiÃ³n: 1.0 m -> 0.75 m debe producir abolladura (acortamiento permanente)
    const vg::VG_Index a = particles.addParticle({0.0f, 1.0f, 0.0f}, 0.0f);
    const vg::VG_Index b = particles.addParticle({1.0f, 1.0f, 0.0f}, 1.0f);
    solver.addDistanceConstraint(particles, a, b, 0.0f, 0.05f, 0.8f, 0.55f, 0.0f);
    particles.m_positions[b] = {0.75f, 1.0f, 0.0f};
    particles.m_prev_positions[b] = particles.m_positions[b];

    // 2. TracciÃ³n: 1.0 m -> 1.20 m NO debe inflar ni hacer crecer la viga mÃ¡s allÃ¡ de +4%
    const vg::VG_Index c_idx = particles.addParticle({0.0f, 2.0f, 0.0f}, 0.0f);
    const vg::VG_Index d_idx = particles.addParticle({1.0f, 2.0f, 0.0f}, 1.0f);
    solver.addDistanceConstraint(particles, c_idx, d_idx, 0.0f, 0.05f, 0.8f, 0.55f, 0.0f);
    particles.m_positions[d_idx] = {1.20f, 2.0f, 0.0f};
    particles.m_prev_positions[d_idx] = particles.m_positions[d_idx];

    for (int i = 0; i < 10; ++i) {
        solver.step(particles, vg::VG_DEFAULT_FIXED_DT_SEC, vg::VG_DEFAULT_SUBSTEPS);
    }

    const vg::VG_DistanceConstraint& comp_beam = solver.m_distance_constraints[0];
    const vg::VG_DistanceConstraint& tens_beam = solver.m_distance_constraints[1];
    const bool ok =
        (comp_beam.m_broken == 0) && (comp_beam.m_rest_length_m < 0.90f) &&
        (tens_beam.m_broken == 0) && (tens_beam.m_rest_length_m <= 1.045f);
    if (!ok) {
        std::printf("  [diag] comp_rest=%.4f tens_rest=%.4f\n", comp_beam.m_rest_length_m, tens_beam.m_rest_length_m);
    }
    check(ok, "beam_plasticity_permanent_dent", "(compression did not dent or tension grew beam)");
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
    bodies.addBox({2.0f, 1.0f, 0.0f}, {0.5f, 1.0f, 1.0f}, 0.0f); // Muro estÃ¡tico [1.5, 2.5]

    vg::VG_ParticleSystem particles;
    particles.addParticle({2.3f, 1.0f, 0.0f}, 1.0f, {15.0f, 0.0f, 0.0f});
    // La partÃ­cula venÃ­a desde -X (1.4 m) y cruzÃ³ profundamente dentro del muro hasta 2.3 m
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

void testVertexTriangleBroadphaseAndFriction() {
    vg::VG_ParticleSystem particles;
    particles.reserve(16);
    vg::VG_XpbdSolver solver;
    solver.initBroadphase(16, 256);
    solver.m_enable_sphere_collisions = false;
    solver.m_tri_friction = 0.45f;

    // TriÃ¡ngulo horizontal estÃ¡tico amplio en y = 1.0
    const vg::VG_Index a = particles.addParticle({-2.0f, 1.0f, -2.0f}, 0.0f);
    const vg::VG_Index b = particles.addParticle({ 4.0f, 1.0f, -2.0f}, 0.0f);
    const vg::VG_Index c = particles.addParticle({ 1.0f, 1.0f,  4.0f}, 0.0f);
    solver.setParticleBodyId(a, 1);
    solver.setParticleBodyId(b, 1);
    solver.setParticleBodyId(c, 1);
    solver.addSurfaceTriangle(a, b, c, 1);

    const vg::VG_Index p = particles.addParticle({0.5f, 1.09f, 0.2f}, 1.0f, {4.0f, -1.0f, 0.0f});
    solver.setParticleBodyId(p, 2);

    for (int i = 0; i < 30; ++i) {
        solver.step(particles, vg::VG_DEFAULT_FIXED_DT_SEC, vg::VG_DEFAULT_SUBSTEPS);
    }

    const bool ok = (particles.m_positions[p].y >= 0.95f) && (particles.m_velocities[p].x < 3.5f);
    if (!ok) {
        std::printf("  [diag] y=%.3f vx=%.3f\n", particles.m_positions[p].y, particles.m_velocities[p].x);
    }
    check(ok, "vertex_triangle_broadphase_and_friction", "(particle fell through or did not decelerate)");
}

void testCarVsCarCollisionNoExplosion() {
    vg::VG_Scene scene;
    vg::VG_ParticleSystem particles;
    particles.reserve(128);
    vg::VG_XpbdSolver solver;
    solver.initBroadphase(128, 512);
    solver.reserveConstraints(512);
    solver.m_enable_sphere_collisions = false;

    const vg::VG_Index id_a = scene.addBeamFrame(
        particles, solver, "CarA", {-1.4f, 0.8f, 0.0f}, {1.8f, 0.7f, 0.9f}, 3, 2, 2,
        vg::vg_materialCrashMetal(), {14.0f, 0.0f, 0.0f}
    );
    const vg::VG_Index id_b = scene.addBeamFrame(
        particles, solver, "CarB", {1.4f, 0.8f, 0.0f}, {1.8f, 0.7f, 0.9f}, 3, 2, 2,
        vg::vg_materialCrashMetal(), {-14.0f, 0.0f, 0.0f}
    );

    for (int i = 0; i < 60; ++i) {
        solver.step(particles, vg::VG_DEFAULT_FIXED_DT_SEC, vg::VG_DEFAULT_SUBSTEPS);
    }

    bool no_nan = true;
    for (vg::VG_Size i = 0; i < particles.size(); ++i) {
        const vg::VG_Vec3 p = particles.m_positions[i];
        if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) {
            no_nan = false;
        }
    }

    vg::VG_Real avg_vx_a = 0.0f;
    vg::VG_Real avg_vx_b = 0.0f;
    if (const vg::VG_Entity* ea = scene.findEntity(id_a)) {
        for (vg::VG_Index i = 0; i < ea->m_particle_count; ++i) {
            avg_vx_a += particles.m_velocities[ea->m_particle_begin + i].x;
        }
        avg_vx_a /= static_cast<vg::VG_Real>(ea->m_particle_count);
    }
    if (const vg::VG_Entity* eb = scene.findEntity(id_b)) {
        for (vg::VG_Index i = 0; i < eb->m_particle_count; ++i) {
            avg_vx_b += particles.m_velocities[eb->m_particle_begin + i].x;
        }
        avg_vx_b /= static_cast<vg::VG_Real>(eb->m_particle_count);
    }

    vg::VG_Real max_dent = 0.0f;
    for (const vg::VG_DistanceConstraint& dc : solver.m_distance_constraints) {
        if (dc.m_initial_rest_length_m > 1e-6f) {
            const vg::VG_Real dent = std::abs(dc.m_rest_length_m - dc.m_initial_rest_length_m) / dc.m_initial_rest_length_m;
            max_dent = std::max(max_dent, dent);
        }
    }

    const bool ok = no_nan && (avg_vx_a < 10.0f) && (avg_vx_b > -10.0f) && (max_dent > 0.02f);
    if (!ok) {
        std::printf("  [diag] no_nan=%d avg_vx_a=%.2f avg_vx_b=%.2f max_dent=%.4f\n",
            no_nan ? 1 : 0, avg_vx_a, avg_vx_b, max_dent);
    }
    check(ok, "car_vs_car_collision_no_explosion", "(NaN, no deceleration, or no dent)");
}

void testOverlappingCarsNoExplosionAndBoundedFlexbody() {
    vg::VG_Skeleton skel;
    if (!vg::vg_loadSkeletonJson("assets/crash_car.vgskel", skel)) {
        const vg::VG_ObjMesh cube = makeUnitCubeObj();
        skel = vg::vg_generateSkeletonFromObj(cube, 3, 2, 2, vg::vg_materialCrashMetal(), "Fallback");
    }

    vg::VG_Scene scene;
    vg::VG_ParticleSystem particles;
    particles.reserve(256);
    vg::VG_XpbdSolver solver;
    solver.initBroadphase(256, 1024);
    solver.reserveConstraints(1024);
    solver.m_enable_sphere_collisions = true;

    scene.addSkeleton(particles, solver, skel, {0.0f, 0.12f, 0.0f}, 1.0f, vg::VG_Vec3(0.0f));
    // Segundo coche solapado intencionalmente 0.8 m dentro del primero
    scene.addSkeleton(particles, solver, skel, {2.2f, 0.12f, 0.0f}, 1.0f, vg::VG_Vec3(0.0f));

    for (int i = 0; i < 60; ++i) {
        solver.step(particles, vg::VG_DEFAULT_FIXED_DT_SEC, vg::VG_DEFAULT_SUBSTEPS);
    }
    scene.updateFlexbodies(particles);

    bool no_nan = true;
    vg::VG_Real max_speed = 0.0f;
    for (vg::VG_Size i = 0; i < particles.size(); ++i) {
        const vg::VG_Vec3 p = particles.m_positions[i];
        const vg::VG_Vec3 v = particles.m_velocities[i];
        if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) ||
            !std::isfinite(v.x) || !std::isfinite(v.y) || !std::isfinite(v.z)) {
            no_nan = false;
        }
        max_speed = std::max(max_speed, glm::length(v));
    }

    // Lanzar artificialmente un nodo 20 m lejos (como tras una rotura violenta) y verificar que ningÃºn triÃ¡ngulo visible se estira
    if (particles.size() > 0) {
        particles.m_positions[0] += vg::VG_Vec3(20.0f, 5.0f, 0.0f);
    }
    scene.updateFlexbodies(particles);

    vg::VG_Real max_tri_edge = 0.0f;
    for (const vg::VG_FlexbodyMesh& fb : scene.m_flexbodies) {
        for (vg::VG_Size i = 0; i + 2 < fb.m_indices.size(); i += 3) {
            if (fb.isTriangleTorn(i)) {
                continue;
            }
            const vg::VG_Vec3& p0 = fb.m_deformed_vertices[fb.m_indices[i]];
            const vg::VG_Vec3& p1 = fb.m_deformed_vertices[fb.m_indices[i + 1]];
            const vg::VG_Vec3& p2 = fb.m_deformed_vertices[fb.m_indices[i + 2]];
            max_tri_edge = std::max(max_tri_edge, glm::length(p1 - p0));
            max_tri_edge = std::max(max_tri_edge, glm::length(p2 - p1));
            max_tri_edge = std::max(max_tri_edge, glm::length(p0 - p2));
        }
    }

    const bool ok = no_nan && (max_speed <= 36.0f) && (max_tri_edge < 2.0f);
    if (!ok) {
        std::printf("  [diag] no_nan=%d max_speed=%.2f max_tri_edge=%.3f\n",
            no_nan ? 1 : 0, max_speed, max_tri_edge);
    }
    check(ok, "overlapping_cars_no_explosion_and_bounded_flexbody", "(NaN, speed explosion, or stretched flexbody)");
}

void testGlbLoaderRoundtrip() {
    vg::VG_ObjMesh mesh;
    const bool loaded = vg::vg_loadMesh("assets/sports_wedge.glb", mesh);
    bool finite_verts = true;
    for (const vg::VG_Vec3& v : mesh.m_vertices) {
        if (!std::isfinite(v.x) || !std::isfinite(v.y) || !std::isfinite(v.z)) {
            finite_verts = false;
        }
    }

    bool bind_ok = false;
    if (loaded && finite_verts) {
        const vg::VG_Skeleton skel = vg::vg_generateSkeletonFromObj(
            mesh, 3, 2, 2, vg::vg_materialCrashMetal(), "Wedge", "assets/sports_wedge.glb"
        );
        vg::VG_Scene scene;
        vg::VG_ParticleSystem particles;
        vg::VG_XpbdSolver solver;
        solver.initBroadphase(64);
        const vg::VG_Index id = scene.addSkeleton(particles, solver, skel, vg::VG_Vec3(0.0f));
        const vg::VG_Entity* e = scene.findEntity(id);
        bind_ok = (e != nullptr && e->m_flexbody_index >= 0 && !scene.m_flexbodies.empty());
    }

    const bool ok =
        loaded &&
        finite_verts &&
        mesh.m_vertices.size() >= 24 &&
        mesh.m_indices.size() >= 36 &&
        (mesh.m_indices.size() % 3) == 0 &&
        bind_ok;
    check(ok, "glb_loader_roundtrip", "(failed to load assets/sports_wedge.glb or bind flexbody)");
}

void testVehicleDriveAcceleratesAndSteers() {
    vg::VG_Scene scene;
    vg::VG_ParticleSystem particles;
    particles.reserve(64);
    vg::VG_XpbdSolver solver;
    solver.initBroadphase(64, 256);
    solver.reserveConstraints(256);
    solver.m_enable_sphere_collisions = false;

    const vg::VG_Index car_id = scene.addBeamFrame(
        particles, solver, "DriveCar", {0.0f, 0.36f, 0.0f}, {1.8f, 0.7f, 0.9f}, 3, 2, 2,
        vg::vg_materialCrashMetal()
    );
    const vg::VG_Entity* car = scene.findEntity(car_id);
    vg::VG_VehicleDriveState drive;
    vg::vg_initVehicleDrive(drive, car_id, car->m_particle_begin, car->m_particle_count, particles);

    const vg::VG_Real sub_dt = vg::VG_DEFAULT_FIXED_DT_SEC / static_cast<vg::VG_Real>(vg::VG_DEFAULT_SUBSTEPS);
    vg::VG_VehicleInput gas{1.0f, 0.0f, false};
    for (int f = 0; f < 45; ++f) {
        for (vg::VG_Index s = 0; s < vg::VG_DEFAULT_SUBSTEPS; ++s) {
            vg::vg_stepVehicleDrive(drive, particles, gas, 0.0f, sub_dt);
            solver.step(particles, sub_dt, 1);
        }
    }

    vg::VG_Vec3 center_after_gas = scene.getEntityPosition(*car, particles, vg::VG_RigidBodySystem{});
    vg::VG_Real avg_vx = 0.0f;
    for (vg::VG_Index i = 0; i < car->m_particle_count; ++i) {
        avg_vx += particles.m_velocities[car->m_particle_begin + i].x;
    }
    avg_vx /= static_cast<vg::VG_Real>(car->m_particle_count);

    vg::VG_VehicleInput turn{0.8f, 1.0f, false};
    for (int f = 0; f < 30; ++f) {
        for (vg::VG_Index s = 0; s < vg::VG_DEFAULT_SUBSTEPS; ++s) {
            vg::vg_stepVehicleDrive(drive, particles, turn, 0.0f, sub_dt);
            solver.step(particles, sub_dt, 1);
        }
    }

    vg::VG_Vec3 center_after_turn = scene.getEntityPosition(*car, particles, vg::VG_RigidBodySystem{});
    bool no_nan = true;
    for (vg::VG_Size i = 0; i < particles.size(); ++i) {
        const vg::VG_Vec3 p = particles.m_positions[i];
        if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) no_nan = false;
    }

    const bool ok = no_nan && (avg_vx > 4.0f) && (center_after_gas.x > 1.0f) && (std::abs(center_after_turn.z) > 0.2f);
    if (!ok) {
        std::printf("  [diag] no_nan=%d avg_vx=%.2f x=%.2f z=%.2f\n",
            no_nan ? 1 : 0, avg_vx, center_after_gas.x, center_after_turn.z);
    }
    check(ok, "vehicle_drive_accelerates_and_steers", "(vehicle failed to accelerate, steer, or produced NaN)");
}

void testGlbAssetPbrAndArmature() {
    vg::VG_GlbAsset asset;
    const bool loaded = vg::vg_loadGlbAsset("assets/humanoid_rig.glb", asset);

    bool hierarchy_ok = false;
    if (loaded && asset.m_armature.boneCount() == 12) {
        // Pelvis (0) es raÃ­z; Spine (1) cuelga de Pelvis (0); Forearm_L (5) cuelga de UpperArm_L (4)
        hierarchy_ok =
            asset.m_armature.m_bones[0].m_name == "Pelvis" &&
            asset.m_armature.m_bones[0].m_parent_bone == -1 &&
            asset.m_armature.m_bones[1].m_name == "Spine" &&
            asset.m_armature.m_bones[1].m_parent_bone == 0 &&
            asset.m_armature.m_bones[5].m_name == "Forearm_L" &&
            asset.m_armature.m_bones[5].m_parent_bone == 4 &&
            asset.m_armature.m_bones[4].m_length_m > 0.20f;
    }

    bool materials_ok = false;
    if (loaded && asset.m_materials.size() == 2 && asset.m_images.size() == 1) {
        const auto& m0 = asset.m_materials[0];
        const auto& m1 = asset.m_materials[1];
        const auto& img0 = asset.m_images[0];
        materials_ok =
            m0.m_name == "Suit_Mat" &&
            m0.m_base_color_image == 0 &&
            std::abs(m0.m_metallic_factor - 0.25f) < 0.01f &&
            std::abs(m0.m_roughness_factor - 0.45f) < 0.01f &&
            m1.m_name == "Skin_Mat" &&
            m1.m_base_color_factor.r > 0.8f &&
            img0.m_mime_type == "image/png" &&
            img0.m_bytes.size() > 32 &&
            img0.m_bytes[0] == 0x89 && img0.m_bytes[1] == 0x50;
    }

    const bool ok =
        loaded &&
        asset.m_mesh.hasNormals() &&
        asset.m_mesh.hasUvs() &&
        asset.m_mesh.hasSkinning() &&
        asset.m_mesh.m_submeshes.size() == 2 &&
        asset.m_mesh.m_positions.size() == 12 * 24 &&
        hierarchy_ok &&
        materials_ok;
    if (!ok) {
        std::printf("  [diag] loaded=%d verts=%zu bones=%zu mats=%zu imgs=%zu sub=%zu\n",
            loaded ? 1 : 0, asset.m_mesh.m_positions.size(), asset.m_armature.boneCount(),
            asset.m_materials.size(), asset.m_images.size(), asset.m_mesh.m_submeshes.size());
    }
    check(ok, "glb_asset_pbr_and_armature", "(failed to parse PBR materials, embedded PNG, or Blender armature)");
}

void testGlbCpuSkinningDeformsMesh() {
    vg::VG_GlbAsset asset;
    if (!vg::vg_loadGlbAsset("assets/humanoid_rig.glb", asset)) {
        check(false, "glb_cpu_skinning_deforms_mesh", "(could not load humanoid_rig.glb)");
        return;
    }

    std::vector<vg::VG_Mat4> local_pose;
    std::vector<vg::VG_Mat4> global_pose;
    std::vector<vg::VG_Mat4> skin_mats;
    std::vector<vg::VG_Vec3> skinned_pos;
    std::vector<vg::VG_Vec3> skinned_nrm;

    // 1. Pose de reposo: debe coincidir exactamente con las posiciones originales
    asset.m_armature.fillRestLocalPose(local_pose);
    asset.m_armature.computeGlobalTransforms(local_pose, global_pose);
    asset.m_armature.computeSkinMatrices(global_pose, skin_mats);
    vg::vg_skinMeshCpu(asset.m_mesh, skin_mats, skinned_pos, skinned_nrm);

    vg::VG_Real max_rest_err = 0.0f;
    for (vg::VG_Size i = 0; i < asset.m_mesh.m_positions.size(); ++i) {
        max_rest_err = std::max(max_rest_err, glm::length(skinned_pos[i] - asset.m_mesh.m_positions[i]));
    }

    // 2. Rotar UpperArm_L (hueso 4) 90Â° en Z: brazo y antebrazo izquierdo deben moverse, Pelvis (0) no
    const vg::VG_Mat4 rot_arm = glm::rotate(vg::VG_Mat4(1.0f), glm::radians(90.0f), vg::VG_Vec3(0.0f, 0.0f, 1.0f));
    local_pose[4] = asset.m_armature.m_bones[4].m_rest_local_matrix * rot_arm;
    asset.m_armature.computeGlobalTransforms(local_pose, global_pose);
    asset.m_armature.computeSkinMatrices(global_pose, skin_mats);
    vg::vg_skinMeshCpu(asset.m_mesh, skin_mats, skinned_pos, skinned_nrm);

    vg::VG_Real max_pelvis_delta = 0.0f;
    vg::VG_Real max_forearm_delta = 0.0f;
    bool normals_unit = true;
    for (vg::VG_Size i = 0; i < asset.m_mesh.m_positions.size(); ++i) {
        const vg::VG_Real d = glm::length(skinned_pos[i] - asset.m_mesh.m_positions[i]);
        const vg::VG_Index j0 = asset.m_mesh.m_joint_indices[i].x;
        if (j0 == 0) max_pelvis_delta = std::max(max_pelvis_delta, d);
        if (j0 == 5) max_forearm_delta = std::max(max_forearm_delta, d);
        const vg::VG_Real nlen = glm::length(skinned_nrm[i]);
        if (!std::isfinite(nlen) || std::abs(nlen - 1.0f) > 0.01f) {
            normals_unit = false;
        }
    }

    const bool ok =
        (max_rest_err < 1e-4f) &&
        (max_pelvis_delta < 1e-4f) &&
        (max_forearm_delta > 0.35f) &&
        normals_unit;
    if (!ok) {
        std::printf("  [diag] rest_err=%.5f pelvis_d=%.5f forearm_d=%.3f normals_ok=%d\n",
            max_rest_err, max_pelvis_delta, max_forearm_delta, normals_unit ? 1 : 0);
    }
    check(ok, "glb_cpu_skinning_deforms_mesh", "(bind pose mismatch or bone rotation did not deform mesh)");
}

void testTriangleBvhRaycastAndSphereQuery() {
    vg::VG_GlbAsset level;
    const bool loaded = vg::vg_loadGlbAsset("assets/demo_arena_level.glb", level);
    vg::VG_TriangleBvh bvh;
    if (loaded) {
        bvh.build(level.m_mesh.m_positions, level.m_mesh.m_indices);
    }

    vg::VG_RaycastHit hit_plat{};
    const bool ray_plat = bvh.raycast({6.5f, 5.0f, 0.0f}, {0.0f, -1.0f, 0.0f}, 20.0f, hit_plat);

    vg::VG_RaycastHit hit_ramp{};
    const bool ray_ramp = bvh.raycast({1.5f, 5.0f, 0.0f}, {0.0f, -1.0f, 0.0f}, 20.0f, hit_ramp);

    vg::VG_RaycastHit miss{};
    const bool ray_miss = bvh.raycast({50.0f, 5.0f, 0.0f}, {0.0f, -1.0f, 0.0f}, 20.0f, miss);

    vg::VG_Index overlap_count = 0;
    bvh.querySphere({6.5f, 1.62f, 0.0f}, 0.25f, [&](vg::VG_Index, const vg::VG_BvhTriangle&) {
        ++overlap_count;
    });

    const bool ok =
        loaded &&
        !bvh.empty() &&
        bvh.nodeCount() > 1 &&
        ray_plat && std::abs(hit_plat.m_point.y - 1.6f) < 0.02f && hit_plat.m_normal.y > 0.95f &&
        ray_ramp && hit_ramp.m_point.y > 0.5f && hit_ramp.m_point.y < 1.2f && hit_ramp.m_normal.y > 0.7f &&
        !ray_miss &&
        overlap_count > 0;
    if (!ok) {
        std::printf("  [diag] loaded=%d tris=%zu nodes=%zu plat_y=%.2f ramp_y=%.2f ov=%u\n",
            loaded ? 1 : 0, bvh.triangleCount(), bvh.nodeCount(), hit_plat.m_point.y, hit_ramp.m_point.y, overlap_count);
    }
    check(ok, "triangle_bvh_raycast_and_sphere_query", "(BVH build, raycast, or sphere overlap failed)");
}

void testStaticLevelBvhParticleAndRigidCollision() {
    vg::VG_GlbAsset level;
    if (!vg::vg_loadGlbAsset("assets/demo_arena_level.glb", level)) {
        check(false, "static_level_bvh_particle_and_rigid_collision", "(could not load demo_arena_level.glb)");
        return;
    }

    vg::VG_TriangleBvh bvh;
    bvh.build(level.m_mesh.m_positions, level.m_mesh.m_indices);

    // PartÃ­cula cayendo sobre la plataforma elevada (y = 1.6 m)
    vg::VG_ParticleSystem particles;
    const vg::VG_Index p_idx = particles.addParticle({6.5f, 2.4f, 0.0f}, 1.0f);
    vg::VG_XpbdSolver solver;
    solver.m_enable_sphere_collisions = false;
    solver.m_particle_radius_m = 0.08f;
    solver.m_static_level_bvh = &bvh;

    // Caja rÃ­gida cayendo sobre la plataforma elevada (y = 1.6 m, half_extents.y = 0.3 -> reposo en y ~ 1.9 m)
    vg::VG_RigidBodySystem rigids;
    const vg::VG_Index r_idx = rigids.addBox({6.5f, 2.5f, 1.4f}, {0.3f, 0.3f, 0.3f}, 5.0f);

    const vg::VG_Real sub_dt = vg::VG_DEFAULT_FIXED_DT_SEC / static_cast<vg::VG_Real>(vg::VG_DEFAULT_SUBSTEPS);
    for (int f = 0; f < 90; ++f) {
        solver.step(particles, vg::VG_DEFAULT_FIXED_DT_SEC, vg::VG_DEFAULT_SUBSTEPS);
        for (vg::VG_Index s = 0; s < vg::VG_DEFAULT_SUBSTEPS; ++s) {
            vg::vg_stepRigidBodies(rigids, {0.0f, -9.81f, 0.0f}, 0.0f, sub_dt, 1);
            vg::vg_solveRigidBodiesVsStaticBvh(rigids, bvh);
        }
    }

    const vg::VG_Real py = particles.m_positions[p_idx].y;
    const vg::VG_Real ry = rigids.m_positions[r_idx].y;
    const bool finite_ok = std::isfinite(py) && std::isfinite(ry);
    const bool ok = finite_ok && (py > 1.55f && py < 1.85f) && (ry > 1.75f && ry < 2.15f);
    if (!ok) {
        std::printf("  [diag] particle_y=%.3f rigid_y=%.3f\n", py, ry);
    }
    check(ok, "static_level_bvh_particle_and_rigid_collision", "(particle or rigid box fell through elevated BVH platform)");
}

void testCameraTrackSplineAndRoundtrip() {
    vg::VG_CameraTrack track;
    track.addKeyframe({0.0f, { 8.0f, 3.0f,  0.0f}, {0.0f, 1.0f, 0.0f}, 45.0f,  0.0f});
    track.addKeyframe({2.0f, { 0.0f, 4.0f,  8.0f}, {0.0f, 1.2f, 0.0f}, 38.0f,  5.0f});
    track.addKeyframe({4.0f, {-8.0f, 3.0f,  0.0f}, {0.0f, 1.0f, 0.0f}, 50.0f, -5.0f});
    track.addKeyframe({6.0f, { 0.0f, 2.5f, -8.0f}, {0.0f, 1.0f, 0.0f}, 45.0f,  0.0f});

    vg::VG_CameraSample s0{}, s_mid{}, s_end{};
    const bool e0 = track.evaluate(0.0f, s0);
    const bool em = track.evaluate(3.0f, s_mid);
    const bool ee = track.evaluate(6.0f, s_end);

    const bool endpoints_ok =
        e0 && em && ee &&
        glm::length(s0.m_position - vg::VG_Vec3(8.0f, 3.0f, 0.0f)) < 1e-4f &&
        glm::length(s_end.m_position - vg::VG_Vec3(0.0f, 2.5f, -8.0f)) < 1e-4f &&
        std::abs(s_mid.m_fov_deg - 44.0f) < 0.5f &&
        std::abs(glm::length(s_mid.m_up) - 1.0f) < 1e-4f;

    const std::string tmp_path = "build/test_cam_track.json";
    const bool saved = vg::vg_saveCameraTrackJson(tmp_path, track);
    vg::VG_CameraTrack loaded;
    const bool loaded_ok = saved && vg::vg_loadCameraTrackJson(tmp_path, loaded);
    std::error_code ec;
    std::filesystem::remove(tmp_path, ec);

    vg::VG_CameraSample s_mid2{};
    const bool em2 = loaded_ok && loaded.evaluate(3.0f, s_mid2);
    const bool roundtrip_ok =
        em2 &&
        loaded.keyframeCount() == 4 &&
        glm::length(s_mid2.m_position - s_mid.m_position) < 1e-2f &&
        std::abs(s_mid2.m_fov_deg - s_mid.m_fov_deg) < 1e-2f;

    check(endpoints_ok && roundtrip_ok, "camera_track_spline_and_roundtrip", "(spline evaluation or JSON roundtrip failed)");
}

void testJointPivotAndLigamentTension() {
    vg::VG_RigidBodySystem bodies;
    bodies.reserve(4);
    const vg::VG_Index b_fixed = bodies.addBox({0.0f, 3.0f, 0.0f}, {0.15f, 0.25f, 0.15f}, 0.0f);
    const vg::VG_Index b_limb = bodies.addBox({0.0f, 2.4f, 0.0f}, {0.08f, 0.25f, 0.08f}, 3.0f);
    bodies.m_no_collide_group[b_fixed] = 1;
    bodies.m_no_collide_group[b_limb] = 1;
    bodies.m_linear_velocities[b_limb] = {4.5f, 0.0f, 0.0f}; // Impulso lateral para forzar swing

    vg::VG_BiomechSystem biomech;
    vg::VG_JointConstraint j{};
    j.m_body_a = b_fixed;
    j.m_body_b = b_limb;
    j.m_type = vg::VG_JointType::ConeTwist;
    j.m_local_anchor_a = {0.0f, -0.25f, 0.0f};
    j.m_local_anchor_b = {0.0f,  0.25f, 0.0f};
    j.m_local_axis_a = {0.0f, -1.0f, 0.0f};
    j.m_local_axis_b = {0.0f, -1.0f, 0.0f};
    j.m_swing_limit_rad = 0.65f; // ~37 deg mÃ¡x
    j.m_ang_compliance = 0.00005f;
    biomech.m_joints.push_back(j);

    vg::VG_LigamentConstraint lig{};
    lig.m_body_a = b_fixed;
    lig.m_body_b = b_limb;
    lig.m_local_anchor_a = {-0.08f, -0.20f, 0.0f};
    lig.m_local_anchor_b = {-0.08f,  0.20f, 0.0f};
    lig.m_rest_length_m = 0.20f;
    lig.m_max_length_m = 0.22f;
    lig.m_compliance = 0.00005f;
    lig.m_tear_strain = 2.0f;
    biomech.m_ligaments.push_back(lig);

    vg::VG_Real max_pivot_err = 0.0f;
    vg::VG_Real max_swing_rad = 0.0f;
    for (int f = 0; f < 90; ++f) {
        vg::vg_stepRigidBodiesWithConstraints(
            bodies, {0.0f, -9.81f, 0.0f}, 0.0f,
            vg::VG_DEFAULT_FIXED_DT_SEC, vg::VG_DEFAULT_SUBSTEPS,
            [&](vg::VG_RigidBodySystem& rb, vg::VG_Real h) {
                biomech.solve(rb, h);
            }
        );
        const vg::VG_Vec3 pa = bodies.m_positions[b_fixed] + bodies.m_orientations[b_fixed] * j.m_local_anchor_a;
        const vg::VG_Vec3 pb = bodies.m_positions[b_limb] + bodies.m_orientations[b_limb] * j.m_local_anchor_b;
        max_pivot_err = std::max(max_pivot_err, glm::length(pa - pb));
        const vg::VG_Vec3 ax_a = bodies.m_orientations[b_fixed] * j.m_local_axis_a;
        const vg::VG_Vec3 ax_b = bodies.m_orientations[b_limb] * j.m_local_axis_b;
        max_swing_rad = std::max(max_swing_rad, std::acos(std::clamp(glm::dot(ax_a, ax_b), -1.0f, 1.0f)));
    }

    const bool ok =
        std::isfinite(bodies.m_positions[b_limb].x) &&
        max_pivot_err < 0.03f &&
        max_swing_rad < (j.m_swing_limit_rad + 0.18f);
    if (!ok) {
        std::printf("  [diag] max_pivot_err=%.4f max_swing_rad=%.3f (limit=%.3f)\n",
            max_pivot_err, max_swing_rad, j.m_swing_limit_rad);
    }
    check(ok, "joint_pivot_and_ligament_tension", "(joint separated or exceeded angular cone limit)");
}

void testHumanoidArmatureRagdollStabilityAndSkinning() {
    vg::VG_GlbAsset asset;
    if (!vg::vg_loadGlbAsset("assets/humanoid_rig.glb", asset)) {
        check(false, "humanoid_armature_ragdoll_stability", "(could not load humanoid_rig.glb)");
        return;
    }

    vg::VG_RigidBodySystem bodies;
    bodies.reserve(32);
    vg::VG_BiomechSystem biomech;
    vg::VG_BiomechRigBinding binding;
    const bool built = vg::vg_buildBiomechRigFromArmature(
        asset.m_armature, bodies, biomech, binding, {0.0f, 0.8f, 0.0f}, 1
    );

    // Verificar pose inicial exacta en skinning (error ~0 en t=0)
    std::vector<vg::VG_Mat4> global_pose;
    std::vector<vg::VG_Mat4> skin_mats;
    std::vector<vg::VG_Vec3> skinned_pos;
    std::vector<vg::VG_Vec3> skinned_nrm;
    binding.syncGlobalPoseFromRigids(bodies, global_pose);
    asset.m_armature.computeSkinMatrices(global_pose, skin_mats);
    vg::vg_skinMeshCpu(asset.m_mesh, skin_mats, skinned_pos, skinned_nrm);

    vg::VG_Real max_init_err = 0.0f;
    for (vg::VG_Size i = 0; i < asset.m_mesh.m_positions.size(); ++i) {
        const vg::VG_Vec3 expected = asset.m_mesh.m_positions[i] + vg::VG_Vec3(0.0f, 0.8f, 0.0f);
        max_init_err = std::max(max_init_err, glm::length(skinned_pos[i] - expected));
    }

    // Dar un leve empujÃ³n lateral en el pecho y simular 120 frames de caÃ­da sobre el suelo
    if (binding.m_bone_to_rigid.size() > 2) {
        bodies.m_linear_velocities[binding.m_bone_to_rigid[2]] = {1.5f, 0.0f, 0.8f};
    }

    for (int f = 0; f < 120; ++f) {
        vg::vg_stepRigidBodiesWithConstraints(
            bodies, {0.0f, -9.81f, 0.0f}, 0.0f,
            vg::VG_DEFAULT_FIXED_DT_SEC, vg::VG_DEFAULT_SUBSTEPS,
            [&](vg::VG_RigidBodySystem& rb, vg::VG_Real h) {
                biomech.solve(rb, h);
            }
        );
    }

    binding.syncGlobalPoseFromRigids(bodies, global_pose);
    asset.m_armature.computeSkinMatrices(global_pose, skin_mats);
    vg::vg_skinMeshCpu(asset.m_mesh, skin_mats, skinned_pos, skinned_nrm);

    bool all_finite = true;
    for (vg::VG_Size b = 0; b < bodies.size(); ++b) {
        const vg::VG_Vec3 p = bodies.m_positions[b];
        if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) all_finite = false;
    }
    for (const vg::VG_Vec3& v : skinned_pos) {
        if (!std::isfinite(v.x) || !std::isfinite(v.y) || !std::isfinite(v.z)) all_finite = false;
    }

    vg::VG_Real max_joint_sep = 0.0f;
    for (const vg::VG_JointConstraint& j : biomech.m_joints) {
        const vg::VG_Vec3 pa = bodies.m_positions[j.m_body_a] + bodies.m_orientations[j.m_body_a] * j.m_local_anchor_a;
        const vg::VG_Vec3 pb = bodies.m_positions[j.m_body_b] + bodies.m_orientations[j.m_body_b] * j.m_local_anchor_b;
        max_joint_sep = std::max(max_joint_sep, glm::length(pa - pb));
    }

    const vg::VG_Real pelvis_y = bodies.m_positions[binding.m_bone_to_rigid[0]].y;
    const bool ok =
        built &&
        bodies.size() == 12 &&
        biomech.m_joints.size() == 11 &&
        biomech.m_ligaments.size() == 22 &&
        biomech.m_muscles.size() == 22 &&
        max_init_err < 1e-3f &&
        all_finite &&
        max_joint_sep < 0.04f &&
        pelvis_y > 0.02f && pelvis_y < 1.25f;
    if (!ok) {
        std::printf("  [diag] built=%d muscles=%zu init_err=%.5f finite=%d max_sep=%.4f pelvis_y=%.3f\n",
            built ? 1 : 0, biomech.m_muscles.size(), max_init_err, all_finite ? 1 : 0, max_joint_sep, pelvis_y);
    }
    check(ok, "humanoid_armature_ragdoll_stability", "(ragdoll NaN, exploded joints, or skinning mismatch)");
}

void testActiveMuscleContractsAndGeneratesTorque() {
    vg::VG_RigidBodySystem bodies;
    bodies.reserve(4);
    // HÃºmero fijo vertical + antebrazo colgando hacia abajo (en reposo en y=2.15)
    const vg::VG_Index upper = bodies.addBox({0.0f, 2.75f, 0.0f}, {0.06f, 0.25f, 0.06f}, 0.0f);
    const vg::VG_Index forearm = bodies.addBox({0.0f, 2.25f, 0.0f}, {0.05f, 0.25f, 0.05f}, 1.8f);
    bodies.m_no_collide_group[upper] = 2;
    bodies.m_no_collide_group[forearm] = 2;

    vg::VG_BiomechSystem biomech;
    vg::VG_JointConstraint elbow{};
    elbow.m_body_a = upper;
    elbow.m_body_b = forearm;
    elbow.m_type = vg::VG_JointType::Hinge;
    elbow.m_local_anchor_a = {0.0f, -0.25f, 0.0f};
    elbow.m_local_anchor_b = {0.0f,  0.25f, 0.0f};
    elbow.m_local_axis_a = {0.0f, -1.0f, 0.0f};
    elbow.m_local_axis_b = {0.0f, -1.0f, 0.0f};
    // Regla de la mano derecha: flexiÃ³n hacia +Z desde (0,-1,0) rota alrededor de -X
    elbow.m_local_ortho_a = {-1.0f, 0.0f, 0.0f};
    elbow.m_local_ortho_b = {-1.0f, 0.0f, 0.0f};
    elbow.m_hinge_min_rad = -0.05f;
    elbow.m_hinge_max_rad = 2.35f;
    biomech.m_joints.push_back(elbow);

    // BÃ­ceps anterior (z = +0.07) que al contraerse flexiona el codo y eleva el antebrazo contra la gravedad
    vg::VG_MuscleFiberConstraint biceps{};
    biceps.m_name = "Biceps_Test";
    biceps.m_body_a = upper;
    biceps.m_body_b = forearm;
    biceps.m_local_origin_a = {0.0f, -0.05f, 0.07f};
    biceps.m_local_insert_b = {0.0f,  0.10f, 0.07f};
    biceps.m_rest_length_m = 0.35f;
    biceps.m_max_contraction = 0.50f;
    biceps.m_activation = 1.0f;
    biceps.m_peak_compliance = 0.00012f;
    biomech.m_muscles.push_back(biceps);

    const vg::VG_Real initial_tip_y = 2.0f;
    for (int f = 0; f < 60; ++f) {
        vg::vg_stepRigidBodiesWithConstraints(
            bodies, {0.0f, -9.81f, 0.0f}, 0.0f,
            vg::VG_DEFAULT_FIXED_DT_SEC, vg::VG_DEFAULT_SUBSTEPS,
            [&](vg::VG_RigidBodySystem& rb, vg::VG_Real h) {
                biomech.solve(rb, h);
            }
        );
    }

    const vg::VG_Vec3 tip_w = bodies.m_positions[forearm] + bodies.m_orientations[forearm] * vg::VG_Vec3(0.0f, -0.25f, 0.0f);
    const vg::VG_Vec3 pa = bodies.m_positions[upper] + bodies.m_orientations[upper] * elbow.m_local_anchor_a;
    const vg::VG_Vec3 pb = bodies.m_positions[forearm] + bodies.m_orientations[forearm] * elbow.m_local_anchor_b;
    const vg::VG_Real pivot_err = glm::length(pa - pb);
    const vg::VG_Real lifted_m = tip_w.y - initial_tip_y;

    const bool ok =
        std::isfinite(tip_w.y) &&
        pivot_err < 0.025f &&
        lifted_m > 0.12f &&
        tip_w.z > 0.15f &&
        biomech.m_muscles[0].m_current_tension > 0.1f;
    if (!ok) {
        std::printf("  [diag] tip=(%.3f, %.3f, %.3f) lifted=%.3f pivot_err=%.4f tension=%.3f\n",
            tip_w.x, tip_w.y, tip_w.z, lifted_m, pivot_err, biomech.m_muscles[0].m_current_tension);
    }
    check(ok, "active_muscle_contracts_and_generates_torque", "(muscle failed to lift forearm against gravity)");
}

void testFleshLayerInertiaAndGroundCompression() {
    vg::VG_GlbAsset asset;
    if (!vg::vg_loadGlbAsset("assets/humanoid_rig.glb", asset)) {
        check(false, "flesh_layer_inertia_and_ground_compression", "(could not load humanoid_rig.glb)");
        return;
    }

    vg::VG_FleshLayer flesh;
    flesh.initFromMesh(asset.m_mesh, asset.m_armature, asset.m_mesh.m_positions);

    // 1. Verificar compresiÃ³n contra el suelo al presionar el personaje 2.5 cm bajo y = 0
    std::vector<vg::VG_Vec3> lowered = asset.m_mesh.m_positions;
    for (vg::VG_Vec3& v : lowered) v.y -= 0.025f;

    std::vector<vg::VG_Vec3> out_pos;
    for (int f = 0; f < 30; ++f) {
        flesh.step(lowered, asset.m_mesh.m_normals, vg::VG_DEFAULT_FIXED_DT_SEC, 0.0f, nullptr, 0.8f, out_pos);
    }

    bool all_finite = true;
    vg::VG_Real min_y = 1e9f;
    vg::VG_Real max_dev = 0.0f;
    for (vg::VG_Size i = 0; i < out_pos.size(); ++i) {
        const vg::VG_Vec3& p = out_pos[i];
        if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) all_finite = false;
        min_y = std::min(min_y, p.y);
        if (lowered[i].y > 0.2f) {
            max_dev = std::max(max_dev, glm::length(p - lowered[i]));
        }
    }

    const bool ok =
        all_finite &&
        out_pos.size() == asset.m_mesh.m_positions.size() &&
        min_y >= 0.0f && // Comprimido limpiamente sobre el plano y = 0
        max_dev > 0.002f && max_dev < 0.06f; // Abultamiento muscular visible y acotado
    if (!ok) {
        std::printf("  [diag] finite=%d min_y=%.4f max_dev=%.4f\n", all_finite ? 1 : 0, min_y, max_dev);
    }
    check(ok, "flesh_layer_inertia_and_ground_compression", "(flesh NaN, no bulge, or failed ground compression)");
}

void testAnatomicalHumanFullRig() {
    vg::VG_GlbAsset asset;
    if (!vg::vg_loadGlbAsset("assets/anatomical_human.glb", asset)) {
        check(false, "anatomical_human_full_rig", "(could not load assets/anatomical_human.glb)");
        return;
    }

    vg::VG_RigidBodySystem bodies;
    bodies.reserve(32);
    vg::VG_BiomechSystem biomech;
    vg::VG_BiomechRigBinding binding;
    const bool built = vg::vg_buildBiomechRigFromArmature(
        asset.m_armature, bodies, biomech, binding, {0.0f, 0.02f, 0.0f}, 3
    );

    // Activar flexiÃ³n de bÃ­ceps + core brace y simular 60 frames
    biomech.setMuscleActivationByKeyword("biceps", 0.85f);
    biomech.setMuscleActivationByKeyword("abdominals", 0.6f);
    biomech.setMuscleActivationByKeyword("erector", 0.6f);

    for (int f = 0; f < 60; ++f) {
        vg::vg_stepRigidBodiesWithConstraints(
            bodies, {0.0f, -9.81f, 0.0f}, 0.0f,
            vg::VG_DEFAULT_FIXED_DT_SEC, vg::VG_DEFAULT_SUBSTEPS,
            [&](vg::VG_RigidBodySystem& rb, vg::VG_Real h) {
                biomech.solve(rb, h);
            }
        );
    }

    std::vector<vg::VG_Mat4> global_pose;
    std::vector<vg::VG_Mat4> skin_mats;
    std::vector<vg::VG_Vec3> skinned_pos;
    std::vector<vg::VG_Vec3> skinned_nrm;
    binding.syncGlobalPoseFromRigids(bodies, global_pose);
    asset.m_armature.computeSkinMatrices(global_pose, skin_mats);
    vg::vg_skinMeshCpu(asset.m_mesh, skin_mats, skinned_pos, skinned_nrm);

    bool all_finite = true;
    for (const vg::VG_Vec3& v : skinned_pos) {
        if (!std::isfinite(v.x) || !std::isfinite(v.y) || !std::isfinite(v.z)) all_finite = false;
    }

    vg::VG_Real max_sep = 0.0f;
    for (const vg::VG_JointConstraint& j : biomech.m_joints) {
        const vg::VG_Vec3 pa = bodies.m_positions[j.m_body_a] + bodies.m_orientations[j.m_body_a] * j.m_local_anchor_a;
        const vg::VG_Vec3 pb = bodies.m_positions[j.m_body_b] + bodies.m_orientations[j.m_body_b] * j.m_local_anchor_b;
        max_sep = std::max(max_sep, glm::length(pa - pb));
    }

    const bool ok =
        built &&
        asset.m_mesh.m_submeshes.size() == 4 &&
        asset.m_materials.size() == 4 &&
        asset.m_mesh.m_positions.size() > 5000 &&
        bodies.size() == 17 &&
        biomech.m_joints.size() == 16 &&
        biomech.m_ligaments.size() == 32 &&
        biomech.m_tendons.size() >= 11 &&
        biomech.m_muscles.size() == 32 &&
        all_finite &&
        max_sep < 0.045f;
    if (!ok) {
        std::printf("  [diag] built=%d b=%zu j=%zu lig=%zu ten=%zu mus=%zu fin=%d sep=%.4f\n",
            built ? 1 : 0, bodies.size(), biomech.m_joints.size(), biomech.m_ligaments.size(),
            biomech.m_tendons.size(), biomech.m_muscles.size(), all_finite ? 1 : 0, max_sep);
    }
    check(ok, "anatomical_human_full_rig", "(failed to build/simulate 17-bone anatomical human with tendons & muscles)");
}

void testAnatomicalRagdollSettlesWithoutSliding() {
    vg::VG_GlbAsset asset;
    if (!vg::vg_loadGlbAsset("assets/anatomical_human.glb", asset)) {
        check(false, "anatomical_ragdoll_settles_without_sliding", "(could not load anatomical_human.glb)");
        return;
    }

    vg::VG_RigidBodySystem bodies;
    bodies.reserve(32);
    vg::VG_BiomechSystem biomech;
    vg::VG_BiomechRigBinding binding;
    vg::vg_buildBiomechRigFromArmature(asset.m_armature, bodies, biomech, binding, {0.0f, 0.05f, 0.0f}, 1);

    // EmpujÃ³n inicial en el pecho para provocar caÃ­da con velocidad horizontal
    if (binding.m_bone_to_rigid.size() > 2) {
        bodies.m_linear_velocities[binding.m_bone_to_rigid[2]] += vg::VG_Vec3(2.2f, 0.0f, 1.1f);
    }

    auto stepFrames = [&](int frames) {
        for (int f = 0; f < frames; ++f) {
            vg::vg_stepRigidBodiesWithConstraints(
                bodies, {0.0f, -9.81f, 0.0f}, 0.0f,
                vg::VG_DEFAULT_FIXED_DT_SEC, vg::VG_DEFAULT_SUBSTEPS,
                [&](vg::VG_RigidBodySystem& rb, vg::VG_Real h) {
                    biomech.solve(rb, h);
                }
            );
        }
    };

    // 3 segundos para caer y frenarse
    stepFrames(180);
    const vg::VG_Vec3 pelvis_at_3s = bodies.m_positions[binding.m_bone_to_rigid[0]];

    // Otros 3 segundos: no debe seguir deslizÃ¡ndose por el suelo
    stepFrames(180);
    const vg::VG_Vec3 pelvis_at_6s = bodies.m_positions[binding.m_bone_to_rigid[0]];
    const vg::VG_Real slide_xz = glm::length(vg::VG_Vec2(pelvis_at_6s.x - pelvis_at_3s.x, pelvis_at_6s.z - pelvis_at_3s.z));

    vg::VG_Real avg_horiz_speed = 0.0f;
    for (vg::VG_Size b = 0; b < bodies.size(); ++b) {
        const vg::VG_Vec3 v = bodies.m_linear_velocities[b];
        avg_horiz_speed += std::hypot(v.x, v.z);
    }
    avg_horiz_speed /= static_cast<vg::VG_Real>(std::max<vg::VG_Size>(1, bodies.size()));

    const bool ok = (slide_xz < 0.04f) && (avg_horiz_speed < 0.03f);
    if (!ok) {
        std::printf("  [diag] slide_xz_3s_to_6s=%.4fm avg_horiz_speed=%.4fm/s\n", slide_xz, avg_horiz_speed);
    }
    check(ok, "anatomical_ragdoll_settles_without_sliding", "(ragdoll kept sliding indefinitely on ground)");
}

void testActiveRagdollStandsUpright() {
    vg::VG_GlbAsset asset;
    if (!vg::vg_loadGlbAsset("assets/anatomical_human.glb", asset)) {
        check(false, "active_ragdoll_stands_upright", "(could not load anatomical_human.glb)");
        return;
    }

    vg::VG_RigidBodySystem bodies;
    bodies.reserve(32);
    vg::VG_BiomechSystem biomech;
    vg::VG_BiomechRigBinding binding;
    vg::vg_buildBiomechRigFromArmature(asset.m_armature, bodies, biomech, binding, {0.0f, 0.02f, 0.0f}, 1);

    vg::VG_ActiveRagdollController ctrl;
    const bool init_ok = ctrl.init(bodies, binding);
    ctrl.m_behavior = vg::VG_RagdollBehavior::StandBalance;

    const vg::VG_Real sub_dt = vg::VG_DEFAULT_FIXED_DT_SEC / static_cast<vg::VG_Real>(vg::VG_DEFAULT_SUBSTEPS);
    for (int f = 0; f < 120; ++f) {
        for (vg::VG_Index s = 0; s < vg::VG_DEFAULT_SUBSTEPS; ++s) {
            ctrl.step(bodies, biomech, binding, 0.0f, nullptr, sub_dt);
            vg::vg_stepRigidBodiesWithConstraints(
                bodies, {0.0f, -9.81f, 0.0f}, 0.0f, sub_dt, 1,
                [&](vg::VG_RigidBodySystem& rb, vg::VG_Real h) {
                    ctrl.solvePoseMotorsXPBD(rb, binding, h);
                    biomech.solve(rb, h);
                }
            );
        }
    }

    const vg::VG_Real pelvis_y = bodies.m_positions[binding.m_bone_to_rigid[static_cast<vg::VG_Size>(ctrl.m_pelvis_bone)]].y;
    const vg::VG_Real head_y = bodies.m_positions[binding.m_bone_to_rigid[static_cast<vg::VG_Size>(ctrl.m_head_bone)]].y;
    const vg::VG_Real chest_up_y = (bodies.m_orientations[binding.m_bone_to_rigid[static_cast<vg::VG_Size>(ctrl.m_chest_bone)]] * vg::VG_Vec3(0.0f, 1.0f, 0.0f)).y;

    vg::VG_Real max_sep = 0.0f;
    for (const vg::VG_JointConstraint& j : biomech.m_joints) {
        const vg::VG_Vec3 pa = bodies.m_positions[j.m_body_a] + bodies.m_orientations[j.m_body_a] * j.m_local_anchor_a;
        const vg::VG_Vec3 pb = bodies.m_positions[j.m_body_b] + bodies.m_orientations[j.m_body_b] * j.m_local_anchor_b;
        max_sep = std::max(max_sep, glm::length(pa - pb));
    }

    const bool ok =
        init_ok &&
        std::isfinite(pelvis_y) &&
        pelvis_y > 0.78f &&
        head_y > 1.42f &&
        chest_up_y > 0.82f &&
        max_sep < 0.045f;
    if (!ok) {
        std::printf("  [diag] pelvis_y=%.3f head_y=%.3f chest_up=%.3f sep=%.4f bal=%.2f\n",
            pelvis_y, head_y, chest_up_y, max_sep, ctrl.m_balance_health);
    }
    check(ok, "active_ragdoll_stands_upright", "(active ragdoll collapsed or separated joints)");
}

void testActiveRagdollWalksAndTimelineImpulse() {
    vg::VG_GlbAsset asset;
    if (!vg::vg_loadGlbAsset("assets/anatomical_human.glb", asset)) {
        check(false, "active_ragdoll_walks_and_timeline_impulse", "(could not load anatomical_human.glb)");
        return;
    }

    vg::VG_RigidBodySystem bodies;
    bodies.reserve(32);
    vg::VG_BiomechSystem biomech;
    vg::VG_BiomechRigBinding binding;
    vg::vg_buildBiomechRigFromArmature(asset.m_armature, bodies, biomech, binding, {0.0f, 0.02f, 0.0f}, 1);

    vg::VG_ActiveRagdollController ctrl;
    ctrl.init(bodies, binding);
    ctrl.m_behavior = vg::VG_RagdollBehavior::StandBalance;
    ctrl.m_walk_speed_mps = 1.25f;

    vg::VG_TimelineEventTrack track;
    track.addEvent({0.0f, vg::VG_TimelineEventType::RagdollBehavior, vg::VG_Vec3(0.0f), vg::VG_RagdollBehavior::WalkCycle, 0});
    track.addEvent({1.5f, vg::VG_TimelineEventType::RagdollChestImpulse, vg::VG_Vec3(4.5f, 0.2f, 0.0f), vg::VG_RagdollBehavior::ImpactBrace, 0});

    vg::VG_Vec3 gravity{0.0f, -9.81f, 0.0f};
    const vg::VG_Real sub_dt = vg::VG_DEFAULT_FIXED_DT_SEC / static_cast<vg::VG_Real>(vg::VG_DEFAULT_SUBSTEPS);
    vg::VG_Real sim_t = 0.0f;

    auto stepN = [&](int frames) {
        for (int f = 0; f < frames; ++f) {
            track.evaluate(sim_t, bodies, binding, ctrl, gravity);
            for (vg::VG_Index s = 0; s < vg::VG_DEFAULT_SUBSTEPS; ++s) {
                ctrl.step(bodies, biomech, binding, 0.0f, nullptr, sub_dt);
                vg::vg_stepRigidBodiesWithConstraints(
                    bodies, gravity, 0.0f, sub_dt, 1,
                    [&](vg::VG_RigidBodySystem& rb, vg::VG_Real h) {
                        ctrl.solvePoseMotorsXPBD(rb, binding, h);
                        biomech.solve(rb, h);
                    }
                );
            }
            sim_t += vg::VG_DEFAULT_FIXED_DT_SEC;
        }
    };

    stepN(90); // 1.5 s caminando
    const vg::VG_Vec3 pelvis_walk = bodies.m_positions[binding.m_bone_to_rigid[static_cast<vg::VG_Size>(ctrl.m_pelvis_bone)]];
    const vg::VG_Vec3 chest_walk = bodies.m_positions[binding.m_bone_to_rigid[static_cast<vg::VG_Size>(ctrl.m_chest_bone)]];

    stepN(30); // +0.5 s tras el impacto programado en t=1.5 s
    const vg::VG_Vec3 pelvis_hit = bodies.m_positions[binding.m_bone_to_rigid[static_cast<vg::VG_Size>(ctrl.m_pelvis_bone)]];
    const vg::VG_Vec3 chest_hit = bodies.m_positions[binding.m_bone_to_rigid[static_cast<vg::VG_Size>(ctrl.m_chest_bone)]];

    const bool events_fired = (track.m_events[0].m_fired != 0) && (track.m_events[1].m_fired != 0);
    const bool walked_ok = (pelvis_walk.z > 0.45f) && (pelvis_walk.y > 0.72f);
    // Con fricciÃ³n de Coulomb realista y pelvis relajada durante bracing, el pecho absorbe el mayor desplazamiento lateral
    const bool reacted_ok = std::isfinite(pelvis_hit.x) && std::isfinite(chest_hit.x) &&
        ((pelvis_hit.x - pelvis_walk.x) > 0.075f) && ((chest_hit.x - chest_walk.x) > 0.14f);

    const bool ok = events_fired && walked_ok && reacted_ok;
    if (!ok) {
        std::printf("  [diag] fired=%d walk=(%.3f, %.3f, %.3f) hit=(%.3f, %.3f, %.3f) d_chest_x=%.3f\n",
            events_fired ? 1 : 0, pelvis_walk.x, pelvis_walk.y, pelvis_walk.z,
            pelvis_hit.x, pelvis_hit.y, pelvis_hit.z, chest_hit.x - chest_walk.x);
    }
    check(ok, "active_ragdoll_walks_and_timeline_impulse", "(walk progression or scheduled timeline impulse failed)");
}

void testActiveRagdollCleanBipedalGait() {
    vg::VG_GlbAsset asset;
    if (!vg::vg_loadGlbAsset("assets/anatomical_human.glb", asset)) {
        check(false, "active_ragdoll_clean_bipedal_gait", "(could not load anatomical_human.glb)");
        return;
    }

    vg::VG_RigidBodySystem bodies;
    bodies.reserve(32);
    vg::VG_BiomechSystem biomech;
    vg::VG_BiomechRigBinding binding;
    vg::vg_buildBiomechRigFromArmature(asset.m_armature, bodies, biomech, binding, {0.0f, 0.02f, 0.0f}, 1);

    vg::VG_ActiveRagdollController ctrl;
    ctrl.init(bodies, binding);
    ctrl.m_behavior = vg::VG_RagdollBehavior::WalkCycle;
    ctrl.m_walk_speed_mps = 1.25f;

    const vg::VG_Index rb_pelvis = binding.m_bone_to_rigid[static_cast<vg::VG_Size>(ctrl.m_pelvis_bone)];
    const vg::VG_Index rb_chest  = binding.m_bone_to_rigid[static_cast<vg::VG_Size>(ctrl.m_chest_bone)];
    const vg::VG_Index rb_fl     = binding.m_bone_to_rigid[static_cast<vg::VG_Size>(ctrl.m_foot_l_bone)];
    const vg::VG_Index rb_fr     = binding.m_bone_to_rigid[static_cast<vg::VG_Size>(ctrl.m_foot_r_bone)];

    vg::VG_Real min_chest_up = 1.0f;
    vg::VG_Real min_pelvis_y = 10.0f;
    vg::VG_Real max_pelvis_y = -10.0f;
    vg::VG_Real max_fl_y = 0.0f, min_fl_y = 10.0f;
    vg::VG_Real max_fr_y = 0.0f, min_fr_y = 10.0f;
    vg::VG_Real max_joint_sep = 0.0f;

    const vg::VG_Real sub_dt = vg::VG_DEFAULT_FIXED_DT_SEC / static_cast<vg::VG_Real>(vg::VG_DEFAULT_SUBSTEPS);
    for (int f = 0; f < 180; ++f) {
        for (vg::VG_Index s = 0; s < vg::VG_DEFAULT_SUBSTEPS; ++s) {
            ctrl.step(bodies, biomech, binding, 0.0f, nullptr, sub_dt);
            vg::vg_stepRigidBodiesWithConstraints(
                bodies, {0.0f, -9.81f, 0.0f}, 0.0f, sub_dt, 1,
                [&](vg::VG_RigidBodySystem& rb, vg::VG_Real h) {
                    ctrl.solvePoseMotorsXPBD(rb, binding, h);
                    biomech.solve(rb, h);
                }
            );
        }
        if (f >= 20) {
            const vg::VG_Real cy = (bodies.m_orientations[rb_chest] * vg::VG_Vec3(0.0f, 1.0f, 0.0f)).y;
            min_chest_up = std::min(min_chest_up, cy);
            min_pelvis_y = std::min(min_pelvis_y, bodies.m_positions[rb_pelvis].y);
            max_pelvis_y = std::max(max_pelvis_y, bodies.m_positions[rb_pelvis].y);
            max_fl_y = std::max(max_fl_y, bodies.m_positions[rb_fl].y);
            min_fl_y = std::min(min_fl_y, bodies.m_positions[rb_fl].y);
            max_fr_y = std::max(max_fr_y, bodies.m_positions[rb_fr].y);
            min_fr_y = std::min(min_fr_y, bodies.m_positions[rb_fr].y);
        }
        for (const vg::VG_JointConstraint& j : biomech.m_joints) {
            const vg::VG_Vec3 pa = bodies.m_positions[j.m_body_a] + bodies.m_orientations[j.m_body_a] * j.m_local_anchor_a;
            const vg::VG_Vec3 pb = bodies.m_positions[j.m_body_b] + bodies.m_orientations[j.m_body_b] * j.m_local_anchor_b;
            max_joint_sep = std::max(max_joint_sep, glm::length(pa - pb));
        }
    }

    const vg::VG_Vec3 final_pelvis = bodies.m_positions[rb_pelvis];
    const bool ok =
        min_chest_up > 0.88f &&
        min_pelvis_y > 0.84f && max_pelvis_y < 1.12f &&
        final_pelvis.z > 2.0f && std::abs(final_pelvis.x) < 0.45f &&
        max_fl_y > 0.14f && min_fl_y < 0.10f &&
        max_fr_y > 0.14f && min_fr_y < 0.10f &&
        max_joint_sep < 0.035f;
    if (!ok) {
        std::printf("  [diag] chest_up=%.3f py=[%.3f..%.3f] pos=(%.2f,%.2f,%.2f) fl=[%.3f..%.3f] fr=[%.3f..%.3f] sep=%.4f\n",
            min_chest_up, min_pelvis_y, max_pelvis_y, final_pelvis.x, final_pelvis.y, final_pelvis.z,
            min_fl_y, max_fl_y, min_fr_y, max_fr_y, max_joint_sep);
    }
    check(ok, "active_ragdoll_clean_bipedal_gait", "(gait failed uprightness, foot lift clearance, or straight progression)");
}

void testCorePhysicsEdgeCases() {
    bool ok = true;

    // 1. dt <= 0, NaN dt, substeps == 0, y step() sin initBroadphase()
    vg::VG_ParticleSystem particles;
    particles.addParticle({0.0f, 1.0f, 0.0f}, 1.0f, vg::VG_Vec3(0.0f), 0.05f);
    vg::VG_XpbdSolver solver;
    solver.step(particles, 0.0f, 4);
    solver.step(particles, -0.016f, 4);
    solver.step(particles, std::numeric_limits<vg::VG_Real>::quiet_NaN(), 4);
    solver.step(particles, vg::VG_DEFAULT_FIXED_DT_SEC, 0);
    // Ahora step() vÃ¡lido sin haber llamado initBroadphase() manualmente
    solver.step(particles, vg::VG_DEFAULT_FIXED_DT_SEC, 4);
    if (!std::isfinite(particles.m_positions[0].y) || particles.m_positions[0].y >= 1.0f) {
        std::printf("  [diag] core 1: dt<=0 / auto-broadphase py=%.4f\n", particles.m_positions[0].y);
        ok = false;
    }

    // 2. SpatialHashGrid con NaN e Ã­ndices enormes no debe colgarse ni salirse de rango
    vg::VG_SpatialHashGrid grid;
    grid.init(0.25f, 32, 16);
    std::vector<vg::VG_Vec3> bad_pos = {
        {std::numeric_limits<vg::VG_Real>::quiet_NaN(), 0.0f, 0.0f},
        {1e20f, -1e20f, 1e15f},
        {0.0f, 0.0f, 0.0f}
    };
    grid.build(bad_pos);
    vg::VG_Size bucket = grid.hashPosition(bad_pos[1]);
    if (bucket >= 32) { std::printf("  [diag] core 2a: bucket=%zu\n", bucket); ok = false; }
    // Empty build
    std::vector<vg::VG_Vec3> empty_pos;
    grid.build(empty_pos);

    // 3. Closest point sobre triÃ¡ngulo degenerado (0/0) no debe devolver NaN
    vg::VG_Vec3 cp = vg::vg_closestPointOnTriangle(
        {0.0f, 0.0f, 0.0f}, {1.0f, 0.0f, 0.0f}, {1.0f, 0.0f, 0.0f}, {1.0f, 0.0f, 0.0f});
    if (!std::isfinite(cp.x) || !std::isfinite(cp.y) || !std::isfinite(cp.z)) {
        std::printf("  [diag] core 3: degen tri cp NaN\n");
        ok = false;
    }

    // 4. Tetraedro pequeÃ±o (1.5 cm) pesado preserva volumen sin NaN
    vg::VG_ParticleSystem small_p;
    vg::VG_XpbdSolver small_s;
    small_s.m_enable_sphere_collisions = false;
    small_s.m_particle_radius_m = 0.004f;
    small_s.m_gravity = vg::VG_Vec3(0.0f);
    const vg::VG_Real h = 0.015f;
    small_p.addParticle({0.0f, 0.05f, 0.0f}, 0.5f, vg::VG_Vec3(0.0f), 0.002f);
    small_p.addParticle({h, 0.05f, 0.0f}, 0.5f, vg::VG_Vec3(0.0f), 0.002f);
    small_p.addParticle({0.0f, 0.05f, h}, 0.5f, vg::VG_Vec3(0.0f), 0.002f);
    small_p.addParticle({0.0f, 0.05f + h, 0.0f}, 0.5f, vg::VG_Vec3(0.0f), 0.002f);
    small_s.addVolumeConstraint(small_p, 0, 1, 2, 3, 0.0f);
    // Comprimir ligeramente
    small_p.m_positions[3].y = 0.05f + h * 0.4f;
    for (int i = 0; i < 30; ++i) {
        small_s.step(small_p, vg::VG_DEFAULT_FIXED_DT_SEC, 4);
    }
    const vg::VG_Real vol_after = glm::dot(
        small_p.m_positions[3] - small_p.m_positions[0],
        glm::cross(small_p.m_positions[1] - small_p.m_positions[0], small_p.m_positions[2] - small_p.m_positions[0])) / 6.0f;
    for (vg::VG_Size i = 0; i < 4; ++i) {
        if (!std::isfinite(small_p.m_positions[i].x) || !std::isfinite(small_p.m_positions[i].y)) {
            std::printf("  [diag] core 4a: small tet NaN at %zu\n", i);
            ok = false;
        }
    }
    if (std::abs(vol_after) < 1e-8f) {
        std::printf("  [diag] core 4b: small tet vol_after=%.10f\n", vol_after);
        ok = false;
    }

    // 5. VG_JobSystem reentrancy
    vg::VG_JobSystem jobs(2);
    std::atomic<int> sum{0};
    jobs.parallelFor(64, 4, [&](vg::VG_Size b, vg::VG_Size e) {
        jobs.parallelFor(e - b, 1, [&](vg::VG_Size ib, vg::VG_Size ie) {
            sum.fetch_add(static_cast<int>(ie - ib), std::memory_order_relaxed);
        });
    });
    if (sum.load() != 64) { std::printf("  [diag] core 5: sum=%d\n", sum.load()); ok = false; }

    // 6. Radio negativo sanitizado
    vg::VG_ParticleSystem neg_p;
    neg_p.addParticle({0.0f, 1.0f, 0.0f}, 1.0f, vg::VG_Vec3(0.0f), 0.02f);
    vg::VG_XpbdSolver neg_solver;
    neg_solver.m_particle_radius_m = -0.5f;
    neg_solver.step(neg_p, vg::VG_DEFAULT_FIXED_DT_SEC, 4);
    if (!std::isfinite(neg_p.m_positions[0].y)) ok = false;

    check(ok, "core_physics_edge_cases", "(failed dt<=0, NaN hash, degen tri, small tet, reentrancy, or neg radius)");
}

void testRigid260BodiesAndWakeIsland() {
    vg::VG_RigidBodySystem bodies;
    bodies.reserve(270);
    const vg::VG_Vec3 gravity{0.0f, -9.81f, 0.0f};

    // 256 cajas en rejilla 16x16 (supera el antiguo lÃ­mite estÃ¡tico de 256 junto con la torre)
    for (int z = 0; z < 16; ++z) {
        for (int x = 0; x < 16; ++x) {
            bodies.addBox({(x - 7.5f) * 1.4f, 0.25f, (z - 7.5f) * 1.4f}, {0.25f, 0.25f, 0.25f}, 1.0f);
        }
    }
    // Torre de 4 cajas apiladas (total 260 cuerpos)
    const vg::VG_Vec3 tower_xz{0.0f, 0.0f, 25.0f};
    const vg::VG_Index base_idx = bodies.addBox({tower_xz.x, 0.50f, tower_xz.z}, {0.5f, 0.5f, 0.5f}, 2.0f);
    bodies.addBox({tower_xz.x, 1.50f, tower_xz.z}, {0.5f, 0.5f, 0.5f}, 2.0f);
    bodies.addBox({tower_xz.x, 2.50f, tower_xz.z}, {0.5f, 0.5f, 0.5f}, 2.0f);
    const vg::VG_Index top_idx = bodies.addBox({tower_xz.x, 3.50f, tower_xz.z}, {0.5f, 0.5f, 0.5f}, 2.0f);

    for (int i = 0; i < 240; ++i) {
        vg::vg_stepRigidBodies(bodies, gravity, 0.0f, vg::VG_DEFAULT_FIXED_DT_SEC, 8);
    }

    bool all_finite = true;
    vg::VG_Size sleeping_count = 0;
    for (vg::VG_Size i = 0; i < bodies.size(); ++i) {
        if (!std::isfinite(bodies.m_positions[i].y)) all_finite = false;
        if (bodies.m_is_sleeping[i] != 0) ++sleeping_count;
    }

    // Golpear la base de la torre: las cajas superiores deben despertarse y caer
    bodies.wakeBody(base_idx);
    bodies.m_linear_velocities[base_idx] = vg::VG_Vec3(12.0f, 0.0f, 0.0f);
    for (int i = 0; i < 90; ++i) {
        vg::vg_stepRigidBodies(bodies, gravity, 0.0f, vg::VG_DEFAULT_FIXED_DT_SEC, 8);
    }
    const bool top_fell = (bodies.m_positions[top_idx].y < 3.0f);
    if (!all_finite || sleeping_count < 250 || !top_fell) {
        std::printf("  [diag] finite=%d sleeping=%zu/%zu top_y=%.3f\n",
            all_finite ? 1 : 0, sleeping_count, bodies.size(), bodies.m_positions[top_idx].y);
    }
    check(all_finite && sleeping_count >= 250 && top_fell,
        "rigid_260_bodies_and_wake_island", "(260 boxes settle/sleep or tower knock failed to wake)");
}

void testBvhEdgeCases() {
    bool ok = true;

    // 1. Muro vertical con cara trasera: una caja acercÃ¡ndose por detrÃ¡s no debe ser succionada
    vg::VG_ObjMesh wall;
    wall.m_vertices = {
        {0.0f, 0.0f, -2.0f}, {0.0f, 0.0f, 2.0f}, {0.0f, 4.0f, 2.0f}, {0.0f, 4.0f, -2.0f}
    };
    wall.m_indices = {0, 1, 2, 0, 2, 3}; // Normal hacia -X o +X segÃºn winding
    vg::VG_TriangleBvh wall_bvh;
    wall_bvh.build(wall.m_vertices, wall.m_indices, vg::VG_Vec3(0.0f), 1.0f);
    // Determinar el lado trasero a partir de la normal real del triÃ¡ngulo
    vg::VG_Vec3 tri_n = glm::normalize(glm::cross(wall.m_vertices[1] - wall.m_vertices[0], wall.m_vertices[2] - wall.m_vertices[0]));
    vg::VG_RigidBodySystem bodies;
    bodies.addBox(tri_n * (-0.35f) + vg::VG_Vec3(0.0f, 1.5f, 0.0f), {0.5f, 0.5f, 0.5f}, 1.0f);
    bodies.m_linear_velocities[0] = tri_n * (-0.2f);
    vg::vg_solveRigidBodiesVsStaticBvh(bodies, wall_bvh);
    // No debe tirar la caja hacia el lado opuesto de donde venÃ­a
    if (glm::dot(bodies.m_positions[0], tri_n) > 0.2f) ok = false;

    // 2. BVH con 300 triÃ¡ngulos sesgados + raycast casi paralelo con direcciÃ³n negativa
    vg::VG_ObjMesh skew;
    for (int i = 0; i < 300; ++i) {
        const vg::VG_Real x = static_cast<vg::VG_Real>(i) * 0.1f;
        const vg::VG_Index base = static_cast<vg::VG_Index>(skew.m_vertices.size());
        skew.m_vertices.push_back({x, 0.0f, -1.0f});
        skew.m_vertices.push_back({x + 0.08f, 0.0f, 1.0f});
        skew.m_vertices.push_back({x + 0.04f, 0.5f, 0.0f});
        skew.m_indices.push_back(base);
        skew.m_indices.push_back(base + 1);
        skew.m_indices.push_back(base + 2);
    }
    vg::VG_TriangleBvh skew_bvh;
    skew_bvh.build(skew.m_vertices, skew.m_indices, vg::VG_Vec3(0.0f), 1.0f);
    vg::VG_RaycastHit hit{};
    const bool hit_ok = skew_bvh.raycast({15.04f, 0.25f, -5.0f}, {0.0f, 0.0f, 1.0f}, 20.0f, hit);
    if (!hit_ok || !std::isfinite(hit.m_distance_m)) ok = false;

    // Raycast negativo casi paralelo no debe crashear ni dar NaN
    vg::VG_RaycastHit neg_hit{};
    (void)skew_bvh.raycast({35.0f, 0.25f, 0.0f}, {-1.0f, 1e-8f, 0.0f}, 100.0f, neg_hit);

    // 3. Escala negativa invierte winding/normal correctamente
    vg::VG_TriangleBvh neg_bvh;
    neg_bvh.build(wall.m_vertices, wall.m_indices, vg::VG_Vec3(0.0f), -1.0f);
    vg::VG_Vec3 neg_n = neg_bvh.m_triangles[0].m_normal;
    if (glm::dot(neg_n, tri_n) >= 0.0f) ok = false;

    // 4. PartÃ­cula rÃ¡pida cruzando un suelo plano BVH no debe hacer tunneling
    vg::VG_ObjMesh floor_mesh;
    floor_mesh.m_vertices = {
        {-5.0f, 1.0f, -5.0f}, {5.0f, 1.0f, -5.0f}, {5.0f, 1.0f, 5.0f}, {-5.0f, 1.0f, 5.0f}
    };
    floor_mesh.m_indices = {0, 2, 1, 0, 3, 2}; // Normal +Y
    vg::VG_TriangleBvh floor_bvh;
    floor_bvh.build(floor_mesh.m_vertices, floor_mesh.m_indices, vg::VG_Vec3(0.0f), 1.0f);
    vg::VG_ParticleSystem pts;
    pts.addParticle({0.0f, 1.04f, 0.0f}, 1.0f, {0.0f, -50.0f, 0.0f}, 0.05f);
    pts.m_prev_positions[0] = {0.0f, 1.04f, 0.0f};
    pts.m_positions[0] = {0.0f, 0.97f, 0.0f}; // CruzÃ³ y=1.0
    vg::vg_solveParticlesVsStaticBvh(pts, floor_bvh, 0.05f, 0.0f);
    if (pts.m_positions[0].y < 1.04f) ok = false;

    check(ok, "bvh_edge_cases", "(backface suction, skewed BVH, neg scale winding, raycast, or crossing failed)");
}

void testBiomechAndActiveRagdollEdgeCases() {
    bool ok = true;

    // 1. Hinge Â±pi wrap y ConeTwist 180Â° singularity sin NaN
    vg::VG_RigidBodySystem bodies;
    bodies.addBox({0.0f, 2.0f, 0.0f}, {0.1f, 0.2f, 0.1f}, 0.0f); // EstÃ¡tico
    bodies.addBox({0.0f, 1.6f, 0.0f}, {0.1f, 0.2f, 0.1f}, 2.0f);
    bodies.m_orientations[1] = glm::angleAxis(3.14f, vg::VG_Vec3(1.0f, 0.0f, 0.0f));
    bodies.m_prev_orientations[1] = bodies.m_orientations[1];

    vg::VG_BiomechSystem bio;
    vg::VG_JointConstraint hinge{};
    hinge.m_type = vg::VG_JointType::Hinge;
    hinge.m_body_a = 0;
    hinge.m_body_b = 1;
    hinge.m_local_anchor_a = {0.0f, -0.2f, 0.0f};
    hinge.m_local_anchor_b = {0.0f, 0.2f, 0.0f};
    hinge.m_local_axis_a = {0.0f, -1.0f, 0.0f};
    hinge.m_local_axis_b = {0.0f, -1.0f, 0.0f};
    hinge.m_local_ortho_a = {1.0f, 0.0f, 0.0f};
    hinge.m_local_ortho_b = {1.0f, 0.0f, 0.0f};
    hinge.m_hinge_min_rad = -1.5f;
    hinge.m_hinge_max_rad = 1.5f;
    hinge.m_angular_damping = 0.0f;
    bio.m_joints.push_back(hinge);
    for (int i = 0; i < 60; ++i) {
        bio.solve(bodies, vg::VG_DEFAULT_FIXED_DT_SEC / 8.0f);
    }
    if (!std::isfinite(bodies.m_positions[1].y) || !std::isfinite(bodies.m_orientations[1].w)) ok = false;

    // 2. Angular damping frena visiblemente un pÃ©ndulo
    auto swingAmplitude = [&](vg::VG_Real damping) -> vg::VG_Real {
        vg::VG_RigidBodySystem bs;
        bs.addBox({0.0f, 2.0f, 0.0f}, {0.1f, 0.1f, 0.1f}, 0.0f);
        bs.addBox({0.0f, 1.5f, 0.0f}, {0.1f, 0.3f, 0.1f}, 2.0f);
        bs.m_angular_velocities[1] = {3.0f, 0.0f, 0.0f};
        vg::VG_BiomechSystem b;
        vg::VG_JointConstraint j{};
        j.m_type = vg::VG_JointType::Hinge;
        j.m_body_a = 0;
        j.m_body_b = 1;
        j.m_local_anchor_a = {0.0f, -0.1f, 0.0f};
        j.m_local_anchor_b = {0.0f, 0.4f, 0.0f};
        j.m_local_axis_a = {0.0f, -1.0f, 0.0f};
        j.m_local_axis_b = {0.0f, -1.0f, 0.0f};
        j.m_local_ortho_a = {1.0f, 0.0f, 0.0f};
        j.m_local_ortho_b = {1.0f, 0.0f, 0.0f};
        j.m_hinge_min_rad = -3.0f;
        j.m_hinge_max_rad = 3.0f;
        j.m_angular_damping = damping;
        b.m_joints.push_back(j);
        vg::VG_Real w_sum = 0.0f;
        for (int i = 0; i < 15; ++i) {
            vg::vg_stepRigidBodiesWithConstraints(bs, {0.0f, -9.81f, 0.0f}, 0.0f, vg::VG_DEFAULT_FIXED_DT_SEC, 8,
                [&](vg::VG_RigidBodySystem& rb, vg::VG_Real h) { b.solve(rb, h); });
            w_sum += glm::length(bs.m_angular_velocities[1]);
        }
        return w_sum;
    };
    if (swingAmplitude(0.85f) >= swingAmplitude(0.0f) * 0.90f) {
        std::printf("  [diag] bio 2: damp0=%.3f damp085=%.3f\n", swingAmplitude(0.0f), swingAmplitude(0.85f));
        ok = false;
    }

    // 3. ConeTwist 180Â° singularity
    vg::VG_RigidBodySystem cb;
    cb.addBox({0.0f, 2.0f, 0.0f}, {0.1f, 0.1f, 0.1f}, 0.0f);
    cb.addBox({0.0f, 2.4f, 0.0f}, {0.1f, 0.2f, 0.1f}, 2.0f);
    cb.m_orientations[1] = glm::angleAxis(3.1415926f, vg::VG_Vec3(0.0f, 0.0f, 1.0f));
    cb.m_prev_orientations[1] = cb.m_orientations[1];
    vg::VG_BiomechSystem cbio;
    vg::VG_JointConstraint ct{};
    ct.m_type = vg::VG_JointType::ConeTwist;
    ct.m_body_a = 0;
    ct.m_body_b = 1;
    ct.m_local_anchor_a = {0.0f, 0.1f, 0.0f};
    ct.m_local_anchor_b = {0.0f, -0.2f, 0.0f};
    ct.m_local_axis_a = {0.0f, 1.0f, 0.0f};
    ct.m_local_axis_b = {0.0f, 1.0f, 0.0f};
    ct.m_swing_limit_rad = 0.8f;
    cbio.m_joints.push_back(ct);
    for (int i = 0; i < 30; ++i) {
        cbio.solve(cb, vg::VG_DEFAULT_FIXED_DT_SEC / 8.0f);
    }
    if (!std::isfinite(cb.m_orientations[1].w) || !std::isfinite(cb.m_positions[1].y)) ok = false;

    // 4. Active ragdoll edge cases sobre anatomical_human.glb si existe
    vg::VG_GlbAsset asset;
    if (vg::vg_loadGlbAsset("assets/anatomical_human.glb", asset) && !asset.m_armature.m_bones.empty()) {
        auto runRagdollCase = [&](const vg::VG_Vec3& offset, const vg::VG_Vec3& gravity,
                                  vg::VG_RagdollBehavior behavior, vg::VG_Real strength,
                                  vg::VG_Real speed, vg::VG_Real yaw, int frames,
                                  vg::VG_Real& out_final_py, vg::VG_Real& out_min_y) {
            vg::VG_RigidBodySystem rb;
            vg::VG_BiomechSystem b;
            vg::VG_BiomechRigBinding bind;
            vg::vg_buildBiomechRigFromArmature(asset.m_armature, rb, b, bind, offset, 1);
            vg::VG_ActiveRagdollController ctrl;
            ctrl.init(rb, bind);
            ctrl.m_behavior = behavior;
            ctrl.m_motor_strength = strength;
            ctrl.m_walk_speed_mps = speed;
            ctrl.m_facing_yaw_rad = yaw;
            out_min_y = 1e9f;
            const vg::VG_Real h = vg::VG_DEFAULT_FIXED_DT_SEC / 8.0f;
            for (int f = 0; f < frames; ++f) {
                for (int s = 0; s < 8; ++s) {
                    ctrl.step(rb, b, bind, 0.0f, nullptr, h, gravity);
                    vg::vg_stepRigidBodiesWithConstraints(rb, gravity, 0.0f, h, 1,
                        [&](vg::VG_RigidBodySystem& r, vg::VG_Real sub_h) {
                            ctrl.solvePoseMotorsXPBD(r, bind, sub_h);
                            b.solve(r, sub_h);
                        });
                }
                if (ctrl.m_pelvis_bone >= 0) {
                    const vg::VG_Real py = rb.m_positions[bind.m_bone_to_rigid[static_cast<vg::VG_Size>(ctrl.m_pelvis_bone)]].y;
                    if (!std::isfinite(py)) { out_final_py = -999.0f; return; }
                    out_min_y = std::min(out_min_y, py);
                }
            }
            out_final_py = (ctrl.m_pelvis_bone >= 0) ? rb.m_positions[bind.m_bone_to_rigid[static_cast<vg::VG_Size>(ctrl.m_pelvis_bone)]].y : 0.0f;
        };

        vg::VG_Real py = 0.0f, miny = 0.0f;
        // Offset +0.5m no levita
        runRagdollCase({0.0f, 0.5f, 0.0f}, {0.0f, -9.81f, 0.0f}, vg::VG_RagdollBehavior::StandBalance, 1.0f, 0.0f, 0.0f, 120, py, miny);
        if (py > 1.25f || py < 0.55f) { std::printf("  [diag] bio 4a offset: py=%.3f miny=%.3f\n", py, miny); ok = false; }

        // Low-G no sale disparado hacia arriba
        runRagdollCase({0.0f, 0.0f, 0.0f}, {0.0f, -1.62f, 0.0f}, vg::VG_RagdollBehavior::StandBalance, 1.0f, 0.0f, 0.0f, 120, py, miny);
        if (py > 1.35f || py < 0.4f) { std::printf("  [diag] bio 4b lowG: py=%.3f miny=%.3f\n", py, miny); ok = false; }

        // motor_strength extremo 2.0 y 0.02 sin explosiÃ³n
        runRagdollCase({0.0f, 0.0f, 0.0f}, {0.0f, -9.81f, 0.0f}, vg::VG_RagdollBehavior::WalkCycle, 2.0f, 2.2f, 1.57f, 90, py, miny);
        if (py < 0.2f || py > 2.0f) { std::printf("  [diag] bio 4c str2: py=%.3f miny=%.3f\n", py, miny); ok = false; }
        runRagdollCase({0.0f, 0.0f, 0.0f}, {0.0f, -9.81f, 0.0f}, vg::VG_RagdollBehavior::WalkCycle, 0.02f, -1.0f, 3.14f, 90, py, miny);
        if (!std::isfinite(py)) { std::printf("  [diag] bio 4d str002 NaN\n"); ok = false; }

        // Passive relaja mÃºsculos y deja caer
        runRagdollCase({0.0f, 0.0f, 0.0f}, {0.0f, -9.81f, 0.0f}, vg::VG_RagdollBehavior::Passive, 1.0f, 0.0f, 0.0f, 120, py, miny);
        if (py > 0.65f) { std::printf("  [diag] bio 4e passive: py=%.3f miny=%.3f\n", py, miny); ok = false; }
    }

    // 5. T-pose humanoid_rig.glb si existe
    vg::VG_GlbAsset tpose_asset;
    if (vg::vg_loadGlbAsset("assets/humanoid_rig.glb", tpose_asset) && !tpose_asset.m_armature.m_bones.empty()) {
        vg::VG_RigidBodySystem rb;
        vg::VG_BiomechSystem b;
        vg::VG_BiomechRigBinding bind;
        vg::vg_buildBiomechRigFromArmature(tpose_asset.m_armature, rb, b, bind, {0.0f, 0.0f, 0.0f}, 1);
        vg::VG_ActiveRagdollController ctrl;
        ctrl.init(rb, bind);
        ctrl.m_behavior = vg::VG_RagdollBehavior::WalkCycle;
        ctrl.m_walk_speed_mps = 1.0f;
        const vg::VG_Real h = vg::VG_DEFAULT_FIXED_DT_SEC / 8.0f;
        for (int f = 0; f < 90; ++f) {
            for (int s = 0; s < 8; ++s) {
                ctrl.step(rb, b, bind, 0.0f, nullptr, h, {0.0f, -9.81f, 0.0f});
                vg::vg_stepRigidBodiesWithConstraints(rb, {0.0f, -9.81f, 0.0f}, 0.0f, h, 1,
                    [&](vg::VG_RigidBodySystem& r, vg::VG_Real sub_h) {
                        ctrl.solvePoseMotorsXPBD(r, bind, sub_h);
                        b.solve(r, sub_h);
                    });
            }
        }
        for (vg::VG_Size i = 0; i < rb.size(); ++i) {
            if (!std::isfinite(rb.m_positions[i].y)) ok = false;
        }
    }

    check(ok, "biomech_and_active_ragdoll_edge_cases", "(hinge wrap, damping, cone-twist, offset, low-G, extreme strength, passive, or T-pose failed)");
}

void testVehicleAndFlexbodyEdgeCases() {
    bool ok = true;

    // 1. Coche boca abajo no conduce; coche en el aire no acelera; direcciÃ³n en parado no gira ni derrapa de lado
    auto makeCar = [](vg::VG_ParticleSystem& pts, vg::VG_VehicleDriveState& st, vg::VG_Real base_y) {
        pts.addParticle({-1.0f, base_y, -0.8f}, 10.0f);
        pts.addParticle({-1.0f, base_y,  0.8f}, 10.0f);
        pts.addParticle({ 1.0f, base_y, -0.8f}, 10.0f);
        pts.addParticle({ 1.0f, base_y,  0.8f}, 10.0f);
        pts.addParticle({-1.0f, base_y + 1.0f, -0.8f}, 10.0f);
        pts.addParticle({-1.0f, base_y + 1.0f,  0.8f}, 10.0f);
        pts.addParticle({ 1.0f, base_y + 1.0f, -0.8f}, 10.0f);
        pts.addParticle({ 1.0f, base_y + 1.0f,  0.8f}, 10.0f);
        vg::vg_initVehicleDrive(st, 1, 0, 8, pts);
    };

    // En el aire (y=5m)
    vg::VG_ParticleSystem air_p;
    vg::VG_VehicleDriveState air_st;
    makeCar(air_p, air_st, 5.0f);
    vg::VG_VehicleInput gas{};
    gas.m_throttle = 1.0f;
    for (int i = 0; i < 30; ++i) {
        vg::vg_stepVehicleDrive(air_st, air_p, gas, 0.0f, vg::VG_DEFAULT_FIXED_DT_SEC);
    }
    if (std::abs(air_p.m_velocities[0].x) > 1e-4f) ok = false;

    // DirecciÃ³n en parado
    vg::VG_ParticleSystem idle_p;
    vg::VG_VehicleDriveState idle_st;
    makeCar(idle_p, idle_st, 0.1f);
    vg::VG_VehicleInput steer_only{};
    steer_only.m_steer = 1.0f;
    for (int i = 0; i < 30; ++i) {
        vg::vg_stepVehicleDrive(idle_st, idle_p, steer_only, 0.0f, vg::VG_DEFAULT_FIXED_DT_SEC);
    }
    if (std::abs(idle_p.m_velocities[0].z) > 1e-4f) ok = false;

    // Entrada NaN sanitizada
    vg::VG_VehicleInput nan_in{};
    nan_in.m_throttle = std::numeric_limits<vg::VG_Real>::quiet_NaN();
    nan_in.m_steer = std::numeric_limits<vg::VG_Real>::infinity();
    vg::vg_stepVehicleDrive(idle_st, idle_p, nan_in, 0.0f, vg::VG_DEFAULT_FIXED_DT_SEC);
    if (!std::isfinite(idle_p.m_velocities[0].x) || !std::isfinite(idle_p.m_velocities[0].z)) ok = false;

    // 2. Flexbody fallido no colapsa a partÃ­cula 0
    vg::VG_ObjMesh quad;
    quad.m_vertices = {{0.0f, 0.0f, 0.0f}, {1.0f, 0.0f, 0.0f}, {1.0f, 1.0f, 0.0f}};
    quad.m_indices = {0, 1, 2};
    vg::VG_FlexbodyMesh flex;
    vg::VG_ParticleSystem empty_pts;
    flex.bindToNodes(quad, {0.0f, 0.0f, 0.0f}, 1.0f, empty_pts, 0, 0);
    if (flex.m_bind_mode[0] != vg::VG_FlexbodyMesh::VG_FLEX_UNBOUND) ok = false;
    flex.updateDeformedVertices(empty_pts); // No crash, mantiene rest verts

    // isTriangleTorn con NaN devuelve true
    flex.m_deformed_vertices[0].x = std::numeric_limits<vg::VG_Real>::quiet_NaN();
    if (!flex.isTriangleTorn(0)) ok = false;

    // 3. Jaula pequeÃ±a de 4 cm rota correctamente sin perder orientaciÃ³n
    vg::VG_ParticleSystem small_cage;
    small_cage.addParticle({0.0f, 0.0f, 0.0f}, 1.0f);
    small_cage.addParticle({0.04f, 0.0f, 0.0f}, 1.0f);
    small_cage.addParticle({0.0f, 0.04f, 0.0f}, 1.0f);
    small_cage.addParticle({0.0f, 0.0f, 0.04f}, 1.0f);
    vg::VG_ObjMesh dot;
    dot.m_vertices = {{0.02f, 0.01f, 0.01f}};
    vg::VG_FlexbodyMesh sflex;
    sflex.bindToNodes(dot, {0.0f, 0.0f, 0.0f}, 1.0f, small_cage, 0, 4);
    if (sflex.m_bind_mode[0] != 1) ok = false;
    // Estirar 18% sin colapsar
    small_cage.m_positions[1].x = 0.04f * 1.18f;
    sflex.updateDeformedVertices(small_cage);
    if (!std::isfinite(sflex.m_deformed_vertices[0].x) || sflex.m_deformed_vertices[0].x <= 0.02f) ok = false;

    // 4. Skeleton JSON con caracteres especiales [FL] y backslash roundtrip
    vg::VG_Skeleton sk;
    sk.m_name = "wheel[FL]\\front\"1";
    sk.m_visual_mesh_path = "assets\\car.obj";
    sk.m_nodes.push_back({{0.0f, 0.5f, 0.0f}, 1.0f, 0.2f});
    sk.m_nodes.push_back({{1.0f, 0.5f, 0.0f}, 1.0f, 0.2f});
    sk.m_beams.push_back({0, 1, 0.0001f, 0.04f, 0.5f, 0.5f, 0.0f});
    const std::string tmp_skel = (std::filesystem::temp_directory_path() / "vg_test_edge_skel.vgskel").string();
    bool saved = vg::vg_saveSkeletonJson(tmp_skel, sk);
    vg::VG_Skeleton loaded;
    bool loaded_ok = saved && vg::vg_loadSkeletonJson(tmp_skel, loaded);
    std::filesystem::remove(tmp_skel);
    if (!loaded_ok || loaded.m_name != sk.m_name || loaded.m_visual_mesh_path != sk.m_visual_mesh_path) ok = false;

    check(ok, "vehicle_and_flexbody_edge_cases", "(air/idle/NaN vehicle, flex unbound/small/NaN, or skel escaping failed)");
}

void testLoadersAndIoEdgeCases() {
    bool ok = true;
    const auto tmp_dir = std::filesystem::temp_directory_path();

    // 1. OBJ con comentarios # e Ã­ndices fuera de rango
    const std::string obj_path = (tmp_dir / "vg_test_bad.obj").string();
    {
        std::ofstream f(obj_path);
        f << "# comentario\nv 0 0 0\nv 1 0 0\nv 0 1 0\nf 1 2 3 # tri ok\nf 1 2 999\nf 1 1 2\n";
    }
    vg::VG_ObjMesh obj;
    const bool obj_ok = vg::vg_loadObj(obj_path, obj);
    std::filesystem::remove(obj_path);
    if (!obj_ok || obj.m_indices.size() != 3) ok = false;

    // 2. Armature con ciclo padre-hijo no debe entrar en bucle infinito
    vg::VG_Armature arm;
    vg::VG_Bone b0, b1;
    b0.m_name = "A"; b0.m_parent_bone = 1;
    b1.m_name = "B"; b1.m_parent_bone = 0;
    arm.m_bones.push_back(b0);
    arm.m_bones.push_back(b1);
    arm.buildEvalOrder();
    if (arm.m_eval_order.size() != 2) ok = false;

    // 3. Skinning con escala no uniforme conserva normales unitarias finitas
    std::vector<vg::VG_Mat4> skin_mats = {glm::scale(vg::VG_Mat4(1.0f), vg::VG_Vec3(4.0f, 1.0f, 1.0f))};
    vg::VG_SkinnedMesh mesh;
    mesh.m_positions = {{0.0f, 0.0f, 0.0f}, {1.0f, 1.0f, 0.0f}};
    mesh.m_normals = {glm::normalize(vg::VG_Vec3(1.0f, 1.0f, 0.0f)), glm::normalize(vg::VG_Vec3(1.0f, 0.0f, 0.0f))};
    mesh.m_joint_indices = {vg::VG_UVec4(0), vg::VG_UVec4(0)};
    mesh.m_joint_weights = {vg::VG_Vec4(1.0f, 0.0f, 0.0f, 0.0f), vg::VG_Vec4(1.0f, 0.0f, 0.0f, 0.0f)};
    std::vector<vg::VG_Vec3> out_p, out_n;
    vg::vg_skinMeshCpu(mesh, skin_mats, out_p, out_n);
    // Para (1,1,0) con escala (4,1,1), normal inversa transpuesta apunta a (0.25, 1, 0) -> y > x
    if (out_n.size() != 2 || !(out_n[0].y > out_n[0].x * 2.0f)) ok = false;

    // 4. Scene JSON roundtrip preservando orientaciÃ³n, IDs, estÃ¡tico y nombres con caracteres especiales
    vg::VG_Scene sc;
    vg::VG_ParticleSystem pts;
    vg::VG_XpbdSolver slv;
    vg::VG_RigidBodySystem rbs;
    vg::VG_BodyMaterial smat{};
    smat.m_mass_kg = 0.0f;
    const vg::VG_Quat rot = glm::angleAxis(0.75f, vg::VG_Vec3(0.0f, 1.0f, 0.0f));
    const vg::VG_Index id_st = sc.addRigidBox(rbs, "Ramp \"Main\" [1]", {2.0f, 0.5f, -3.0f}, {1.0f, 0.25f, 2.0f}, smat, rot);
    vg::VG_BodyMaterial dmat{};
    dmat.m_mass_kg = 3.0f;
    const vg::VG_Index id_ch = sc.addRigidBox(rbs, "Child\\Box", {2.0f, 2.0f, -3.0f}, {0.3f, 0.3f, 0.3f}, dmat);
    if (auto* ce = sc.findEntity(id_ch)) ce->m_parent_id = id_st;
    const std::string sc_path = (tmp_dir / "vg_test_scene.json").string();
    const bool sc_saved = vg::vg_saveSceneJson(sc_path, sc, pts, rbs);
    // Cargar JSON corrupto NO debe borrar la escena existente
    const std::string bad_sc_path = (tmp_dir / "vg_test_bad_scene.json").string();
    { std::ofstream bf(bad_sc_path); bf << "{broken"; }
    const bool bad_loaded = vg::vg_loadSceneJson(bad_sc_path, sc, pts, slv, rbs);
    std::filesystem::remove(bad_sc_path);
    if (bad_loaded || sc.m_entities.size() != 2) ok = false;

    vg::VG_Scene sc2;
    vg::VG_ParticleSystem pts2;
    vg::VG_XpbdSolver slv2;
    vg::VG_RigidBodySystem rbs2;
    const bool sc_loaded = sc_saved && vg::vg_loadSceneJson(sc_path, sc2, pts2, slv2, rbs2);
    std::filesystem::remove(sc_path);
    if (!sc_loaded || sc2.m_entities.size() != 2 || rbs2.m_inv_masses[0] != 0.0f) ok = false;
    if (sc_loaded && sc2.m_entities[0].m_name != "Ramp \"Main\" [1]") ok = false;
    if (sc_loaded && sc2.m_entities[1].m_parent_id != sc2.m_entities[0].m_id) ok = false;
    if (sc_loaded && std::abs(glm::dot(rbs2.m_orientations[0], rot)) < 0.999f) ok = false;

    // 5. VG_AnimationClip corrupto no crashea y Wheel [FL] roundtrip
    vg::VG_AnimationClip clip;
    clip.recordFrame(0.0f, 0, sc, pts, rbs);
    const std::string clip_path = (tmp_dir / "vg_test_clip.json").string();
    const bool clip_saved = clip.exportJson(clip_path);
    const std::string bad_clip_path = (tmp_dir / "vg_test_bad_clip.json").string();
    { std::ofstream bf(bad_clip_path); bf << "{\"frames\":[{\"time\":abc"; }
    vg::VG_AnimationClip clip2;
    const bool bad_clip_ok = clip2.importJson(bad_clip_path);
    std::filesystem::remove(bad_clip_path);
    if (bad_clip_ok) ok = false;
    const bool clip_ok = clip_saved && clip2.importJson(clip_path) && clip2.frameCount() == 1;
    std::filesystem::remove(clip_path);
    if (!clip_ok) ok = false;

    // 6. VG_CameraTrack 60 FPS roundtrip, ordenaciÃ³n addKeyframe y rechazo NaN
    vg::VG_CameraTrack track;
    track.addKeyframe({0.50f, {5.0f, 2.0f, 5.0f}, {0.0f, 1.0f, 0.0f}, 45.0f, 0.0f});
    track.addKeyframe({0.00f, {0.0f, 2.0f, 5.0f}, {0.0f, 1.0f, 0.0f}, 45.0f, 0.0f});
    track.addKeyframe({0.10f, {0.2f, 2.0f, 5.0f}, {0.0f, 1.0f, 0.0f}, 45.0f, 0.0f});
    track.addKeyframe({std::numeric_limits<vg::VG_Real>::quiet_NaN(), {0.0f, 0.0f, 0.0f}, {0.0f, 0.0f, 0.0f}, 45.0f, 0.0f});
    if (track.m_keyframes.size() != 3 || track.m_keyframes[0].m_time_sec != 0.0f) ok = false;
    // Simular pista 60 FPS cargada desde JSON (debe preservar los 3 frames separados por 16.6ms)
    track.m_keyframes.clear();
    track.m_keyframes.push_back({0.0f, {0.0f, 2.0f, 5.0f}, {0.0f, 1.0f, 0.0f}, 45.0f, 0.0f});
    track.m_keyframes.push_back({1.0f / 60.0f, {0.2f, 2.0f, 5.0f}, {0.0f, 1.0f, 0.0f}, 45.0f, 0.0f});
    track.m_keyframes.push_back({2.0f / 60.0f, {0.4f, 2.0f, 5.0f}, {0.0f, 1.0f, 0.0f}, 45.0f, 0.0f});
    const std::string tr_path = (tmp_dir / "vg_test_cam.json").string();
    const bool tr_saved = vg::vg_saveCameraTrackJson(tr_path, track);
    vg::VG_CameraTrack track2;
    const bool tr_loaded = tr_saved && vg::vg_loadCameraTrackJson(tr_path, track2);
    std::filesystem::remove(tr_path);
    if (!tr_loaded || track2.m_keyframes.size() != 3) ok = false;

    check(ok, "loaders_and_io_edge_cases", "(OBJ, cyclic armature, non-uniform skinning, scene.json, clip, or cam track failed)");
}

void testBiomechClipRecordApplyAndJtonV2Roundtrip() {
    vg::VG_GlbAsset asset;
    if (!vg::vg_loadGlbAsset("assets/anatomical_human.glb", asset) || asset.m_armature.empty()) {
        check(false, "biomech_clip_record_apply_and_jton_v2_roundtrip", "(missing assets/anatomical_human.glb)");
        return;
    }

    vg::VG_Scene sc;
    vg::VG_ParticleSystem pts;
    vg::VG_RigidBodySystem rb;
    vg::VG_BiomechSystem bio;
    vg::VG_BiomechRigBinding bind;
    vg::vg_buildBiomechRigFromArmature(asset.m_armature, rb, bio, bind, {0.0f, 0.02f, 0.0f}, 1);

    vg::VG_ActiveRagdollController ctrl;
    ctrl.init(rb, bind);
    ctrl.m_behavior = vg::VG_RagdollBehavior::WalkCycle;
    ctrl.m_walk_speed_mps = 1.25f;

    std::vector<vg::VG_Mat4> global_pose, skin_mats;
    std::vector<vg::VG_Vec3> skinned_pos, skinned_nrm, flesh_out;
    bind.syncGlobalPoseFromRigids(rb, global_pose);
    asset.m_armature.computeSkinMatrices(global_pose, skin_mats);
    vg::vg_skinMeshCpu(asset.m_mesh, skin_mats, skinned_pos, skinned_nrm);

    vg::VG_FleshLayer flesh;
    flesh.initFromMesh(asset.m_mesh, asset.m_armature, skinned_pos);

    vg::VG_AnimationClip clip;
    const vg::VG_Real dt = vg::VG_DEFAULT_FIXED_DT_SEC;
    const vg::VG_Real h = dt / 8.0f;
    bool ok = true;
    constexpr int kFrames = 20;

    for (int f = 0; f < kFrames; ++f) {
        if (f == 10 && !bio.m_ligaments.empty() && !bio.m_tendons.empty()) {
            bio.m_ligaments[0].m_torn = 1;
            bio.m_tendons[0].m_ruptured = 1;
        }
        for (int s = 0; s < 8; ++s) {
            ctrl.step(rb, bio, bind, 0.0f, nullptr, h);
            vg::vg_stepRigidBodiesWithConstraints(rb, {0.0f, -9.81f, 0.0f}, 0.0f, h, 1,
                [&](vg::VG_RigidBodySystem& r, vg::VG_Real sub_h) {
                    ctrl.solvePoseMotorsXPBD(r, bind, sub_h);
                    bio.solve(r, sub_h);
                });
        }
        bind.syncGlobalPoseFromRigids(rb, global_pose);
        asset.m_armature.computeSkinMatrices(global_pose, skin_mats);
        vg::vg_skinMeshCpu(asset.m_mesh, skin_mats, skinned_pos, skinned_nrm);
        flesh.step(skinned_pos, skinned_nrm, dt, 0.0f, nullptr, bio.averageMuscleActivation(), flesh_out);

        clip.recordFrame(
            static_cast<vg::VG_Real>(f) * dt,
            static_cast<uint64_t>(f),
            sc, pts, rb,
            &asset.m_armature, &bind, &bio, &ctrl, &flesh, &skinned_pos, true
        );
    }

    const vg::VG_Size bone_count = asset.m_armature.boneCount();
    if (!clip.hasBiomechFrames() || clip.biomechFrameCount() != kFrames ||
        clip.m_biomech_meta.m_bone_names.size() != bone_count ||
        clip.m_biomech_meta.m_muscle_names.size() != bio.m_muscles.size()) {
        std::printf("  [diag] jton_v2 meta mismatch\n");
        ok = false;
    }

    // Verificar reconstrucciÃ³n FK global del Ãºltimo frame contra syncGlobalPoseFromRigids
    {
        const vg::VG_BiomechFrame& last_bf = clip.m_frames.back().m_biomech;
        std::vector<vg::VG_Mat4> local_rec(bone_count, vg::VG_Mat4(1.0f));
        std::vector<vg::VG_Mat4> global_rec;
        for (vg::VG_Size b = 0; b < bone_count; ++b) {
            const vg::VG_BonePoseKey& bk = last_bf.m_bones[b];
            local_rec[b] =
                glm::translate(vg::VG_Mat4(1.0f), bk.m_local_translation) *
                glm::mat4_cast(bk.m_local_rotation) *
                glm::scale(vg::VG_Mat4(1.0f), bk.m_local_scale);
        }
        asset.m_armature.computeGlobalTransforms(local_rec, global_rec);
        float max_fk_err = 0.0f;
        for (vg::VG_Size b = 0; b < bone_count; ++b) {
            for (int col = 0; col < 4; ++col) {
                for (int row = 0; row < 4; ++row) {
                    max_fk_err = std::max(max_fk_err, std::abs(global_rec[b][col][row] - global_pose[b][col][row]));
                }
            }
        }
        if (max_fk_err > 1e-4f) {
            std::printf("  [diag] jton_v2 FK reconstruction err=%.6f\n", max_fk_err);
            ok = false;
        }
    }

    // Roundtrip .jton v2
    const auto tmp_dir = std::filesystem::temp_directory_path();
    const std::string jton_path = (tmp_dir / "vg_test_biomech_v2.jton").string();
    const bool exported = clip.exportJson(jton_path, true, true);
    vg::VG_AnimationClip loaded;
    const bool imported = exported && loaded.importJson(jton_path);
    std::filesystem::remove(jton_path);

    if (!imported || !loaded.hasBiomechFrames() || loaded.frameCount() != kFrames ||
        loaded.m_biomech_meta.m_bone_names.size() != bone_count ||
        loaded.m_biomech_meta.m_muscle_names.size() != bio.m_muscles.size() ||
        loaded.m_biomech_meta.m_tendon_names.size() != bio.m_tendons.size() ||
        loaded.m_biomech_meta.m_ligament_count != bio.m_ligaments.size()) {
        std::printf("  [diag] jton_v2 import meta mismatch (exp=%d imp=%d)\n", exported ? 1 : 0, imported ? 1 : 0);
        ok = false;
    }

    if (imported) {
        const vg::VG_BiomechFrame& orig_last = clip.m_frames.back().m_biomech;
        const vg::VG_BiomechFrame& load_last = loaded.m_frames.back().m_biomech;
        if (load_last.m_bones.size() != bone_count ||
            load_last.m_flesh_deltas.size() != orig_last.m_flesh_deltas.size() ||
            load_last.m_ragdoll_behavior != orig_last.m_ragdoll_behavior ||
            std::abs(load_last.m_balance_health - orig_last.m_balance_health) > 1e-4f ||
            (!load_last.m_ligament_torn.empty() && load_last.m_ligament_torn[0] != 1) ||
            (!load_last.m_tendon_ruptured.empty() && load_last.m_tendon_ruptured[0] != 1)) {
            std::printf("  [diag] jton_v2 state mismatch\n");
            ok = false;
        }
        float max_err = 0.0f;
        for (vg::VG_Size b = 0; b < std::min(orig_last.m_bones.size(), load_last.m_bones.size()); ++b) {
            max_err = std::max(max_err, glm::length(orig_last.m_bones[b].m_local_translation - load_last.m_bones[b].m_local_translation));
            max_err = std::max(max_err, glm::length(orig_last.m_bones[b].m_body_position - load_last.m_bones[b].m_body_position));
            const float qdot = std::abs(glm::dot(orig_last.m_bones[b].m_local_rotation, load_last.m_bones[b].m_local_rotation));
            max_err = std::max(max_err, 1.0f - qdot);
        }
        for (vg::VG_Size v = 0; v < std::min(orig_last.m_flesh_deltas.size(), load_last.m_flesh_deltas.size()); ++v) {
            max_err = std::max(max_err, glm::length(orig_last.m_flesh_deltas[v] - load_last.m_flesh_deltas[v]));
        }
        if (max_err > 1e-4f) {
            std::printf("  [diag] jton_v2 roundtrip max_err=%.6f\n", max_err);
            ok = false;
        }

        // Aplicar Ãºltimo frame sobre un rig limpio
        vg::VG_RigidBodySystem rb2;
        vg::VG_BiomechSystem bio2;
        vg::VG_BiomechRigBinding bind2;
        vg::vg_buildBiomechRigFromArmature(asset.m_armature, rb2, bio2, bind2, {0.0f, 0.02f, 0.0f}, 1);
        vg::VG_ActiveRagdollController ctrl2;
        ctrl2.init(rb2, bind2);
        std::vector<vg::VG_Vec3> out_deltas;
        loaded.applyFrame(kFrames - 1, sc, pts, rb2, &bind2, &bio2, &ctrl2, &out_deltas);
        for (vg::VG_Size b = 0; b < bone_count; ++b) {
            const vg::VG_Index idx_a = bind.m_bone_to_rigid[b];
            const vg::VG_Index idx_b = bind2.m_bone_to_rigid[b];
            if (glm::length(rb.m_positions[idx_a] - rb2.m_positions[idx_b]) > 1e-4f) {
                ok = false;
            }
        }
        if (!bio2.m_ligaments.empty() && bio2.m_ligaments[0].m_torn != 1) ok = false;
        if (!bio2.m_tendons.empty() && bio2.m_tendons[0].m_ruptured != 1) ok = false;
        if (out_deltas.size() != orig_last.m_flesh_deltas.size()) ok = false;
    }

    // Retrocompatibilidad .jton v1 (sin bloque biomech)
    const std::string v1_path = (tmp_dir / "vg_test_v1.jton").string();
    {
        std::ofstream f(v1_path);
        f << "{\n  \"fps\": 60, \"frame_count\": 1, \"entities\": [{\"id\": 1, \"name\": \"Box\"}],\n"
             "  \"frames\": [{\"time\": 0.0, \"step\": 0, \"keys\": [{\"id\": 1, \"pos\": [1,2,3], \"rot\": [0,0,0,1]}]}]\n}\n";
    }
    vg::VG_AnimationClip v1_clip;
    const bool v1_ok = v1_clip.importJson(v1_path);
    std::filesystem::remove(v1_path);
    if (!v1_ok || v1_clip.frameCount() != 1 || v1_clip.hasBiomechFrames()) {
        std::printf("  [diag] jton v1 back-compat failed\n");
        ok = false;
    }

    // CSV biomecÃ¡nico (cabecera + 20 * 17 filas)
    const std::string csv_path = (tmp_dir / "vg_test_biomech.csv").string();
    const bool csv_ok = clip.exportBiomechCsv(csv_path);
    size_t lines = 0;
    if (csv_ok) {
        std::ifstream cf(csv_path);
        std::string line;
        while (std::getline(cf, line)) {
            if (!line.empty()) ++lines;
        }
    }
    std::filesystem::remove(csv_path);
    if (!csv_ok || lines != 1u + static_cast<size_t>(kFrames) * bone_count) {
        std::printf("  [diag] biomech CSV lines=%zu expected=%zu\n", lines, 1u + static_cast<size_t>(kFrames) * bone_count);
        ok = false;
    }

    check(ok, "biomech_clip_record_apply_and_jton_v2_roundtrip", "(FK, jton v2 roundtrip, apply, v1 compat, or CSV failed)");
}

void testBiomechGlbExportAndRoundtrip() {
    vg::VG_GlbAsset asset;
    if (!vg::vg_loadGlbAsset("assets/anatomical_human.glb", asset) || asset.m_armature.empty()) {
        check(false, "biomech_glb_export_and_roundtrip", "(missing assets/anatomical_human.glb)");
        return;
    }

    vg::VG_Scene sc;
    vg::VG_ParticleSystem pts;
    vg::VG_RigidBodySystem rb;
    vg::VG_BiomechSystem bio;
    vg::VG_BiomechRigBinding bind;
    vg::vg_buildBiomechRigFromArmature(asset.m_armature, rb, bio, bind, {0.0f, 0.02f, 0.0f}, 1);

    vg::VG_ActiveRagdollController ctrl;
    ctrl.init(rb, bind);
    ctrl.m_behavior = vg::VG_RagdollBehavior::WalkCycle;
    ctrl.m_walk_speed_mps = 1.25f;

    vg::VG_AnimationClip clip;
    const vg::VG_Real dt = vg::VG_DEFAULT_FIXED_DT_SEC;
    const vg::VG_Real h = dt / 8.0f;
    constexpr int kFrames = 20;
    for (int f = 0; f < kFrames; ++f) {
        for (int s = 0; s < 8; ++s) {
            ctrl.step(rb, bio, bind, 0.0f, nullptr, h);
            vg::vg_stepRigidBodiesWithConstraints(rb, {0.0f, -9.81f, 0.0f}, 0.0f, h, 1,
                [&](vg::VG_RigidBodySystem& r, vg::VG_Real sub_h) {
                    ctrl.solvePoseMotorsXPBD(r, bind, sub_h);
                    bio.solve(r, sub_h);
                });
        }
        clip.recordFrame(static_cast<vg::VG_Real>(f) * dt, static_cast<uint64_t>(f), sc, pts, rb, &asset.m_armature, &bind, &bio, &ctrl);
    }

    std::vector<vg::VG_Mat4> live_global, live_skin;
    std::vector<vg::VG_Vec3> live_pos, live_nrm;
    bind.syncGlobalPoseFromRigids(rb, live_global);
    asset.m_armature.computeSkinMatrices(live_global, live_skin);
    vg::vg_skinMeshCpu(asset.m_mesh, live_skin, live_pos, live_nrm);

    const std::string tmp_glb = (std::filesystem::temp_directory_path() / "vg_test_biomech_export.glb").string();
    const bool exported = vg::vg_exportBiomechGlb(tmp_glb, asset, clip);
    bool ok = exported;

    // Validar cabecera binaria GLB y alineaciÃ³n de chunks
    if (exported) {
        std::ifstream in(tmp_glb, std::ios::binary | std::ios::ate);
        const auto file_size = static_cast<size_t>(in.tellg());
        in.seekg(0);
        std::vector<uint8_t> bytes(file_size);
        in.read(reinterpret_cast<char*>(bytes.data()), static_cast<std::streamsize>(file_size));
        in.close();

        auto readU32 = [&](size_t off) -> uint32_t {
            return static_cast<uint32_t>(bytes[off]) |
                   (static_cast<uint32_t>(bytes[off + 1]) << 8) |
                   (static_cast<uint32_t>(bytes[off + 2]) << 16) |
                   (static_cast<uint32_t>(bytes[off + 3]) << 24);
        };
        if (file_size < 28u) {
            ok = false;
        } else {
            const uint32_t magic = readU32(0);
            const uint32_t ver = readU32(4);
            const uint32_t total = readU32(8);
            const uint32_t json_len = readU32(12);
            const uint32_t json_type = readU32(16);
            const size_t bin_hdr = 20u + json_len;
            if (magic != 0x46546C67u || ver != 2u || total != file_size ||
                json_type != 0x4E4F534Au || (json_len & 3u) != 0u || bin_hdr + 8u > file_size) {
                std::printf("  [diag] GLB header invalid\n");
                ok = false;
            } else {
                const uint32_t bin_len = readU32(bin_hdr);
                const uint32_t bin_type = readU32(bin_hdr + 4u);
                if (bin_type != 0x004E4942u || (bin_len & 3u) != 0u || bin_hdr + 8u + bin_len != file_size) {
                    std::printf("  [diag] GLB BIN chunk invalid\n");
                    ok = false;
                }
            }
        }
    }

    // Recargar con vg_loadGlbAsset y verificar geometrÃ­a, materiales, skin y animaciÃ³n
    vg::VG_GlbAsset reloaded;
    const bool reloaded_ok = ok && vg::vg_loadGlbAsset(tmp_glb, reloaded);
    std::filesystem::remove(tmp_glb);

    const vg::VG_Size bone_count = asset.m_armature.boneCount();
    if (!reloaded_ok ||
        reloaded.m_mesh.m_positions.size() != asset.m_mesh.m_positions.size() ||
        reloaded.m_mesh.m_indices.size() != asset.m_mesh.m_indices.size() ||
        reloaded.m_mesh.m_submeshes.size() != asset.m_mesh.m_submeshes.size() ||
        reloaded.m_materials.size() != asset.m_materials.size() ||
        reloaded.m_images.size() != asset.m_images.size() ||
        reloaded.m_armature.boneCount() != bone_count ||
        reloaded.m_animations.size() != 1u ||
        reloaded.m_animations[0].m_channels.size() != bone_count * 2u) {
        std::printf("  [diag] GLB reload mismatch ok=%d pos=%zu/%zu idx=%zu/%zu sub=%zu/%zu mat=%zu/%zu img=%zu/%zu bones=%zu/%zu anims=%zu ch=%zu/%zu\n",
            reloaded_ok ? 1 : 0,
            reloaded.m_mesh.m_positions.size(), asset.m_mesh.m_positions.size(),
            reloaded.m_mesh.m_indices.size(), asset.m_mesh.m_indices.size(),
            reloaded.m_mesh.m_submeshes.size(), asset.m_mesh.m_submeshes.size(),
            reloaded.m_materials.size(), asset.m_materials.size(),
            reloaded.m_images.size(), asset.m_images.size(),
            reloaded.m_armature.boneCount(), bone_count,
            reloaded.m_animations.size(),
            reloaded.m_animations.empty() ? 0 : reloaded.m_animations[0].m_channels.size(),
            bone_count * 2u);
        ok = false;
    }

    if (reloaded_ok && ok) {
        for (vg::VG_Size b = 0; b < bone_count; ++b) {
            if (reloaded.m_armature.m_bones[b].m_name != asset.m_armature.m_bones[b].m_name ||
                reloaded.m_armature.m_bones[b].m_parent_bone != asset.m_armature.m_bones[b].m_parent_bone) {
                ok = false;
            }
        }

        const vg::VG_GlbAnimation& anim = reloaded.m_animations[0];
        const vg::VG_Size check_frames[3] = {0u, kFrames / 2u, kFrames - 1u};
        std::vector<vg::VG_Mat4> last_local(bone_count, vg::VG_Mat4(1.0f));
        for (vg::VG_Size b = 0; b < bone_count; ++b) {
            last_local[b] = reloaded.m_armature.m_bones[b].m_rest_local_matrix;
        }
        std::vector<vg::VG_Vec3> lt_last(bone_count, vg::VG_Vec3(0.0f));
        std::vector<vg::VG_Quat> lr_last(bone_count, vg::VG_Quat(1.0f, 0.0f, 0.0f, 0.0f));

        for (const vg::VG_GlbAnimChannel& ch : anim.m_channels) {
            if (ch.m_bone_index < 0 || static_cast<vg::VG_Size>(ch.m_bone_index) >= bone_count ||
                ch.m_times_sec.size() != kFrames || ch.m_times_sec[0] != 0.0f) {
                ok = false;
                continue;
            }
            for (vg::VG_Size k = 1; k < ch.m_times_sec.size(); ++k) {
                if (!(ch.m_times_sec[k] > ch.m_times_sec[k - 1])) ok = false;
            }
            const vg::VG_Size bi = static_cast<vg::VG_Size>(ch.m_bone_index);
            if (ch.m_path == vg::VG_GlbAnimPath::Translation) {
                for (vg::VG_Size cf : check_frames) {
                    if (glm::length(ch.m_vec3_values[cf] - clip.m_frames[cf].m_biomech.m_bones[bi].m_local_translation) > 1e-4f) {
                        ok = false;
                    }
                }
                lt_last[bi] = ch.m_vec3_values.back();
            } else if (ch.m_path == vg::VG_GlbAnimPath::Rotation) {
                for (vg::VG_Size k = 1; k < ch.m_quat_values.size(); ++k) {
                    if (glm::dot(ch.m_quat_values[k], ch.m_quat_values[k - 1]) < -1e-5f) {
                        std::printf("  [diag] GLB quat hemisphere flip at bone=%zu frame=%zu\n", bi, k);
                        ok = false;
                    }
                }
                for (vg::VG_Size cf : check_frames) {
                    const float qdot = std::abs(glm::dot(ch.m_quat_values[cf], clip.m_frames[cf].m_biomech.m_bones[bi].m_local_rotation));
                    if (1.0f - qdot > 1e-4f) ok = false;
                }
                lr_last[bi] = ch.m_quat_values.back();
            }
        }

        // Skinning del Ãºltimo frame reconstruido desde el GLB recargado vs malla live
        for (vg::VG_Size b = 0; b < bone_count; ++b) {
            last_local[b] = glm::translate(vg::VG_Mat4(1.0f), lt_last[b]) * glm::mat4_cast(lr_last[b]);
        }
        std::vector<vg::VG_Mat4> rec_global, rec_skin;
        std::vector<vg::VG_Vec3> rec_pos, rec_nrm;
        reloaded.m_armature.computeGlobalTransforms(last_local, rec_global);
        reloaded.m_armature.computeSkinMatrices(rec_global, rec_skin);
        vg::vg_skinMeshCpu(reloaded.m_mesh, rec_skin, rec_pos, rec_nrm);

        float max_v_err = 0.0f;
        for (vg::VG_Size v = 0; v < std::min(live_pos.size(), rec_pos.size()); ++v) {
            max_v_err = std::max(max_v_err, glm::length(live_pos[v] - rec_pos[v]));
        }
        if (max_v_err > 1e-3f) {
            std::printf("  [diag] GLB skin roundtrip max_v_err=%.6f\n", max_v_err);
            ok = false;
        }
    }

    check(ok, "biomech_glb_export_and_roundtrip", "(GLB header, reload, channels, quat continuity, or skinning mismatch)");
}

void testGlbExportEdgeCases() {
    bool ok = true;
    const auto tmp_dir = std::filesystem::temp_directory_path();

    // Construir asset mÃ­nimo con esqueleto de 2 huesos
    vg::VG_GlbAsset asset;
    asset.m_armature.m_name = "TestRig";
    vg::VG_Bone b0{}, b1{};
    b0.m_name = "Root"; b0.m_parent_bone = -1; b0.m_node_index = 1; b0.m_rest_local_matrix = vg::VG_Mat4(1.0f);
    b1.m_name = "Child"; b1.m_parent_bone = 0; b1.m_node_index = 2; b1.m_rest_local_matrix = glm::translate(vg::VG_Mat4(1.0f), vg::VG_Vec3(0.0f, 1.0f, 0.0f));
    asset.m_armature.m_bones = {b0, b1};
    asset.m_armature.buildEvalOrder();

    // 1. Clip vacÃ­o devuelve false sin crear archivo
    const std::string empty_path = (tmp_dir / "vg_test_empty.glb").string();
    std::filesystem::remove(empty_path);
    vg::VG_AnimationClip empty_clip;
    if (vg::vg_exportBiomechGlb(empty_path, asset, empty_clip) || std::filesystem::exists(empty_path)) {
        ok = false;
    }

    // 2. Mismatch de boneCount devuelve false sin crear archivo
    vg::VG_AnimationClip bad_clip;
    bad_clip.m_biomech_meta.m_has_biomech = true;
    vg::VG_AnimationFrame bf0{};
    bf0.m_biomech.m_bones.resize(1);
    bad_clip.m_frames.push_back(bf0);
    if (vg::vg_exportBiomechGlb(empty_path, asset, bad_clip) || std::filesystem::exists(empty_path)) {
        ok = false;
    }

    // 3. Skeleton-only (sin malla) exporta GLB vÃ¡lido sin crash
    vg::VG_AnimationClip skel_clip;
    skel_clip.m_biomech_meta.m_has_biomech = true;
    vg::VG_AnimationFrame sf0{};
    sf0.m_time_sec = 0.0f;
    sf0.m_biomech.m_bones.resize(2);
    skel_clip.m_frames.push_back(sf0);
    const std::string skel_glb = (tmp_dir / "vg_test_skel_only.glb").string();
    if (!vg::vg_exportBiomechGlb(skel_glb, asset, skel_clip)) {
        ok = false;
    } else {
        {
            std::ifstream in(skel_glb, std::ios::binary | std::ios::ate);
            if (static_cast<size_t>(in.tellg()) < 28u) ok = false;
        }
        std::filesystem::remove(skel_glb);
    }

    // 4. Con malla + 1 Ãºnico frame + timestamps duplicados + NaN/Inf sanitizados
    asset.m_mesh.m_positions = {{0, 0, 0}, {1, 0, 0}, {0, 1, 0}};
    asset.m_mesh.m_normals = {{0, 0, 1}, {0, 0, 1}, {0, 0, 1}};
    asset.m_mesh.m_joint_indices = {vg::VG_UVec4(0), vg::VG_UVec4(1, 0, 0, 0), vg::VG_UVec4(1, 0, 0, 0)};
    asset.m_mesh.m_joint_weights = {vg::VG_Vec4(1, 0, 0, 0), vg::VG_Vec4(1, 0, 0, 0), vg::VG_Vec4(1, 0, 0, 0)};
    asset.m_mesh.m_indices = {0, 1, 2};
    vg::VG_SubMesh sm{}; sm.m_index_offset = 0; sm.m_index_count = 3; sm.m_material_index = -1;
    asset.m_mesh.m_submeshes = {sm};

    const std::string one_glb = (tmp_dir / "vg_test_one_frame.glb").string();
    vg::VG_GlbAsset reloaded_one;
    if (!vg::vg_exportBiomechGlb(one_glb, asset, skel_clip) ||
        !vg::vg_loadGlbAsset(one_glb, reloaded_one) ||
        reloaded_one.m_animations.size() != 1u ||
        reloaded_one.m_animations[0].m_channels.empty() ||
        reloaded_one.m_animations[0].m_channels[0].m_times_sec.size() != 1u) {
        ok = false;
    }
    std::filesystem::remove(one_glb);

    // Duplicados + NaN/Inf
    vg::VG_AnimationClip dup_clip;
    dup_clip.m_biomech_meta.m_has_biomech = true;
    vg::VG_AnimationFrame df0{}, df1{};
    df0.m_time_sec = 1.0f;
    df1.m_time_sec = 1.0f; // duplicado
    df0.m_biomech.m_bones.resize(2);
    df1.m_biomech.m_bones.resize(2);
    df1.m_biomech.m_bones[0].m_local_translation.x = std::numeric_limits<vg::VG_Real>::quiet_NaN();
    df1.m_biomech.m_bones[0].m_local_rotation.w = std::numeric_limits<vg::VG_Real>::infinity();
    dup_clip.m_frames.push_back(df0);
    dup_clip.m_frames.push_back(df1);

    const std::string dup_glb = (tmp_dir / "vg_test_dup_nan.glb").string();
    vg::VG_GlbAsset reloaded_dup;
    if (!vg::vg_exportBiomechGlb(dup_glb, asset, dup_clip) ||
        !vg::vg_loadGlbAsset(dup_glb, reloaded_dup) ||
        reloaded_dup.m_animations.size() != 1u) {
        ok = false;
    } else {
        for (const auto& ch : reloaded_dup.m_animations[0].m_channels) {
            if (ch.m_times_sec.size() != 2u || !(ch.m_times_sec[1] > ch.m_times_sec[0])) ok = false;
            for (const auto& v : ch.m_vec3_values) {
                if (!std::isfinite(v.x) || !std::isfinite(v.y) || !std::isfinite(v.z)) ok = false;
            }
            for (const auto& q : ch.m_quat_values) {
                if (!std::isfinite(q.x) || !std::isfinite(q.y) || !std::isfinite(q.z) || !std::isfinite(q.w)) ok = false;
            }
        }
    }
    std::filesystem::remove(dup_glb);

    check(ok, "glb_export_edge_cases", "(empty, mismatch, skeleton-only, 1-frame, duplicate time, or NaN sanitization failed)");
}

void testStanceFootNoSliding() {
    vg::VG_GlbAsset asset;
    if (!vg::vg_loadGlbAsset("assets/anatomical_human.glb", asset)) {
        check(false, "stance_foot_no_sliding", "(missing assets/anatomical_human.glb)");
        return;
    }

    vg::VG_RigidBodySystem bodies;
    bodies.reserve(32);
    vg::VG_BiomechSystem biomech;
    vg::VG_BiomechRigBinding binding;
    vg::vg_buildBiomechRigFromArmature(asset.m_armature, bodies, biomech, binding, {0.0f, 0.02f, 0.0f}, 1);

    vg::VG_ActiveRagdollController ctrl;
    ctrl.init(bodies, binding);
    ctrl.m_behavior = vg::VG_RagdollBehavior::WalkCycle;
    ctrl.m_walk_speed_mps = 1.25f;

    const vg::VG_Index rb_pelvis = binding.m_bone_to_rigid[static_cast<vg::VG_Size>(ctrl.m_pelvis_bone)];
    const vg::VG_Index rb_fl = binding.m_bone_to_rigid[static_cast<vg::VG_Size>(ctrl.m_foot_l_bone)];
    const vg::VG_Index rb_fr = binding.m_bone_to_rigid[static_cast<vg::VG_Size>(ctrl.m_foot_r_bone)];

    const vg::VG_Real sub_dt = vg::VG_DEFAULT_FIXED_DT_SEC / static_cast<vg::VG_Real>(vg::VG_DEFAULT_SUBSTEPS);

    bool prev_pl = false, prev_pr = false;
    vg::VG_Vec3 start_l(0.0f), start_r(0.0f);
    int plants_l = 0, plants_r = 0;
    vg::VG_Real max_slip_l = 0.0f, max_slip_r = 0.0f;
    vg::VG_Real sum_frame_slip = 0.0f;
    int planted_frames = 0;

    for (int f = 0; f < 180; ++f) {
        for (vg::VG_Index s = 0; s < vg::VG_DEFAULT_SUBSTEPS; ++s) {
            ctrl.step(bodies, biomech, binding, 0.0f, nullptr, sub_dt);
            vg::vg_stepRigidBodiesWithConstraints(
                bodies, {0.0f, -9.81f, 0.0f}, 0.0f, sub_dt, 1,
                [&](vg::VG_RigidBodySystem& rb, vg::VG_Real h) {
                    ctrl.solvePoseMotorsXPBD(rb, binding, h);
                    biomech.solve(rb, h);
                }
            );
        }

        if (f >= 20) {
            const vg::VG_Vec3 pl = bodies.m_positions[rb_fl];
            const vg::VG_Vec3 pr = bodies.m_positions[rb_fr];
            if (ctrl.m_foot_l_planted) {
                if (!prev_pl) { start_l = pl; ++plants_l; }
                const vg::VG_Real d = glm::length(vg::VG_Vec2(pl.x - start_l.x, pl.z - start_l.z));
                max_slip_l = std::max(max_slip_l, d);
                sum_frame_slip += d;
                ++planted_frames;
            }
            if (ctrl.m_foot_r_planted) {
                if (!prev_pr) { start_r = pr; ++plants_r; }
                const vg::VG_Real d = glm::length(vg::VG_Vec2(pr.x - start_r.x, pr.z - start_r.z));
                max_slip_r = std::max(max_slip_r, d);
                sum_frame_slip += d;
                ++planted_frames;
            }
            prev_pl = ctrl.m_foot_l_planted;
            prev_pr = ctrl.m_foot_r_planted;
        }
    }

    const vg::VG_Real avg_slip = (planted_frames > 0) ? (sum_frame_slip / static_cast<vg::VG_Real>(planted_frames)) : 1.0f;
    const vg::VG_Real max_slip = std::max(max_slip_l, max_slip_r);
    const vg::VG_Real walk_z = bodies.m_positions[rb_pelvis].z;

    // Verificar que un empujÃ³n fuerte libera los pies plantados (no se queda pegado al suelo)
    const vg::VG_Index rb_chest = binding.m_bone_to_rigid[static_cast<vg::VG_Size>(ctrl.m_chest_bone)];
    bodies.m_linear_velocities[rb_chest] += vg::VG_Vec3(5.0f, 0.2f, 0.0f);
    ctrl.m_balance_health = 0.25f;
    ctrl.step(bodies, biomech, binding, 0.0f, nullptr, sub_dt);
    const bool released_on_shove = (!ctrl.m_foot_l_planted && !ctrl.m_foot_r_planted);

    const bool ok =
        plants_l >= 2 && plants_r >= 2 &&
        walk_z > 2.0f &&
        avg_slip < 0.035f &&
        max_slip < 0.065f &&
        released_on_shove;
    if (!ok) {
        std::printf("  [diag] stance_slip: plants=(%d,%d) walk_z=%.2f avg_slip=%.4fm max_slip=(%.4f,%.4f)m rel=%d\n",
            plants_l, plants_r, walk_z, avg_slip, max_slip_l, max_slip_r, released_on_shove ? 1 : 0);
    }
    check(ok, "stance_foot_no_sliding", "(stance foot slipped too far or did not release on shove)");
}

void testMotionGraphTransitionsBlendAndJsonRoundtrip() {
    vg::VG_GlbAsset asset;
    if (!vg::vg_loadGlbAsset("assets/anatomical_human.glb", asset)) {
        check(false, "motion_graph_transitions_blend_and_roundtrip", "(missing assets/anatomical_human.glb)");
        return;
    }

    vg::VG_MotionGraph graph;
    auto s_stand = vg::vg_makeMotionPreset(0, {40.0f, 60.0f});
    s_stand.m_duration_sec = 0.4f;
    auto s_walk = vg::vg_makeMotionPreset(1, {240.0f, 60.0f});
    s_walk.m_duration_sec = 0.6f;
    auto s_wave = vg::vg_makeMotionPreset(5, {440.0f, 60.0f});
    s_wave.m_duration_sec = 0.5f;
    auto s_shove = vg::vg_makeMotionPreset(7, {640.0f, 60.0f});
    s_shove.m_duration_sec = 0.4f;

    const vg::VG_Index id_stand = graph.addState(s_stand);
    const vg::VG_Index id_walk  = graph.addState(s_walk);
    const vg::VG_Index id_wave  = graph.addState(s_wave);
    const vg::VG_Index id_shove = graph.addState(s_shove);
    const vg::VG_Index id_walk_wave = graph.createDerivedBlendedState(id_walk, id_wave, 0.9f, "Walk+Wave");

    bool ok = (id_walk_wave != 0);
    if (const vg::VG_MotionState* ww = graph.findState(id_walk_wave)) {
        if (ww->m_behavior != vg::VG_RagdollBehavior::WalkCycle ||
            ww->m_pose_mods.m_upper_body_override < 0.85f ||
            ww->m_pose_mods.m_arm_r_pitch_rad > -1.5f) {
            ok = false;
        }
    } else {
        ok = false;
    }

    graph.m_entry_state_id = id_stand;
    graph.addTransition(id_stand, id_walk, vg::VG_MotionCondition::AfterDuration, 0.20f);
    graph.addTransition(id_walk, id_walk_wave, vg::VG_MotionCondition::AfterDuration, 0.20f);
    graph.addTransition(id_walk_wave, id_shove, vg::VG_MotionCondition::AfterDuration, 0.10f);

    // Roundtrip JSON (.vggraph)
    const std::string tmp_graph = (std::filesystem::temp_directory_path() / "vg_test_motion_graph.vggraph").string();
    const bool saved = vg::vg_saveMotionGraphJson(tmp_graph, graph);
    vg::VG_MotionGraph loaded;
    const bool imported = saved && vg::vg_loadMotionGraphJson(tmp_graph, loaded);
    std::filesystem::remove(tmp_graph);

    if (!imported || loaded.m_states.size() != graph.m_states.size() ||
        loaded.m_transitions.size() != graph.m_transitions.size() ||
        loaded.m_entry_state_id != id_stand) {
        ok = false;
    }

    // Ejecutar grafo cargado sobre el humano anatÃ³mico real hasta completar la secuencia
    vg::VG_RigidBodySystem bodies;
    bodies.reserve(32);
    vg::VG_BiomechSystem biomech;
    vg::VG_BiomechRigBinding binding;
    vg::vg_buildBiomechRigFromArmature(asset.m_armature, bodies, biomech, binding, {0.0f, 0.02f, 0.0f}, 1);

    vg::VG_ActiveRagdollController ctrl;
    ctrl.init(bodies, binding);
    loaded.m_enabled = true;
    loaded.resetRuntime();

    vg::VG_Vec3 gravity{0.0f, -9.81f, 0.0f};
    const vg::VG_Real dt = vg::VG_DEFAULT_FIXED_DT_SEC;
    const vg::VG_Real h = dt / 8.0f;
    bool visited_walk = false, visited_blend = false, visited_shove = false;

    for (int f = 0; f < 160; ++f) {
        loaded.evaluate(dt, bodies, binding, ctrl, gravity);
        if (loaded.m_current_state_id == id_walk) visited_walk = true;
        if (loaded.m_current_state_id == id_walk_wave) visited_blend = true;
        if (loaded.m_current_state_id == id_shove) visited_shove = true;
        for (int s = 0; s < 8; ++s) {
            ctrl.step(bodies, biomech, binding, 0.0f, nullptr, h, gravity);
            vg::vg_stepRigidBodiesWithConstraints(bodies, gravity, 0.0f, h, 1,
                [&](vg::VG_RigidBodySystem& r, vg::VG_Real sub_h) {
                    ctrl.solvePoseMotorsXPBD(r, binding, sub_h);
                    biomech.solve(r, sub_h);
                });
        }
        if (loaded.m_finished) break;
    }

    const vg::VG_Index rb_pelvis = binding.m_bone_to_rigid[static_cast<vg::VG_Size>(ctrl.m_pelvis_bone)];
    if (!loaded.m_finished || !visited_walk || !visited_blend || !visited_shove ||
        !std::isfinite(bodies.m_positions[rb_pelvis].z) || bodies.m_positions[rb_pelvis].z < 0.45f) {
        std::printf("  [diag] mg: fin=%d vis=(%d,%d,%d) pz=%.2f\n",
            loaded.m_finished ? 1 : 0, visited_walk ? 1 : 0, visited_blend ? 1 : 0, visited_shove ? 1 : 0,
            bodies.m_positions[rb_pelvis].z);
        ok = false;
    }

    check(ok, "motion_graph_transitions_blend_and_roundtrip", "(derived blend, transitions, JSON roundtrip, or physics execution failed)");
}

void testClysmBrisaImportColorsAndWalk() {
    vg::VG_GlbAsset asset;
    if (!vg::vg_loadGlbAsset("assets/brisa.glb", asset)) {
        check(false, "clysm_brisa_import_colors_and_walk", "(could not load assets/brisa.glb)");
        return;
    }

    bool ok = (asset.m_armature.boneCount() == 32u) &&
              (asset.m_mesh.m_submeshes.size() == 6u) &&
              asset.m_mesh.hasColors() &&
              asset.m_mesh.hasSkinning();

    // Verificar que COLOR_0 contiene colores reales (no todo blanco)
    bool has_non_white = false;
    for (const vg::VG_Vec4& c : asset.m_mesh.m_colors) {
        if (c.r < 0.95f || c.g < 0.95f || c.b < 0.95f) {
            has_non_white = true;
            break;
        }
    }
    if (!has_non_white) ok = false;

    vg::VG_Scene sc;
    vg::VG_ParticleSystem pts;
    vg::VG_RigidBodySystem bodies;
    bodies.reserve(40);
    vg::VG_BiomechSystem biomech;
    vg::VG_BiomechRigBinding binding;
    vg::vg_buildBiomechRigFromArmature(asset.m_armature, bodies, biomech, binding, {0.0f, 0.02f, 0.0f}, 1);
    const bool profile_ok = vg::vg_applyClysmCharacterProfileJson("assets/brisa.json", asset.m_armature, binding, biomech);
    if (!profile_ok) ok = false;

    vg::VG_ActiveRagdollController ctrl;
    if (!ctrl.init(bodies, binding) || ctrl.m_pelvis_bone < 0 || ctrl.m_foot_l_bone < 0 || ctrl.m_foot_r_bone < 0) {
        ok = false;
    }
    ctrl.m_behavior = vg::VG_RagdollBehavior::WalkCycle;
    ctrl.m_walk_speed_mps = 1.20f;

    vg::VG_AnimationClip clip;
    const vg::VG_Real dt = vg::VG_DEFAULT_FIXED_DT_SEC;
    const vg::VG_Real h = dt / 8.0f;
    for (int f = 0; f < 60; ++f) {
        for (int s = 0; s < 8; ++s) {
            ctrl.step(bodies, biomech, binding, 0.0f, nullptr, h);
            vg::vg_stepRigidBodiesWithConstraints(bodies, {0.0f, -9.81f, 0.0f}, 0.0f, h, 1,
                [&](vg::VG_RigidBodySystem& rb, vg::VG_Real sub_h) {
                    ctrl.solvePoseMotorsXPBD(rb, binding, sub_h);
                    biomech.solve(rb, sub_h);
                });
        }
        if (f % 10 == 0) {
            clip.recordFrame(static_cast<vg::VG_Real>(f) * dt, static_cast<uint64_t>(f), sc, pts, bodies, &asset.m_armature, &binding, &biomech, &ctrl);
        }
    }

    const vg::VG_Index rb_pelvis = binding.m_bone_to_rigid[static_cast<vg::VG_Size>(ctrl.m_pelvis_bone)];
    const vg::VG_Vec3 final_p = bodies.m_positions[rb_pelvis];
    if (!std::isfinite(final_p.y) || final_p.y < 0.65f || final_p.z < 0.40f) {
        std::printf("  [diag] brisa walk: final_p=(%.2f, %.2f, %.2f)\n", final_p.x, final_p.y, final_p.z);
        ok = false;
    }

    // Exportar .glb animado de Brisa y comprobar que conserva COLOR_0 y 32 huesos animados
    const std::string tmp_glb = (std::filesystem::temp_directory_path() / "vg_test_brisa_anim.glb").string();
    vg::VG_GlbAsset reloaded;
    if (!vg::vg_exportBiomechGlb(tmp_glb, asset, clip) ||
        !vg::vg_loadGlbAsset(tmp_glb, reloaded) ||
        !reloaded.m_mesh.hasColors() ||
        reloaded.m_armature.boneCount() != 32u ||
        reloaded.m_animations.empty()) {
        std::printf("  [diag] brisa GLB roundtrip failed\n");
        ok = false;
    }
    std::filesystem::remove(tmp_glb);

    check(ok, "clysm_brisa_import_colors_and_walk", "(brisa.glb COLOR_0, brisa.json springs, walk, or GLB export failed)");
}

void testSceneRemoveEntityReindexesCleanly() {
    vg::VG_Scene sc;
    vg::VG_ParticleSystem pts;
    vg::VG_XpbdSolver solver;
    vg::VG_RigidBodySystem rbs;

    const vg::VG_Index id_r1 = sc.addRigidBox(rbs, "Box1", {-1.0f, 1.0f, 0.0f}, {0.3f, 0.3f, 0.3f}, vg::vg_materialWood());
    const vg::VG_Index id_r2 = sc.addRigidBox(rbs, "Box2", { 1.0f, 1.0f, 0.0f}, {0.3f, 0.3f, 0.3f}, vg::vg_materialWood(), vg::VG_Quat(1,0,0,0), id_r1);
    const vg::VG_Index id_s1 = sc.addSoftCube(pts, solver, "Soft1", {-2.0f, 1.5f, 0.0f}, 0.5f, vg::vg_materialRubber());
    const vg::VG_Index id_s2 = sc.addSoftCube(pts, solver, "Soft2", { 2.0f, 1.5f, 0.0f}, 0.5f, vg::vg_materialRubber());

    bool ok = (sc.m_entities.size() == 4u && rbs.size() == 2u && pts.size() == 16u);

    // Borrar el padre rÃ­gido: Box2 debe re-emparentarse a raÃ­z y reindexarse a rigid_index=0
    if (!sc.removeEntity(id_r1, pts, solver, rbs)) ok = false;
    if (sc.m_entities.size() != 3u || rbs.size() != 1u) ok = false;
    if (const vg::VG_Entity* b2 = sc.findEntity(id_r2)) {
        if (b2->m_parent_id != vg::VG_INVALID_ENTITY_ID || b2->m_rigid_index != 0) ok = false;
    } else {
        ok = false;
    }

    // Borrar el primer soft-cube: Soft2 debe reindexarse a particle_begin=0 y simular sin explosiÃ³n
    if (!sc.removeEntity(id_s1, pts, solver, rbs)) ok = false;
    if (sc.m_entities.size() != 2u || pts.size() != 8u) ok = false;
    if (const vg::VG_Entity* s2 = sc.findEntity(id_s2)) {
        if (s2->m_particle_begin != 0u || s2->m_particle_count != 8u) ok = false;
    } else {
        ok = false;
    }

    for (int i = 0; i < 15; ++i) {
        solver.step(pts, vg::VG_DEFAULT_FIXED_DT_SEC, 4);
        vg::vg_stepRigidBodies(rbs, {0.0f, -9.81f, 0.0f}, 0.0f, vg::VG_DEFAULT_FIXED_DT_SEC, 4);
    }
    for (vg::VG_Size i = 0; i < pts.size(); ++i) {
        if (!std::isfinite(pts.m_positions[i].y)) ok = false;
    }
    if (!std::isfinite(rbs.m_positions[0].y)) ok = false;

    check(ok, "scene_remove_entity_reindexes_cleanly", "(rigid/soft deletion or SoA reindexing failed)");
}

void testBasicAnimPresetsAndPoseCapture() {
    vg::VG_GlbAsset asset;
    if (!vg::vg_loadGlbAsset("assets/brisa.glb", asset)) {
        check(false, "basic_anim_presets_and_pose_capture", "(could not load assets/brisa.glb)");
        return;
    }

    vg::VG_RigidBodySystem bodies;
    bodies.reserve(40);
    vg::VG_BiomechSystem biomech;
    vg::VG_BiomechRigBinding binding;
    vg::vg_buildBiomechRigFromArmature(asset.m_armature, bodies, biomech, binding, {0.0f, 0.02f, 0.0f}, 1);
    vg::vg_applyClysmCharacterProfileJson("assets/brisa.json", asset.m_armature, binding, biomech);

    vg::VG_ActiveRagdollController ctrl;
    ctrl.init(bodies, binding);

    // 1. Verificar que los nuevos presets bÃ¡sicos (Wave, Sit, Lie Down, Jump, Crouch Idle, Cheer) se crean y ejecutan estables
    bool ok = true;
    const int basic_presets[] = {5, 9, 10, 11, 12, 13};
    vg::VG_Vec3 gravity{0.0f, -9.81f, 0.0f};
    const vg::VG_Real dt = vg::VG_DEFAULT_FIXED_DT_SEC;
    const vg::VG_Real h = dt / 8.0f;

    vg::VG_MotionGraph g_roundtrip;
    for (int p : basic_presets) {
        vg::VG_MotionState st = vg::vg_makeMotionPreset(p);
        g_roundtrip.addState(st);
        ctrl.m_behavior = st.m_behavior;
        ctrl.m_walk_speed_mps = st.m_walk_speed_mps;
        ctrl.m_pose_mods = st.m_pose_mods;
        ctrl.m_balance_health = 1.0f;
        if (glm::length(st.m_entry_impulse) > 0.1f && ctrl.m_pelvis_bone >= 0) {
            const vg::VG_Index prb = binding.m_bone_to_rigid[static_cast<vg::VG_Size>(ctrl.m_pelvis_bone)];
            bodies.m_linear_velocities[prb] += st.m_entry_impulse;
        }
        for (int f = 0; f < 25; ++f) {
            for (int s = 0; s < 8; ++s) {
                ctrl.step(bodies, biomech, binding, 0.0f, nullptr, h, gravity);
                vg::vg_stepRigidBodiesWithConstraints(bodies, gravity, 0.0f, h, 1,
                    [&](vg::VG_RigidBodySystem& rb, vg::VG_Real sub_h) {
                        ctrl.solvePoseMotorsXPBD(rb, binding, sub_h);
                        biomech.solve(rb, sub_h);
                    });
            }
        }
        for (vg::VG_Size i = 0; i < bodies.size(); ++i) {
            if (!std::isfinite(bodies.m_positions[i].y)) ok = false;
        }
    }

    // Roundtrip JSON con los nuevos campos de pose (hip/knee/pel_y/wave)
    const std::string tmp_g = (std::filesystem::temp_directory_path() / "vg_test_basic_anims.vggraph").string();
    vg::VG_MotionGraph loaded_g;
    if (!vg::vg_saveMotionGraphJson(tmp_g, g_roundtrip) ||
        !vg::vg_loadMotionGraphJson(tmp_g, loaded_g) ||
        loaded_g.m_states.size() != 6u ||
        loaded_g.m_states[0].m_pose_mods.m_wave_amp_rad < 0.3f ||
        loaded_g.m_states[1].m_pose_mods.m_hip_l_flex_rad < 1.2f ||
        loaded_g.m_states[2].m_pose_mods.m_pelvis_y_offset_m > -0.5f) {
        ok = false;
    }
    std::filesystem::remove(tmp_g);

    // 2. Rotar manualmente un brazo y verificar que capturePoseModifiersFromBodies captura el Ã¡ngulo
    for (vg::VG_Size i = 0; i < ctrl.m_roles.size(); ++i) {
        if (ctrl.m_roles[i] == vg::VG_BoneRole::UpperArmR) {
            const vg::VG_Index rb = binding.m_bone_to_rigid[i];
            bodies.m_orientations[rb] = glm::angleAxis(-1.8f, vg::VG_Vec3(1.0f, 0.0f, 0.0f)) * ctrl.m_rest_orientations[i];
            break;
        }
    }
    const vg::VG_RagdollPoseModifiers captured = ctrl.capturePoseModifiersFromBodies(bodies, binding);
    if (captured.m_upper_body_override < 0.9f || captured.m_arm_r_pitch_rad > -1.0f) {
        std::printf("  [diag] capturePose arm_r_pitch=%.3f\n", captured.m_arm_r_pitch_rad);
        ok = false;
    }

    check(ok, "basic_anim_presets_and_pose_capture", "(preset stability, JSON roundtrip, or pose capture failed)");
}

void testMotionGraphRemoveAllAndRecover() {
    vg::VG_MotionGraph mg;
    mg.buildDefaultShowcaseGraph();
    bool ok = (mg.m_states.size() == 4 && mg.m_transitions.size() == 3);

    // 1. Eliminar estado intermedio limpia sus transiciones entrantes y salientes
    const vg::VG_Index mid_id = mg.m_states[1].m_id;
    if (!mg.removeState(mid_id) || mg.m_states.size() != 3 || mg.m_transitions.size() != 1) {
        ok = false;
    }

    // 2. Eliminar el entry state reasigna entry al primer estado restante
    const vg::VG_Index old_entry = mg.m_entry_state_id;
    if (!mg.removeState(old_entry) || mg.m_entry_state_id == 0 || mg.m_entry_state_id == old_entry) {
        ok = false;
    }

    // 3. Eliminar hasta dejar el grafo completamente vacÃ­o (incluso el Ãºltimo estado)
    while (!mg.m_states.empty()) {
        if (!mg.removeState(mg.m_states.front().m_id)) {
            ok = false;
            break;
        }
    }
    if (!mg.empty() || mg.m_entry_state_id != 0 || mg.m_current_state_id != 0 || !mg.m_transitions.empty()) {
        ok = false;
    }
    if (mg.removeState(999)) {
        ok = false;
    }

    // 4. Evaluar un grafo vacÃ­o habilitado no crashea ni corrompe gravedad
    vg::VG_RigidBodySystem bodies;
    vg::VG_BiomechRigBinding binding;
    vg::VG_ActiveRagdollController ctrl;
    vg::VG_Vec3 grav{0.0f, -9.81f, 0.0f};
    mg.m_enabled = true;
    mg.evaluate(vg::VG_DEFAULT_FIXED_DT_SEC, bodies, binding, ctrl, grav);
    if (std::abs(grav.y + 9.81f) > 1e-5f || std::abs(mg.totalSequenceDurationSec()) > 1e-5f) {
        ok = false;
    }

    // 5. AÃ±adir un nuevo estado tras vaciar recupera entry_state_id automÃ¡ticamente
    const vg::VG_Index new_id = mg.addState(vg::vg_makeMotionPreset(5, {40.0f, 60.0f}));
    if (new_id == 0 || mg.m_entry_state_id != new_id || mg.m_states.size() != 1) {
        ok = false;
    }

    check(ok, "motion_graph_remove_all_and_recover", "(removeState down to empty or recovery failed)");
}

} // namespace

int runExportSquarePatrolDemo() {
    vg::VG_GlbAsset asset;
    if (!vg::vg_loadGlbAsset("assets/anatomical_human.glb", asset) || asset.m_armature.empty()) {
        std::printf("[square-demo] Error: no se pudo cargar assets/anatomical_human.glb\n");
        return 1;
    }

    vg::VG_Scene sc;
    vg::VG_ParticleSystem pts;
    vg::VG_RigidBodySystem bodies;
    bodies.reserve(32);
    vg::VG_BiomechSystem biomech;
    vg::VG_BiomechRigBinding binding;
    vg::vg_buildBiomechRigFromArmature(asset.m_armature, bodies, biomech, binding, {0.0f, 0.02f, 0.0f}, 1);

    vg::VG_ActiveRagdollController ctrl;
    ctrl.init(bodies, binding);

    vg::VG_MotionGraph graph;
    graph.buildSquarePatrolDemoGraph();
    graph.m_enabled = true;
    graph.resetRuntime();

    std::filesystem::create_directories("assets");
    std::filesystem::create_directories("exports");
    vg::vg_saveMotionGraphJson("assets/square_patrol_demo.vggraph", graph);

    vg::VG_AnimationClip clip;
    vg::VG_CameraTrack cam_track;
    vg::VG_Vec3 gravity{0.0f, -9.81f, 0.0f};
    const vg::VG_Real dt = vg::VG_DEFAULT_FIXED_DT_SEC;
    const vg::VG_Real h = dt / static_cast<vg::VG_Real>(vg::VG_DEFAULT_SUBSTEPS);
    const vg::VG_Index rb_pelvis = binding.m_bone_to_rigid[static_cast<vg::VG_Size>(ctrl.m_pelvis_bone)];

    vg::VG_Vec3 cam_target_smooth = bodies.m_positions[rb_pelvis] + vg::VG_Vec3(0.0f, 0.05f, 0.0f);
    vg::VG_Vec3 cam_offset{2.2f, 1.45f, 2.6f};

    for (int f = 0; f < 1200; ++f) {
        const vg::VG_Real t_sec = static_cast<vg::VG_Real>(f) * dt;
        graph.evaluate(dt, bodies, binding, ctrl, gravity);
        for (vg::VG_Index s = 0; s < vg::VG_DEFAULT_SUBSTEPS; ++s) {
            ctrl.step(bodies, biomech, binding, 0.0f, nullptr, h, gravity);
            vg::vg_stepRigidBodiesWithConstraints(
                bodies, gravity, 0.0f, h, 1,
                [&](vg::VG_RigidBodySystem& rb, vg::VG_Real sub_h) {
                    ctrl.solvePoseMotorsXPBD(rb, binding, sub_h);
                    biomech.solve(rb, sub_h);
                }
            );
        }
        clip.recordFrame(t_sec, static_cast<uint64_t>(f), sc, pts, bodies, &asset.m_armature, &binding, &biomech, &ctrl);

        const vg::VG_Vec3 p = bodies.m_positions[rb_pelvis] + vg::VG_Vec3(0.0f, 0.05f, 0.0f);
        cam_target_smooth += (p - cam_target_smooth) * 0.14f;
        if (f % 15 == 0 || graph.m_finished) {
            vg::VG_CameraKeyframe kf{};
            kf.m_time_sec = t_sec;
            kf.m_target = cam_target_smooth;
            kf.m_position = cam_target_smooth + cam_offset;
            kf.m_fov_deg = 42.0f;
            kf.m_roll_deg = 0.0f;
            cam_track.addKeyframe(kf);
        }
        if (graph.m_finished) break;
    }

    vg::VG_GlbExportOptions opts{};
    opts.m_clip_name = "SquarePatrolDemo";
    const bool ok_jton = clip.exportJson("exports/square_patrol_demo.jton", true, false);
    const bool ok_glb = vg::vg_exportBiomechGlb("exports/square_patrol_demo.glb", asset, clip, opts);
    const bool ok_cam = vg::vg_saveCameraTrackJson("assets/square_patrol_camera.json", cam_track);

    const vg::VG_Vec3 final_p = bodies.m_positions[rb_pelvis];
    std::printf("[square-demo] frames=%zu dur=%.2fs final_pelvis=(%.2f, %.2f, %.2f) jton=%d glb=%d cam=%d\n",
        clip.frameCount(), clip.durationSec(), final_p.x, final_p.y, final_p.z,
        ok_jton ? 1 : 0, ok_glb ? 1 : 0, ok_cam ? 1 : 0);
    return (ok_jton && ok_glb && ok_cam && clip.frameCount() > 900) ? 0 : 1;
}

void testInputActionMapAndSerialization() {
    vg::VG_InputMap input;
    input.setContext(vg::VG_InputContext::OnFoot);

    // 1. Defaults y transiciones pressed -> held -> released
    input.clearRawKeys();
    input.setKeyState(vg::VG_KeyCode::W, true);
    input.setKeyState(vg::VG_KeyCode::Right, true);
    input.setKeyState(vg::VG_KeyCode::Space, true);
    input.update();

    const bool pressed_ok =
        input.isDown(vg::VG_InputAction::MoveForward) &&
        input.wasPressed(vg::VG_InputAction::MoveForward) &&
        input.isDown(vg::VG_InputAction::MoveRight) &&
        input.isDown(vg::VG_InputAction::PlayPause) &&
        input.isDown(vg::VG_InputAction::Jump) &&
        !input.isDown(vg::VG_InputAction::Throttle) && // Aislado por contexto Vehicle
        !input.isDown(vg::VG_InputAction::ObjMoveForward); // Aislado por contexto Object

    const vg::VG_Vec2 move_onfoot = input.getMoveAxis2D();
    const bool axis_onfoot_ok = (std::fabs(move_onfoot.x - 1.0f) < 1e-5f) && (std::fabs(move_onfoot.y - 1.0f) < 1e-5f);

    // Segundo frame manteniendo W y soltando Right
    input.clearRawKeys();
    input.setKeyState(vg::VG_KeyCode::W, true);
    input.update();
    const bool held_release_ok =
        input.isDown(vg::VG_InputAction::MoveForward) &&
        !input.wasPressed(vg::VG_InputAction::MoveForward) &&
        !input.isDown(vg::VG_InputAction::MoveRight) &&
        input.wasReleased(vg::VG_InputAction::MoveRight);

    // 2. Cambio de contexto a Vehicle y Object
    input.setContext(vg::VG_InputContext::Vehicle);
    input.clearRawKeys();
    input.setKeyState(vg::VG_KeyCode::A, true);
    input.setKeyState(vg::VG_KeyCode::S, true);
    input.update();
    const vg::VG_Vec2 move_veh = input.getMoveAxis2D();
    const bool vehicle_ok =
        input.isDown(vg::VG_InputAction::SteerLeft) &&
        input.isDown(vg::VG_InputAction::BrakeReverse) &&
        !input.isDown(vg::VG_InputAction::MoveLeft) &&
        (std::fabs(move_veh.x + 1.0f) < 1e-5f) &&
        (std::fabs(move_veh.y + 1.0f) < 1e-5f);

    input.setContext(vg::VG_InputContext::Object);
    input.clearRawKeys();
    input.setKeyState(vg::VG_KeyCode::Q, true);
    input.update();
    const bool object_ok =
        input.isDown(vg::VG_InputAction::ObjMoveUp) &&
        (std::fabs(input.getAxis(vg::VG_InputAction::ObjMoveDown, vg::VG_InputAction::ObjMoveUp) - 1.0f) < 1e-5f);

    // 3. Round-trip JSON + fallback ante archivo ausente o corrupto
    const std::filesystem::path tmp_path = std::filesystem::temp_directory_path() / "vg_test_input_bindings.json";
    const std::filesystem::path missing_path = std::filesystem::temp_directory_path() / "vg_test_missing_input_bindings.json";
    const std::filesystem::path corrupt_path = std::filesystem::temp_directory_path() / "vg_test_corrupt_input_bindings.json";
    std::error_code ec;
    std::filesystem::remove(tmp_path, ec);
    std::filesystem::remove(missing_path, ec);
    std::filesystem::remove(corrupt_path, ec);

    input.setBinding(vg::VG_InputAction::Jump, vg::VG_KeyCode::E, vg::VG_KeyCode::Num1);
    input.setBinding(vg::VG_InputAction::Horn, vg::VG_KeyCode::K, vg::VG_KeyCode::None);
    const bool saved = input.saveToJson(tmp_path);

    vg::VG_InputMap loaded;
    const bool loaded_ok = loaded.loadFromJson(tmp_path);
    const vg::VG_ActionBinding jump_b = loaded.getBinding(vg::VG_InputAction::Jump);
    const vg::VG_ActionBinding horn_b = loaded.getBinding(vg::VG_InputAction::Horn);
    const bool roundtrip_ok = saved && loaded_ok &&
        jump_b.m_primary == vg::VG_KeyCode::E &&
        jump_b.m_secondary == vg::VG_KeyCode::Num1 &&
        horn_b.m_primary == vg::VG_KeyCode::K &&
        horn_b.m_secondary == vg::VG_KeyCode::None;

    const bool missing_fallback = !loaded.loadFromJson(missing_path) &&
        loaded.getBinding(vg::VG_InputAction::Jump).m_primary == vg::VG_KeyCode::Space;

    {
        std::ofstream bad(corrupt_path, std::ios::binary | std::ios::trunc);
        bad << "{ invalid json!!!";
    }
    const bool corrupt_fallback = !loaded.loadFromJson(corrupt_path) &&
        loaded.getBinding(vg::VG_InputAction::Throttle).m_primary == vg::VG_KeyCode::W;

    std::filesystem::remove(tmp_path, ec);
    std::filesystem::remove(corrupt_path, ec);

    check(
        pressed_ok && axis_onfoot_ok && held_release_ok && vehicle_ok && object_ok &&
        roundtrip_ok && missing_fallback && corrupt_fallback,
        "input_action_map_and_serialization",
        "(context isolation, axis resolution, or JSON roundtrip/fallback failed)"
    );
}

void testRecordToggleInput() {
    vg::VG_InputMap input;
    const bool ctx_ok = vg::vg_inputActionContext(vg::VG_InputAction::RecordToggle) == vg::VG_InputContext::Global;
    const bool default_ok = input.getBinding(vg::VG_InputAction::RecordToggle).m_primary == vg::VG_KeyCode::F8;

    input.setContext(vg::VG_InputContext::Vehicle);
    input.clearRawKeys();
    input.setKeyState(vg::VG_KeyCode::F8, true);
    input.update();
    const bool global_active = input.wasPressed(vg::VG_InputAction::RecordToggle);

    const std::filesystem::path p1 = std::filesystem::temp_directory_path() / "vg_test_record_toggle.json";
    const std::filesystem::path p2 = std::filesystem::temp_directory_path() / "vg_test_record_toggle_old.json";
    std::error_code ec;
    input.setBinding(vg::VG_InputAction::RecordToggle, vg::VG_KeyCode::F9, vg::VG_KeyCode::None);
    const bool saved = input.saveToJson(p1);
    vg::VG_InputMap loaded;
    const bool rt_ok = saved && loaded.loadFromJson(p1) &&
        loaded.getBinding(vg::VG_InputAction::RecordToggle).m_primary == vg::VG_KeyCode::F9;

    {
        std::ofstream old(p2, std::ios::binary | std::ios::trunc);
        old << "{\n  \"version\": 1,\n  \"bindings\": {\n"
            << "    \"Jump\": { \"context\": \"OnFoot\", \"primary\": \"E\", \"secondary\": \"None\" }\n  }\n}\n";
    }
    vg::VG_InputMap legacy;
    const bool legacy_ok = legacy.loadFromJson(p2) &&
        legacy.getBinding(vg::VG_InputAction::Jump).m_primary == vg::VG_KeyCode::E &&
        legacy.getBinding(vg::VG_InputAction::RecordToggle).m_primary == vg::VG_KeyCode::F8;
    std::filesystem::remove(p1, ec);
    std::filesystem::remove(p2, ec);

    check(ctx_ok && default_ok && global_active && rt_ok && legacy_ok,
        "input_record_toggle", "(RecordToggle context/default/roundtrip/legacy load failed)");
}

void testAnimationClipTrim() {
    vg::VG_AnimationClip clip;
    for (int i = 0; i < 6; ++i) {
        vg::VG_AnimationFrame f;
        f.m_time_sec = 1.0f + 0.5f * static_cast<float>(i);
        f.m_step = static_cast<uint64_t>(i);
        vg::VG_EntityKeyframe kf;
        kf.m_entity_id = 1;
        kf.m_position = vg::VG_Vec3(static_cast<float>(i), 0.0f, 0.0f);
        f.m_entities.push_back(kf);
        f.m_biomech.m_bones.resize(2);
        f.m_biomech.m_flesh_deltas.assign(3, vg::VG_Vec3(static_cast<float>(i)));
        clip.m_frames.push_back(std::move(f));
    }
    clip.m_biomech_meta.m_has_biomech = true;

    const bool bad1 = !clip.trim(3, 2);
    const bool bad2 = !clip.trim(0, 6);
    const bool unchanged = clip.frameCount() == 6 && std::fabs(clip.m_frames.front().m_time_sec - 1.0f) < 1e-6f;
    vg::VG_AnimationClip empty;
    const bool bad3 = !empty.trim(0, 0);

    const bool ok = clip.trim(2, 4);
    const bool shape_ok = ok && clip.frameCount() == 3 &&
        clip.m_frames[0].m_time_sec == 0.0f &&
        std::fabs(clip.m_frames[1].m_time_sec - 0.5f) < 1e-6f &&
        std::fabs(clip.m_frames[2].m_time_sec - 1.0f) < 1e-6f &&
        std::fabs(clip.durationSec() - 1.0f) < 1e-6f &&
        clip.m_frames[0].m_step == 2 && clip.m_frames[2].m_step == 4;
    const bool bio_ok = clip.hasBiomechFrames() && clip.biomechFrameCount() == 3 &&
        clip.m_frames[0].m_biomech.m_bones.size() == 2 &&
        clip.m_frames[0].m_biomech.m_flesh_deltas.size() == 3 &&
        std::fabs(clip.m_frames[2].m_biomech.m_flesh_deltas[0].x - 4.0f) < 1e-6f &&
        std::fabs(clip.m_frames[0].m_entities[0].m_position.x - 2.0f) < 1e-6f;

    check(bad1 && bad2 && bad3 && unchanged && shape_ok && bio_ok,
        "animation_clip_trim", "(trim range validation, time renormalization or biomech preservation failed)");
}

void testVehicleInputFromMapAndContextIsolation() {
    vg::VG_InputMap input;
    input.setContext(vg::VG_InputContext::Vehicle);
    input.clearRawKeys();
    input.setKeyState(vg::VG_KeyCode::W, true);
    input.setKeyState(vg::VG_KeyCode::D, true);
    input.setKeyState(vg::VG_KeyCode::B, true);
    input.update();

    const vg::VG_VehicleInput vi = vg::vg_vehicleInputFromMap(input);
    const bool drive_ok =
        std::abs(vi.m_throttle - 1.0f) < 1e-5f &&
        std::abs(vi.m_steer - 1.0f) < 1e-5f &&
        vi.m_handbrake;

    // En otro contexto (ej. OnFoot) las acciones de vehÃ­culo deben permanecer a cero
    input.setContext(vg::VG_InputContext::OnFoot);
    input.update();
    const vg::VG_VehicleInput isolated = vg::vg_vehicleInputFromMap(input);
    const bool isolated_ok =
        std::abs(isolated.m_throttle) < 1e-5f &&
        std::abs(isolated.m_steer) < 1e-5f &&
        !isolated.m_handbrake;

    // Remapeo personalizado de Throttle y SteerLeft
    input.setContext(vg::VG_InputContext::Vehicle);
    input.setBinding(vg::VG_InputAction::BrakeReverse, vg::VG_KeyCode::K, vg::VG_KeyCode::None);
    input.setBinding(vg::VG_InputAction::SteerLeft, vg::VG_KeyCode::J, vg::VG_KeyCode::None);
    input.clearRawKeys();
    input.setKeyState(vg::VG_KeyCode::K, true);
    input.setKeyState(vg::VG_KeyCode::J, true);
    input.update();
    const vg::VG_VehicleInput remapped = vg::vg_vehicleInputFromMap(input);
    const bool remap_ok =
        std::abs(remapped.m_throttle + 1.0f) < 1e-5f &&
        std::abs(remapped.m_steer + 1.0f) < 1e-5f &&
        !remapped.m_handbrake;

    check(
        drive_ok && isolated_ok && remap_ok,
        "vehicle_input_from_map_and_context_isolation",
        "(vg_vehicleInputFromMap mapping, context isolation, or custom binding failed)"
    );
}

void testGamepadGrabThrowAndAxes() {
    const auto approx = [](float a, float b) { return std::fabs(a - b) < 1e-4f; };

    // 1. Grab/Throw: OnFoot, aislados frente a Vehicle/Object
    vg::VG_InputMap input;
    const bool ctx_ok =
        vg::vg_inputActionContext(vg::VG_InputAction::Grab) == vg::VG_InputContext::OnFoot &&
        vg::vg_inputActionContext(vg::VG_InputAction::Throw) == vg::VG_InputContext::OnFoot &&
        vg::vg_inputActionFromName("Grab") == vg::VG_InputAction::Grab &&
        vg::vg_inputActionFromName("Throw") == vg::VG_InputAction::Throw;
    const bool defaults_ok =
        input.getBinding(vg::VG_InputAction::Grab).m_primary == vg::VG_KeyCode::E &&
        input.getBinding(vg::VG_InputAction::Grab).m_gamepad == vg::VG_KeyCode::GamepadWest &&
        input.getBinding(vg::VG_InputAction::Throw).m_primary == vg::VG_KeyCode::Q &&
        input.getBinding(vg::VG_InputAction::Throw).m_gamepad == vg::VG_KeyCode::GamepadRB &&
        input.getBinding(vg::VG_InputAction::Jump).m_primary == vg::VG_KeyCode::Space &&
        input.getBinding(vg::VG_InputAction::Jump).m_gamepad == vg::VG_KeyCode::GamepadSouth;

    input.setContext(vg::VG_InputContext::OnFoot);
    input.clearRawKeys();
    input.setKeyState(vg::VG_KeyCode::E, true);
    input.setKeyState(vg::VG_KeyCode::GamepadRB, true);
    input.update();
    const bool onfoot_ok = input.isDown(vg::VG_InputAction::Grab) && input.isDown(vg::VG_InputAction::Throw);

    input.setContext(vg::VG_InputContext::Vehicle);
    input.update();
    const bool veh_iso = !input.isDown(vg::VG_InputAction::Grab) && !input.isDown(vg::VG_InputAction::Throw);
    input.setContext(vg::VG_InputContext::Object);
    input.update();
    const bool obj_iso = !input.isDown(vg::VG_InputAction::Grab) && !input.isDown(vg::VG_InputAction::Throw);

    // 2. BotÃ³n de mando, sin teclado
    input.setContext(vg::VG_InputContext::OnFoot);
    input.clearRawKeys();
    input.setKeyState(vg::VG_KeyCode::GamepadSouth, true);
    input.update();
    const bool pad_button_ok = input.isDown(vg::VG_InputAction::Jump) && !input.isDown(vg::VG_InputAction::Grab);

    // 3. Deadzone y ejes
    input.clearRawKeys();
    input.setGamepadAxis(vg::VG_GamepadAxis::LeftX, 0.10f);
    input.setGamepadAxis(vg::VG_GamepadAxis::RightY, -0.05f);
    const bool dead_ok = approx(input.getGamepadAxis(vg::VG_GamepadAxis::LeftX), 0.0f) &&
        approx(input.getLookAxis2D().y, 0.0f);
    input.setGamepadAxis(vg::VG_GamepadAxis::LeftX, 1.0f);
    input.setGamepadAxis(vg::VG_GamepadAxis::LeftY, -0.575f); // (0.575-0.15)/0.85 = 0.5
    input.setGamepadAxis(vg::VG_GamepadAxis::RightX, 1.0f);
    input.setGamepadAxis(vg::VG_GamepadAxis::RightY, 1.0f);
    input.setGamepadAxis(vg::VG_GamepadAxis::LeftTrigger, 1.5f);
    const vg::VG_Vec2 mv = input.getMoveAxis2D();
    const vg::VG_Vec2 lk = input.getLookAxis2D();
    const bool axes_ok = approx(mv.x, 1.0f) && approx(mv.y, -0.5f) && approx(lk.x, 1.0f) && approx(lk.y, 1.0f) &&
        approx(input.getGamepadAxis(vg::VG_GamepadAxis::LeftTrigger), 1.0f);

    // Teclado + stick con clamp
    input.update();
    input.setKeyState(vg::VG_KeyCode::D, true);
    input.update();
    const bool clamp_ok = approx(input.getMoveAxis2D().x, 1.0f);
    const bool conn_ok = !input.isGamepadConnected();
    input.setGamepadConnected(true);
    const bool conn2_ok = conn_ok && input.isGamepadConnected();
    input.clearRawKeys();
    const bool clear_ok = approx(input.getGamepadAxis(vg::VG_GamepadAxis::LeftX), 0.0f);

    // 4. VehÃ­culo: gatillos + direcciÃ³n analÃ³gica
    vg::VG_InputMap veh;
    veh.setContext(vg::VG_InputContext::Vehicle);
    veh.clearRawKeys();
    veh.setGamepadAxis(vg::VG_GamepadAxis::RightTrigger, 0.75f);
    veh.setGamepadAxis(vg::VG_GamepadAxis::LeftTrigger, 0.25f);
    veh.setGamepadAxis(vg::VG_GamepadAxis::LeftX, -1.0f);
    veh.update();
    const vg::VG_VehicleInput vi = vg::vg_vehicleInputFromMap(veh);
    const bool veh_ok = approx(vi.m_throttle, 0.5f) && approx(vi.m_steer, -1.0f) && !vi.m_handbrake;
    veh.setKeyState(vg::VG_KeyCode::W, true);
    veh.setKeyState(vg::VG_KeyCode::GamepadEast, true);
    veh.update();
    const vg::VG_VehicleInput vi2 = vg::vg_vehicleInputFromMap(veh);
    const bool veh_clamp_ok = approx(vi2.m_throttle, 1.0f) && vi2.m_handbrake;

    // 5. JSON: round-trip con "gamepad" + carga de JSON antiguo
    const std::filesystem::path p1 = std::filesystem::temp_directory_path() / "vg_test_gamepad_bindings.json";
    const std::filesystem::path p2 = std::filesystem::temp_directory_path() / "vg_test_gamepad_bindings_old.json";
    std::error_code ec;
    vg::VG_InputMap src;
    src.setBinding(vg::VG_InputAction::Grab, vg::VG_KeyCode::G, vg::VG_KeyCode::None, vg::VG_KeyCode::GamepadLB);
    src.setGamepadKey(vg::VG_InputAction::Throw, vg::VG_KeyCode::GamepadDpadUp);
    vg::VG_InputMap dst;
    const bool rt_ok = src.saveToJson(p1) && dst.loadFromJson(p1) &&
        dst.getBinding(vg::VG_InputAction::Grab).m_primary == vg::VG_KeyCode::G &&
        dst.getBinding(vg::VG_InputAction::Grab).m_gamepad == vg::VG_KeyCode::GamepadLB &&
        dst.getBinding(vg::VG_InputAction::Throw).m_gamepad == vg::VG_KeyCode::GamepadDpadUp;
    {
        std::ofstream old(p2, std::ios::binary | std::ios::trunc);
        old << "{\n  \"version\": 1,\n  \"bindings\": {\n"
            << "    \"Jump\": { \"context\": \"OnFoot\", \"primary\": \"E\", \"secondary\": \"None\" }\n  }\n}\n";
    }
    vg::VG_InputMap legacy;
    const bool legacy_ok = legacy.loadFromJson(p2) &&
        legacy.getBinding(vg::VG_InputAction::Jump).m_primary == vg::VG_KeyCode::E &&
        legacy.getBinding(vg::VG_InputAction::Jump).m_gamepad == vg::VG_KeyCode::GamepadSouth &&
        legacy.getBinding(vg::VG_InputAction::Grab).m_primary == vg::VG_KeyCode::E &&
        legacy.getBinding(vg::VG_InputAction::Grab).m_gamepad == vg::VG_KeyCode::GamepadWest &&
        legacy.getBinding(vg::VG_InputAction::Throw).m_primary == vg::VG_KeyCode::Q &&
        legacy.getBinding(vg::VG_InputAction::Throw).m_gamepad == vg::VG_KeyCode::GamepadRB;
    std::filesystem::remove(p1, ec);
    std::filesystem::remove(p2, ec);

    check(
        ctx_ok && defaults_ok && onfoot_ok && veh_iso && obj_iso && pad_button_ok && dead_ok && axes_ok &&
        clamp_ok && conn2_ok && clear_ok && veh_ok && veh_clamp_ok && rt_ok && legacy_ok,
        "gamepad_grab_throw_axes_and_json",
        "(gamepad buttons, deadzone, axes, vehicle analog input or JSON compat failed)"
    );
}

void testAssetImporterGltfObjAndRigScaleOrientation() {
    namespace fs = std::filesystem;
    std::error_code ec;
    const fs::path tmp_root = fs::temp_directory_path(ec) / "vg_test_asset_importer_hito22";
    fs::remove_all(tmp_root, ec);
    fs::create_directories(tmp_root / "src", ec);
    fs::create_directories(tmp_root / "imported", ec);

    // 1. OBJ en centimetros Z-Up (z de 20 a 220 cm -> 2.0 m de alto tras Z-Up->Y-Up y escala 0.01 + snap Y=0)
    const fs::path src_obj = tmp_root / "src" / "pillar zup.obj";
    {
        std::ofstream f(src_obj);
        f << "# OBJ Z-Up en cm\n";
        f << "v 0.0 0.0 20.0\n";
        f << "v 100.0 0.0 20.0\n";
        f << "v 0.0 50.0 220.0\n";
        f << "vn 0.0 0.0 1.0\n";
        f << "f 1//1 2//1 3//1\n";
    }
    vg::VG_AssetImportOptions obj_opts{};
    obj_opts.m_dest_dir = (tmp_root / "imported").generic_string();
    obj_opts.m_uniform_scale = 0.01f;
    obj_opts.m_up_axis = vg::VG_AssetUpAxis::ZUpToYUp;
    obj_opts.m_snap_to_ground = true;
    vg::VG_AssetImportResult obj_res{};
    const bool obj_imp_ok = vg::vg_importAssetFile(src_obj.generic_string(), obj_opts, obj_res);
    const vg::VG_Vec3 obj_dim = obj_res.dimensions();
    const bool obj_geom_ok =
        obj_imp_ok &&
        obj_res.m_vertex_count == 3u &&
        obj_res.m_triangle_count == 1u &&
        std::abs(obj_res.m_aabb_min.y) < 1e-4f &&
        std::abs(obj_dim.y - 2.0f) < 1e-3f &&
        std::abs(obj_dim.x - 1.0f) < 1e-3f;

    // 2. glTF (.gltf JSON + buffer .bin externo) -> cargado con vg_loadGlbAsset e importado como .glb empaquetado
    const fs::path src_bin = tmp_root / "src" / "tri_ext.bin";
    const fs::path src_gltf = tmp_root / "src" / "tri_ext.gltf";
    {
        const float verts[9] = {
            0.0f, 0.0f, 0.0f,
            2.0f, 0.0f, 0.0f,
            0.0f, 3.0f, 0.0f
        };
        const uint16_t idxs[3] = {0u, 1u, 2u};
        std::ofstream bf(src_bin, std::ios::binary);
        bf.write(reinterpret_cast<const char*>(verts), sizeof(verts));
        bf.write(reinterpret_cast<const char*>(idxs), sizeof(idxs));
        const char pad[2] = {0, 0};
        bf.write(pad, 2);
    }
    {
        std::ofstream gf(src_gltf);
        gf << "{\n"
           << "  \"asset\": {\"version\": \"2.0\"},\n"
           << "  \"scene\": 0,\n"
           << "  \"scenes\": [{\"nodes\": [0]}],\n"
           << "  \"nodes\": [{\"name\": \"TriNode\", \"mesh\": 0}],\n"
           << "  \"meshes\": [{\"primitives\": [{\"attributes\": {\"POSITION\": 0}, \"indices\": 1, \"mode\": 4}]}],\n"
           << "  \"buffers\": [{\"uri\": \"tri_ext.bin\", \"byteLength\": 44}],\n"
           << "  \"bufferViews\": [\n"
           << "    {\"buffer\": 0, \"byteOffset\": 0, \"byteLength\": 36},\n"
           << "    {\"buffer\": 0, \"byteOffset\": 36, \"byteLength\": 6}\n"
           << "  ],\n"
           << "  \"accessors\": [\n"
           << "    {\"bufferView\": 0, \"componentType\": 5126, \"count\": 3, \"type\": \"VEC3\"},\n"
           << "    {\"bufferView\": 1, \"componentType\": 5123, \"count\": 3, \"type\": \"SCALAR\"}\n"
           << "  ]\n"
           << "}\n";
    }
    vg::VG_ObjMesh gltf_direct_mesh;
    const bool gltf_direct_ok = vg::vg_loadMesh(src_gltf.generic_string(), gltf_direct_mesh) &&
                                gltf_direct_mesh.m_vertices.size() == 3u;

    vg::VG_AssetImportOptions gltf_opts{};
    gltf_opts.m_dest_dir = (tmp_root / "imported").generic_string();
    gltf_opts.m_uniform_scale = 0.5f;
    gltf_opts.m_pack_gltf_to_glb = true;
    vg::VG_AssetImportResult gltf_res{};
    const bool gltf_imp_ok = vg::vg_importAssetFile(src_gltf.generic_string(), gltf_opts, gltf_res);
    vg::VG_GlbAsset packed_reloaded;
    const bool gltf_pack_ok =
        gltf_imp_ok &&
        vg::vg_lowercaseAssetExt(gltf_res.m_imported_path) == ".glb" &&
        vg::vg_loadGlbAsset(gltf_res.m_imported_path, packed_reloaded) &&
        packed_reloaded.m_mesh.m_positions.size() == 3u &&
        std::abs(gltf_res.dimensions().y - 1.5f) < 1e-4f;

    // 3. Rigged GLB con escala (0.5x) + FlipForward180Y conserva skinning exacto y escala unitaria osea
    bool rig_transform_ok = false;
    vg::VG_GlbAsset orig_rig;
    if (vg::vg_loadGlbAsset("assets/humanoid_rig.glb", orig_rig) && orig_rig.hasArmature()) {
        std::vector<vg::VG_Mat4> orig_loc, orig_glob, orig_skin;
        std::vector<vg::VG_Vec3> orig_sk_pos, orig_sk_nrm;
        orig_rig.m_armature.fillRestLocalPose(orig_loc);
        orig_rig.m_armature.computeGlobalTransforms(orig_loc, orig_glob);
        orig_rig.m_armature.computeSkinMatrices(orig_glob, orig_skin);
        vg::vg_skinMeshCpu(orig_rig.m_mesh, orig_skin, orig_sk_pos, orig_sk_nrm);

        vg::VG_AssetImportOptions rig_opts{};
        rig_opts.m_dest_dir = (tmp_root / "imported").generic_string();
        rig_opts.m_uniform_scale = 0.5f;
        rig_opts.m_up_axis = vg::VG_AssetUpAxis::FlipForward180Y;
        vg::VG_AssetImportResult rig_res{};
        if (vg::vg_importAssetFile("assets/humanoid_rig.glb", rig_opts, rig_res)) {
            vg::VG_GlbAsset imp_rig;
            if (vg::vg_loadGlbAsset(rig_res.m_imported_path, imp_rig) &&
                imp_rig.m_armature.boneCount() == orig_rig.m_armature.boneCount() &&
                imp_rig.m_mesh.m_positions.size() == orig_sk_pos.size()) {
                std::vector<vg::VG_Mat4> imp_loc, imp_glob, imp_skin;
                std::vector<vg::VG_Vec3> imp_sk_pos, imp_sk_nrm;
                imp_rig.m_armature.fillRestLocalPose(imp_loc);
                imp_rig.m_armature.computeGlobalTransforms(imp_loc, imp_glob);
                imp_rig.m_armature.computeSkinMatrices(imp_glob, imp_skin);
                vg::vg_skinMeshCpu(imp_rig.m_mesh, imp_skin, imp_sk_pos, imp_sk_nrm);

                const glm::mat3 r3(rig_opts.computeRotationMatrix());
                vg::VG_Real max_err = 0.0f;
                for (vg::VG_Size i = 0; i < imp_sk_pos.size(); ++i) {
                    const vg::VG_Vec3 expected = r3 * (orig_sk_pos[i] * 0.5f);
                    max_err = std::max(max_err, glm::length(imp_sk_pos[i] - expected));
                }
                bool unit_bone_scales = true;
                for (const vg::VG_Bone& b : imp_rig.m_armature.m_bones) {
                    if (glm::length(b.m_rest_local_scale - vg::VG_Vec3(1.0f)) > 1e-3f) {
                        unit_bone_scales = false;
                        break;
                    }
                }
                rig_transform_ok = (max_err < 1e-3f) && unit_bone_scales;
            }
        }
    }

    // 4. Deduplicacion sin sobrescritura y rechazo de extension no soportada
    gltf_opts.m_overwrite_existing = false;
    vg::VG_AssetImportResult dup_res{};
    const bool dedup_ok =
        vg::vg_importAssetFile(src_gltf.generic_string(), gltf_opts, dup_res) &&
        dup_res.m_imported_path != gltf_res.m_imported_path &&
        fs::exists(dup_res.m_imported_path, ec);

    vg::VG_AssetImportResult bad_res{};
    const bool reject_ok = !vg::vg_importAssetFile((tmp_root / "src" / "unsupported.fbx").generic_string(), gltf_opts, bad_res);

    fs::remove_all(tmp_root, ec);

    check(
        obj_geom_ok && gltf_direct_ok && gltf_pack_ok && rig_transform_ok && dedup_ok && reject_ok,
        "asset_importer_gltf_obj_and_rig_scale_orientation",
        "(OBJ Z-up/cm import, external .gltf->.glb pack, rigged skinning similarity transform, or deduplication failed)"
    );
}

static vg::VG_SignedIndex addSyntheticBone(
    vg::VG_Armature& arm,
    const char* name,
    vg::VG_SignedIndex parent,
    const vg::VG_Vec3& world_pos,
    vg::VG_Real length_m
) {
    vg::VG_Bone b{};
    b.m_name = name;
    b.m_parent_bone = parent;
    b.m_node_index = static_cast<vg::VG_Index>(arm.m_bones.size());
    const vg::VG_Vec3 parent_pos = (parent >= 0 && static_cast<vg::VG_Size>(parent) < arm.m_bones.size())
        ? arm.m_bones[static_cast<vg::VG_Size>(parent)].m_rest_world_head
        : vg::VG_Vec3(0.0f);
    b.m_rest_local_translation = world_pos - parent_pos;
    b.m_rest_local_matrix = glm::translate(vg::VG_Mat4(1.0f), b.m_rest_local_translation);
    b.m_inverse_bind_matrix = glm::translate(vg::VG_Mat4(1.0f), -world_pos);
    b.m_rest_world_head = world_pos;
    b.m_length_m = length_m;
    arm.m_bones.push_back(b);
    return static_cast<vg::VG_SignedIndex>(arm.m_bones.size() - 1);
}

static bool validateSyntheticHumanoidRetargeting(
    const vg::VG_Armature& arm,
    const char* tag
) {
    vg::VG_RigidBodySystem bodies;
    bodies.reserve(32);
    vg::VG_BiomechSystem biomech;
    vg::VG_BiomechRigBinding binding;
    const bool built = vg::vg_buildBiomechRigFromArmature(arm, bodies, biomech, binding, {0.0f, 0.02f, 0.0f}, 1);

    auto hasMuscle = [&](const char* exact_name) -> bool {
        for (const vg::VG_MuscleFiberConstraint& m : biomech.m_muscles) {
            if (m.m_name == exact_name) return true;
        }
        return false;
    };
    auto hasTendon = [&](const char* exact_name) -> bool {
        for (const vg::VG_TendonConstraint& t : biomech.m_tendons) {
            if (t.m_name == exact_name) return true;
        }
        return false;
    };

    const bool muscles_ok =
        hasMuscle("Biceps_L") && hasMuscle("Biceps_R") &&
        hasMuscle("Deltoid_L") && hasMuscle("Deltoid_R") &&
        hasMuscle("ForearmFlexor_L") && hasMuscle("ForearmFlexor_R") &&
        hasMuscle("HipFlexor_L") && hasMuscle("HipFlexor_R") &&
        hasMuscle("Hamstring_L") && hasMuscle("Hamstring_R") &&
        hasMuscle("Gastrocnemius_L") && hasMuscle("Gastrocnemius_R");
    const bool tendons_ok =
        hasTendon("BicepsDistalTendon_L") && hasTendon("BicepsDistalTendon_R") &&
        hasTendon("PatellarTendon_L") && hasTendon("PatellarTendon_R") &&
        hasTendon("AchillesTendon_L") && hasTendon("AchillesTendon_R") &&
        hasTendon("NuchalTendon");

    vg::VG_ActiveRagdollController ctrl;
    const bool init_ok = ctrl.init(bodies, binding);

    auto hasRole = [&](vg::VG_BoneRole role) -> bool {
        return std::find(ctrl.m_roles.begin(), ctrl.m_roles.end(), role) != ctrl.m_roles.end();
    };
    const bool roles_ok =
        ctrl.m_pelvis_bone >= 0 &&
        ctrl.m_chest_bone >= 0 &&
        ctrl.m_head_bone >= 0 &&
        ctrl.m_foot_l_bone >= 0 &&
        ctrl.m_foot_r_bone >= 0 &&
        hasRole(vg::VG_BoneRole::UpperArmL) && hasRole(vg::VG_BoneRole::UpperArmR) &&
        hasRole(vg::VG_BoneRole::ForearmL) && hasRole(vg::VG_BoneRole::ForearmR) &&
        hasRole(vg::VG_BoneRole::HandL) && hasRole(vg::VG_BoneRole::HandR) &&
        hasRole(vg::VG_BoneRole::ThighL) && hasRole(vg::VG_BoneRole::ThighR) &&
        hasRole(vg::VG_BoneRole::ShinL) && hasRole(vg::VG_BoneRole::ShinR) &&
        hasRole(vg::VG_BoneRole::FootL) && hasRole(vg::VG_BoneRole::FootR);

    ctrl.m_behavior = vg::VG_RagdollBehavior::StandBalance;
    const vg::VG_Real sub_dt = vg::VG_DEFAULT_FIXED_DT_SEC / static_cast<vg::VG_Real>(vg::VG_DEFAULT_SUBSTEPS);
    for (int f = 0; f < 60; ++f) {
        for (vg::VG_Index s = 0; s < vg::VG_DEFAULT_SUBSTEPS; ++s) {
            ctrl.step(bodies, biomech, binding, 0.0f, nullptr, sub_dt);
            vg::vg_stepRigidBodiesWithConstraints(
                bodies, {0.0f, -9.81f, 0.0f}, 0.0f, sub_dt, 1,
                [&](vg::VG_RigidBodySystem& rb, vg::VG_Real h) {
                    ctrl.solvePoseMotorsXPBD(rb, binding, h);
                    biomech.solve(rb, h);
                }
            );
        }
    }

    bool all_finite = true;
    for (vg::VG_Size b = 0; b < bodies.size(); ++b) {
        const vg::VG_Vec3 p = bodies.m_positions[b];
        const vg::VG_Quat q = bodies.m_orientations[b];
        if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) ||
            !std::isfinite(q.w) || !std::isfinite(q.x) || !std::isfinite(q.y) || !std::isfinite(q.z)) {
            all_finite = false;
            break;
        }
    }

    vg::VG_Real max_sep = 0.0f;
    for (const vg::VG_JointConstraint& j : biomech.m_joints) {
        const vg::VG_Vec3 pa = bodies.m_positions[j.m_body_a] + bodies.m_orientations[j.m_body_a] * j.m_local_anchor_a;
        const vg::VG_Vec3 pb = bodies.m_positions[j.m_body_b] + bodies.m_orientations[j.m_body_b] * j.m_local_anchor_b;
        max_sep = std::max(max_sep, glm::length(pa - pb));
    }

    const bool ok =
        built &&
        bodies.size() == arm.boneCount() &&
        biomech.m_joints.size() == (arm.boneCount() - 1) &&
        muscles_ok &&
        tendons_ok &&
        init_ok &&
        roles_ok &&
        all_finite &&
        max_sep < 0.06f;

    if (!ok) {
        std::printf("  [diag:%s] built=%d b=%zu j=%zu mus=%zu(%d) ten=%zu(%d) init=%d roles=%d fin=%d sep=%.4f\n",
            tag, built ? 1 : 0, bodies.size(), biomech.m_joints.size(),
            biomech.m_muscles.size(), muscles_ok ? 1 : 0,
            biomech.m_tendons.size(), tendons_ok ? 1 : 0,
            init_ok ? 1 : 0, roles_ok ? 1 : 0, all_finite ? 1 : 0, max_sep);
    }
    return ok;
}

void testMixamoSyntheticRigRetargeting() {
    // Verify normalizer + alias table edge cases first
    const bool norm_ok =
        vg::vg_classifyBoneName("mixamorig:Hips") == vg::VG_BoneRole::Pelvis &&
        vg::vg_classifyBoneName("mixamorig1:Spine2") == vg::VG_BoneRole::Chest &&
        vg::vg_classifyBoneName("mixamorig:LeftUpLeg") == vg::VG_BoneRole::ThighL &&
        vg::vg_classifyBoneName("mixamorig1:RightLeg") == vg::VG_BoneRole::ShinR &&
        vg::vg_classifyBoneName("mixamorig:LeftArm") == vg::VG_BoneRole::UpperArmL &&
        vg::vg_classifyBoneName("mixamorig:RightForeArm") == vg::VG_BoneRole::ForearmR &&
        vg::vg_classifyBoneName("mixamorig:LeftToeBase") == vg::VG_BoneRole::ToeL &&
        vg::vg_classifyBoneName("UpperArm_R") == vg::VG_BoneRole::UpperArmR;

    vg::VG_Armature mixamo{};
    const auto hips   = addSyntheticBone(mixamo, "mixamorig:Hips",          -1,     { 0.00f, 0.96f, 0.00f}, 0.14f);
    const auto spine  = addSyntheticBone(mixamo, "mixamorig:Spine",         hips,   { 0.00f, 1.08f, 0.00f}, 0.14f);
    const auto spine1 = addSyntheticBone(mixamo, "mixamorig1:Spine1",       spine,  { 0.00f, 1.22f, 0.00f}, 0.14f);
    const auto spine2 = addSyntheticBone(mixamo, "mixamorig:Spine2",        spine1, { 0.00f, 1.36f, 0.00f}, 0.18f);
    const auto neck   = addSyntheticBone(mixamo, "mixamorig:Neck",          spine2, { 0.00f, 1.54f, 0.00f}, 0.10f);
    addSyntheticBone(mixamo, "mixamorig:Head",                              neck,   { 0.00f, 1.64f, 0.00f}, 0.19f);

    const auto sh_l   = addSyntheticBone(mixamo, "mixamorig:LeftShoulder",  spine2, {-0.10f, 1.48f, 0.00f}, 0.10f);
    const auto ua_l   = addSyntheticBone(mixamo, "mixamorig:LeftArm",       sh_l,   {-0.20f, 1.46f, 0.00f}, 0.28f);
    const auto fa_l   = addSyntheticBone(mixamo, "mixamorig:LeftForeArm",   ua_l,   {-0.22f, 1.18f, 0.00f}, 0.25f);
    addSyntheticBone(mixamo, "mixamorig:LeftHand",                          fa_l,   {-0.23f, 0.93f, 0.00f}, 0.15f);

    const auto sh_r   = addSyntheticBone(mixamo, "mixamorig:RightShoulder", spine2, { 0.10f, 1.48f, 0.00f}, 0.10f);
    const auto ua_r   = addSyntheticBone(mixamo, "mixamorig:RightArm",      sh_r,   { 0.20f, 1.46f, 0.00f}, 0.28f);
    const auto fa_r   = addSyntheticBone(mixamo, "mixamorig:RightForeArm",  ua_r,   { 0.22f, 1.18f, 0.00f}, 0.25f);
    addSyntheticBone(mixamo, "mixamorig:RightHand",                         fa_r,   { 0.23f, 0.93f, 0.00f}, 0.15f);

    const auto th_l   = addSyntheticBone(mixamo, "mixamorig:LeftUpLeg",     hips,   {-0.10f, 0.92f, 0.00f}, 0.42f);
    const auto shn_l  = addSyntheticBone(mixamo, "mixamorig:LeftLeg",       th_l,   {-0.10f, 0.50f, 0.00f}, 0.41f);
    const auto ft_l   = addSyntheticBone(mixamo, "mixamorig:LeftFoot",      shn_l,  {-0.10f, 0.09f, 0.00f}, 0.19f);
    addSyntheticBone(mixamo, "mixamorig:LeftToeBase",                       ft_l,   {-0.10f, 0.04f, 0.16f}, 0.08f);

    const auto th_r   = addSyntheticBone(mixamo, "mixamorig:RightUpLeg",    hips,   { 0.10f, 0.92f, 0.00f}, 0.42f);
    const auto shn_r  = addSyntheticBone(mixamo, "mixamorig:RightLeg",      th_r,   { 0.10f, 0.50f, 0.00f}, 0.41f);
    const auto ft_r   = addSyntheticBone(mixamo, "mixamorig:RightFoot",     shn_r,  { 0.10f, 0.09f, 0.00f}, 0.19f);
    addSyntheticBone(mixamo, "mixamorig:RightToeBase",                      ft_r,   { 0.10f, 0.04f, 0.16f}, 0.08f);

    const bool rig_ok = validateSyntheticHumanoidRetargeting(mixamo, "mixamo");
    check(norm_ok && rig_ok, "mixamo_synthetic_rig_retargeting", "(Mixamo bone alias mapping, biomech rig, or active ragdoll init/sim failed)");
}

void testRigifySyntheticRigRetargeting() {
    const bool norm_ok =
        vg::vg_classifyBoneName("Armature|DEF-pelvis") == vg::VG_BoneRole::Pelvis &&
        vg::vg_classifyBoneName("DEF-spine.001") == vg::VG_BoneRole::Spine &&
        vg::vg_classifyBoneName("DEF-spine.003") == vg::VG_BoneRole::Chest &&
        vg::vg_classifyBoneName("ORG-spine.004") == vg::VG_BoneRole::Neck &&
        vg::vg_classifyBoneName("MCH-spine.006") == vg::VG_BoneRole::Head &&
        vg::vg_classifyBoneName("DEF-upper_arm.L") == vg::VG_BoneRole::UpperArmL &&
        vg::vg_classifyBoneName("ORG-forearm.R") == vg::VG_BoneRole::ForearmR &&
        vg::vg_classifyBoneName("DEF-thigh.L") == vg::VG_BoneRole::ThighL &&
        vg::vg_classifyBoneName("DEF-shin.R") == vg::VG_BoneRole::ShinR &&
        vg::vg_classifyBoneName("DEF-toe.L") == vg::VG_BoneRole::ToeL;

    vg::VG_Armature rigify{};
    const auto pelvis = addSyntheticBone(rigify, "Armature|DEF-pelvis", -1,     { 0.00f, 0.96f, 0.00f}, 0.14f);
    const auto sp0    = addSyntheticBone(rigify, "DEF-spine",           pelvis, { 0.00f, 1.06f, 0.00f}, 0.11f);
    const auto sp1    = addSyntheticBone(rigify, "DEF-spine.001",       sp0,    { 0.00f, 1.17f, 0.00f}, 0.11f);
    const auto sp2    = addSyntheticBone(rigify, "DEF-spine.002",       sp1,    { 0.00f, 1.28f, 0.00f}, 0.11f);
    const auto sp3    = addSyntheticBone(rigify, "DEF-spine.003",       sp2,    { 0.00f, 1.39f, 0.00f}, 0.15f);
    const auto sp4    = addSyntheticBone(rigify, "DEF-spine.004",       sp3,    { 0.00f, 1.54f, 0.00f}, 0.10f);
    addSyntheticBone(rigify, "DEF-spine.006",                           sp4,    { 0.00f, 1.64f, 0.00f}, 0.19f);

    const auto sh_l   = addSyntheticBone(rigify, "DEF-shoulder.L",      sp3,    {-0.10f, 1.48f, 0.00f}, 0.10f);
    const auto ua_l   = addSyntheticBone(rigify, "DEF-upper_arm.L",     sh_l,   {-0.20f, 1.46f, 0.00f}, 0.28f);
    const auto fa_l   = addSyntheticBone(rigify, "DEF-forearm.L",       ua_l,   {-0.22f, 1.18f, 0.00f}, 0.25f);
    addSyntheticBone(rigify, "DEF-hand.L",                              fa_l,   {-0.23f, 0.93f, 0.00f}, 0.15f);

    const auto sh_r   = addSyntheticBone(rigify, "ORG-shoulder.R",      sp3,    { 0.10f, 1.48f, 0.00f}, 0.10f);
    const auto ua_r   = addSyntheticBone(rigify, "MCH-upper_arm.R",     sh_r,   { 0.20f, 1.46f, 0.00f}, 0.28f);
    const auto fa_r   = addSyntheticBone(rigify, "DEF-forearm.R",       ua_r,   { 0.22f, 1.18f, 0.00f}, 0.25f);
    addSyntheticBone(rigify, "DEF-hand.R",                              fa_r,   { 0.23f, 0.93f, 0.00f}, 0.15f);

    const auto th_l   = addSyntheticBone(rigify, "DEF-thigh.L",         pelvis, {-0.10f, 0.92f, 0.00f}, 0.42f);
    const auto shn_l  = addSyntheticBone(rigify, "DEF-shin.L",          th_l,   {-0.10f, 0.50f, 0.00f}, 0.41f);
    const auto ft_l   = addSyntheticBone(rigify, "DEF-foot.L",          shn_l,  {-0.10f, 0.09f, 0.00f}, 0.19f);
    addSyntheticBone(rigify, "DEF-toe.L",                               ft_l,   {-0.10f, 0.04f, 0.16f}, 0.08f);

    const auto th_r   = addSyntheticBone(rigify, "DEF-thigh.R",         pelvis, { 0.10f, 0.92f, 0.00f}, 0.42f);
    const auto shn_r  = addSyntheticBone(rigify, "DEF-shin.R",          th_r,   { 0.10f, 0.50f, 0.00f}, 0.41f);
    const auto ft_r   = addSyntheticBone(rigify, "DEF-foot.R",          shn_r,  { 0.10f, 0.09f, 0.00f}, 0.19f);
    addSyntheticBone(rigify, "DEF-toe.R",                               ft_r,   { 0.10f, 0.04f, 0.16f}, 0.08f);

    const bool rig_ok = validateSyntheticHumanoidRetargeting(rigify, "rigify");
    check(norm_ok && rig_ok, "rigify_synthetic_rig_retargeting", "(Rigify bone alias mapping, biomech rig, or active ragdoll init/sim failed)");
}

static void testPrefabPhysicalRoundtripSpawnAndCorrupt() {
    namespace fs = std::filesystem;
    const std::string path = "vg_test_phys.vgprefab";

    vg::VG_Prefab src;
    src.m_name = "Crash \"Crate\"";
    src.m_kind = vg::VG_PrefabKind::RigidBox;
    src.m_body_type = vg::VG_BodyType::RigidBody;
    src.m_flags = vg::VG_BODY_FLAG_GRAVITY | vg::VG_BODY_FLAG_COLLIDE_GROUND;
    src.m_half_extents = {0.3f, 0.2f, 0.6f};
    src.m_orientation = glm::normalize(vg::VG_Quat(0.9f, 0.1f, 0.3f, 0.2f));
    src.m_material = vg::vg_materialCrashMetal();
    src.m_material.m_mass_kg = 7.25f;
    src.m_material.m_distance_compliance = 0.00123f;
    src.m_material.m_restitution = 0.42f;
    src.m_material.m_static_friction = 0.81f;
    src.m_material.m_dynamic_friction = 0.37f;
    src.m_material.m_yield_strain = 0.05f;
    src.m_material.m_break_strain = 0.33f;
    src.m_material.m_linear_damping = 0.9991f;
    src.m_material.m_angular_damping = 0.975f;

    check(vg::vg_savePrefabJson(path, src), "Prefab: guardar .vgprefab fisico");
    vg::VG_Prefab dst;
    const bool loaded = vg::vg_loadPrefabJson(path, dst);
    check(loaded, "Prefab: cargar .vgprefab fisico");
    const bool same =
        dst.m_name == src.m_name && dst.m_kind == src.m_kind && dst.m_flags == src.m_flags &&
        std::abs(dst.m_half_extents.z - 0.6f) < 1e-5f &&
        std::abs(glm::dot(dst.m_orientation, src.m_orientation)) > 0.9999f &&
        std::abs(dst.m_material.m_mass_kg - 7.25f) < 1e-5f &&
        std::abs(dst.m_material.m_distance_compliance - 0.00123f) < 1e-7f &&
        std::abs(dst.m_material.m_restitution - 0.42f) < 1e-5f &&
        std::abs(dst.m_material.m_static_friction - 0.81f) < 1e-5f &&
        std::abs(dst.m_material.m_dynamic_friction - 0.37f) < 1e-5f &&
        std::abs(dst.m_material.m_yield_strain - 0.05f) < 1e-5f &&
        std::abs(dst.m_material.m_break_strain - 0.33f) < 1e-5f &&
        std::abs(dst.m_material.m_linear_damping - 0.9991f) < 1e-5f &&
        std::abs(dst.m_material.m_angular_damping - 0.975f) < 1e-5f;
    check(same, "Prefab: round-trip conserva material XPBD, flags y geometria");

    vg::VG_Scene scene;
    vg::VG_ParticleSystem particles;
    vg::VG_XpbdSolver solver;
    vg::VG_RigidBodySystem rigid;
    const vg::VG_Index id = vg::vg_spawnPrefabInScene(dst, {1.0f, 2.0f, 3.0f}, scene, particles, solver, rigid);
    const vg::VG_Entity* e = scene.findEntity(id);
    check(e != nullptr && e->m_rigid_index >= 0 && rigid.size() == 1 &&
          e->m_name == src.m_name && e->m_descriptor.m_flags == src.m_flags &&
          std::abs(e->m_descriptor.m_material.m_mass_kg - 7.25f) < 1e-5f &&
          std::abs(e->m_initial_position.y - 2.0f) < 1e-5f,
          "Prefab: vg_spawnPrefabInScene crea entidad con parametros guardados");

    // Spawn de un CharacterRig no instancia nada en escena (lo hace el editor)
    vg::VG_Prefab rig_p = dst;
    rig_p.m_kind = vg::VG_PrefabKind::CharacterRig;
    check(vg::vg_spawnPrefabInScene(rig_p, {0, 0, 0}, scene, particles, solver, rigid) == vg::VG_INVALID_ENTITY_ID &&
          scene.m_entities.size() == 1, "Prefab: CharacterRig no se instancia en escena");

    // Round-trip desde entidad real
    const vg::VG_Prefab from_ent = vg::vg_makePrefabFromEntity(*e);
    check(from_ent.m_kind == vg::VG_PrefabKind::RigidBox && from_ent.m_name == src.m_name,
          "Prefab: vg_makePrefabFromEntity detecta RigidBox");

    // JSON corrupto / sin kind / sin name: false y sin mutar
    auto writeText = [&](const std::string& txt) { std::ofstream o(path, std::ios::binary | std::ios::trunc); o << txt; };
    vg::VG_Prefab sentinel;
    sentinel.m_name = "SENTINEL";
    sentinel.m_material.m_mass_kg = 99.0f;
    bool all_reject = true;
    const char* bad_docs[] = {
        "{ this is not json",
        "",
        "{\"kind\": \"RigidBox\", \"name\": \"x\"",
        "{\"name\": \"NoKind\", \"mass\": 3}",
        "{\"kind\": \"RigidBox\", \"mass\": 3}",
        "{\"kind\": \"Bogus\", \"name\": \"x\"}"
    };
    const vg::VG_Size scene_entities_before = scene.m_entities.size();
    for (const char* doc : bad_docs) {
        writeText(doc);
        if (vg::vg_loadPrefabJson(path, sentinel)) all_reject = false;
    }
    check(all_reject && sentinel.m_name == "SENTINEL" && sentinel.m_material.m_mass_kg == 99.0f &&
          scene.m_entities.size() == scene_entities_before && !vg::vg_loadPrefabJson("no_such_file.vgprefab", sentinel),
          "Prefab: JSON corrupto o sin kind/name devuelve false sin mutar");

    std::error_code ec;
    fs::remove(path, ec);
}

static void testPrefabCharacterRigRoundtrip() {
    namespace fs = std::filesystem;
    const std::string path = "vg_test_rig.vgprefab";
    vg::VG_Prefab src;
    src.m_name = "Brisa";
    src.m_kind = vg::VG_PrefabKind::CharacterRig;
    src.m_mesh_path = "assets/imported/brisa.glb";
    src.m_input_context = vg::VG_InputContext::OnFoot;
    src.m_ragdoll_behavior = vg::VG_RagdollBehavior::WalkCycle;
    src.m_walk_speed_mps = 2.65f;
    src.m_motor_strength = 1.4f;

    check(vg::vg_savePrefabJson(path, src), "Prefab: guardar CharacterRig");
    vg::VG_Prefab dst;
    check(vg::vg_loadPrefabJson(path, dst) &&
          dst.m_kind == vg::VG_PrefabKind::CharacterRig &&
          dst.m_name == "Brisa" &&
          dst.m_mesh_path == "assets/imported/brisa.glb" &&
          dst.m_input_context == vg::VG_InputContext::OnFoot &&
          dst.m_ragdoll_behavior == vg::VG_RagdollBehavior::WalkCycle &&
          std::abs(dst.m_walk_speed_mps - 2.65f) < 1e-5f &&
          std::abs(dst.m_motor_strength - 1.4f) < 1e-5f,
          "Prefab: round-trip CharacterRig (malla, contexto de entrada y ragdoll)");
    std::error_code ec;
    fs::remove(path, ec);
}

static void testInputSetBindingOverloads() {
    vg::VG_InputMap input;
    // Jump defaults to Space / None / GamepadSouth
    const vg::VG_KeyCode orig_pad = input.getBinding(vg::VG_InputAction::Jump).m_gamepad;
    input.setBinding(vg::VG_InputAction::Jump, vg::VG_KeyCode::K, vg::VG_KeyCode::J);
    const vg::VG_ActionBinding after_keys = input.getBinding(vg::VG_InputAction::Jump);
    const bool preserves_pad =
        orig_pad == vg::VG_KeyCode::GamepadSouth &&
        after_keys.m_primary == vg::VG_KeyCode::K &&
        after_keys.m_secondary == vg::VG_KeyCode::J &&
        after_keys.m_gamepad == vg::VG_KeyCode::GamepadSouth;

    input.setBinding(vg::VG_InputAction::Jump, vg::VG_KeyCode::Space, vg::VG_KeyCode::None, vg::VG_KeyCode::GamepadEast);
    const vg::VG_ActionBinding after_full = input.getBinding(vg::VG_InputAction::Jump);
    const bool updates_pad =
        after_full.m_primary == vg::VG_KeyCode::Space &&
        after_full.m_secondary == vg::VG_KeyCode::None &&
        after_full.m_gamepad == vg::VG_KeyCode::GamepadEast;

    check(
        preserves_pad && updates_pad,
        "input_set_binding_overloads_preserve_gamepad",
        "(setBinding 2/3-arg failed to preserve m_gamepad or 4-arg failed to update it)"
    );
}

static void testTriggerVolumeEventsAndActions() {
    vg::VG_RigidBodySystem bodies;
    bodies.reserve(4);
    const vg::VG_Index rb_idx = bodies.addBox({5.0f, 1.0f, 0.0f}, {0.2f, 0.2f, 0.2f}, 2.0f);
    vg::VG_Vec3 gravity{0.0f, -9.81f, 0.0f};

    // 1. Rotated Box: exact OnEnter -> OnStay -> OnExit sequence, no solid collision
    vg::VG_TriggerSystem sys;
    vg::VG_TriggerVolume box_vol{};
    box_vol.m_name = "RotBox";
    box_vol.m_shape = vg::VG_TriggerShape::Box;
    box_vol.m_position = {0.0f, 1.0f, 0.0f};
    box_vol.m_orientation = glm::angleAxis(glm::radians(45.0f), vg::VG_Vec3(0.0f, 1.0f, 0.0f));
    box_vol.m_half_extents = {1.2f, 0.5f, 0.25f};
    box_vol.m_action = vg::VG_TriggerAction::None;
    const vg::VG_Index box_id = sys.addTrigger(box_vol);

    // For +45 deg around +Y: local +X maps to (+cos45, 0, -sin45), local +Z maps to (+sin45, 0, +cos45).
    // So (0.8, 1.0, 0.8) lies along local +Z (~1.13 > 0.25 + 0.2) -> outside,
    // and (0.8, 1.0, -0.8) lies along local +X (~1.13 <= 1.2) -> inside.
    bodies.m_positions[rb_idx] = {0.8f, 1.0f, 0.8f};
    sys.evaluate(bodies, nullptr, nullptr, gravity);
    const bool rot_outside_ok = sys.m_last_events.empty() && !sys.findTrigger(box_id)->m_any_inside;

    const vg::VG_Vec3 inside_pos{0.8f, 1.0f, -0.8f};
    bodies.m_positions[rb_idx] = inside_pos;
    sys.evaluate(bodies, nullptr, nullptr, gravity);
    const bool box_enter_ok =
        sys.m_last_events.size() == 1 &&
        sys.m_last_events[0].m_trigger_id == box_id &&
        sys.m_last_events[0].m_type == vg::VG_TriggerEventType::OnEnter &&
        sys.m_last_events[0].m_subject_id == static_cast<int32_t>(rb_idx) &&
        sys.findTrigger(box_id)->m_any_inside &&
        glm::length(bodies.m_positions[rb_idx] - inside_pos) < 1e-6f;

    sys.evaluate(bodies, nullptr, nullptr, gravity);
    const bool box_stay_ok =
        sys.m_last_events.size() == 1 &&
        sys.m_last_events[0].m_type == vg::VG_TriggerEventType::OnStay &&
        sys.findTrigger(box_id)->m_any_inside;

    bodies.m_positions[rb_idx] = {5.0f, 1.0f, 0.0f};
    sys.evaluate(bodies, nullptr, nullptr, gravity);
    const bool box_exit_ok =
        sys.m_last_events.size() == 1 &&
        sys.m_last_events[0].m_type == vg::VG_TriggerEventType::OnExit &&
        !sys.findTrigger(box_id)->m_any_inside;

    // 2. Sphere + Impulse + one_shot + resetRuntime()
    sys.clear();
    vg::VG_TriggerVolume sph_vol{};
    sph_vol.m_name = "BoostSphere";
    sph_vol.m_shape = vg::VG_TriggerShape::Sphere;
    sph_vol.m_position = {0.0f, 1.0f, 0.0f};
    sph_vol.m_radius_m = 1.0f;
    sph_vol.m_one_shot = true;
    sph_vol.m_fire_on = vg::VG_TriggerEventType::OnEnter;
    sph_vol.m_action = vg::VG_TriggerAction::Impulse;
    sph_vol.m_vector = {0.0f, 7.5f, 0.0f};
    const vg::VG_Index sph_id = sys.addTrigger(sph_vol);

    bodies.m_positions[rb_idx] = {0.0f, 1.0f, 0.5f};
    bodies.m_linear_velocities[rb_idx] = {0.0f, 0.0f, 0.0f};
    sys.evaluate(bodies, nullptr, nullptr, gravity);
    const bool sph_enter_imp =
        sys.m_last_events.size() == 1 &&
        sys.m_last_events[0].m_type == vg::VG_TriggerEventType::OnEnter &&
        std::abs(bodies.m_linear_velocities[rb_idx].y - 7.5f) < 1e-4f &&
        sys.findTrigger(sph_id)->m_triggered_once;

    // Stay + Exit + Re-enter should NOT apply impulse again due to one_shot
    sys.evaluate(bodies, nullptr, nullptr, gravity);
    const bool sph_stay_ok =
        sys.m_last_events.size() == 1 &&
        sys.m_last_events[0].m_type == vg::VG_TriggerEventType::OnStay &&
        std::abs(bodies.m_linear_velocities[rb_idx].y - 7.5f) < 1e-4f;

    bodies.m_positions[rb_idx] = {4.0f, 1.0f, 0.0f};
    sys.evaluate(bodies, nullptr, nullptr, gravity);
    const bool sph_exit_ok =
        sys.m_last_events.size() == 1 &&
        sys.m_last_events[0].m_type == vg::VG_TriggerEventType::OnExit;

    bodies.m_positions[rb_idx] = {0.0f, 1.0f, 0.2f};
    sys.evaluate(bodies, nullptr, nullptr, gravity);
    const bool one_shot_respected =
        sys.m_last_events.size() == 1 &&
        sys.m_last_events[0].m_type == vg::VG_TriggerEventType::OnEnter &&
        std::abs(bodies.m_linear_velocities[rb_idx].y - 7.5f) < 1e-4f;

    sys.resetRuntime();
    const bool reset_cleared =
        !sys.findTrigger(sph_id)->m_any_inside &&
        !sys.findTrigger(sph_id)->m_triggered_once &&
        sys.m_last_events.empty();

    sys.evaluate(bodies, nullptr, nullptr, gravity);
    const bool refire_after_reset =
        std::abs(bodies.m_linear_velocities[rb_idx].y - 15.0f) < 1e-4f;

    // 3. GravityChange
    sys.clear();
    vg::VG_TriggerVolume grav_vol{};
    grav_vol.m_name = "LowGrav";
    grav_vol.m_position = {0.0f, 1.0f, 0.0f};
    grav_vol.m_action = vg::VG_TriggerAction::GravityChange;
    grav_vol.m_vector = {0.0f, -1.62f, 0.0f};
    sys.addTrigger(grav_vol);
    bodies.m_positions[rb_idx] = {0.0f, 1.0f, 0.0f};
    sys.evaluate(bodies, nullptr, nullptr, gravity);
    const bool grav_ok = std::abs(gravity.y - (-1.62f)) < 1e-4f;

    // 4. MotionGraphTransition
    sys.clear();
    vg::VG_MotionGraph mg;
    vg::VG_MotionState st1{};
    st1.m_name = "Idle";
    st1.m_behavior = vg::VG_RagdollBehavior::StandBalance;
    st1.m_duration_sec = 2.0f;
    st1.m_loop = true;
    vg::VG_MotionState st2{};
    st2.m_name = "Walk";
    st2.m_behavior = vg::VG_RagdollBehavior::WalkCycle;
    st2.m_duration_sec = 2.0f;
    st2.m_loop = true;
    const vg::VG_Index s1 = mg.addState(st1);
    const vg::VG_Index s2 = mg.addState(st2);
    mg.addTransition(s1, s2, vg::VG_MotionCondition::Manual, 0.25f, 0.0f);
    mg.m_entry_state_id = s1;
    mg.resetRuntime();

    vg::VG_TriggerVolume mg_vol{};
    mg_vol.m_name = "StartWalk";
    mg_vol.m_position = {0.0f, 1.0f, 0.0f};
    mg_vol.m_action = vg::VG_TriggerAction::MotionGraphTransition;
    mg_vol.m_target_state_id = s2;
    sys.addTrigger(mg_vol);
    bodies.m_positions[rb_idx] = {0.0f, 1.0f, 0.0f};
    sys.evaluate(bodies, nullptr, &mg, gravity);
    const bool mg_ok = (mg.m_pending_manual_to_id == s2);

    check(
        rot_outside_ok && box_enter_ok && box_stay_ok && box_exit_ok &&
        sph_enter_imp && sph_stay_ok && sph_exit_ok && one_shot_respected &&
        reset_cleared && refire_after_reset && grav_ok && mg_ok,
        "trigger_volume_events_and_actions",
        "(rotated Box/Sphere events, Impulse/one_shot, GravityChange, MotionGraphTransition, or resetRuntime failed)"
    );
}

void testObjectGrabberPickHoldAndThrow() {
    vg::VG_Scene scene;
    vg::VG_ParticleSystem particles;
    vg::VG_XpbdSolver solver;
    vg::VG_RigidBodySystem bodies;
    bodies.reserve(16);

    const vg::VG_SignedIndex holder_group = 7;
    const vg::VG_Vec3 origin{0.0f, 1.0f, 0.0f};
    const vg::VG_Vec3 forward{0.0f, 0.0f, 1.0f};

    // 1. Non-grabbable candidates: out-of-range, static, non-pickable, and holder's own bone group
    scene.addRigidBox(bodies, "FarBox", {0.0f, 1.0f, 5.0f}, {0.25f, 0.25f, 0.25f}, vg::vg_materialWood());
    scene.addRigidBox(bodies, "StaticBox", {0.0f, 1.0f, 0.8f}, {0.25f, 0.25f, 0.25f}, vg::vg_materialStatic());
    const vg::VG_Index non_pick_id =
        scene.addRigidBox(bodies, "NonPickable", {0.0f, 1.0f, 0.9f}, {0.25f, 0.25f, 0.25f}, vg::vg_materialWood());
    scene.findEntity(non_pick_id)->m_descriptor.setFlag(vg::VG_BODY_FLAG_PICKABLE, false);
    const vg::VG_Index own_bone_id =
        scene.addRigidBox(bodies, "OwnBone", {0.0f, 1.0f, 0.5f}, {0.15f, 0.15f, 0.15f}, vg::vg_materialWood());
    bodies.m_no_collide_group[static_cast<vg::VG_Size>(scene.findEntity(own_bone_id)->m_rigid_index)] = holder_group;

    vg::VG_ObjectGrabber grabber;
    const bool reject_all_ok =
        !grabber.tryGrabNearest(origin, forward, scene, particles, bodies, holder_group) &&
        !grabber.isHolding();

    // 2. Pickable dynamic rigid within range
    const vg::VG_Index crate_id =
        scene.addRigidBox(bodies, "PickableCrate", {0.2f, 0.6f, 1.6f}, {0.25f, 0.25f, 0.25f}, vg::vg_materialWood());
    const vg::VG_Size crate_rb = static_cast<vg::VG_Size>(scene.findEntity(crate_id)->m_rigid_index);
    bodies.m_no_collide_group[crate_rb] = 2;
    bodies.m_angular_velocities[crate_rb] = {4.0f, -3.0f, 2.0f};

    const bool rigid_grabbed = grabber.tryGrabNearest(origin, forward, scene, particles, bodies, holder_group);
    const bool rigid_group_swapped =
        rigid_grabbed &&
        grabber.isHolding() &&
        !grabber.m_is_soft &&
        grabber.m_held_entity_id == crate_id &&
        bodies.m_no_collide_group[crate_rb] == holder_group;

    const vg::VG_Vec3 hold_pt = grabber.computeHoldPoint(origin, forward);
    const vg::VG_Real initial_dist = glm::length(hold_pt - bodies.m_positions[crate_rb]);
    const vg::VG_Real dt = vg::VG_DEFAULT_FIXED_DT_SEC;
    bool rigid_finite = true;
    for (int f = 0; f < 30; ++f) {
        grabber.stepHold(hold_pt, dt, scene, particles, bodies);
        vg::vg_stepRigidBodies(bodies, {0.0f, -9.81f, 0.0f}, 0.0f, dt, 4);
        const vg::VG_Vec3 p = bodies.m_positions[crate_rb];
        const vg::VG_Vec3 v = bodies.m_linear_velocities[crate_rb];
        if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) ||
            !std::isfinite(v.x) || !std::isfinite(v.y) || !std::isfinite(v.z)) {
            rigid_finite = false;
        }
    }
    const vg::VG_Real final_dist = glm::length(hold_pt - bodies.m_positions[crate_rb]);
    const bool rigid_hold_ok = rigid_finite && (final_dist < initial_dist) && (final_dist < 0.25f);

    const vg::VG_Vec3 pre_throw_vel = bodies.m_linear_velocities[crate_rb];
    const bool rigid_released = grabber.release(forward, true, scene, particles, bodies);
    const vg::VG_Vec3 post_throw_vel = bodies.m_linear_velocities[crate_rb];
    const bool rigid_throw_ok =
        rigid_released &&
        !grabber.isHolding() &&
        bodies.m_no_collide_group[crate_rb] == 2 &&
        (post_throw_vel.z > pre_throw_vel.z + 5.0f) &&
        (post_throw_vel.y > pre_throw_vel.y + 1.0f);

    // 3. Pickable soft-body
    scene.clear(particles, solver, bodies);
    const vg::VG_Index soft_id =
        scene.addSoftCube(particles, solver, "PickableSoft", {0.0f, 0.6f, 1.7f}, 0.4f, vg::vg_materialRubber());
    const vg::VG_Entity* soft_ent = scene.findEntity(soft_id);

    const bool soft_grabbed =
        grabber.tryGrabNearest(origin, forward, scene, particles, bodies, holder_group) &&
        grabber.isHolding() &&
        grabber.m_is_soft &&
        grabber.m_held_entity_id == soft_id;

    auto softCentroid = [&]() -> vg::VG_Vec3 {
        vg::VG_Vec3 c(0.0f);
        for (vg::VG_Index i = 0; i < soft_ent->m_particle_count; ++i) {
            c += particles.m_positions[soft_ent->m_particle_begin + i];
        }
        return c / static_cast<vg::VG_Real>(soft_ent->m_particle_count);
    };

    const vg::VG_Real soft_dist0 = glm::length(hold_pt - softCentroid());
    for (int f = 0; f < 30; ++f) {
        grabber.stepHold(hold_pt, dt, scene, particles, bodies);
        solver.step(particles, dt, 4);
    }
    const vg::VG_Real soft_dist1 = glm::length(hold_pt - softCentroid());
    const bool soft_hold_ok = std::isfinite(soft_dist1) && (soft_dist1 < soft_dist0) && (soft_dist1 < 0.35f);

    const vg::VG_Vec3 soft_v_before = particles.m_velocities[soft_ent->m_particle_begin];
    const bool soft_released = grabber.release(forward, true, scene, particles, bodies);
    const vg::VG_Vec3 soft_v_after = particles.m_velocities[soft_ent->m_particle_begin];
    const bool soft_throw_ok =
        soft_released &&
        !grabber.isHolding() &&
        (soft_v_after.z > soft_v_before.z + 5.0f) &&
        (soft_v_after.y > soft_v_before.y + 1.0f);

    check(
        reject_all_ok && rigid_group_swapped && rigid_hold_ok && rigid_throw_ok &&
        soft_grabbed && soft_hold_ok && soft_throw_ok,
        "object_grabber_pick_hold_and_throw",
        "(rigid/soft pick, no_collide_group swap/restore, rejection filter, stepHold, or throw failed)"
    );
}

void testSpringArmBvhObbAndSmoothing() {
    vg::VG_SpringArmCamera arm;
    const vg::VG_Vec3 target{0.0f, 1.5f, 0.0f};
    const vg::VG_Real desired_dist = 4.5f;
    const vg::VG_Real dt = 1.0f / 60.0f;
    const vg::VG_Real ground_y = 0.0f;
    vg::VG_Vec3 cam_pos{0.0f};
    vg::VG_Vec3 cam_target{0.0f};

    // 1. BVH wall at z = 2.0m shortens distance respecting m_probe_radius_m and sets m_is_occluded
    vg::VG_TriangleBvh wall_bvh;
    const std::vector<vg::VG_Vec3> wall_verts = {
        {-3.0f, 0.0f, 2.0f},
        { 3.0f, 0.0f, 2.0f},
        { 3.0f, 4.0f, 2.0f},
        {-3.0f, 4.0f, 2.0f}
    };
    const std::vector<vg::VG_Index> wall_indices = {0, 1, 2, 0, 2, 3};
    wall_bvh.build(wall_verts, wall_indices);

    arm.reset(target, desired_dist);
    arm.evaluate(target, 0.0f, 0.0f, desired_dist, dt, ground_y, &wall_bvh, nullptr, cam_pos, cam_target);
    const vg::VG_Real expected_bvh_dist = 2.0f - arm.m_probe_radius_m;
    const bool bvh_ok =
        arm.m_is_occluded &&
        std::abs(arm.m_current_dist_m - expected_bvh_dist) < 0.02f &&
        std::abs(cam_pos.z - expected_bvh_dist) < 0.02f;

    // 2. Dynamic rigid box (inv_mass > 0) is ignored; rotated static OBB (inv_mass == 0) occludes
    vg::VG_RigidBodySystem bodies;
    bodies.addBox({0.0f, 1.5f, 1.5f}, {0.5f, 0.5f, 0.5f}, 10.0f); // dynamic

    arm.reset(target, desired_dist);
    arm.evaluate(target, 0.0f, 0.0f, desired_dist, dt, ground_y, nullptr, &bodies, cam_pos, cam_target);
    const bool dynamic_ignored_ok =
        !arm.m_is_occluded &&
        std::abs(arm.m_current_dist_m - desired_dist) < 1e-3f;

    const vg::VG_Quat rot_45_y = glm::angleAxis(0.78539816f, vg::VG_Vec3(0.0f, 1.0f, 0.0f));
    bodies.addBox({0.0f, 1.5f, 2.5f}, {1.0f, 1.0f, 0.25f}, 0.0f, rot_45_y); // static rotated OBB

    arm.reset(target, desired_dist);
    arm.evaluate(target, 0.0f, 0.0f, desired_dist, dt, ground_y, nullptr, &bodies, cam_pos, cam_target);
    const vg::VG_Real obb_occluded_dist = arm.m_current_dist_m;
    const bool static_obb_ok =
        arm.m_is_occluded &&
        obb_occluded_dist >= arm.m_min_dist_m - 1e-4f &&
        obb_occluded_dist < 2.25f - arm.m_probe_radius_m + 0.05f;

    // 3. Asymmetric smoothing: clearing obstacle recovers progressively (no 1-frame teleport) and converges
    arm.evaluate(target, 0.0f, 0.0f, desired_dist, dt, ground_y, nullptr, nullptr, cam_pos, cam_target);
    const vg::VG_Real dist_after_1_frame = arm.m_current_dist_m;
    const bool progressive_ok =
        !arm.m_is_occluded &&
        dist_after_1_frame > obb_occluded_dist + 0.05f &&
        dist_after_1_frame < desired_dist - 0.5f;

    for (int f = 0; f < 120; ++f) {
        arm.evaluate(target, 0.0f, 0.0f, desired_dist, dt, ground_y, nullptr, nullptr, cam_pos, cam_target);
    }
    const bool converged_ok = std::abs(arm.m_current_dist_m - desired_dist) < 0.02f;

    // 4. Ground clearance when pitching steep downward and no NaNs
    arm.evaluate(target, 0.0f, -1.2f, desired_dist, dt, ground_y, nullptr, nullptr, cam_pos, cam_target);
    const bool finite_ok =
        std::isfinite(cam_pos.x) && std::isfinite(cam_pos.y) && std::isfinite(cam_pos.z) &&
        std::isfinite(cam_target.x) && std::isfinite(cam_target.y) && std::isfinite(cam_target.z);
    const bool ground_ok = finite_ok && (cam_pos.y >= ground_y + arm.m_ground_clearance_m - 1e-5f);

    if (!(bvh_ok && dynamic_ignored_ok && static_obb_ok && progressive_ok && converged_ok && ground_ok)) {
        std::printf(
            "  [diag] spring_arm: bvh=%d dyn_ign=%d obb=%d (d=%.3f) prog=%d (d1=%.3f) conv=%d (df=%.3f) gnd=%d (y=%.3f)\n",
            bvh_ok ? 1 : 0, dynamic_ignored_ok ? 1 : 0, static_obb_ok ? 1 : 0, obb_occluded_dist,
            progressive_ok ? 1 : 0, dist_after_1_frame, converged_ok ? 1 : 0, arm.m_current_dist_m,
            ground_ok ? 1 : 0, cam_pos.y
        );
    }
    check(
        bvh_ok && dynamic_ignored_ok && static_obb_ok && progressive_ok && converged_ok && ground_ok,
        "spring_arm_bvh_obb_and_smoothing",
        "(BVH occlusion, static rotated OBB vs dynamic ignore, asymmetric recovery, or ground clearance failed)"
    );
}

void testSceneIoFullPlayableRoundtrip() {
    vg::VG_Scene sc_in;
    vg::VG_ParticleSystem pts_in;
    vg::VG_XpbdSolver solver_in;
    vg::VG_RigidBodySystem rbs_in;

    const vg::VG_Index parent_id = sc_in.addRigidBox(
        rbs_in, "Platform", {1.5f, 2.0f, -0.5f}, {1.2f, 0.25f, 1.2f}, vg::vg_materialWood()
    );
    const vg::VG_Index child_id = sc_in.addRigidBox(
        rbs_in, "CrateChild", {1.5f, 2.6f, -0.5f}, {0.35f, 0.35f, 0.35f}, vg::vg_materialWood(),
        glm::angleAxis(0.45f, vg::VG_Vec3(0.0f, 1.0f, 0.0f)), parent_id
    );
    (void)child_id;
    sc_in.addSoftCube(pts_in, solver_in, "GelCube", {-1.0f, 1.5f, 0.5f}, 0.6f, vg::vg_materialRubber());

    vg::VG_TriggerSystem trigs_in;
    vg::VG_TriggerVolume t_box{};
    t_box.m_name = "BoostPad";
    t_box.m_enabled = true;
    t_box.m_one_shot = false;
    t_box.m_shape = vg::VG_TriggerShape::Box;
    t_box.m_position = {2.0f, 0.75f, -3.0f};
    t_box.m_orientation = glm::normalize(glm::angleAxis(0.75f, vg::VG_Vec3(0.0f, 1.0f, 0.0f)));
    t_box.m_half_extents = {1.5f, 0.6f, 2.2f};
    t_box.m_fire_on = vg::VG_TriggerEventType::OnStay;
    t_box.m_action = vg::VG_TriggerAction::Impulse;
    t_box.m_vector = {0.0f, 12.5f, 4.0f};
    trigs_in.addTrigger(t_box);

    vg::VG_TriggerVolume t_sphere{};
    t_sphere.m_name = "BossCue";
    t_sphere.m_enabled = true;
    t_sphere.m_one_shot = true;
    t_sphere.m_shape = vg::VG_TriggerShape::Sphere;
    t_sphere.m_position = {-4.0f, 1.2f, 5.5f};
    t_sphere.m_radius_m = 2.75f;
    t_sphere.m_fire_on = vg::VG_TriggerEventType::OnEnter;
    t_sphere.m_action = vg::VG_TriggerAction::MotionGraphTransition;
    t_sphere.m_target_state_id = 7u;
    trigs_in.addTrigger(t_sphere);

    vg::VG_SceneExtras extras_in{};
    extras_in.m_triggers = &trigs_in;
    extras_in.m_static_level_path = "assets/levels/arena.glb";
    extras_in.m_character_rig_path = "assets/brisa.glb";
    extras_in.m_environment = vg::vg_envSunset();
    extras_in.m_environment.m_draw_sky_dome = false;
    extras_in.m_has_environment = true;
    extras_in.m_gravity = {0.25f, -3.71f, -0.10f};
    extras_in.m_has_gravity = true;
    extras_in.m_ground_y_m = -1.25f;
    extras_in.m_has_ground_y = true;

    const auto tmp_dir = std::filesystem::temp_directory_path();
    const std::string scene_path = (tmp_dir / "vg_test_full_playable.vgscene").string();
    const std::string corrupt_path = (tmp_dir / "vg_test_corrupt.vgscene").string();
    const std::string legacy_path = (tmp_dir / "vg_test_legacy_v1.json").string();

    bool ok = vg::vg_saveSceneJson(scene_path, sc_in, pts_in, rbs_in, &extras_in);

    vg::VG_Scene sc_out;
    vg::VG_ParticleSystem pts_out;
    vg::VG_XpbdSolver solver_out;
    vg::VG_RigidBodySystem rbs_out;
    vg::VG_TriggerSystem trigs_out;
    vg::VG_SceneExtras extras_out{};
    extras_out.m_triggers = &trigs_out;

    if (!vg::vg_loadSceneJson(scene_path, sc_out, pts_out, solver_out, rbs_out, &extras_out)) {
        ok = false;
    }

    // Verify entities and parent/child hierarchy
    if (sc_out.m_entities.size() != 3u) {
        ok = false;
    } else {
        vg::VG_Index loaded_parent = vg::VG_INVALID_ENTITY_ID;
        vg::VG_Index loaded_child_parent = vg::VG_INVALID_ENTITY_ID;
        for (const vg::VG_Entity& e : sc_out.m_entities) {
            if (e.m_name == "Platform") loaded_parent = e.m_id;
            if (e.m_name == "CrateChild") loaded_child_parent = e.m_parent_id;
        }
        if (loaded_parent == vg::VG_INVALID_ENTITY_ID || loaded_child_parent != loaded_parent) {
            ok = false;
        }
    }

    // Verify triggers round-trip
    if (trigs_out.m_triggers.size() != 2u) {
        ok = false;
    } else {
        const vg::VG_TriggerVolume& r0 = trigs_out.m_triggers[0];
        const vg::VG_TriggerVolume& r1 = trigs_out.m_triggers[1];
        const float q_dot = std::abs(glm::dot(r0.m_orientation, t_box.m_orientation));
        if (r0.m_name != "BoostPad" || !r0.m_enabled || r0.m_one_shot ||
            r0.m_shape != vg::VG_TriggerShape::Box ||
            glm::length(r0.m_position - t_box.m_position) > 1e-4f ||
            q_dot < 0.9999f ||
            glm::length(r0.m_half_extents - t_box.m_half_extents) > 1e-4f ||
            r0.m_fire_on != vg::VG_TriggerEventType::OnStay ||
            r0.m_action != vg::VG_TriggerAction::Impulse ||
            glm::length(r0.m_vector - t_box.m_vector) > 1e-4f) {
            ok = false;
        }
        if (r1.m_name != "BossCue" || !r1.m_enabled || !r1.m_one_shot ||
            r1.m_shape != vg::VG_TriggerShape::Sphere ||
            glm::length(r1.m_position - t_sphere.m_position) > 1e-4f ||
            std::abs(r1.m_radius_m - t_sphere.m_radius_m) > 1e-4f ||
            r1.m_fire_on != vg::VG_TriggerEventType::OnEnter ||
            r1.m_action != vg::VG_TriggerAction::MotionGraphTransition ||
            r1.m_target_state_id != 7u) {
            ok = false;
        }
    }

    // Verify environment, gravity, ground, and asset paths
    const vg::VG_EnvironmentSettings sunset = vg::vg_envSunset();
    if (!extras_out.m_has_environment ||
        glm::length(extras_out.m_environment.m_sky_horizon_rgb - sunset.m_sky_horizon_rgb) > 1e-4f ||
        glm::length(extras_out.m_environment.m_sun_dir - sunset.m_sun_dir) > 1e-4f ||
        std::abs(extras_out.m_environment.m_sun_intensity - sunset.m_sun_intensity) > 1e-4f ||
        extras_out.m_environment.m_draw_sky_dome != false ||
        !extras_out.m_has_gravity ||
        glm::length(extras_out.m_gravity - extras_in.m_gravity) > 1e-4f ||
        glm::length(solver_out.m_gravity - extras_in.m_gravity) > 1e-4f ||
        !extras_out.m_has_ground_y ||
        std::abs(extras_out.m_ground_y_m - extras_in.m_ground_y_m) > 1e-4f ||
        std::abs(solver_out.m_ground_y_m - extras_in.m_ground_y_m) > 1e-4f ||
        extras_out.m_static_level_path != "assets/levels/arena.glb" ||
        extras_out.m_character_rig_path != "assets/brisa.glb") {
        ok = false;
    }

    // Verify corrupt JSON returns false without clearing existing entities or triggers
    {
        std::ofstream bad(corrupt_path);
        bad << "{ \"version\": 2, \"world\": { \"gravity\": [0, -1, 0] ";
    }
    if (vg::vg_loadSceneJson(corrupt_path, sc_out, pts_out, solver_out, rbs_out, &extras_out)) {
        ok = false;
    }
    if (sc_out.m_entities.size() != 3u || trigs_out.m_triggers.size() != 2u) {
        ok = false;
    }

    // Verify legacy v1 JSON (only "entities") loads cleanly, clears old triggers, and keeps m_has_environment == false
    {
        std::ofstream v1(legacy_path);
        v1 << "{\n  \"entities\": [\n"
           << "    {\n"
           << "      \"id\": 10,\n"
           << "      \"parent_id\": -1,\n"
           << "      \"name\": \"LegacyBox\",\n"
           << "      \"type\": 1,\n"
           << "      \"flags\": 3,\n"
           << "      \"active\": true,\n"
           << "      \"pos\": [0.0, 1.0, 0.0],\n"
           << "      \"rot\": [0.0, 0.0, 0.0, 1.0],\n"
           << "      \"half_extents\": [0.5, 0.5, 0.5],\n"
           << "      \"mass\": 2.0\n"
           << "    }\n"
           << "  ]\n}\n";
    }
    if (!vg::vg_loadSceneJson(legacy_path, sc_out, pts_out, solver_out, rbs_out, &extras_out)) {
        ok = false;
    }
    if (sc_out.m_entities.size() != 1u || sc_out.m_entities[0].m_name != "LegacyBox" ||
        !trigs_out.m_triggers.empty() || extras_out.m_has_environment ||
        extras_out.m_has_gravity || extras_out.m_has_ground_y ||
        !extras_out.m_static_level_path.empty() || !extras_out.m_character_rig_path.empty()) {
        ok = false;
    }

    std::error_code ec;
    std::filesystem::remove(scene_path, ec);
    std::filesystem::remove(corrupt_path, ec);
    std::filesystem::remove(legacy_path, ec);

    check(ok, "scene_io_full_playable_roundtrip", "(full .vgscene roundtrip, corrupt guard, or legacy v1 fallback failed)");
}

void testActiveRagdollArmReachGrabPose() {
    vg::VG_GlbAsset asset;
    if (!vg::vg_loadGlbAsset("assets/anatomical_human.glb", asset)) {
        check(false, "active_ragdoll_arm_reach_grab_pose", "(could not load anatomical_human.glb)");
        return;
    }

    vg::VG_Scene scene;
    vg::VG_ParticleSystem particles;
    vg::VG_RigidBodySystem bodies;
    bodies.reserve(40);
    vg::VG_BiomechSystem biomech;
    vg::VG_BiomechRigBinding binding;
    vg::vg_buildBiomechRigFromArmature(asset.m_armature, bodies, biomech, binding, {0.0f, 0.02f, 0.0f}, 1);

    vg::VG_ActiveRagdollController ctrl;
    const bool init_ok = ctrl.init(bodies, binding);
    ctrl.m_behavior = vg::VG_RagdollBehavior::StandBalance;

    const bool arm_bones_ok =
        init_ok &&
        ctrl.m_pelvis_bone >= 0 &&
        ctrl.m_upper_arm_l_bone >= 0 && ctrl.m_upper_arm_r_bone >= 0 &&
        ctrl.m_forearm_l_bone >= 0 && ctrl.m_forearm_r_bone >= 0 &&
        ctrl.m_hand_l_bone >= 0 && ctrl.m_hand_r_bone >= 0;
    if (!arm_bones_ok) {
        check(false, "active_ragdoll_arm_reach_grab_pose", "(failed to init active ragdoll or cache arm bones)");
        return;
    }

    const vg::VG_Index pelvis_rb = binding.m_bone_to_rigid[static_cast<vg::VG_Size>(ctrl.m_pelvis_bone)];
    const vg::VG_Index hand_l_rb = binding.m_bone_to_rigid[static_cast<vg::VG_Size>(ctrl.m_hand_l_bone)];
    const vg::VG_Index hand_r_rb = binding.m_bone_to_rigid[static_cast<vg::VG_Size>(ctrl.m_hand_r_bone)];

    const vg::VG_Real dt = vg::VG_DEFAULT_FIXED_DT_SEC;
    const vg::VG_Real sub_dt = dt / static_cast<vg::VG_Real>(vg::VG_DEFAULT_SUBSTEPS);
    auto stepRagdollFrame = [&]() {
        for (vg::VG_Index s = 0; s < vg::VG_DEFAULT_SUBSTEPS; ++s) {
            ctrl.step(bodies, biomech, binding, 0.0f, nullptr, sub_dt);
            vg::vg_stepRigidBodiesWithConstraints(
                bodies, {0.0f, -9.81f, 0.0f}, 0.0f, sub_dt, 1,
                [&](vg::VG_RigidBodySystem& rb, vg::VG_Real h) {
                    ctrl.solvePoseMotorsXPBD(rb, binding, h);
                    biomech.solve(rb, h);
                }
            );
        }
    };
    auto allBodiesFinite = [&]() -> bool {
        for (vg::VG_Size i = 0; i < bodies.size(); ++i) {
            const vg::VG_Vec3& p = bodies.m_positions[i];
            const vg::VG_Vec3& v = bodies.m_linear_velocities[i];
            if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) ||
                !std::isfinite(v.x) || !std::isfinite(v.y) || !std::isfinite(v.z)) {
                return false;
            }
        }
        return std::isfinite(ctrl.m_arm_reach.m_weight);
    };

    // 1. Baseline: 30 frames in StandBalance without arm reach
    vg::VG_Vec3 base_hand_l_rel(0.0f);
    vg::VG_Vec3 base_hand_r_rel(0.0f);
    int base_samples = 0;
    for (int f = 0; f < 30; ++f) {
        stepRagdollFrame();
        if (f >= 20) {
            const vg::VG_Vec3 pel = bodies.m_positions[pelvis_rb];
            base_hand_l_rel += (bodies.m_positions[hand_l_rb] - pel);
            base_hand_r_rel += (bodies.m_positions[hand_r_rb] - pel);
            ++base_samples;
        }
    }
    base_hand_l_rel /= static_cast<vg::VG_Real>(base_samples);
    base_hand_r_rel /= static_cast<vg::VG_Real>(base_samples);

    // 2. Activate reach target + grab a pickable box with VG_ObjectGrabber
    const vg::VG_Vec3 init_pelvis = bodies.m_positions[pelvis_rb];
    const vg::VG_Vec3 reach_offset{0.0f, 0.22f, 0.62f};
    const vg::VG_Vec3 init_target = init_pelvis + reach_offset;

    const vg::VG_Index box_id =
        scene.addRigidBox(bodies, "ReachCrate", init_target, {0.14f, 0.14f, 0.14f}, vg::vg_materialWood());
    (void)box_id;

    vg::VG_ObjectGrabber grabber;
    grabber.m_hold_distance_m = 0.68f;
    grabber.m_hold_height_offset_m = 0.04f;
    const vg::VG_Vec3 init_origin = (ctrl.m_chest_bone >= 0)
        ? bodies.m_positions[binding.m_bone_to_rigid[static_cast<vg::VG_Size>(ctrl.m_chest_bone)]]
        : init_pelvis;
    const bool grabbed_ok = grabber.tryGrabNearest(
        init_origin, {0.0f, 0.0f, 1.0f}, scene, particles, bodies, binding.m_no_collide_group);

    ctrl.setReachTarget(init_target, 0.26f);

    // 45 frames in StandBalance while holding
    for (int f = 0; f < 45; ++f) {
        const vg::VG_Vec3 pel = bodies.m_positions[pelvis_rb];
        const vg::VG_Vec3 target = pel + reach_offset;
        if (grabber.isHolding()) {
            grabber.stepHold(target, dt, scene, particles, bodies);
        }
        ctrl.setReachTarget(target, 0.26f);
        stepRagdollFrame();
    }

    const vg::VG_Real weight_stand = ctrl.m_arm_reach.m_weight;
    const vg::VG_Vec3 pel_stand = bodies.m_positions[pelvis_rb];
    const vg::VG_Vec3 stand_hand_l_rel = bodies.m_positions[hand_l_rb] - pel_stand;
    const vg::VG_Vec3 stand_hand_r_rel = bodies.m_positions[hand_r_rb] - pel_stand;
    const vg::VG_Real dist_base_l = glm::length(base_hand_l_rel - reach_offset);
    const vg::VG_Real dist_base_r = glm::length(base_hand_r_rel - reach_offset);
    const vg::VG_Real dist_stand_l = glm::length(stand_hand_l_rel - reach_offset);
    const vg::VG_Real dist_stand_r = glm::length(stand_hand_r_rel - reach_offset);

    // 35 frames in WalkCycle while holding the box
    ctrl.m_behavior = vg::VG_RagdollBehavior::WalkCycle;
    ctrl.m_walk_speed_mps = 1.25f;
    for (int f = 0; f < 35; ++f) {
        const vg::VG_Vec3 pel = bodies.m_positions[pelvis_rb];
        const vg::VG_Real yaw = ctrl.m_current_yaw_rad;
        const vg::VG_Vec3 fwd{std::sin(yaw), 0.0f, std::cos(yaw)};
        const vg::VG_Vec3 hold_pt = pel + fwd * 0.62f + vg::VG_Vec3(0.0f, 0.22f, 0.0f);
        if (grabber.isHolding()) {
            grabber.stepHold(hold_pt, dt, scene, particles, bodies);
            vg::VG_Vec3 held_pos(0.0f);
            const vg::VG_Vec3 reach_pt = grabber.getHeldWorldPosition(scene, particles, bodies, held_pos)
                ? (held_pos * 0.70f + hold_pt * 0.30f)
                : hold_pt;
            ctrl.setReachTarget(reach_pt, 0.26f);
        }
        stepRagdollFrame();
    }

    const vg::VG_Real weight_walk = ctrl.m_arm_reach.m_weight;
    const vg::VG_Real pelvis_y_walk = bodies.m_positions[pelvis_rb].y;
    const bool finite_after_walk = allBodiesFinite();

    // 3. Clear reach target and verify smooth decay to < 0.05 in 40 frames
    grabber.release({0.0f, 0.0f, 1.0f}, false, scene, particles, bodies);
    ctrl.clearReachTarget();
    ctrl.m_behavior = vg::VG_RagdollBehavior::StandBalance;
    for (int f = 0; f < 40; ++f) {
        stepRagdollFrame();
    }
    const vg::VG_Real weight_after_clear = ctrl.m_arm_reach.m_weight;
    const bool finite_after_clear = allBodiesFinite();

    // 4. Verify reach yields automatically on ImpactBrace / low balance_health
    ctrl.setReachTarget(bodies.m_positions[pelvis_rb] + reach_offset, 0.26f);
    for (int f = 0; f < 25; ++f) {
        stepRagdollFrame();
    }
    const vg::VG_Real weight_before_brace = ctrl.m_arm_reach.m_weight;
    ctrl.m_behavior = vg::VG_RagdollBehavior::ImpactBrace;
    ctrl.m_balance_health = 0.25f;
    for (int f = 0; f < 20; ++f) {
        stepRagdollFrame();
    }
    const vg::VG_Real weight_after_brace = ctrl.m_arm_reach.m_weight;
    const bool finite_after_brace = allBodiesFinite();

    const bool ok =
        grabbed_ok &&
        weight_stand > 0.90f &&
        weight_walk > 0.90f &&
        stand_hand_l_rel.z > base_hand_l_rel.z + 0.12f &&
        stand_hand_r_rel.z > base_hand_r_rel.z + 0.12f &&
        dist_stand_l < dist_base_l - 0.10f &&
        dist_stand_r < dist_base_r - 0.10f &&
        pel_stand.y > 0.65f &&
        pelvis_y_walk > 0.65f &&
        weight_after_clear < 0.05f &&
        weight_before_brace > 0.70f &&
        weight_after_brace < weight_before_brace * 0.5f &&
        finite_after_walk &&
        finite_after_clear &&
        finite_after_brace;

    if (!ok) {
        std::printf(
            "  [diag] grabbed=%d w_stand=%.3f w_walk=%.3f w_clear=%.3f w_pre_brace=%.3f w_brace=%.3f "
            "baseZ=(%.3f,%.3f) standZ=(%.3f,%.3f) distBase=(%.3f,%.3f) distStand=(%.3f,%.3f) pelY=(%.3f,%.3f)\n",
            grabbed_ok ? 1 : 0, weight_stand, weight_walk, weight_after_clear, weight_before_brace, weight_after_brace,
            base_hand_l_rel.z, base_hand_r_rel.z, stand_hand_l_rel.z, stand_hand_r_rel.z,
            dist_base_l, dist_base_r, dist_stand_l, dist_stand_r, pel_stand.y, pelvis_y_walk);
    }
    check(ok, "active_ragdoll_arm_reach_grab_pose", "(arm reach blend, hand advance, stability, or brace yield failed)");
}

void testActiveRagdollHitReactionAndFallReach() {
    vg::VG_GlbAsset asset;
    if (!vg::vg_loadGlbAsset("assets/anatomical_human.glb", asset)) {
        check(false, "active_ragdoll_hit_reaction_and_fall_reach", "(could not load anatomical_human.glb)");
        return;
    }

    vg::VG_RigidBodySystem bodies;
    bodies.reserve(40);
    vg::VG_BiomechSystem biomech;
    vg::VG_BiomechRigBinding binding;
    vg::vg_buildBiomechRigFromArmature(asset.m_armature, bodies, biomech, binding, {0.0f, 0.02f, 0.0f}, 1);

    vg::VG_ActiveRagdollController ctrl;
    const bool init_ok = ctrl.init(bodies, binding);
    ctrl.m_behavior = vg::VG_RagdollBehavior::StandBalance;

    const bool bones_ok =
        init_ok &&
        ctrl.m_pelvis_bone >= 0 &&
        ctrl.m_chest_bone >= 0 &&
        ctrl.m_hand_l_bone >= 0 &&
        ctrl.m_hand_r_bone >= 0;
    if (!bones_ok) {
        check(false, "active_ragdoll_hit_reaction_and_fall_reach", "(failed to init active ragdoll or cache key bones)");
        return;
    }

    const vg::VG_Index pelvis_rb = binding.m_bone_to_rigid[static_cast<vg::VG_Size>(ctrl.m_pelvis_bone)];
    const vg::VG_Index chest_rb = binding.m_bone_to_rigid[static_cast<vg::VG_Size>(ctrl.m_chest_bone)];
    const vg::VG_Index hand_l_rb = binding.m_bone_to_rigid[static_cast<vg::VG_Size>(ctrl.m_hand_l_bone)];
    const vg::VG_Index hand_r_rb = binding.m_bone_to_rigid[static_cast<vg::VG_Size>(ctrl.m_hand_r_bone)];

    const vg::VG_Real dt = vg::VG_DEFAULT_FIXED_DT_SEC;
    const vg::VG_Real sub_dt = dt / static_cast<vg::VG_Real>(vg::VG_DEFAULT_SUBSTEPS);
    auto stepRagdollFrame = [&]() {
        for (vg::VG_Index s = 0; s < vg::VG_DEFAULT_SUBSTEPS; ++s) {
            ctrl.step(bodies, biomech, binding, 0.0f, nullptr, sub_dt);
            vg::vg_stepRigidBodiesWithConstraints(
                bodies, {0.0f, -9.81f, 0.0f}, 0.0f, sub_dt, 1,
                [&](vg::VG_RigidBodySystem& rb, vg::VG_Real h) {
                    ctrl.solvePoseMotorsXPBD(rb, binding, h);
                    biomech.solve(rb, h);
                }
            );
        }
    };
    auto allBodiesFinite = [&]() -> bool {
        for (vg::VG_Size i = 0; i < bodies.size(); ++i) {
            const vg::VG_Vec3& p = bodies.m_positions[i];
            const vg::VG_Vec3& v = bodies.m_linear_velocities[i];
            if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) ||
                !std::isfinite(v.x) || !std::isfinite(v.y) || !std::isfinite(v.z)) {
                return false;
            }
        }
        return std::isfinite(ctrl.m_hit_reaction.m_intensity) &&
               std::isfinite(ctrl.m_fall_reach.m_weight);
    };
    auto maxJointSeparation = [&]() -> vg::VG_Real {
        vg::VG_Real max_sep = 0.0f;
        for (const vg::VG_JointConstraint& j : biomech.m_joints) {
            if (j.m_body_a >= bodies.size() || j.m_body_b >= bodies.size()) continue;
            const vg::VG_Vec3 wa = bodies.m_positions[j.m_body_a] + bodies.m_orientations[j.m_body_a] * j.m_local_anchor_a;
            const vg::VG_Vec3 wb = bodies.m_positions[j.m_body_b] + bodies.m_orientations[j.m_body_b] * j.m_local_anchor_b;
            max_sep = std::max(max_sep, glm::length(wa - wb));
        }
        return max_sep;
    };

    // Settle in StandBalance
    for (int f = 0; f < 25; ++f) {
        stepRagdollFrame();
    }

    // 1. Frontal push (-Z): directional hit reaction + decay + stays upright
    const vg::VG_Vec3 front_imp{0.0f, 0.15f, -2.0f};
    bodies.m_linear_velocities[chest_rb] += front_imp;
    bodies.m_linear_velocities[pelvis_rb] += front_imp * 0.45f;
    ctrl.notifyImpact(front_imp, 0.72f);
    stepRagdollFrame();

    const vg::VG_Real front_intensity = ctrl.m_hit_reaction.m_intensity;
    const vg::VG_Real front_dir_z = ctrl.m_hit_reaction.m_local_dir.z;

    for (int f = 0; f < 80; ++f) {
        stepRagdollFrame();
    }
    const vg::VG_Real front_decayed = ctrl.m_hit_reaction.m_intensity;
    const vg::VG_Real pelvis_y_after_front = bodies.m_positions[pelvis_rb].y;
    const bool finite_after_front = allBodiesFinite();

    // 2. Lateral push (+X): directional hit reaction
    const vg::VG_Vec3 side_imp{2.0f, 0.15f, 0.0f};
    bodies.m_linear_velocities[chest_rb] += side_imp;
    bodies.m_linear_velocities[pelvis_rb] += side_imp * 0.45f;
    ctrl.notifyImpact(side_imp, 0.72f);
    stepRagdollFrame();

    const vg::VG_Real side_intensity = ctrl.m_hit_reaction.m_intensity;
    const vg::VG_Real side_dir_x = ctrl.m_hit_reaction.m_local_dir.x;

    for (int f = 0; f < 80; ++f) {
        stepRagdollFrame();
    }

    // 3. Automatic detection by chest velocity delta (without calling notifyImpact)
    ctrl.m_hit_reaction.m_intensity = 0.0f;
    bodies.m_linear_velocities[chest_rb] += vg::VG_Vec3(0.0f, 0.0f, 3.2f);
    stepRagdollFrame();
    const vg::VG_Real auto_detect_intensity = ctrl.m_hit_reaction.m_intensity;

    // 4. Strong knockdown -> Reach-for-Ground reflex
    const vg::VG_Real pre_fall_hand_l_y = bodies.m_positions[hand_l_rb].y;
    const vg::VG_Real pre_fall_hand_r_y = bodies.m_positions[hand_r_rb].y;
    ctrl.m_auto_recover = false;
    ctrl.m_balance_health = 0.25f;
    bodies.m_linear_velocities[chest_rb] += vg::VG_Vec3(0.0f, 0.2f, -6.0f);
    bodies.m_linear_velocities[pelvis_rb] += vg::VG_Vec3(0.0f, 0.1f, -3.2f);

    vg::VG_Real max_fall_reach_w = 0.0f;
    vg::VG_Real min_hand_l_y = pre_fall_hand_l_y;
    vg::VG_Real min_hand_r_y = pre_fall_hand_r_y;
    bool targets_valid = false;
    bool fall_finite = true;

    for (int f = 0; f < 65; ++f) {
        stepRagdollFrame();
        if (!allBodiesFinite()) {
            fall_finite = false;
            break;
        }
        max_fall_reach_w = std::max(max_fall_reach_w, ctrl.m_fall_reach.m_weight);
        min_hand_l_y = std::min(min_hand_l_y, bodies.m_positions[hand_l_rb].y);
        min_hand_r_y = std::min(min_hand_r_y, bodies.m_positions[hand_r_rb].y);
        if (ctrl.m_fall_reach.m_weight > 0.35f) {
            const vg::VG_Vec3& tl = ctrl.m_fall_reach.m_ground_target_l;
            const vg::VG_Vec3& tr = ctrl.m_fall_reach.m_ground_target_r;
            if (std::isfinite(tl.x) && std::isfinite(tl.y) && std::isfinite(tl.z) &&
                std::isfinite(tr.x) && std::isfinite(tr.y) && std::isfinite(tr.z) &&
                tl.y >= -0.05f && tl.y <= 0.30f &&
                tr.y >= -0.05f && tr.y <= 0.30f) {
                targets_valid = true;
            }
        }
    }
    const vg::VG_Real joint_sep = maxJointSeparation();

    const bool ok =
        front_intensity > 0.35f &&
        front_dir_z < -0.5f &&
        front_decayed < 0.15f &&
        pelvis_y_after_front > 0.65f &&
        finite_after_front &&
        side_intensity > 0.35f &&
        side_dir_x > 0.5f &&
        auto_detect_intensity > 0.20f &&
        max_fall_reach_w > 0.35f &&
        targets_valid &&
        min_hand_l_y < pre_fall_hand_l_y - 0.18f &&
        min_hand_r_y < pre_fall_hand_r_y - 0.18f &&
        min_hand_l_y < 0.65f &&
        min_hand_r_y < 0.65f &&
        fall_finite &&
        joint_sep < 0.35f;

    if (!ok) {
        std::printf(
            "  [diag] hit_fall: front=(i=%.3f,z=%.3f,dec=%.3f,pelY=%.3f) side=(i=%.3f,x=%.3f) "
            "auto=%.3f fallW=%.3f tgts=%d handY=(%.3f->%.3f, %.3f->%.3f) fin=%d sep=%.3f\n",
            front_intensity, front_dir_z, front_decayed, pelvis_y_after_front,
            side_intensity, side_dir_x, auto_detect_intensity, max_fall_reach_w,
            targets_valid ? 1 : 0, pre_fall_hand_l_y, min_hand_l_y, pre_fall_hand_r_y, min_hand_r_y,
            fall_finite ? 1 : 0, joint_sep);
    }
    check(ok, "active_ragdoll_hit_reaction_and_fall_reach", "(directional hit reaction, auto-shock detection, or fall reach failed)");
}

int main(int argc, char** argv) {
    if (argc > 1 && std::string(argv[1]) == "--export-square-demo") {
        return runExportSquarePatrolDemo();
    }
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
    testVertexTriangleBroadphaseAndFriction();
    testCarVsCarCollisionNoExplosion();
    testOverlappingCarsNoExplosionAndBoundedFlexbody();
    testGlbLoaderRoundtrip();
    testVehicleDriveAcceleratesAndSteers();
    testGlbAssetPbrAndArmature();
    testGlbCpuSkinningDeformsMesh();
    testTriangleBvhRaycastAndSphereQuery();
    testStaticLevelBvhParticleAndRigidCollision();
    testCameraTrackSplineAndRoundtrip();
    testJointPivotAndLigamentTension();
    testHumanoidArmatureRagdollStabilityAndSkinning();
    testActiveMuscleContractsAndGeneratesTorque();
    testFleshLayerInertiaAndGroundCompression();
    testAnatomicalHumanFullRig();
    testAnatomicalRagdollSettlesWithoutSliding();
    testActiveRagdollStandsUpright();
    testActiveRagdollWalksAndTimelineImpulse();
    testActiveRagdollCleanBipedalGait();
    testCorePhysicsEdgeCases();
    testRigid260BodiesAndWakeIsland();
    testBvhEdgeCases();
    testBiomechAndActiveRagdollEdgeCases();
    testVehicleAndFlexbodyEdgeCases();
    testLoadersAndIoEdgeCases();
    testBiomechClipRecordApplyAndJtonV2Roundtrip();
    testBiomechGlbExportAndRoundtrip();
    testGlbExportEdgeCases();
    testStanceFootNoSliding();
    testMotionGraphTransitionsBlendAndJsonRoundtrip();
    testClysmBrisaImportColorsAndWalk();
    testSceneRemoveEntityReindexesCleanly();
    testBasicAnimPresetsAndPoseCapture();
    testMotionGraphRemoveAllAndRecover();
    testInputActionMapAndSerialization();
    testVehicleInputFromMapAndContextIsolation();
    testAssetImporterGltfObjAndRigScaleOrientation();
    testMixamoSyntheticRigRetargeting();
    testRigifySyntheticRigRetargeting();
    testPrefabPhysicalRoundtripSpawnAndCorrupt();
    testPrefabCharacterRigRoundtrip();
    testRecordToggleInput();
    testGamepadGrabThrowAndAxes();
    testAnimationClipTrim();
    testInputSetBindingOverloads();
    testTriggerVolumeEventsAndActions();
    testObjectGrabberPickHoldAndThrow();
    testSpringArmBvhObbAndSmoothing();
    testSceneIoFullPlayableRoundtrip();
    testActiveRagdollArmReachGrabPose();
    testActiveRagdollHitReactionAndFallReach();

    if (g_failures == 0) {
        std::printf("[motorvg] TODOS LOS TESTS PASARON (64/64)\n");
        return 0;
    }
    std::printf("[motorvg] FALLARON %d TESTS\n", g_failures);
    return 1;
}
