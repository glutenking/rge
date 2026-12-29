#include "vg/vg_entity.hpp"
#include "vg/vg_particle_system.hpp"
#include "vg/vg_rigid_body.hpp"
#include "vg/vg_types.hpp"
#include "vg/vg_xpbd_solver.hpp"

#include <cmath>
#include <cstdio>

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

} // namespace

int main() {
    std::printf("[motorvg] Ejecutando tests unitarios headless...\n");
    testRigidZeroDriftOnGround();
    testRigidOverlapNoExplosion();
    testWakeIslandSelective();
    testSoftBodyVolumePreservation();
    testEntityDescriptorFlags();

    if (g_failures == 0) {
        std::printf("[motorvg] TODOS LOS TESTS PASARON (5/5)\n");
        return 0;
    }
    std::printf("[motorvg] FALLARON %d TESTS\n", g_failures);
    return 1;
}
