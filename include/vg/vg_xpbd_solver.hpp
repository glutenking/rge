#pragma once

#include "vg/vg_job_system.hpp"
#include "vg/vg_particle_system.hpp"
#include "vg/vg_spatial_hash_grid.hpp"
#include "vg/vg_types.hpp"

#include <vector>

namespace vg {

struct VG_DistanceConstraint {
    VG_Index m_idx_a = 0;
    VG_Index m_idx_b = 0;
    VG_Real m_rest_length_m = 0.0f;
    VG_Real m_compliance = 0.0f;
    VG_Real m_lambda = 0.0f;
};

struct VG_VolumeConstraint {
    VG_Index m_idx_a = 0;
    VG_Index m_idx_b = 0;
    VG_Index m_idx_c = 0;
    VG_Index m_idx_d = 0;
    VG_Real m_rest_volume_m3 = 0.0f;
    VG_Real m_compliance = 0.0f;
    VG_Real m_lambda = 0.0f;
};

struct VG_SurfaceTriangle {
    VG_Index m_idx_a = 0;
    VG_Index m_idx_b = 0;
    VG_Index m_idx_c = 0;
    VG_Index m_body_id = 0;
};

class VG_XpbdSolver {
public:
    VG_Vec3 m_gravity{0.0f, -9.81f, 0.0f};
    VG_Real m_ground_y_m = 0.0f;
    VG_Real m_ground_friction = 0.002f;
    VG_Real m_particle_radius_m = 0.08f;
    VG_Real m_collision_friction = 0.005f;
    VG_Real m_damping = 0.9998f;
    bool m_enable_sphere_collisions = true;

    VG_Real m_last_step_ms = 0.0f;

    VG_SpatialHashGrid m_spatial_grid;
    VG_JobSystem m_job_system;

    std::vector<VG_DistanceConstraint> m_distance_constraints;
    std::vector<VG_VolumeConstraint> m_volume_constraints;
    std::vector<VG_SurfaceTriangle> m_surface_triangles;
    std::vector<VG_Index> m_particle_body_ids;

    // Buffers pre-alocados para colisión esfera-esfera paralela (Jacobi, sin mutexes)
    std::vector<VG_Vec3> m_collision_deltas;
    std::vector<VG_Index> m_collision_counts;

    // Graph Coloring para resolver restricciones de distancia sin condiciones de carrera
    std::vector<VG_Index> m_distance_colored_indices;
    std::vector<VG_Index> m_distance_color_offsets;

    void initBroadphase(VG_Size max_particles, VG_Size table_size = 1024);

    void reserveConstraints(VG_Size capacity);
    void clearConstraints();
    void setParticleBodyId(VG_Index particle_idx, VG_Index body_id);
    void addSurfaceTriangle(VG_Index idx_a, VG_Index idx_b, VG_Index idx_c, VG_Index body_id);
    void buildDistanceColorGroups(VG_Size particle_count);
    void addDistanceConstraint(
        const VG_ParticleSystem& particles,
        VG_Index idx_a,
        VG_Index idx_b,
        VG_Real compliance = 0.0f
    );
    void addVolumeConstraint(
        const VG_ParticleSystem& particles,
        VG_Index idx_a,
        VG_Index idx_b,
        VG_Index idx_c,
        VG_Index idx_d,
        VG_Real compliance = 0.0f
    );

    // Avanza la simulación un paso fijo dt_sec dividido en substeps.
    // Cero asignaciones dinámicas dentro de step().
    void step(VG_ParticleSystem& particles, VG_Real dt_sec, VG_Index substeps);

private:
    void solveDistanceConstraints(VG_ParticleSystem& particles, VG_Real h_sec);
    void solveVolumeConstraints(VG_ParticleSystem& particles, VG_Real h_sec);
    void solveSphereCollisions(VG_ParticleSystem& particles);
    void solveVertexTriangleCollisions(VG_ParticleSystem& particles);
    void solveGroundCollisions(VG_ParticleSystem& particles);
};

} // namespace vg
