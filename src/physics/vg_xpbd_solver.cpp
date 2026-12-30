#include "vg/vg_xpbd_solver.hpp"
#include "vg/vg_triangle_bvh.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>

namespace vg {

void VG_XpbdSolver::initBroadphase(VG_Size max_particles, VG_Size table_size) {
    m_spatial_grid.init(m_particle_radius_m * 2.5f, table_size, max_particles);
    m_collision_deltas.assign(max_particles, VG_Vec3(0.0f));
    m_collision_counts.assign(max_particles, 0);
    m_tri_visited_stamp.assign(max_particles, 0);
    m_tri_visit_token = 0;
}

void VG_XpbdSolver::reserveConstraints(VG_Size capacity) {
    m_distance_constraints.reserve(capacity);
    m_volume_constraints.reserve(capacity);
    m_surface_triangles.reserve(capacity);
}

void VG_XpbdSolver::clearConstraints() {
    m_distance_constraints.clear();
    m_volume_constraints.clear();
    m_surface_triangles.clear();
    m_particle_body_ids.clear();
    m_distance_colored_indices.clear();
    m_distance_color_offsets.clear();
}

void VG_XpbdSolver::setParticleBodyId(VG_Index particle_idx, VG_Index body_id) {
    if (particle_idx >= m_particle_body_ids.size()) {
        m_particle_body_ids.resize(static_cast<VG_Size>(particle_idx) + 1, 0);
    }
    m_particle_body_ids[particle_idx] = body_id;
}

void VG_XpbdSolver::addSurfaceTriangle(
    VG_Index idx_a,
    VG_Index idx_b,
    VG_Index idx_c,
    VG_Index body_id
) {
    m_surface_triangles.push_back(VG_SurfaceTriangle{idx_a, idx_b, idx_c, body_id});
}

void VG_XpbdSolver::addDistanceConstraint(
    const VG_ParticleSystem& particles,
    VG_Index idx_a,
    VG_Index idx_b,
    VG_Real compliance,
    VG_Real yield_strain,
    VG_Real plasticity_rate,
    VG_Real max_plastic_strain,
    VG_Real break_strain
) {
    const VG_Vec3 diff = particles.m_positions[idx_a] - particles.m_positions[idx_b];
    const VG_Real rest_length_m = glm::length(diff);
    m_distance_constraints.push_back(VG_DistanceConstraint{
        idx_a,
        idx_b,
        rest_length_m,
        rest_length_m,
        compliance,
        0.0f,
        yield_strain,
        plasticity_rate,
        max_plastic_strain,
        break_strain,
        0
    });
}

void VG_XpbdSolver::addVolumeConstraint(
    const VG_ParticleSystem& particles,
    VG_Index idx_a,
    VG_Index idx_b,
    VG_Index idx_c,
    VG_Index idx_d,
    VG_Real compliance
) {
    const VG_Vec3 e1 = particles.m_positions[idx_b] - particles.m_positions[idx_a];
    const VG_Vec3 e2 = particles.m_positions[idx_c] - particles.m_positions[idx_a];
    const VG_Vec3 e3 = particles.m_positions[idx_d] - particles.m_positions[idx_a];
    const VG_Real rest_volume_m3 = glm::dot(glm::cross(e1, e2), e3) / 6.0f;

    m_volume_constraints.push_back(VG_VolumeConstraint{
        idx_a,
        idx_b,
        idx_c,
        idx_d,
        rest_volume_m3,
        compliance,
        0.0f
    });
}

void VG_XpbdSolver::buildDistanceColorGroups(VG_Size particle_count) {
    m_distance_colored_indices.clear();
    m_distance_color_offsets.clear();

    const VG_Size constraint_count = m_distance_constraints.size();
    if (constraint_count == 0 || particle_count == 0) {
        return;
    }

    // Coloreado greedy: cada grupo (color) contiene restricciones sin vértices compartidos.
    std::vector<VG_Index> constraint_colors(constraint_count, 0);
    std::vector<VG_Index> vertex_last_color(particle_count, UINT32_MAX);
    std::vector<uint8_t> assigned(constraint_count, 0);

    VG_Size remaining = constraint_count;
    VG_Index current_color = 0;
    m_distance_color_offsets.push_back(0);

    while (remaining > 0) {
        for (VG_Size i = 0; i < constraint_count; ++i) {
            if (assigned[i] != 0) {
                continue;
            }
            const VG_DistanceConstraint& c = m_distance_constraints[i];
            if (vertex_last_color[c.m_idx_a] == current_color ||
                vertex_last_color[c.m_idx_b] == current_color) {
                continue;
            }

            assigned[i] = 1;
            constraint_colors[i] = current_color;
            vertex_last_color[c.m_idx_a] = current_color;
            vertex_last_color[c.m_idx_b] = current_color;
            m_distance_colored_indices.push_back(static_cast<VG_Index>(i));
            --remaining;
        }
        ++current_color;
        m_distance_color_offsets.push_back(static_cast<VG_Index>(m_distance_colored_indices.size()));
    }
}

void VG_XpbdSolver::step(VG_ParticleSystem& particles, VG_Real dt_sec, VG_Index substeps) {
    if (substeps == 0 || particles.size() == 0) {
        m_last_step_ms = 0.0f;
        return;
    }

    const auto start_time = std::chrono::steady_clock::now();

    const VG_Real h_sec = dt_sec / static_cast<VG_Real>(substeps);
    const VG_Real inv_h = 1.0f / h_sec;
    const VG_Size count = particles.size();

    for (VG_Index substep = 0; substep < substeps; ++substep) {
        // 1. Predicción: gravedad + integración explícita
        for (VG_Size i = 0; i < count; ++i) {
            const VG_Real w = particles.m_inv_masses[i];
            if (w <= 0.0f) {
                particles.m_prev_positions[i] = particles.m_positions[i];
                continue;
            }
            particles.m_velocities[i] += h_sec * m_gravity;
            particles.m_prev_positions[i] = particles.m_positions[i];
            particles.m_positions[i] += h_sec * particles.m_velocities[i];
        }

        // Reiniciar multiplicadores lambda por substep
        for (VG_DistanceConstraint& c : m_distance_constraints) {
            c.m_lambda = 0.0f;
        }
        for (VG_VolumeConstraint& c : m_volume_constraints) {
            c.m_lambda = 0.0f;
        }

        // 2. Resolución de restricciones y colisiones
        solveDistanceConstraints(particles, h_sec);
        solveVolumeConstraints(particles, h_sec);
        if (m_enable_sphere_collisions) {
            solveSphereCollisions(particles);
        } else if (!m_surface_triangles.empty()) {
            m_spatial_grid.build(particles.m_positions);
        }
        solveVertexTriangleCollisions(particles);
        if (m_static_level_bvh != nullptr && !m_static_level_bvh->empty()) {
            vg_solveParticlesVsStaticBvh(particles, *m_static_level_bvh, m_particle_radius_m, 0.04f);
        }
        solveGroundCollisions(particles);

        // 3. Actualización de velocidades + amortiguamiento opcional
        for (VG_Size i = 0; i < count; ++i) {
            const VG_Real w = particles.m_inv_masses[i];
            if (w <= 0.0f) {
                particles.m_velocities[i] = VG_Vec3(0.0f);
                continue;
            }
            particles.m_velocities[i] =
                (particles.m_positions[i] - particles.m_prev_positions[i]) * inv_h;
            particles.m_velocities[i] *= m_damping;
            if (m_max_speed_mps > 0.0f) {
                const VG_Real spd_sq = glm::dot(particles.m_velocities[i], particles.m_velocities[i]);
                if (spd_sq > m_max_speed_mps * m_max_speed_mps) {
                    particles.m_velocities[i] *= (m_max_speed_mps / std::sqrt(spd_sq));
                }
            }
        }
    }

    const auto end_time = std::chrono::steady_clock::now();
    m_last_step_ms = std::chrono::duration<VG_Real, std::milli>(end_time - start_time).count();
}

void VG_XpbdSolver::solveDistanceConstraints(VG_ParticleSystem& particles, VG_Real h_sec) {
    const VG_Real inv_h2 = 1.0f / (h_sec * h_sec);

    auto solveOne = [&](VG_DistanceConstraint& c) {
        if (c.m_broken != 0) {
            return;
        }

        const VG_Real w_a = particles.m_inv_masses[c.m_idx_a];
        const VG_Real w_b = particles.m_inv_masses[c.m_idx_b];
        const VG_Real w_sum = w_a + w_b;
        if (w_sum <= 0.0f) {
            return;
        }

        VG_Vec3& x_a = particles.m_positions[c.m_idx_a];
        VG_Vec3& x_b = particles.m_positions[c.m_idx_b];

        const VG_Vec3 delta = x_a - x_b;
        const VG_Real dist = glm::length(delta);
        if (dist <= 1e-6f) {
            return;
        }

        const VG_Real diff_len = dist - c.m_rest_length_m;
        const VG_Real strain = (c.m_rest_length_m > 1e-6f)
            ? (std::abs(diff_len) / c.m_rest_length_m)
            : 0.0f;
        const VG_Real total_strain = (c.m_initial_rest_length_m > 1e-6f)
            ? (std::abs(dist - c.m_initial_rest_length_m) / c.m_initial_rest_length_m)
            : strain;

        // Rotura / fractura de viga por sobrecarga
        if (c.m_break_strain > 0.0f && (strain >= c.m_break_strain || total_strain >= c.m_break_strain)) {
            c.m_broken = 1;
            c.m_lambda = 0.0f;
            return;
        }

        // Plasticidad asimétrica realista: compresión permite abolladuras profundas;
        // tracción apenas elonga (+4% máx) antes de romperse, evitando que piezas/coches crezcan.
        if (c.m_yield_strain > 0.0f && strain > c.m_yield_strain) {
            const VG_Real elastic_limit = c.m_yield_strain * c.m_rest_length_m;
            const VG_Real excess = std::abs(diff_len) - elastic_limit;
            const VG_Real sign = (diff_len >= 0.0f) ? 1.0f : -1.0f;
            const VG_Real rate = std::clamp(c.m_plasticity_rate, 0.0f, 1.0f);
            c.m_rest_length_m += sign * excess * rate;
            if (c.m_initial_rest_length_m > 1e-6f) {
                const VG_Real max_p = std::clamp(c.m_max_plastic_strain, 0.0f, 0.80f);
                const VG_Real min_len = std::max(0.20f, 1.0f - max_p) * c.m_initial_rest_length_m;
                const VG_Real max_len = 1.04f * c.m_initial_rest_length_m;
                c.m_rest_length_m = std::clamp(c.m_rest_length_m, min_len, max_len);
            }
        }

        const VG_Vec3 grad = delta / dist;
        const VG_Real constraint = dist - c.m_rest_length_m;
        const VG_Real alpha_tilde = c.m_compliance * inv_h2;
        const VG_Real delta_lambda = (-constraint - alpha_tilde * c.m_lambda) / (w_sum + alpha_tilde);

        c.m_lambda += delta_lambda;

        const VG_Vec3 correction = delta_lambda * grad;
        x_a += w_a * correction;
        x_b -= w_b * correction;
    };

    if (m_distance_color_offsets.size() >= 2) {
        const VG_Size color_count = m_distance_color_offsets.size() - 1;
        for (VG_Size color = 0; color < color_count; ++color) {
            const VG_Index begin = m_distance_color_offsets[color];
            const VG_Index end = m_distance_color_offsets[color + 1];
            const VG_Size group_size = static_cast<VG_Size>(end - begin);

            m_job_system.parallelFor(group_size, 128, [&](VG_Size local_begin, VG_Size local_end) {
                for (VG_Size k = local_begin; k < local_end; ++k) {
                    const VG_Index c_idx = m_distance_colored_indices[begin + k];
                    solveOne(m_distance_constraints[c_idx]);
                }
            });
        }
        return;
    }

    for (VG_DistanceConstraint& c : m_distance_constraints) {
        solveOne(c);
    }
}

void VG_XpbdSolver::solveVolumeConstraints(VG_ParticleSystem& particles, VG_Real h_sec) {
    const VG_Real inv_h2 = 1.0f / (h_sec * h_sec);

    for (VG_VolumeConstraint& c : m_volume_constraints) {
        const VG_Real w_a = particles.m_inv_masses[c.m_idx_a];
        const VG_Real w_b = particles.m_inv_masses[c.m_idx_b];
        const VG_Real w_c = particles.m_inv_masses[c.m_idx_c];
        const VG_Real w_d = particles.m_inv_masses[c.m_idx_d];

        VG_Vec3& x_a = particles.m_positions[c.m_idx_a];
        VG_Vec3& x_b = particles.m_positions[c.m_idx_b];
        VG_Vec3& x_c = particles.m_positions[c.m_idx_c];
        VG_Vec3& x_d = particles.m_positions[c.m_idx_d];

        const VG_Vec3 e1 = x_b - x_a;
        const VG_Vec3 e2 = x_c - x_a;
        const VG_Vec3 e3 = x_d - x_a;

        const VG_Vec3 grad_b = glm::cross(e2, e3) / 6.0f;
        const VG_Vec3 grad_c = glm::cross(e3, e1) / 6.0f;
        const VG_Vec3 grad_d = glm::cross(e1, e2) / 6.0f;
        const VG_Vec3 grad_a = -(grad_b + grad_c + grad_d);

        const VG_Real w_grad_sum =
            w_a * glm::dot(grad_a, grad_a) +
            w_b * glm::dot(grad_b, grad_b) +
            w_c * glm::dot(grad_c, grad_c) +
            w_d * glm::dot(grad_d, grad_d);

        const VG_Real alpha_tilde = c.m_compliance * inv_h2;
        const VG_Real denom = w_grad_sum + alpha_tilde;
        if (denom <= 1e-8f) {
            continue;
        }

        const VG_Real volume_m3 = glm::dot(glm::cross(e1, e2), e3) / 6.0f;
        const VG_Real constraint = volume_m3 - c.m_rest_volume_m3;
        const VG_Real delta_lambda = (-constraint - alpha_tilde * c.m_lambda) / denom;

        c.m_lambda += delta_lambda;

        x_a += (w_a * delta_lambda) * grad_a;
        x_b += (w_b * delta_lambda) * grad_b;
        x_c += (w_c * delta_lambda) * grad_c;
        x_d += (w_d * delta_lambda) * grad_d;
    }
}

void VG_XpbdSolver::solveSphereCollisions(VG_ParticleSystem& particles) {
    const VG_Size count = particles.size();
    if (count == 0) {
        return;
    }

    const VG_Real min_dist = m_particle_radius_m * 2.0f;
    const VG_Real min_dist_sq = min_dist * min_dist;

    m_spatial_grid.build(particles.m_positions);

    // Asegurar buffers Jacobi pre-alocados (no reasigna si count <= max_particles)
    if (m_collision_deltas.size() < count) {
        m_collision_deltas.resize(count, VG_Vec3(0.0f));
        m_collision_counts.resize(count, 0);
    }

    // 1. Detección y acumulación paralela estilo Jacobi (cada hilo escribe solo en su índice i)
    m_job_system.parallelFor(count, 64, [&](VG_Size begin, VG_Size end) {
        for (VG_Size i = begin; i < end; ++i) {
            VG_Vec3 total_delta(0.0f);
            VG_Index hit_count = 0;

            const VG_Real w_i = particles.m_inv_masses[i];
            if (w_i > 0.0f) {
                const VG_Vec3 x_i = particles.m_positions[i];
                const VG_Vec3 prev_i = particles.m_prev_positions[i];
                const VG_SignedIndex cx = m_spatial_grid.toCellCoord(x_i.x);
                const VG_SignedIndex cy = m_spatial_grid.toCellCoord(x_i.y);
                const VG_SignedIndex cz = m_spatial_grid.toCellCoord(x_i.z);

                for (VG_SignedIndex dz = -1; dz <= 1; ++dz) {
                    for (VG_SignedIndex dy = -1; dy <= 1; ++dy) {
                        for (VG_SignedIndex dx = -1; dx <= 1; ++dx) {
                            m_spatial_grid.forEachInCell(cx + dx, cy + dy, cz + dz, [&](VG_Index j) {
                                if (j == i) {
                                    return;
                                }

                                const VG_Real w_j = particles.m_inv_masses[j];
                                const VG_Real w_sum = w_i + w_j;
                                if (w_sum <= 0.0f) {
                                    return;
                                }

                                const VG_Vec3 x_j = particles.m_positions[j];
                                const VG_Vec3 diff = x_j - x_i;
                                const VG_Real dist_sq = glm::dot(diff, diff);

                                if (dist_sq >= min_dist_sq || dist_sq <= 1e-12f) {
                                    return;
                                }

                                const VG_Real dist = std::sqrt(dist_sq);
                                const VG_Vec3 normal = diff / dist;
                                const VG_Real penetration = min_dist - dist;
                                const VG_Vec3 corr = (penetration / w_sum) * normal;

                                // Fricción tangencial básica usando desplazamiento del substep
                                const VG_Vec3 rel_disp =
                                    (x_j - particles.m_prev_positions[j]) -
                                    (x_i - prev_i);
                                const VG_Vec3 tang = rel_disp - glm::dot(rel_disp, normal) * normal;
                                const VG_Vec3 fric = (m_collision_friction / w_sum) * tang;

                                total_delta += w_i * (fric - corr);
                                ++hit_count;
                            });
                        }
                    }
                }
            }

            m_collision_deltas[i] = total_delta;
            m_collision_counts[i] = hit_count;
        }
    });

    // 2. Aplicación paralela promediada (evita sobre-correcciones en apilamientos densos)
    m_job_system.parallelFor(count, 256, [&](VG_Size begin, VG_Size end) {
        for (VG_Size i = begin; i < end; ++i) {
            const VG_Index hits = m_collision_counts[i];
            if (hits > 0) {
                const VG_Vec3 avg_delta = m_collision_deltas[i] / static_cast<VG_Real>(hits);
                particles.m_positions[i] += avg_delta;
                const VG_Real d_len = glm::length(avg_delta);
                if (d_len > 0.012f) {
                    const VG_Real split = ((d_len - 0.012f) / d_len) * 0.85f;
                    particles.m_prev_positions[i] += avg_delta * split;
                }
            }
        }
    });
}

void VG_XpbdSolver::solveVertexTriangleCollisions(VG_ParticleSystem& particles) {
    if (m_surface_triangles.empty()) {
        return;
    }

    const VG_Size count = particles.size();
    if (count == 0) {
        return;
    }
    const VG_Real contact_dist = m_particle_radius_m;
    const VG_Real contact_dist_sq = contact_dist * contact_dist;

    if (m_tri_visited_stamp.size() < count) {
        m_tri_visited_stamp.resize(count, 0);
    }

    auto resolveTriParticle = [&](
        const VG_SurfaceTriangle& tri,
        VG_Size p_idx,
        const VG_Vec3& a,
        const VG_Vec3& b,
        const VG_Vec3& c,
        const VG_Vec3& mn,
        const VG_Vec3& mx,
        VG_Real w_a,
        VG_Real w_b,
        VG_Real w_c
    ) {
        if (p_idx < m_particle_body_ids.size() &&
            m_particle_body_ids[p_idx] == tri.m_body_id) {
            return;
        }
        if (p_idx == tri.m_idx_a || p_idx == tri.m_idx_b || p_idx == tri.m_idx_c) {
            return;
        }

        const VG_Real w_p = particles.m_inv_masses[p_idx];
        if (w_p <= 0.0f && w_a <= 0.0f && w_b <= 0.0f && w_c <= 0.0f) {
            return;
        }

        const VG_Vec3& p = particles.m_positions[p_idx];
        if (p.x < mn.x || p.x > mx.x ||
            p.y < mn.y || p.y > mx.y ||
            p.z < mn.z || p.z > mx.z) {
            return;
        }

        // Punto más cercano en el triángulo ABC al punto P (con coordenadas baricéntricas)
        const VG_Vec3 ab = b - a;
        const VG_Vec3 ac = c - a;
        const VG_Vec3 ap = p - a;

        const VG_Real d1 = glm::dot(ab, ap);
        const VG_Real d2 = glm::dot(ac, ap);
        VG_Real u = 0.0f;
        VG_Real v = 0.0f;
        VG_Real w = 0.0f;

        if (d1 <= 0.0f && d2 <= 0.0f) {
            u = 1.0f;
        } else {
            const VG_Vec3 bp = p - b;
            const VG_Real d3 = glm::dot(ab, bp);
            const VG_Real d4 = glm::dot(ac, bp);
            if (d3 >= 0.0f && d4 <= d3) {
                v = 1.0f;
            } else {
                const VG_Real vc = d1 * d4 - d3 * d2;
                if (vc <= 0.0f && d1 >= 0.0f && d3 <= 0.0f) {
                    v = d1 / (d1 - d3);
                    u = 1.0f - v;
                } else {
                    const VG_Vec3 cp = p - c;
                    const VG_Real d5 = glm::dot(ab, cp);
                    const VG_Real d6 = glm::dot(ac, cp);
                    if (d6 >= 0.0f && d5 <= d6) {
                        w = 1.0f;
                    } else {
                        const VG_Real vb = d5 * d2 - d1 * d6;
                        if (vb <= 0.0f && d2 >= 0.0f && d6 <= 0.0f) {
                            w = d2 / (d2 - d6);
                            u = 1.0f - w;
                        } else {
                            const VG_Real va = d3 * d6 - d5 * d4;
                            if (va <= 0.0f && (d4 - d3) >= 0.0f && (d5 - d6) >= 0.0f) {
                                w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
                                v = 1.0f - w;
                            } else {
                                const VG_Real denom = 1.0f / (va + vb + vc);
                                v = vb * denom;
                                w = vc * denom;
                                u = 1.0f - v - w;
                            }
                        }
                    }
                }
            }
        }

        const VG_Vec3 closest = u * a + v * b + w * c;
        const VG_Vec3 diff = p - closest;
        const VG_Real dist_sq = glm::dot(diff, diff);
        if (dist_sq >= contact_dist_sq || dist_sq <= 1e-12f) {
            return;
        }

        const VG_Real dist = std::sqrt(dist_sq);
        const VG_Vec3 normal = diff / dist;
        const VG_Real penetration = contact_dist - dist;

        const VG_Real w_sum =
            w_p + (w_a * u * u) + (w_b * v * v) + (w_c * w * w);
        if (w_sum <= 1e-8f) {
            return;
        }

        const VG_Real scale = penetration / w_sum;
        const VG_Vec3 corr = scale * normal;

        const VG_Vec3 dp_p = w_p * corr;
        const VG_Vec3 dp_a = -(w_a * u) * corr;
        const VG_Vec3 dp_b = -(w_b * v) * corr;
        const VG_Vec3 dp_c = -(w_c * w) * corr;
        particles.m_positions[p_idx] += dp_p;
        particles.m_positions[tri.m_idx_a] += dp_a;
        particles.m_positions[tri.m_idx_b] += dp_b;
        particles.m_positions[tri.m_idx_c] += dp_c;

        // Split-impulse ante solapamientos profundos (ej. arrastrar un coche dentro de otro)
        if (penetration > 0.012f) {
            const VG_Real split = ((penetration - 0.012f) / penetration) * 0.85f;
            particles.m_prev_positions[p_idx] += dp_p * split;
            particles.m_prev_positions[tri.m_idx_a] += dp_a * split;
            particles.m_prev_positions[tri.m_idx_b] += dp_b * split;
            particles.m_prev_positions[tri.m_idx_c] += dp_c * split;
        }

        // Fricción tangencial estilo Coulomb (roce metal-metal / chasis-carrocería)
        if (m_tri_friction > 0.0f) {
            const VG_Vec3 prev_closest =
                u * particles.m_prev_positions[tri.m_idx_a] +
                v * particles.m_prev_positions[tri.m_idx_b] +
                w * particles.m_prev_positions[tri.m_idx_c];
            const VG_Vec3 rel_disp =
                (p - particles.m_prev_positions[p_idx]) - (closest - prev_closest);
            const VG_Vec3 tang_disp = rel_disp - glm::dot(rel_disp, normal) * normal;
            const VG_Real tang_len = glm::length(tang_disp);
            if (tang_len > 1e-7f) {
                const VG_Real fric_mag = std::min(tang_len, m_tri_friction * penetration);
                const VG_Vec3 fric_corr = (fric_mag / (tang_len * w_sum)) * tang_disp;
                particles.m_positions[p_idx] -= w_p * fric_corr;
                particles.m_positions[tri.m_idx_a] += (w_a * u) * fric_corr;
                particles.m_positions[tri.m_idx_b] += (w_b * v) * fric_corr;
                particles.m_positions[tri.m_idx_c] += (w_c * w) * fric_corr;
            }
        }
    };

    for (const VG_SurfaceTriangle& tri : m_surface_triangles) {
        const VG_Vec3 a = particles.m_positions[tri.m_idx_a];
        const VG_Vec3 b = particles.m_positions[tri.m_idx_b];
        const VG_Vec3 c = particles.m_positions[tri.m_idx_c];
        const VG_Real w_a = particles.m_inv_masses[tri.m_idx_a];
        const VG_Real w_b = particles.m_inv_masses[tri.m_idx_b];
        const VG_Real w_c = particles.m_inv_masses[tri.m_idx_c];

        const VG_Vec3 mn = glm::min(a, glm::min(b, c)) - VG_Vec3(contact_dist);
        const VG_Vec3 mx = glm::max(a, glm::max(b, c)) + VG_Vec3(contact_dist);

        const VG_SignedIndex min_cx = m_spatial_grid.toCellCoord(mn.x);
        const VG_SignedIndex min_cy = m_spatial_grid.toCellCoord(mn.y);
        const VG_SignedIndex min_cz = m_spatial_grid.toCellCoord(mn.z);
        const VG_SignedIndex max_cx = m_spatial_grid.toCellCoord(mx.x);
        const VG_SignedIndex max_cy = m_spatial_grid.toCellCoord(mx.y);
        const VG_SignedIndex max_cz = m_spatial_grid.toCellCoord(mx.z);

        const int64_t sx = static_cast<int64_t>(max_cx) - static_cast<int64_t>(min_cx) + 1;
        const int64_t sy = static_cast<int64_t>(max_cy) - static_cast<int64_t>(min_cy) + 1;
        const int64_t sz = static_cast<int64_t>(max_cz) - static_cast<int64_t>(min_cz) + 1;
        const bool use_grid = (sx > 0 && sy > 0 && sz > 0 && sx <= 64 && sy <= 64 && sz <= 64 && (sx * sy * sz) <= 64);

        if (use_grid) {
            ++m_tri_visit_token;
            if (m_tri_visit_token == 0) {
                std::fill(m_tri_visited_stamp.begin(), m_tri_visited_stamp.end(), 0);
                m_tri_visit_token = 1;
            }
            for (VG_SignedIndex cz = min_cz; cz <= max_cz; ++cz) {
                for (VG_SignedIndex cy = min_cy; cy <= max_cy; ++cy) {
                    for (VG_SignedIndex cx = min_cx; cx <= max_cx; ++cx) {
                        m_spatial_grid.forEachInCell(cx, cy, cz, [&](VG_Index p_idx_u) {
                            const VG_Size p_idx = static_cast<VG_Size>(p_idx_u);
                            if (m_tri_visited_stamp[p_idx] == m_tri_visit_token) {
                                return;
                            }
                            m_tri_visited_stamp[p_idx] = m_tri_visit_token;
                            resolveTriParticle(tri, p_idx, a, b, c, mn, mx, w_a, w_b, w_c);
                        });
                    }
                }
            }
        } else {
            for (VG_Size p_idx = 0; p_idx < count; ++p_idx) {
                resolveTriParticle(tri, p_idx, a, b, c, mn, mx, w_a, w_b, w_c);
            }
        }
    }
}

void VG_XpbdSolver::solveGroundCollisions(VG_ParticleSystem& particles) {
    const VG_Size count = particles.size();
    for (VG_Size i = 0; i < count; ++i) {
        if (particles.m_inv_masses[i] <= 0.0f) {
            continue;
        }

        VG_Vec3& pos = particles.m_positions[i];
        if (pos.y < m_ground_y_m) {
            pos.y = m_ground_y_m;

            // Fricción por partícula en el plano XZ
            const VG_Real friction = particles.m_frictions[i];
            VG_Vec3& prev = particles.m_prev_positions[i];
            const VG_Real dx = pos.x - prev.x;
            const VG_Real dz = pos.z - prev.z;
            pos.x = prev.x + dx * (1.0f - friction);
            pos.z = prev.z + dz * (1.0f - friction);
        }
    }
}

} // namespace vg
