#include "vg/vg_xpbd_solver.hpp"
#include "vg/vg_triangle_bvh.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>

namespace vg {

void VG_XpbdSolver::initBroadphase(VG_Size max_particles, VG_Size table_size) {
    const VG_Real cell_size = std::max(m_particle_radius_m * 2.5f, 0.05f);
    m_spatial_grid.init(cell_size, table_size, max_particles);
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
        // Usar UINT32_MAX como centinela "sin asignar" para no omitir colisiones con body_id == 0.
        m_particle_body_ids.resize(static_cast<VG_Size>(particle_idx) + 1, UINT32_MAX);
    }
    m_particle_body_ids[particle_idx] = body_id;
}

void VG_XpbdSolver::addSurfaceTriangle(
    VG_Index idx_a,
    VG_Index idx_b,
    VG_Index idx_c,
    VG_Index body_id
) {
    if (idx_a == idx_b || idx_b == idx_c || idx_a == idx_c) {
        return;
    }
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
    const VG_Size pcount = particles.size();
    if (idx_a >= pcount || idx_b >= pcount || idx_a == idx_b) {
        return;
    }
    const VG_Vec3 diff = particles.m_positions[idx_a] - particles.m_positions[idx_b];
    const VG_Real rest_length_m = glm::length(diff);
    if (!std::isfinite(rest_length_m)) {
        return;
    }
    m_distance_constraints.push_back(VG_DistanceConstraint{
        idx_a,
        idx_b,
        rest_length_m,
        rest_length_m,
        std::max(0.0f, compliance),
        0.0f,
        std::max(0.0f, yield_strain),
        std::clamp(plasticity_rate, 0.0f, 1.0f),
        std::clamp(max_plastic_strain, 0.0f, 0.90f),
        std::max(0.0f, break_strain),
        0
    });
    // Invalidar grupos de coloreado existentes para no omitir silenciosamente restricciones añadidas después.
    m_distance_colored_indices.clear();
    m_distance_color_offsets.clear();
}

void VG_XpbdSolver::addVolumeConstraint(
    const VG_ParticleSystem& particles,
    VG_Index idx_a,
    VG_Index idx_b,
    VG_Index idx_c,
    VG_Index idx_d,
    VG_Real compliance
) {
    const VG_Size pcount = particles.size();
    if (idx_a >= pcount || idx_b >= pcount || idx_c >= pcount || idx_d >= pcount) {
        return;
    }
    if (idx_a == idx_b || idx_a == idx_c || idx_a == idx_d ||
        idx_b == idx_c || idx_b == idx_d || idx_c == idx_d) {
        return;
    }
    const VG_Vec3 e1 = particles.m_positions[idx_b] - particles.m_positions[idx_a];
    const VG_Vec3 e2 = particles.m_positions[idx_c] - particles.m_positions[idx_a];
    const VG_Vec3 e3 = particles.m_positions[idx_d] - particles.m_positions[idx_a];
    const VG_Real rest_volume_m3 = glm::dot(glm::cross(e1, e2), e3) / 6.0f;
    if (!std::isfinite(rest_volume_m3)) {
        return;
    }

    m_volume_constraints.push_back(VG_VolumeConstraint{
        idx_a,
        idx_b,
        idx_c,
        idx_d,
        rest_volume_m3,
        std::max(0.0f, compliance),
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
    std::vector<VG_Index> vertex_last_color(particle_count, UINT32_MAX);
    std::vector<uint8_t> assigned(constraint_count, 0);

    VG_Size remaining = 0;
    for (VG_Size i = 0; i < constraint_count; ++i) {
        const VG_DistanceConstraint& c = m_distance_constraints[i];
        if (c.m_idx_a < particle_count && c.m_idx_b < particle_count) {
            ++remaining;
        } else {
            assigned[i] = 1; // Ignorar índices fuera de rango
        }
    }
    if (remaining == 0) {
        return;
    }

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
    if (!std::isfinite(dt_sec) || !(dt_sec > 1e-7f) || substeps == 0 || particles.size() == 0) {
        m_last_step_ms = 0.0f;
        return;
    }

    const auto start_time = std::chrono::steady_clock::now();

    const VG_Real h_sec = dt_sec / static_cast<VG_Real>(substeps);
    const VG_Real inv_h = 1.0f / h_sec;
    const VG_Size count = particles.size();

    // Asegurar broadphase inicializada y con tamaño de celda >= 2 * radio si el usuario no llamó initBroadphase()
    const bool need_grid = (m_enable_sphere_collisions && m_particle_radius_m > 0.0f) || !m_surface_triangles.empty();
    if (need_grid) {
        if (!m_spatial_grid.isInitialized()) {
            initBroadphase(std::max<VG_Size>(count, 64), 1024);
        } else if (m_particle_radius_m > 0.0f && m_spatial_grid.cellSize() < m_particle_radius_m * 2.0f) {
            m_spatial_grid.setCellSize(m_particle_radius_m * 2.5f);
        }
    }

    for (VG_Index substep = 0; substep < substeps; ++substep) {
        // 1. Predicción: gravedad + integración explícita
        for (VG_Size i = 0; i < count; ++i) {
            const VG_Real w = particles.m_inv_masses[i];
            if (w <= 0.0f || !std::isfinite(particles.m_positions[i].x) ||
                !std::isfinite(particles.m_positions[i].y) || !std::isfinite(particles.m_positions[i].z)) {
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
        if (m_enable_sphere_collisions && m_particle_radius_m > 0.0f) {
            solveSphereCollisions(particles);
        }
        if (!m_surface_triangles.empty() && m_particle_radius_m > 0.0f) {
            // Reconstruir siempre tras sphere collisions para no usar un grid obsoleto
            m_spatial_grid.build(particles.m_positions);
            solveVertexTriangleCollisions(particles);
        }
        if (m_static_level_bvh != nullptr && !m_static_level_bvh->empty() && m_particle_radius_m > 0.0f) {
            vg_solveParticlesVsStaticBvh(particles, *m_static_level_bvh, m_particle_radius_m, 0.04f);
        }
        solveGroundCollisions(particles);

        // 3. Actualización de velocidades + amortiguamiento opcional
        const VG_Real damp = std::clamp(m_damping, 0.0f, 1.0f);
        for (VG_Size i = 0; i < count; ++i) {
            const VG_Real w = particles.m_inv_masses[i];
            if (w <= 0.0f) {
                particles.m_velocities[i] = VG_Vec3(0.0f);
                continue;
            }
            const VG_Vec3 v = (particles.m_positions[i] - particles.m_prev_positions[i]) * inv_h;
            if (!std::isfinite(v.x) || !std::isfinite(v.y) || !std::isfinite(v.z)) {
                particles.m_velocities[i] = VG_Vec3(0.0f);
                particles.m_positions[i] = particles.m_prev_positions[i];
                continue;
            }
            particles.m_velocities[i] = v * damp;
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
    const VG_Size pcount = particles.size();
    const VG_Real inv_h2 = 1.0f / std::max(h_sec * h_sec, 1e-14f);

    auto solveOne = [&](VG_DistanceConstraint& c) {
        if (c.m_broken != 0 || c.m_idx_a >= pcount || c.m_idx_b >= pcount || c.m_idx_a == c.m_idx_b) {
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
        if (!std::isfinite(dist)) {
            return;
        }

        VG_Vec3 grad(0.0f, 1.0f, 0.0f);
        if (dist <= 1e-6f) {
            if (c.m_rest_length_m <= 1e-6f) {
                return;
            }
            // Separar partículas coincidentes en un eje determinista
            grad = VG_Vec3(0.0f, (c.m_idx_a < c.m_idx_b) ? 1.0f : -1.0f, 0.0f);
        } else {
            grad = delta / dist;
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

        const VG_Real constraint = dist - c.m_rest_length_m;
        const VG_Real alpha_tilde = std::max(0.0f, c.m_compliance) * inv_h2;
        const VG_Real denom = w_sum + alpha_tilde;
        if (denom <= 1e-12f) {
            return;
        }
        const VG_Real delta_lambda = (-constraint - alpha_tilde * c.m_lambda) / denom;
        if (!std::isfinite(delta_lambda)) {
            return;
        }

        c.m_lambda += delta_lambda;

        const VG_Vec3 correction = delta_lambda * grad;
        if (w_a > 0.0f) x_a += w_a * correction;
        if (w_b > 0.0f) x_b -= w_b * correction;
    };

    const bool use_colored =
        (m_distance_color_offsets.size() >= 2) &&
        (m_distance_colored_indices.size() == m_distance_constraints.size());

    if (use_colored) {
        const VG_Size color_count = m_distance_color_offsets.size() - 1;
        for (VG_Size color = 0; color < color_count; ++color) {
            const VG_Index begin = m_distance_color_offsets[color];
            const VG_Index end = m_distance_color_offsets[color + 1];
            const VG_Size group_size = static_cast<VG_Size>(end - begin);

            m_job_system.parallelFor(group_size, 128, [&](VG_Size local_begin, VG_Size local_end) {
                for (VG_Size k = local_begin; k < local_end; ++k) {
                    const VG_Index c_idx = m_distance_colored_indices[begin + k];
                    if (c_idx < m_distance_constraints.size()) {
                        solveOne(m_distance_constraints[c_idx]);
                    }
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
    const VG_Size pcount = particles.size();
    const VG_Real inv_h2 = 1.0f / std::max(h_sec * h_sec, 1e-14f);

    for (VG_VolumeConstraint& c : m_volume_constraints) {
        if (c.m_idx_a >= pcount || c.m_idx_b >= pcount || c.m_idx_c >= pcount || c.m_idx_d >= pcount) {
            continue;
        }
        const VG_Real w_a = particles.m_inv_masses[c.m_idx_a];
        const VG_Real w_b = particles.m_inv_masses[c.m_idx_b];
        const VG_Real w_c = particles.m_inv_masses[c.m_idx_c];
        const VG_Real w_d = particles.m_inv_masses[c.m_idx_d];
        if ((w_a + w_b + w_c + w_d) <= 0.0f) {
            continue;
        }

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

        const VG_Real alpha_tilde = std::max(0.0f, c.m_compliance) * inv_h2;
        const VG_Real denom = w_grad_sum + alpha_tilde;
        // Umbral seguro en escala L^4 para tetraedros pequeños (~1 cm) o pesados
        if (!std::isfinite(denom) || denom <= 1e-18f) {
            continue;
        }

        const VG_Real volume_m3 = glm::dot(glm::cross(e1, e2), e3) / 6.0f;
        const VG_Real constraint = volume_m3 - c.m_rest_volume_m3;
        const VG_Real delta_lambda = (-constraint - alpha_tilde * c.m_lambda) / denom;
        if (!std::isfinite(delta_lambda)) {
            continue;
        }

        c.m_lambda += delta_lambda;

        // Limitar desplazamiento por substep para evitar explosiones cuando un tetraedro colapsa o se invierte
        const VG_Real char_len = std::cbrt(std::abs(c.m_rest_volume_m3) * 6.0f + 1e-9f);
        const VG_Real max_disp = 0.25f * char_len;
        auto applyCorr = [&](VG_Vec3& x, VG_Real w, const VG_Vec3& grad) {
            if (w <= 0.0f) return;
            VG_Vec3 dx = (w * delta_lambda) * grad;
            const VG_Real len_sq = glm::dot(dx, dx);
            if (!std::isfinite(len_sq)) return;
            if (len_sq > max_disp * max_disp && len_sq > 1e-16f) {
                dx *= (max_disp / std::sqrt(len_sq));
            }
            x += dx;
        };

        applyCorr(x_a, w_a, grad_a);
        applyCorr(x_b, w_b, grad_b);
        applyCorr(x_c, w_c, grad_c);
        applyCorr(x_d, w_d, grad_d);
    }
}

void VG_XpbdSolver::solveSphereCollisions(VG_ParticleSystem& particles) {
    const VG_Size count = particles.size();
    if (count == 0 || m_particle_radius_m <= 0.0f || !m_spatial_grid.isInitialized()) {
        return;
    }

    const VG_Real min_dist = m_particle_radius_m * 2.0f;
    const VG_Real min_dist_sq = min_dist * min_dist;
    const VG_Real fric_k = std::clamp(m_collision_friction, 0.0f, 1.0f);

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

                // Deduplicar buckets hash colisionados entre los 27 vecinos (cero allocs, stack local)
                VG_Size visited_buckets[27];
                VG_Index visited_count = 0;

                for (VG_SignedIndex dz = -1; dz <= 1; ++dz) {
                    for (VG_SignedIndex dy = -1; dy <= 1; ++dy) {
                        for (VG_SignedIndex dx = -1; dx <= 1; ++dx) {
                            const VG_SignedIndex nx = cx + dx;
                            const VG_SignedIndex ny = cy + dy;
                            const VG_SignedIndex nz = cz + dz;
                            const VG_Size h = m_spatial_grid.hashCoords(nx, ny, nz);
                            bool dup = false;
                            for (VG_Index v = 0; v < visited_count; ++v) {
                                if (visited_buckets[v] == h) {
                                    dup = true;
                                    break;
                                }
                            }
                            if (dup) {
                                continue;
                            }
                            visited_buckets[visited_count++] = h;

                            m_spatial_grid.forEachInCell(nx, ny, nz, [&](VG_Index j) {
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

                                if (dist_sq >= min_dist_sq) {
                                    return;
                                }

                                VG_Vec3 normal(0.0f, 1.0f, 0.0f);
                                VG_Real dist = 0.0f;
                                if (dist_sq <= 1e-12f) {
                                    // Separación determinista simétrica para partículas coincidentes
                                    const VG_Real s = (i < j) ? 1.0f : -1.0f;
                                    normal = VG_Vec3(s, 0.0f, 0.0f);
                                } else {
                                    dist = std::sqrt(dist_sq);
                                    normal = diff / dist;
                                }
                                const VG_Real penetration = min_dist - dist;
                                const VG_Vec3 corr = (penetration / w_sum) * normal;

                                // Fricción tangencial básica usando desplazamiento del substep
                                const VG_Vec3 rel_disp =
                                    (x_j - particles.m_prev_positions[j]) -
                                    (x_i - prev_i);
                                const VG_Vec3 tang = rel_disp - glm::dot(rel_disp, normal) * normal;
                                const VG_Vec3 fric = (fric_k / w_sum) * tang;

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
    if (m_surface_triangles.empty() || m_particle_radius_m <= 0.0f) {
        return;
    }

    const VG_Size count = particles.size();
    if (count == 0) {
        return;
    }
    const VG_Real contact_dist = m_particle_radius_m;
    const VG_Real contact_dist_sq = contact_dist * contact_dist;
    const VG_Real fric_k = std::clamp(m_tri_friction, 0.0f, 1.0f);

    if (m_tri_visited_stamp.size() < count) {
        m_tri_visited_stamp.resize(count, 0);
    }

    auto resolveTriParticle = [&](const VG_SurfaceTriangle& tri, VG_Size p_idx) {
        if (tri.m_idx_a >= count || tri.m_idx_b >= count || tri.m_idx_c >= count) {
            return;
        }
        if (p_idx < m_particle_body_ids.size() &&
            m_particle_body_ids[p_idx] != UINT32_MAX &&
            m_particle_body_ids[p_idx] == tri.m_body_id) {
            return;
        }
        if (p_idx == tri.m_idx_a || p_idx == tri.m_idx_b || p_idx == tri.m_idx_c) {
            return;
        }

        const VG_Real w_p = particles.m_inv_masses[p_idx];
        const VG_Real w_a = particles.m_inv_masses[tri.m_idx_a];
        const VG_Real w_b = particles.m_inv_masses[tri.m_idx_b];
        const VG_Real w_c = particles.m_inv_masses[tri.m_idx_c];
        if (w_p <= 0.0f && w_a <= 0.0f && w_b <= 0.0f && w_c <= 0.0f) {
            return;
        }

        // Releer vértices actuales para evitar sobre-corrección K-veces en un triángulo dinámico
        const VG_Vec3 a = particles.m_positions[tri.m_idx_a];
        const VG_Vec3 b = particles.m_positions[tri.m_idx_b];
        const VG_Vec3 c = particles.m_positions[tri.m_idx_c];
        const VG_Vec3 mn = glm::min(a, glm::min(b, c)) - VG_Vec3(contact_dist);
        const VG_Vec3 mx = glm::max(a, glm::max(b, c)) + VG_Vec3(contact_dist);

        const VG_Vec3 p = particles.m_positions[p_idx];
        if (p.x < mn.x || p.x > mx.x ||
            p.y < mn.y || p.y > mx.y ||
            p.z < mn.z || p.z > mx.z) {
            return;
        }

        // Punto más cercano en el triángulo ABC al punto P (Voronoi seguro contra triángulos degenerados 0/0)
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
                    const VG_Real denom = d1 - d3;
                    v = (denom > 1e-12f) ? (d1 / denom) : 0.0f;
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
                            const VG_Real denom = d2 - d6;
                            w = (denom > 1e-12f) ? (d2 / denom) : 0.0f;
                            u = 1.0f - w;
                        } else {
                            const VG_Real va = d3 * d6 - d5 * d4;
                            if (va <= 0.0f && (d4 - d3) >= 0.0f && (d5 - d6) >= 0.0f) {
                                const VG_Real denom = (d4 - d3) + (d5 - d6);
                                w = (denom > 1e-12f) ? ((d4 - d3) / denom) : 0.0f;
                                v = 1.0f - w;
                            } else {
                                const VG_Real sum = va + vb + vc;
                                if (sum > 1e-12f) {
                                    const VG_Real inv_sum = 1.0f / sum;
                                    v = vb * inv_sum;
                                    w = vc * inv_sum;
                                    u = 1.0f - v - w;
                                } else {
                                    // Triángulo degenerado/colineal: proyectar sobre el segmento más largo
                                    const VG_Real l_ab = glm::dot(ab, ab);
                                    const VG_Real l_ac = glm::dot(ac, ac);
                                    const VG_Vec3 bc = c - b;
                                    const VG_Real l_bc = glm::dot(bc, bc);
                                    if (l_ab >= l_ac && l_ab >= l_bc && l_ab > 1e-12f) {
                                        v = std::clamp(glm::dot(ap, ab) / l_ab, 0.0f, 1.0f);
                                        u = 1.0f - v;
                                    } else if (l_ac >= l_bc && l_ac > 1e-12f) {
                                        w = std::clamp(glm::dot(ap, ac) / l_ac, 0.0f, 1.0f);
                                        u = 1.0f - w;
                                    } else if (l_bc > 1e-12f) {
                                        w = std::clamp(glm::dot(bp, bc) / l_bc, 0.0f, 1.0f);
                                        v = 1.0f - w;
                                    } else {
                                        u = 1.0f;
                                    }
                                }
                            }
                        }
                    }
                }
            }
        }

        const VG_Vec3 closest = u * a + v * b + w * c;
        const VG_Vec3 diff = p - closest;
        const VG_Real dist_sq = glm::dot(diff, diff);
        if (dist_sq >= contact_dist_sq) {
            return;
        }

        const VG_Vec3 prev_closest =
            u * particles.m_prev_positions[tri.m_idx_a] +
            v * particles.m_prev_positions[tri.m_idx_b] +
            w * particles.m_prev_positions[tri.m_idx_c];
        const VG_Vec3 prev_diff = particles.m_prev_positions[p_idx] - prev_closest;

        VG_Vec3 normal(0.0f, 1.0f, 0.0f);
        VG_Real dist = 0.0f;
        bool crossed = false;
        if (dist_sq > 1e-12f) {
            dist = std::sqrt(dist_sq);
            normal = diff / dist;
            if (glm::dot(prev_diff, normal) < 0.0f) {
                normal = -normal;
                crossed = true;
            }
        } else {
            const VG_Vec3 fn = glm::cross(ab, ac);
            const VG_Real flen = glm::length(fn);
            if (flen <= 1e-10f) {
                return;
            }
            normal = fn / flen;
            if (glm::dot(prev_diff, normal) < 0.0f) {
                normal = -normal;
            }
        }

        const VG_Real penetration = crossed ? (contact_dist + dist) : (contact_dist - dist);
        if (penetration <= 0.0f) {
            return;
        }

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
        if (w_p > 0.0f) particles.m_positions[p_idx] += dp_p;
        if (w_a > 0.0f) particles.m_positions[tri.m_idx_a] += dp_a;
        if (w_b > 0.0f) particles.m_positions[tri.m_idx_b] += dp_b;
        if (w_c > 0.0f) particles.m_positions[tri.m_idx_c] += dp_c;

        // Split-impulse ante solapamientos profundos (ej. arrastrar un coche dentro de otro)
        if (penetration > 0.012f) {
            const VG_Real split = ((penetration - 0.012f) / penetration) * 0.85f;
            if (w_p > 0.0f) particles.m_prev_positions[p_idx] += dp_p * split;
            if (w_a > 0.0f) particles.m_prev_positions[tri.m_idx_a] += dp_a * split;
            if (w_b > 0.0f) particles.m_prev_positions[tri.m_idx_b] += dp_b * split;
            if (w_c > 0.0f) particles.m_prev_positions[tri.m_idx_c] += dp_c * split;
        }

        // Fricción tangencial estilo Coulomb (roce metal-metal / chasis-carrocería)
        if (fric_k > 0.0f) {
            const VG_Vec3 rel_disp =
                (p - particles.m_prev_positions[p_idx]) - (closest - prev_closest);
            const VG_Vec3 tang_disp = rel_disp - glm::dot(rel_disp, normal) * normal;
            const VG_Real tang_len = glm::length(tang_disp);
            if (tang_len > 1e-7f) {
                const VG_Real fric_mag = std::min(tang_len, fric_k * penetration);
                const VG_Vec3 fric_corr = (fric_mag / (tang_len * w_sum)) * tang_disp;
                if (w_p > 0.0f) particles.m_positions[p_idx] -= w_p * fric_corr;
                if (w_a > 0.0f) particles.m_positions[tri.m_idx_a] += (w_a * u) * fric_corr;
                if (w_b > 0.0f) particles.m_positions[tri.m_idx_b] += (w_b * v) * fric_corr;
                if (w_c > 0.0f) particles.m_positions[tri.m_idx_c] += (w_c * w) * fric_corr;
            }
        }
    };

    const bool grid_ok = m_spatial_grid.isInitialized();

    for (const VG_SurfaceTriangle& tri : m_surface_triangles) {
        if (tri.m_idx_a >= count || tri.m_idx_b >= count || tri.m_idx_c >= count) {
            continue;
        }
        const VG_Vec3 a = particles.m_positions[tri.m_idx_a];
        const VG_Vec3 b = particles.m_positions[tri.m_idx_b];
        const VG_Vec3 c = particles.m_positions[tri.m_idx_c];

        const VG_Vec3 mn = glm::min(a, glm::min(b, c)) - VG_Vec3(contact_dist);
        const VG_Vec3 mx = glm::max(a, glm::max(b, c)) + VG_Vec3(contact_dist);

        const int64_t min_cx = static_cast<int64_t>(m_spatial_grid.toCellCoord(mn.x));
        const int64_t min_cy = static_cast<int64_t>(m_spatial_grid.toCellCoord(mn.y));
        const int64_t min_cz = static_cast<int64_t>(m_spatial_grid.toCellCoord(mn.z));
        const int64_t max_cx = static_cast<int64_t>(m_spatial_grid.toCellCoord(mx.x));
        const int64_t max_cy = static_cast<int64_t>(m_spatial_grid.toCellCoord(mx.y));
        const int64_t max_cz = static_cast<int64_t>(m_spatial_grid.toCellCoord(mx.z));

        const int64_t sx = max_cx - min_cx + 1;
        const int64_t sy = max_cy - min_cy + 1;
        const int64_t sz = max_cz - min_cz + 1;
        const bool use_grid = grid_ok && (sx > 0 && sy > 0 && sz > 0 && sx <= 64 && sy <= 64 && sz <= 64 && (sx * sy * sz) <= 64);

        if (use_grid) {
            ++m_tri_visit_token;
            if (m_tri_visit_token == 0) {
                std::fill(m_tri_visited_stamp.begin(), m_tri_visited_stamp.end(), 0);
                m_tri_visit_token = 1;
            }
            for (int64_t cz = min_cz; cz <= max_cz; ++cz) {
                for (int64_t cy = min_cy; cy <= max_cy; ++cy) {
                    for (int64_t cx = min_cx; cx <= max_cx; ++cx) {
                        m_spatial_grid.forEachInCell(
                            static_cast<VG_SignedIndex>(cx),
                            static_cast<VG_SignedIndex>(cy),
                            static_cast<VG_SignedIndex>(cz),
                            [&](VG_Index p_idx_u) {
                                const VG_Size p_idx = static_cast<VG_Size>(p_idx_u);
                                if (p_idx >= count || m_tri_visited_stamp[p_idx] == m_tri_visit_token) {
                                    return;
                                }
                                m_tri_visited_stamp[p_idx] = m_tri_visit_token;
                                resolveTriParticle(tri, p_idx);
                            }
                        );
                    }
                }
            }
        } else {
            for (VG_Size p_idx = 0; p_idx < count; ++p_idx) {
                resolveTriParticle(tri, p_idx);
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
        VG_Vec3& prev = particles.m_prev_positions[i];
        if (pos.y < m_ground_y_m) {
            // Split-impulse si la partícula nació profundamente enterrada bajo el suelo
            if (prev.y < m_ground_y_m - 0.015f) {
                prev.y = m_ground_y_m - 0.015f;
            }
            pos.y = m_ground_y_m;

            // Fricción por partícula en el plano XZ (acotada a [0, 1])
            const VG_Real friction = std::clamp(particles.m_frictions[i], 0.0f, 1.0f);
            const VG_Real dx = pos.x - prev.x;
            const VG_Real dz = pos.z - prev.z;
            pos.x = prev.x + dx * (1.0f - friction);
            pos.z = prev.z + dz * (1.0f - friction);
        }
    }
}

} // namespace vg
