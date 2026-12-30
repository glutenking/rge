#pragma once

#include "vg/vg_particle_system.hpp"
#include "vg/vg_rigid_body.hpp"
#include "vg/vg_types.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <numeric>
#include <vector>

namespace vg {

struct VG_BvhTriangle {
    VG_Vec3 m_a{0.0f};
    VG_Vec3 m_b{0.0f};
    VG_Vec3 m_c{0.0f};
    VG_Vec3 m_normal{0.0f, 1.0f, 0.0f};
    VG_Vec3 m_centroid{0.0f};
};

// Nodo plano cache-friendly (32 bytes).
// Si m_count > 0 es hoja (triángulos [m_left_or_first .. m_left_or_first + m_count)).
// Si m_count == 0 es nodo interno (hijos: m_left_or_first y m_left_or_first + 1).
struct VG_BvhNode {
    VG_Vec3 m_min{0.0f};
    VG_Index m_left_or_first = 0;
    VG_Vec3 m_max{0.0f};
    VG_Index m_count = 0;

    bool isLeaf() const { return m_count > 0; }
};

struct VG_RaycastHit {
    bool m_hit = false;
    VG_Real m_distance_m = 0.0f;
    VG_Vec3 m_point{0.0f};
    VG_Vec3 m_normal{0.0f, 1.0f, 0.0f};
    VG_Index m_tri_index = 0;
};

struct VG_EnvironmentSettings {
    VG_Vec3 m_sky_zenith_rgb{0.10f, 0.22f, 0.44f};
    VG_Vec3 m_sky_horizon_rgb{0.58f, 0.72f, 0.86f};
    VG_Vec3 m_ground_rgb{0.12f, 0.13f, 0.15f};
    VG_Vec3 m_sun_dir{0.45f, 0.75f, 0.48f};
    VG_Real m_sun_intensity = 1.0f;
    bool m_draw_sky_dome = true;
};

inline VG_EnvironmentSettings vg_envDaylight() {
    VG_EnvironmentSettings env{};
    env.m_sky_zenith_rgb = {0.11f, 0.28f, 0.58f};
    env.m_sky_horizon_rgb = {0.66f, 0.79f, 0.90f};
    env.m_ground_rgb = {0.14f, 0.15f, 0.17f};
    env.m_sun_dir = glm::normalize(VG_Vec3(0.45f, 0.78f, 0.42f));
    env.m_sun_intensity = 1.0f;
    return env;
}

inline VG_EnvironmentSettings vg_envSunset() {
    VG_EnvironmentSettings env{};
    env.m_sky_zenith_rgb = {0.12f, 0.14f, 0.30f};
    env.m_sky_horizon_rgb = {0.88f, 0.48f, 0.28f};
    env.m_ground_rgb = {0.11f, 0.10f, 0.12f};
    env.m_sun_dir = glm::normalize(VG_Vec3(0.82f, 0.26f, 0.51f));
    env.m_sun_intensity = 1.15f;
    return env;
}

inline VG_EnvironmentSettings vg_envNightStudio() {
    VG_EnvironmentSettings env{};
    env.m_sky_zenith_rgb = {0.03f, 0.04f, 0.08f};
    env.m_sky_horizon_rgb = {0.10f, 0.12f, 0.18f};
    env.m_ground_rgb = {0.06f, 0.07f, 0.09f};
    env.m_sun_dir = glm::normalize(VG_Vec3(-0.35f, 0.85f, 0.38f));
    env.m_sun_intensity = 0.55f;
    return env;
}

// Punto más cercano en un triángulo ABC a un punto P (Real-Time Collision Detection, Ericson)
// Protegido contra denominadores 0/0 en triángulos degenerados o colineales.
inline VG_Vec3 vg_closestPointOnTriangle(
    const VG_Vec3& p,
    const VG_Vec3& a,
    const VG_Vec3& b,
    const VG_Vec3& c
) {
    const VG_Vec3 ab = b - a;
    const VG_Vec3 ac = c - a;
    const VG_Vec3 ap = p - a;
    const VG_Real d1 = glm::dot(ab, ap);
    const VG_Real d2 = glm::dot(ac, ap);
    if (d1 <= 0.0f && d2 <= 0.0f) return a;

    const VG_Vec3 bp = p - b;
    const VG_Real d3 = glm::dot(ab, bp);
    const VG_Real d4 = glm::dot(ac, bp);
    if (d3 >= 0.0f && d4 <= d3) return b;

    const VG_Real vc = d1 * d4 - d3 * d2;
    if (vc <= 0.0f && d1 >= 0.0f && d3 <= 0.0f) {
        const VG_Real denom = d1 - d3;
        const VG_Real v = (denom > 1e-12f) ? (d1 / denom) : 0.0f;
        return a + v * ab;
    }

    const VG_Vec3 cp = p - c;
    const VG_Real d5 = glm::dot(ab, cp);
    const VG_Real d6 = glm::dot(ac, cp);
    if (d6 >= 0.0f && d5 <= d6) return c;

    const VG_Real vb = d5 * d2 - d1 * d6;
    if (vb <= 0.0f && d2 >= 0.0f && d6 <= 0.0f) {
        const VG_Real denom = d2 - d6;
        const VG_Real w = (denom > 1e-12f) ? (d2 / denom) : 0.0f;
        return a + w * ac;
    }

    const VG_Real va = d3 * d6 - d5 * d4;
    if (va <= 0.0f && (d4 - d3) >= 0.0f && (d5 - d6) >= 0.0f) {
        const VG_Real denom = (d4 - d3) + (d5 - d6);
        const VG_Real w = (denom > 1e-12f) ? ((d4 - d3) / denom) : 0.0f;
        return b + w * (c - b);
    }

    const VG_Real sum = va + vb + vc;
    if (sum > 1e-12f) {
        const VG_Real inv_sum = 1.0f / sum;
        const VG_Real v = vb * inv_sum;
        const VG_Real w = vc * inv_sum;
        return a + ab * v + ac * w;
    }

    // Fallback colineal/degenerado: proyectar sobre el segmento más largo
    const VG_Real l_ab = glm::dot(ab, ab);
    const VG_Real l_ac = glm::dot(ac, ac);
    const VG_Vec3 bc = c - b;
    const VG_Real l_bc = glm::dot(bc, bc);
    if (l_ab >= l_ac && l_ab >= l_bc && l_ab > 1e-12f) {
        return a + ab * std::clamp(glm::dot(ap, ab) / l_ab, 0.0f, 1.0f);
    }
    if (l_ac >= l_bc && l_ac > 1e-12f) {
        return a + ac * std::clamp(glm::dot(ap, ac) / l_ac, 0.0f, 1.0f);
    }
    if (l_bc > 1e-12f) {
        return b + bc * std::clamp(glm::dot(bp, bc) / l_bc, 0.0f, 1.0f);
    }
    return a;
}

// BVH de triángulos estáticos para escenarios/niveles grandes (puro C++20, cero asignaciones al consultar).
class VG_TriangleBvh {
public:
    std::vector<VG_BvhTriangle> m_triangles;
    std::vector<VG_Index> m_tri_indices;
    std::vector<VG_BvhNode> m_nodes;

    bool empty() const { return m_nodes.empty() || m_triangles.empty(); }
    VG_Size triangleCount() const { return m_triangles.size(); }
    VG_Size nodeCount() const { return m_nodes.size(); }

    void clear() {
        m_triangles.clear();
        m_tri_indices.clear();
        m_nodes.clear();
    }

    void build(
        const std::vector<VG_Vec3>& vertices,
        const std::vector<VG_Index>& indices,
        const VG_Vec3& offset = VG_Vec3(0.0f),
        VG_Real scale = 1.0f
    ) {
        clear();
        const VG_Size tri_count = indices.size() / 3;
        if (tri_count == 0 || vertices.empty() || !std::isfinite(scale) || std::abs(scale) <= 1e-6f) {
            return;
        }

        const bool flip_winding = (scale < 0.0f);
        m_triangles.reserve(tri_count);
        for (VG_Size i = 0; i + 2 < indices.size(); i += 3) {
            const VG_Index i0 = indices[i];
            const VG_Index i1 = flip_winding ? indices[i + 2] : indices[i + 1];
            const VG_Index i2 = flip_winding ? indices[i + 1] : indices[i + 2];
            if (i0 >= vertices.size() || i1 >= vertices.size() || i2 >= vertices.size()) {
                continue;
            }
            const VG_Vec3 a = offset + vertices[i0] * scale;
            const VG_Vec3 b = offset + vertices[i1] * scale;
            const VG_Vec3 c = offset + vertices[i2] * scale;
            const VG_Vec3 cr = glm::cross(b - a, c - a);
            const VG_Real area2 = glm::length(cr);
            if (!std::isfinite(area2) || area2 <= 1e-10f) {
                continue;
            }
            VG_BvhTriangle tri{};
            tri.m_a = a;
            tri.m_b = b;
            tri.m_c = c;
            tri.m_normal = cr / area2;
            tri.m_centroid = (a + b + c) * (1.0f / 3.0f);
            m_triangles.push_back(tri);
        }

        if (m_triangles.empty()) {
            return;
        }

        m_tri_indices.resize(m_triangles.size());
        std::iota(m_tri_indices.begin(), m_tri_indices.end(), 0u);

        m_nodes.reserve(m_triangles.size() * 2);
        VG_BvhNode root{};
        root.m_left_or_first = 0;
        root.m_count = static_cast<VG_Index>(m_triangles.size());
        m_nodes.push_back(root);
        updateBounds(0);
        subdivide(0, 0);
    }

    template <typename Fn>
    void queryAabb(const VG_Vec3& qmin, const VG_Vec3& qmax, Fn&& callback) const {
        if (empty()) return;
        constexpr int kMaxStack = 128;
        VG_Index stack[kMaxStack];
        int sp = 0;
        stack[sp++] = 0;

        while (sp > 0) {
            const VG_BvhNode& node = m_nodes[stack[--sp]];
            if (!aabbOverlap(node.m_min, node.m_max, qmin, qmax)) {
                continue;
            }
            if (node.isLeaf()) {
                for (VG_Index i = 0; i < node.m_count; ++i) {
                    const VG_Index tri_idx = m_tri_indices[node.m_left_or_first + i];
                    callback(tri_idx, m_triangles[tri_idx]);
                }
            } else if (sp + 2 <= kMaxStack) {
                stack[sp++] = node.m_left_or_first;
                stack[sp++] = node.m_left_or_first + 1;
            }
        }
    }

    template <typename Fn>
    void querySphere(const VG_Vec3& center, VG_Real radius, Fn&& callback) const {
        if (radius < 0.0f) return;
        const VG_Vec3 r_vec(radius);
        queryAabb(center - r_vec, center + r_vec, std::forward<Fn>(callback));
    }

    bool raycast(
        const VG_Vec3& origin,
        const VG_Vec3& dir_unit,
        VG_Real max_dist_m,
        VG_RaycastHit& out_hit
    ) const {
        out_hit = VG_RaycastHit{};
        if (empty() || !(max_dist_m > 0.0f)) return false;

        VG_Real best_t = max_dist_m;
        constexpr int kMaxStack = 128;
        VG_Index stack[kMaxStack];
        int sp = 0;
        stack[sp++] = 0;

        while (sp > 0) {
            const VG_BvhNode& node = m_nodes[stack[--sp]];
            if (!rayAabb(origin, dir_unit, node.m_min, node.m_max, best_t)) {
                continue;
            }
            if (node.isLeaf()) {
                for (VG_Index i = 0; i < node.m_count; ++i) {
                    const VG_Index tri_idx = m_tri_indices[node.m_left_or_first + i];
                    const VG_BvhTriangle& tri = m_triangles[tri_idx];
                    VG_Real t = 0.0f;
                    if (rayTriangle(origin, dir_unit, tri, best_t, t)) {
                        best_t = t;
                        out_hit.m_hit = true;
                        out_hit.m_distance_m = t;
                        out_hit.m_point = origin + dir_unit * t;
                        out_hit.m_normal = (glm::dot(tri.m_normal, dir_unit) > 0.0f) ? -tri.m_normal : tri.m_normal;
                        out_hit.m_tri_index = tri_idx;
                    }
                }
            } else if (sp + 2 <= kMaxStack) {
                stack[sp++] = node.m_left_or_first;
                stack[sp++] = node.m_left_or_first + 1;
            }
        }
        return out_hit.m_hit;
    }

private:
    static bool aabbOverlap(const VG_Vec3& amin, const VG_Vec3& amax, const VG_Vec3& bmin, const VG_Vec3& bmax) {
        return (amin.x <= bmax.x && amax.x >= bmin.x) &&
               (amin.y <= bmax.y && amax.y >= bmin.y) &&
               (amin.z <= bmax.z && amax.z >= bmin.z);
    }

    // Prueba slab exacta sin el bug de signo 1e30f para rayos casi paralelos
    static bool rayAabb(
        const VG_Vec3& origin,
        const VG_Vec3& dir,
        const VG_Vec3& bmin,
        const VG_Vec3& bmax,
        VG_Real max_t
    ) {
        VG_Real enter = 0.0f;
        VG_Real exit = max_t;
        for (int k = 0; k < 3; ++k) {
            if (std::abs(dir[k]) <= 1e-12f) {
                if (origin[k] < bmin[k] || origin[k] > bmax[k]) {
                    return false;
                }
            } else {
                const VG_Real inv_d = 1.0f / dir[k];
                VG_Real t0 = (bmin[k] - origin[k]) * inv_d;
                VG_Real t1 = (bmax[k] - origin[k]) * inv_d;
                if (t0 > t1) std::swap(t0, t1);
                enter = std::max(enter, t0);
                exit = std::min(exit, t1);
                if (exit < enter) {
                    return false;
                }
            }
        }
        return exit >= enter;
    }

    static bool rayTriangle(
        const VG_Vec3& origin,
        const VG_Vec3& dir,
        const VG_BvhTriangle& tri,
        VG_Real max_t,
        VG_Real& out_t
    ) {
        const VG_Vec3 e1 = tri.m_b - tri.m_a;
        const VG_Vec3 e2 = tri.m_c - tri.m_a;
        const VG_Vec3 pvec = glm::cross(dir, e2);
        const VG_Real det = glm::dot(e1, pvec);
        if (std::abs(det) < 1e-12f) return false;
        const VG_Real inv_det = 1.0f / det;
        const VG_Vec3 tvec = origin - tri.m_a;
        const VG_Real u = glm::dot(tvec, pvec) * inv_det;
        if (u < 0.0f || u > 1.0f) return false;
        const VG_Vec3 qvec = glm::cross(tvec, e1);
        const VG_Real v = glm::dot(dir, qvec) * inv_det;
        if (v < 0.0f || u + v > 1.0f) return false;
        const VG_Real t = glm::dot(e2, qvec) * inv_det;
        if (t <= 1e-6f || t >= max_t) return false;
        out_t = t;
        return true;
    }

    void updateBounds(VG_Index node_idx) {
        VG_BvhNode& node = m_nodes[node_idx];
        VG_Vec3 mn(std::numeric_limits<VG_Real>::max());
        VG_Vec3 mx(-std::numeric_limits<VG_Real>::max());
        for (VG_Index i = 0; i < node.m_count; ++i) {
            const VG_BvhTriangle& tri = m_triangles[m_tri_indices[node.m_left_or_first + i]];
            mn = glm::min(mn, glm::min(tri.m_a, glm::min(tri.m_b, tri.m_c)));
            mx = glm::max(mx, glm::max(tri.m_a, glm::max(tri.m_b, tri.m_c)));
        }
        node.m_min = mn;
        node.m_max = mx;
    }

    void subdivide(VG_Index node_idx, int depth) {
        constexpr int kMaxDepth = 48;
        if (m_nodes[node_idx].m_count <= 4 || depth >= kMaxDepth) {
            return;
        }
        const VG_Vec3 extent = m_nodes[node_idx].m_max - m_nodes[node_idx].m_min;
        int axis = 0;
        if (extent.y > extent.x) axis = 1;
        if (extent.z > extent[axis]) axis = 2;
        const VG_Real split_pos = m_nodes[node_idx].m_min[axis] + extent[axis] * 0.5f;

        const VG_Index first = m_nodes[node_idx].m_left_or_first;
        const VG_Index count = m_nodes[node_idx].m_count;
        VG_Index i = first;
        VG_Index j = first + count - 1;
        while (i <= j) {
            if (m_triangles[m_tri_indices[i]].m_centroid[axis] < split_pos) {
                ++i;
            } else {
                std::swap(m_tri_indices[i], m_tri_indices[j]);
                if (j == 0) break;
                --j;
            }
        }

        const VG_Index left_count = i - first;
        // Fallback por mediana cuando la partición espacial está muy desbalanceada (garantiza profundidad O(log N))
        const VG_Index min_side = std::max<VG_Index>(1, count / 8);
        if (left_count < min_side || left_count > (count - min_side)) {
            const VG_Index mid = count / 2;
            std::nth_element(
                m_tri_indices.begin() + first,
                m_tri_indices.begin() + first + mid,
                m_tri_indices.begin() + first + count,
                [&](VG_Index a, VG_Index b) {
                    return m_triangles[a].m_centroid[axis] < m_triangles[b].m_centroid[axis];
                }
            );
            i = first + mid;
        }

        const VG_Index final_left_count = i - first;
        const VG_Index right_count = count - final_left_count;
        if (final_left_count == 0 || right_count == 0) {
            return;
        }

        const VG_Index left_idx = static_cast<VG_Index>(m_nodes.size());
        m_nodes.push_back(VG_BvhNode{VG_Vec3(0.0f), first, VG_Vec3(0.0f), final_left_count});
        m_nodes.push_back(VG_BvhNode{VG_Vec3(0.0f), i, VG_Vec3(0.0f), right_count});

        m_nodes[node_idx].m_left_or_first = left_idx;
        m_nodes[node_idx].m_count = 0;

        updateBounds(left_idx);
        updateBounds(left_idx + 1);
        subdivide(left_idx, depth + 1);
        subdivide(left_idx + 1, depth + 1);
    }
};

// Resuelve colisiones de partículas contra una malla estática de nivel acelerada por BVH.
// Cero asignaciones dinámicas; corrige correctamente cruces de plano a alta velocidad.
inline void vg_solveParticlesVsStaticBvh(
    VG_ParticleSystem& particles,
    const VG_TriangleBvh& bvh,
    VG_Real particle_radius_m,
    VG_Real friction = 0.04f
) {
    if (bvh.empty() || particle_radius_m <= 0.0f) return;
    const VG_Real r_sq = particle_radius_m * particle_radius_m;
    const VG_Real fric_k = std::clamp(friction, 0.0f, 1.0f);
    const VG_Size count = particles.size();

    for (VG_Size i = 0; i < count; ++i) {
        if (particles.m_inv_masses[i] <= 0.0f) continue;

        VG_Vec3& pos = particles.m_positions[i];
        const VG_Vec3& prev = particles.m_prev_positions[i];

        bvh.querySphere(pos, particle_radius_m, [&](VG_Index, const VG_BvhTriangle& tri) {
            const VG_Vec3 closest = vg_closestPointOnTriangle(pos, tri.m_a, tri.m_b, tri.m_c);
            const VG_Vec3 diff = pos - closest;
            const VG_Real dist_sq = glm::dot(diff, diff);
            if (dist_sq >= r_sq) return;

            VG_Vec3 normal = tri.m_normal;
            VG_Real dist = 0.0f;
            bool crossed = false;
            if (dist_sq > 1e-10f) {
                dist = std::sqrt(dist_sq);
                normal = diff / dist;
                // Mantener orientación coherente respecto al lado de entrada
                if (glm::dot(prev - closest, normal) < 0.0f) {
                    normal = -normal;
                    crossed = true;
                }
            } else if (glm::dot(prev - tri.m_a, normal) < 0.0f) {
                normal = -normal;
            }

            const VG_Real pen = crossed ? (particle_radius_m + dist) : (particle_radius_m - dist);
            if (pen <= 0.0f) return;

            pos += normal * pen;

            // Fricción tangencial suave sobre el triángulo estático
            const VG_Vec3 disp = pos - prev;
            const VG_Vec3 tang = disp - glm::dot(disp, normal) * normal;
            pos -= tang * fric_k;
        });
    }
}

// Resuelve colisiones de cuerpos rígidos (OBB) contra una malla estática de nivel BVH.
// Cero asignaciones dinámicas; muestrea 8 esquinas + 6 centros de cara sin succión de cara trasera.
inline void vg_solveRigidBodiesVsStaticBvh(
    VG_RigidBodySystem& bodies,
    const VG_TriangleBvh& bvh,
    VG_Real corner_margin_m = 0.01f,
    VG_Real friction = 0.5f
) {
    if (bvh.empty() || corner_margin_m <= 0.0f) return;
    constexpr VG_Vec3 unit_samples[14] = {
        // 8 esquinas
        {-1, -1, -1}, { 1, -1, -1}, {-1,  1, -1}, { 1,  1, -1},
        {-1, -1,  1}, { 1, -1,  1}, {-1,  1,  1}, { 1,  1,  1},
        // 6 centros de cara (evita que pilares pequeños atraviesen caras planas)
        {-1,  0,  0}, { 1,  0,  0}, { 0, -1,  0}, { 0,  1,  0}, { 0,  0, -1}, { 0,  0,  1}
    };

    const VG_Size count = bodies.size();
    const VG_Real mu = std::clamp(friction, 0.0f, 1.5f);
    for (VG_Size b = 0; b < count; ++b) {
        if (bodies.m_inv_masses[b] <= 0.0f || bodies.m_is_sleeping[b] != 0) {
            continue;
        }

        const VG_Vec3 pos = bodies.m_positions[b];
        const VG_Quat q = bodies.m_orientations[b];
        const VG_Vec3 he = bodies.m_half_extents[b];
        const VG_Real bound_r = glm::length(he) + corner_margin_m;

        VG_Vec3 total_dp(0.0f);
        VG_Vec3 total_dtheta(0.0f);
        VG_Real max_pen = 0.0f;
        VG_Index contact_count = 0;

        const VG_Real w_b = bodies.m_inv_masses[b];
        const VG_Vec3 inv_I = bodies.m_inv_inertias[b];
        const VG_Quat q_inv = glm::conjugate(q);

        bvh.queryAabb(pos - VG_Vec3(bound_r), pos + VG_Vec3(bound_r), [&](VG_Index, const VG_BvhTriangle& tri) {
            const VG_Vec3 n = tri.m_normal;
            // Exigir que el centro de la caja esté en el lado frontal del triángulo (evita succión de cara trasera)
            const VG_Real center_side = glm::dot(pos - tri.m_a, n);
            if (center_side <= 0.0f) return;

            for (int c = 0; c < 14; ++c) {
                const VG_Vec3 r_local = unit_samples[c] * he;
                const VG_Vec3 corner_w = pos + (q * r_local);
                const VG_Vec3 closest = vg_closestPointOnTriangle(corner_w, tri.m_a, tri.m_b, tri.m_c);
                const VG_Vec3 diff = corner_w - closest;
                const VG_Real dist_sq = glm::dot(diff, diff);

                const VG_Real signed_d = glm::dot(diff, n);
                const VG_Vec3 proj = corner_w - signed_d * n;
                const VG_Real tang_err_sq = glm::dot(proj - closest, proj - closest);
                if (signed_d >= corner_margin_m || signed_d < -0.35f || tang_err_sq > 0.02f * 0.02f) {
                    if (dist_sq >= corner_margin_m * corner_margin_m) {
                        continue;
                    }
                }

                const VG_Real pen = corner_margin_m - signed_d;
                if (pen <= 0.0f) continue;

                const VG_Vec3 n_local = q_inv * n;
                const VG_Vec3 rn_local = glm::cross(r_local, n_local);
                const VG_Real w_ang = glm::dot(rn_local, inv_I * rn_local);
                const VG_Real w_sum = w_b + w_ang;
                if (w_sum <= 1e-8f) continue;

                const VG_Real lambda = pen / w_sum;
                total_dp += (w_b * lambda) * n;
                total_dtheta += q * (inv_I * (rn_local * lambda));
                max_pen = std::max(max_pen, pen);
                ++contact_count;
            }
        });

        if (contact_count > 0) {
            const VG_Real dp_len = glm::length(total_dp);
            // Normalización estilo Jacobi (evita hundimiento 4x por dividir doblemente entre contact_count)
            VG_Real scale = 1.0f;
            if (dp_len > max_pen && dp_len > 1e-8f) {
                scale = max_pen / dp_len;
            }

            const VG_Vec3 applied_dp = total_dp * scale;
            const VG_Vec3 applied_dtheta = total_dtheta * (scale * 0.65f);
            bodies.m_positions[b] += applied_dp;
            const VG_Quat dq(0.0f, applied_dtheta.x, applied_dtheta.y, applied_dtheta.z);
            bodies.m_orientations[b] = detail::vg_safeNormalizeQuat(
                bodies.m_orientations[b] + 0.5f * (dq * bodies.m_orientations[b])
            );

            // Actualizar velocidad lineal y angular coherentemente + fricción tangencial
            if (dp_len > 1e-8f) {
                const VG_Vec3 n_avg = total_dp / dp_len;
                const VG_Real vn = glm::dot(bodies.m_linear_velocities[b], n_avg);
                if (vn < 0.0f) {
                    const VG_Vec3 v_tang = bodies.m_linear_velocities[b] - vn * n_avg;
                    bodies.m_linear_velocities[b] = v_tang * (1.0f - std::clamp(mu * 0.14f, 0.0f, 0.5f));
                }
                const VG_Real dtheta_len = glm::length(applied_dtheta);
                if (dtheta_len > 1e-6f) {
                    // Añadir par de contacto angular amortiguado
                    const VG_Vec3 w_add = applied_dtheta * 15.0f;
                    bodies.m_angular_velocities[b] += glm::clamp(w_add, VG_Vec3(-4.0f), VG_Vec3(4.0f));
                }
            }
        }
    }
}

} // namespace vg
