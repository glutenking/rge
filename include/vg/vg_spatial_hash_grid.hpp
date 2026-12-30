#pragma once

#include "vg/vg_types.hpp"

#include <algorithm>
#include <cmath>
#include <vector>

namespace vg {

// Broadphase ligera basada en Spatial Hashing con memoria pre-alocada (cero allocs en step()).
class VG_SpatialHashGrid {
public:
    void init(VG_Real cell_size_m, VG_Size table_size, VG_Size max_particles) {
        m_cell_size_m = (std::isfinite(cell_size_m) && cell_size_m > 1e-6f) ? cell_size_m : 0.2f;
        m_inv_cell_size = 1.0f / m_cell_size_m;
        m_table_size = (table_size > 0) ? table_size : 1;

        m_cell_counts.assign(m_table_size, 0);
        m_cell_starts.assign(m_table_size + 1, 0);
        m_cell_cursors.assign(m_table_size, 0);
        m_sorted_particles.assign(max_particles, 0);
    }

    bool isInitialized() const {
        return m_table_size > 0 &&
               m_cell_counts.size() >= m_table_size &&
               m_cell_starts.size() > m_table_size &&
               m_cell_cursors.size() >= m_table_size;
    }

    VG_Real cellSize() const { return m_cell_size_m; }
    VG_Size tableSize() const { return m_table_size; }

    void setCellSize(VG_Real cell_size_m) {
        if (std::isfinite(cell_size_m) && cell_size_m > 1e-6f) {
            m_cell_size_m = cell_size_m;
            m_inv_cell_size = 1.0f / cell_size_m;
        }
    }

    void build(const std::vector<VG_Vec3>& positions) {
        if (!isInitialized()) {
            return;
        }
        const VG_Size count = positions.size();
        if (count == 0) {
            std::fill(m_cell_starts.begin(), m_cell_starts.end(), 0);
            std::fill(m_cell_counts.begin(), m_cell_counts.end(), 0);
            return;
        }
        if (m_sorted_particles.size() < count) {
            // Solo ocurre si no se reservó capacidad suficiente al inicializar.
            m_sorted_particles.resize(count);
        }

        std::fill(m_cell_counts.begin(), m_cell_counts.end(), 0);

        for (VG_Size i = 0; i < count; ++i) {
            const VG_Size h = hashPosition(positions[i]);
            ++m_cell_counts[h];
        }

        VG_Index running = 0;
        for (VG_Size i = 0; i < m_table_size; ++i) {
            m_cell_starts[i] = running;
            m_cell_cursors[i] = running;
            running += m_cell_counts[i];
        }
        m_cell_starts[m_table_size] = running;

        for (VG_Size i = 0; i < count; ++i) {
            const VG_Size h = hashPosition(positions[i]);
            const VG_Index dst = m_cell_cursors[h]++;
            m_sorted_particles[dst] = static_cast<VG_Index>(i);
        }
    }

    VG_SignedIndex toCellCoord(VG_Real v) const {
        if (!std::isfinite(v)) {
            return 0;
        }
        const double scaled = std::floor(static_cast<double>(v) * static_cast<double>(m_inv_cell_size));
        const double clamped = std::clamp(scaled, -1.0e7, 1.0e7);
        return static_cast<VG_SignedIndex>(clamped);
    }

    VG_Size hashCoords(VG_SignedIndex cx, VG_SignedIndex cy, VG_SignedIndex cz) const {
        if (m_table_size == 0) {
            return 0;
        }
        const uint32_t ux = static_cast<uint32_t>(cx) * 92837111u;
        const uint32_t uy = static_cast<uint32_t>(cy) * 689287499u;
        const uint32_t uz = static_cast<uint32_t>(cz) * 283923481u;
        return static_cast<VG_Size>(ux ^ uy ^ uz) % m_table_size;
    }

    VG_Size hashPosition(const VG_Vec3& p) const {
        return hashCoords(toCellCoord(p.x), toCellCoord(p.y), toCellCoord(p.z));
    }

    template <typename Fn>
    void forEachInCell(VG_SignedIndex cx, VG_SignedIndex cy, VG_SignedIndex cz, Fn&& fn) const {
        if (!isInitialized()) {
            return;
        }
        const VG_Size h = hashCoords(cx, cy, cz);
        const VG_Index begin = m_cell_starts[h];
        const VG_Index end = m_cell_starts[h + 1];
        for (VG_Index k = begin; k < end; ++k) {
            fn(m_sorted_particles[k]);
        }
    }

private:
    VG_Real m_cell_size_m = 0.2f;
    VG_Real m_inv_cell_size = 5.0f;
    VG_Size m_table_size = 0;

    std::vector<VG_Index> m_cell_counts;
    std::vector<VG_Index> m_cell_starts;
    std::vector<VG_Index> m_cell_cursors;
    std::vector<VG_Index> m_sorted_particles;
};

} // namespace vg
