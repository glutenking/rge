#pragma once

#include "vg/vg_types.hpp"

#include <vector>

namespace vg {

// Contenedor Structure of Arrays (SoA) para partículas físicas.
struct VG_ParticleSystem {
    std::vector<VG_Vec3> m_positions;
    std::vector<VG_Vec3> m_prev_positions;
    std::vector<VG_Vec3> m_velocities;
    std::vector<VG_Real> m_inv_masses;
    std::vector<VG_Real> m_frictions;

    void reserve(VG_Size capacity) {
        m_positions.reserve(capacity);
        m_prev_positions.reserve(capacity);
        m_velocities.reserve(capacity);
        m_inv_masses.reserve(capacity);
        m_frictions.reserve(capacity);
    }

    void clear() {
        m_positions.clear();
        m_prev_positions.clear();
        m_velocities.clear();
        m_inv_masses.clear();
        m_frictions.clear();
    }

    VG_Index addParticle(
        const VG_Vec3& position,
        VG_Real inv_mass,
        const VG_Vec3& velocity = VG_Vec3(0.0f),
        VG_Real friction = 0.02f
    ) {
        const VG_Index index = static_cast<VG_Index>(m_positions.size());
        m_positions.push_back(position);
        m_prev_positions.push_back(position);
        m_velocities.push_back(velocity);
        m_inv_masses.push_back(inv_mass);
        m_frictions.push_back(friction);
        return index;
    }

    VG_Size size() const {
        return m_positions.size();
    }
};

} // namespace vg
