#pragma once

#include "vg/vg_scene.hpp"
#include "vg/vg_types.hpp"

#include <cstdio>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

namespace vg {

struct VG_EntityKeyframe {
    VG_Index m_entity_id = VG_INVALID_ENTITY_ID;
    VG_Vec3 m_position{0.0f};
    VG_Quat m_orientation{1.0f, 0.0f, 0.0f, 0.0f};
    // Si es SoftBody, guarda también las posiciones de sus vértices (caché de deformación para Clysm)
    std::vector<VG_Vec3> m_vertices;
};

struct VG_AnimationFrame {
    VG_Real m_time_sec = 0.0f;
    uint64_t m_step = 0;
    std::vector<VG_EntityKeyframe> m_entities;
};

// Clip de animación física grabado en RAM para scrubbing, playback y exportación a Clysm.
class VG_AnimationClip {
public:
    std::vector<std::string> m_entity_names;
    std::vector<VG_Index> m_entity_ids;
    std::vector<VG_AnimationFrame> m_frames;

    void clear() {
        m_entity_names.clear();
        m_entity_ids.clear();
        m_frames.clear();
    }

    VG_Size frameCount() const {
        return m_frames.size();
    }

    void recordFrame(
        VG_Real time_sec,
        uint64_t step,
        const VG_Scene& scene,
        const VG_ParticleSystem& particles,
        const VG_RigidBodySystem& rigid_bodies
    ) {
        if (m_frames.empty()) {
            m_entity_names.clear();
            m_entity_ids.clear();
            for (const VG_Entity& e : scene.m_entities) {
                m_entity_names.push_back(e.m_name);
                m_entity_ids.push_back(e.m_id);
            }
        }

        VG_AnimationFrame frame;
        frame.m_time_sec = time_sec;
        frame.m_step = step;
        frame.m_entities.reserve(scene.m_entities.size());

        for (const VG_Entity& e : scene.m_entities) {
            VG_EntityKeyframe kf;
            kf.m_entity_id = e.m_id;
            kf.m_position = scene.getEntityPosition(e, particles, rigid_bodies);
            if (e.m_rigid_index >= 0 && static_cast<VG_Size>(e.m_rigid_index) < rigid_bodies.size()) {
                kf.m_orientation = rigid_bodies.m_orientations[static_cast<VG_Size>(e.m_rigid_index)];
            } else if (e.m_particle_count > 0 && (e.m_particle_begin + e.m_particle_count) <= particles.size()) {
                kf.m_vertices.reserve(e.m_particle_count);
                for (VG_Index i = 0; i < e.m_particle_count; ++i) {
                    kf.m_vertices.push_back(particles.m_positions[e.m_particle_begin + i]);
                }
            }
            frame.m_entities.push_back(std::move(kf));
        }

        m_frames.push_back(std::move(frame));
    }

    void applyFrame(
        VG_Size frame_idx,
        const VG_Scene& scene,
        VG_ParticleSystem& particles,
        VG_RigidBodySystem& rigid_bodies
    ) const {
        if (frame_idx >= m_frames.size()) {
            return;
        }
        const VG_AnimationFrame& frame = m_frames[frame_idx];
        for (const VG_EntityKeyframe& kf : frame.m_entities) {
            const VG_Entity* e = scene.findEntity(kf.m_entity_id);
            if (e == nullptr) {
                continue;
            }
            if (e->m_rigid_index >= 0 && static_cast<VG_Size>(e->m_rigid_index) < rigid_bodies.size()) {
                const VG_Size r_idx = static_cast<VG_Size>(e->m_rigid_index);
                rigid_bodies.m_positions[r_idx] = kf.m_position;
                rigid_bodies.m_prev_positions[r_idx] = kf.m_position;
                rigid_bodies.m_orientations[r_idx] = kf.m_orientation;
                rigid_bodies.m_prev_orientations[r_idx] = kf.m_orientation;
                rigid_bodies.m_linear_velocities[r_idx] = VG_Vec3(0.0f);
                rigid_bodies.m_angular_velocities[r_idx] = VG_Vec3(0.0f);
            } else if (!kf.m_vertices.empty() && (e->m_particle_begin + e->m_particle_count) <= particles.size()) {
                const VG_Size copy_count = std::min<VG_Size>(e->m_particle_count, kf.m_vertices.size());
                for (VG_Size i = 0; i < copy_count; ++i) {
                    const VG_Size p_idx = e->m_particle_begin + i;
                    particles.m_positions[p_idx] = kf.m_vertices[i];
                    particles.m_prev_positions[p_idx] = kf.m_vertices[i];
                    particles.m_velocities[p_idx] = VG_Vec3(0.0f);
                }
            }
        }
    }

    // Exportación JSON lista para importar en Clysm (transforms + caché de vértices opcional).
    bool exportJson(const std::string& path, bool include_soft_vertices = true) const {
        std::ofstream out(path);
        if (!out.is_open()) {
            return false;
        }

        out << "{\n";
        out << "  \"fps\": 60,\n";
        out << "  \"frame_count\": " << m_frames.size() << ",\n";
        out << "  \"entities\": [";
        for (VG_Size i = 0; i < m_entity_names.size(); ++i) {
            out << "{\"id\": " << m_entity_ids[i] << ", \"name\": \"" << m_entity_names[i] << "\"}";
            if (i + 1 < m_entity_names.size()) out << ", ";
        }
        out << "],\n";

        out << "  \"frames\": [\n";
        for (VG_Size f = 0; f < m_frames.size(); ++f) {
            const VG_AnimationFrame& frame = m_frames[f];
            out << "    {\n";
            out << "      \"time\": " << frame.m_time_sec << ",\n";
            out << "      \"step\": " << frame.m_step << ",\n";
            out << "      \"keys\": [\n";
            for (VG_Size k = 0; k < frame.m_entities.size(); ++k) {
                const VG_EntityKeyframe& kf = frame.m_entities[k];
                out << "        {\"id\": " << kf.m_entity_id
                    << ", \"pos\": [" << kf.m_position.x << ", " << kf.m_position.y << ", " << kf.m_position.z << "]"
                    << ", \"rot\": [" << kf.m_orientation.x << ", " << kf.m_orientation.y << ", " << kf.m_orientation.z << ", " << kf.m_orientation.w << "]";
                if (include_soft_vertices && !kf.m_vertices.empty()) {
                    out << ", \"verts\": [";
                    for (VG_Size v = 0; v < kf.m_vertices.size(); ++v) {
                        out << "[" << kf.m_vertices[v].x << ", " << kf.m_vertices[v].y << ", " << kf.m_vertices[v].z << "]";
                        if (v + 1 < kf.m_vertices.size()) out << ", ";
                    }
                    out << "]";
                }
                out << "}" << (k + 1 < frame.m_entities.size() ? "," : "") << "\n";
            }
            out << "      ]\n";
            out << "    }" << (f + 1 < m_frames.size() ? "," : "") << "\n";
        }
        out << "  ]\n}\n";
        return true;
    }

    // Importación JSON de un clip previamente exportado (transforms + vértices de soft-bodies).
    bool importJson(const std::string& path) {
        std::ifstream in(path);
        if (!in.is_open()) {
            return false;
        }
        std::ostringstream ss;
        ss << in.rdbuf();
        const std::string content = ss.str();

        clear();

        // 1. Leer cabecera "entities": [{"id": ..., "name": "..."}, ...]
        const size_t ent_start = content.find("\"entities\": [");
        if (ent_start != std::string::npos) {
            const size_t ent_end = content.find(']', ent_start);
            if (ent_end != std::string::npos) {
                size_t cur = ent_start;
                while (true) {
                    const size_t o = content.find('{', cur);
                    if (o == std::string::npos || o >= ent_end) break;
                    const size_t c = content.find('}', o);
                    if (c == std::string::npos || c > ent_end) break;
                    const std::string block = content.substr(o, c - o + 1);
                    cur = c + 1;

                    VG_Index id = 0;
                    const size_t id_pos = block.find("\"id\": ");
                    if (id_pos != std::string::npos) {
                        id = static_cast<VG_Index>(std::stoul(block.substr(id_pos + 6)));
                    }
                    std::string name;
                    const size_t n_pos = block.find("\"name\": \"");
                    if (n_pos != std::string::npos) {
                        const size_t n_end = block.find('"', n_pos + 9);
                        if (n_end != std::string::npos) {
                            name = block.substr(n_pos + 9, n_end - (n_pos + 9));
                        }
                    }
                    m_entity_ids.push_back(id);
                    m_entity_names.push_back(name);
                }
            }
        }

        // 2. Leer "frames": [...]
        size_t f_cur = content.find("\"frames\": [");
        if (f_cur == std::string::npos) {
            return false;
        }

        auto parseVec3 = [](const std::string& src, size_t start, VG_Vec3& out_v) -> size_t {
            const size_t l = src.find('[', start);
            if (l == std::string::npos) return std::string::npos;
            const size_t r = src.find(']', l);
            if (r == std::string::npos) return std::string::npos;
            std::string inner = src.substr(l + 1, r - l - 1);
            for (char& ch : inner) if (ch == ',') ch = ' ';
            std::istringstream iss(inner);
            iss >> out_v.x >> out_v.y >> out_v.z;
            return r + 1;
        };

        auto parseQuat = [](const std::string& src, size_t start, VG_Quat& out_q) -> size_t {
            const size_t l = src.find('[', start);
            if (l == std::string::npos) return std::string::npos;
            const size_t r = src.find(']', l);
            if (r == std::string::npos) return std::string::npos;
            std::string inner = src.substr(l + 1, r - l - 1);
            for (char& ch : inner) if (ch == ',') ch = ' ';
            std::istringstream iss(inner);
            iss >> out_q.x >> out_q.y >> out_q.z >> out_q.w;
            return r + 1;
        };

        while (true) {
            const size_t t_pos = content.find("\"time\": ", f_cur);
            if (t_pos == std::string::npos) break;
            const size_t next_t = content.find("\"time\": ", t_pos + 8);
            const size_t frame_end = (next_t == std::string::npos) ? content.size() : next_t;
            f_cur = frame_end;

            VG_AnimationFrame frame;
            frame.m_time_sec = std::stof(content.substr(t_pos + 8));
            const size_t s_pos = content.find("\"step\": ", t_pos);
            if (s_pos != std::string::npos && s_pos < frame_end) {
                frame.m_step = std::stoull(content.substr(s_pos + 8));
            }

            const size_t keys_pos = content.find("\"keys\": [", t_pos);
            if (keys_pos != std::string::npos && keys_pos < frame_end) {
                size_t k_cur = keys_pos;
                while (k_cur < frame_end) {
                    const size_t ko = content.find('{', k_cur);
                    if (ko == std::string::npos || ko >= frame_end) break;
                    const size_t kc = content.find('}', ko);
                    if (kc == std::string::npos || kc >= frame_end) break;
                    const std::string kblock = content.substr(ko, kc - ko + 1);
                    k_cur = kc + 1;

                    VG_EntityKeyframe kf;
                    const size_t id_pos = kblock.find("\"id\": ");
                    if (id_pos != std::string::npos) {
                        kf.m_entity_id = static_cast<VG_Index>(std::stoul(kblock.substr(id_pos + 6)));
                    }
                    const size_t p_pos = kblock.find("\"pos\": ");
                    if (p_pos != std::string::npos) {
                        parseVec3(kblock, p_pos + 7, kf.m_position);
                    }
                    const size_t r_pos = kblock.find("\"rot\": ");
                    if (r_pos != std::string::npos) {
                        parseQuat(kblock, r_pos + 7, kf.m_orientation);
                    }
                    const size_t v_pos = kblock.find("\"verts\": [");
                    if (v_pos != std::string::npos) {
                        size_t vc = v_pos + 10;
                        while (vc < kblock.size()) {
                            const size_t vl = kblock.find('[', vc);
                            if (vl == std::string::npos) break;
                            VG_Vec3 vert{};
                            const size_t next_vc = parseVec3(kblock, vl, vert);
                            if (next_vc == std::string::npos) break;
                            kf.m_vertices.push_back(vert);
                            vc = next_vc;
                        }
                    }
                    frame.m_entities.push_back(std::move(kf));
                }
            }
            m_frames.push_back(std::move(frame));
        }

        return !m_frames.empty();
    }

    // Exportación CSV compacta de transforms (ideal para hojas de cálculo o importadores rápidos).
    bool exportCsv(const std::string& path) const {
        std::ofstream out(path);
        if (!out.is_open()) {
            return false;
        }
        out << "frame,time_sec,step,entity_id,pos_x,pos_y,pos_z,rot_x,rot_y,rot_z,rot_w\n";
        char line[256];
        for (VG_Size f = 0; f < m_frames.size(); ++f) {
            const VG_AnimationFrame& frame = m_frames[f];
            for (const VG_EntityKeyframe& kf : frame.m_entities) {
                std::snprintf(
                    line,
                    sizeof(line),
                    "%zu,%.4f,%llu,%u,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f\n",
                    f,
                    frame.m_time_sec,
                    static_cast<unsigned long long>(frame.m_step),
                    kf.m_entity_id,
                    kf.m_position.x, kf.m_position.y, kf.m_position.z,
                    kf.m_orientation.x, kf.m_orientation.y, kf.m_orientation.z, kf.m_orientation.w
                );
                out << line;
            }
        }
        return true;
    }
};

} // namespace vg
