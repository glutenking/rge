#pragma once

#include "vg/vg_scene.hpp"
#include "vg/vg_skeleton.hpp"
#include "vg/vg_types.hpp"

#include <algorithm>
#include <cctype>
#include <cerrno>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <locale>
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

    VG_Size findFrameForTime(VG_Real time_sec) const {
        if (m_frames.empty()) return 0;
        if (!std::isfinite(time_sec) || time_sec <= m_frames.front().m_time_sec) return 0;
        if (time_sec >= m_frames.back().m_time_sec) return m_frames.size() - 1;
        for (VG_Size i = 0; i + 1 < m_frames.size(); ++i) {
            if (time_sec >= m_frames[i].m_time_sec && time_sec <= m_frames[i + 1].m_time_sec) {
                return (time_sec - m_frames[i].m_time_sec <= m_frames[i + 1].m_time_sec - time_sec) ? i : (i + 1);
            }
        }
        return m_frames.size() - 1;
    }

    void recordFrame(
        VG_Real time_sec,
        uint64_t step,
        const VG_Scene& scene,
        const VG_ParticleSystem& particles,
        const VG_RigidBodySystem& rigid_bodies
    ) {
        for (const VG_Entity& e : scene.m_entities) {
            if (std::find(m_entity_ids.begin(), m_entity_ids.end(), e.m_id) == m_entity_ids.end()) {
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
            } else if (e.m_particle_count > 0 &&
                       static_cast<VG_Size>(e.m_particle_begin) + static_cast<VG_Size>(e.m_particle_count) <= particles.size()) {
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
                const VG_Quat q = detail::vg_safeNormalizeQuat(kf.m_orientation);
                rigid_bodies.m_positions[r_idx] = kf.m_position;
                rigid_bodies.m_prev_positions[r_idx] = kf.m_position;
                rigid_bodies.m_orientations[r_idx] = q;
                rigid_bodies.m_prev_orientations[r_idx] = q;
                rigid_bodies.m_linear_velocities[r_idx] = VG_Vec3(0.0f);
                rigid_bodies.m_angular_velocities[r_idx] = VG_Vec3(0.0f);
                rigid_bodies.wakeBody(static_cast<VG_Index>(r_idx));
            } else if (!kf.m_vertices.empty() &&
                       kf.m_vertices.size() == static_cast<VG_Size>(e->m_particle_count) &&
                       static_cast<VG_Size>(e->m_particle_begin) + static_cast<VG_Size>(e->m_particle_count) <= particles.size()) {
                for (VG_Size i = 0; i < kf.m_vertices.size(); ++i) {
                    const VG_Size p_idx = static_cast<VG_Size>(e->m_particle_begin) + i;
                    particles.m_positions[p_idx] = kf.m_vertices[i];
                    particles.m_prev_positions[p_idx] = kf.m_vertices[i];
                    particles.m_velocities[p_idx] = VG_Vec3(0.0f);
                }
            }
        }
    }

    // Exportación JSON lista para importar en Clysm (locale-independent y strings escapados).
    bool exportJson(const std::string& path, bool include_soft_vertices = true) const {
        std::ofstream out(path);
        if (!out.is_open()) {
            return false;
        }
        out.imbue(std::locale::classic());
        out << std::setprecision(7);

        VG_Real fps = 60.0f;
        if (m_frames.size() >= 2) {
            const VG_Real dur = m_frames.back().m_time_sec - m_frames.front().m_time_sec;
            if (dur > 1e-4f) {
                fps = static_cast<VG_Real>(m_frames.size() - 1) / dur;
            }
        }
        auto sF = [](VG_Real v) -> VG_Real { return std::isfinite(v) ? v : 0.0f; };

        out << "{\n";
        out << "  \"fps\": " << sF(fps) << ",\n";
        out << "  \"frame_count\": " << m_frames.size() << ",\n";
        out << "  \"entities\": [";
        for (VG_Size i = 0; i < m_entity_names.size(); ++i) {
            out << "{\"id\": " << m_entity_ids[i] << ", \"name\": \"" << detail::skel_io::escapeJson(m_entity_names[i]) << "\"}";
            if (i + 1 < m_entity_names.size()) out << ", ";
        }
        out << "],\n";

        out << "  \"frames\": [\n";
        for (VG_Size f = 0; f < m_frames.size(); ++f) {
            const VG_AnimationFrame& frame = m_frames[f];
            out << "    {\n";
            out << "      \"time\": " << sF(frame.m_time_sec) << ",\n";
            out << "      \"step\": " << frame.m_step << ",\n";
            out << "      \"keys\": [\n";
            for (VG_Size k = 0; k < frame.m_entities.size(); ++k) {
                const VG_EntityKeyframe& kf = frame.m_entities[k];
                out << "        {\"id\": " << kf.m_entity_id
                    << ", \"pos\": [" << sF(kf.m_position.x) << ", " << sF(kf.m_position.y) << ", " << sF(kf.m_position.z) << "]"
                    << ", \"rot\": [" << sF(kf.m_orientation.x) << ", " << sF(kf.m_orientation.y) << ", " << sF(kf.m_orientation.z) << ", " << sF(kf.m_orientation.w) << "]";
                if (include_soft_vertices && !kf.m_vertices.empty()) {
                    out << ", \"verts\": [";
                    for (VG_Size v = 0; v < kf.m_vertices.size(); ++v) {
                        out << "[" << sF(kf.m_vertices[v].x) << ", " << sF(kf.m_vertices[v].y) << ", " << sF(kf.m_vertices[v].z) << "]";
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
        return out.good();
    }

    // Importación JSON segura (sin excepciones, quote-aware, no destructiva si falla).
    bool importJson(const std::string& path) {
        std::ifstream in(path);
        if (!in.is_open()) {
            return false;
        }
        std::ostringstream ss;
        ss << in.rdbuf();
        const std::string content = ss.str();

        VG_AnimationClip tmp;

        // 1. Leer cabecera "entities": [...]
        std::string ent_sec;
        if (detail::skel_io::extractArraySection(content, "entities", ent_sec)) {
            detail::skel_io::forEachObjectInArray(ent_sec, [&](const std::string& block) {
                VG_Index id = 0;
                detail::skel_io::extractUint(block, "id", id);
                const std::string name = detail::skel_io::extractString(block, "name");
                tmp.m_entity_ids.push_back(id);
                tmp.m_entity_names.push_back(name);
            });
        }

        // 2. Leer "frames": [...]
        std::string frames_sec;
        if (!detail::skel_io::extractArraySection(content, "frames", frames_sec)) {
            return false;
        }

        auto parseQuat = [](const std::string& block, const char* key, VG_Quat& out_q) {
            size_t pos = detail::skel_io::findTopLevelKeyColon(block, key);
            if (pos == std::string::npos) return;
            while (pos < block.size() && std::isspace(static_cast<unsigned char>(block[pos]))) ++pos;
            if (pos >= block.size() || block[pos] != '[') return;
            ++pos;
            float vals[4] = {0.0f, 0.0f, 0.0f, 1.0f};
            for (int k = 0; k < 4; ++k) {
                while (pos < block.size() && (std::isspace(static_cast<unsigned char>(block[pos])) || block[pos] == ',')) ++pos;
                const char* ptr = block.c_str() + pos;
                char* endp = nullptr;
                errno = 0;
                const float v = std::strtof(ptr, &endp);
                if (endp == ptr || errno == ERANGE || !std::isfinite(v)) return;
                vals[k] = v;
                pos = static_cast<size_t>(endp - block.c_str());
            }
            out_q = detail::vg_safeNormalizeQuat(VG_Quat(vals[3], vals[0], vals[1], vals[2]));
        };

        auto parseUint64 = [](const std::string& block, const char* key, uint64_t fb) -> uint64_t {
            size_t pos = detail::skel_io::findTopLevelKeyColon(block, key);
            if (pos == std::string::npos) return fb;
            while (pos < block.size() && std::isspace(static_cast<unsigned char>(block[pos]))) ++pos;
            if (pos >= block.size() || block[pos] == '-') return fb;
            const char* ptr = block.c_str() + pos;
            char* endp = nullptr;
            errno = 0;
            const unsigned long long v = std::strtoull(ptr, &endp, 10);
            if (endp == ptr || errno == ERANGE) return fb;
            return static_cast<uint64_t>(v);
        };

        detail::skel_io::forEachObjectInArray(frames_sec, [&](const std::string& fblock) {
            VG_AnimationFrame frame;
            if (detail::skel_io::findTopLevelKeyColon(fblock, "time") == std::string::npos) {
                return;
            }
            frame.m_time_sec = detail::skel_io::extractFloat(fblock, "time", 0.0f);
            frame.m_step = parseUint64(fblock, "step", 0);

            std::string keys_sec;
            if (detail::skel_io::extractArraySection(fblock, "keys", keys_sec)) {
                detail::skel_io::forEachObjectInArray(keys_sec, [&](const std::string& kblock) {
                    VG_EntityKeyframe kf;
                    detail::skel_io::extractUint(kblock, "id", kf.m_entity_id);
                    kf.m_position = detail::skel_io::extractVec3(kblock, "pos", VG_Vec3(0.0f));
                    parseQuat(kblock, "rot", kf.m_orientation);

                    std::string verts_sec;
                    if (detail::skel_io::extractArraySection(kblock, "verts", verts_sec)) {
                        size_t vp = 0;
                        while (vp < verts_sec.size()) {
                            const size_t l = verts_sec.find('[', vp);
                            if (l == std::string::npos) break;
                            const size_t r = verts_sec.find(']', l + 1);
                            if (r == std::string::npos) break;
                            size_t cp = l + 1;
                            float vals[3] = {0.0f, 0.0f, 0.0f};
                            bool ok = true;
                            for (int k = 0; k < 3; ++k) {
                                while (cp < r && (std::isspace(static_cast<unsigned char>(verts_sec[cp])) || verts_sec[cp] == ',')) ++cp;
                                const char* ptr = verts_sec.c_str() + cp;
                                char* endp = nullptr;
                                errno = 0;
                                const float v = std::strtof(ptr, &endp);
                                if (endp == ptr || errno == ERANGE || !std::isfinite(v)) { ok = false; break; }
                                vals[k] = v;
                                cp = static_cast<size_t>(endp - verts_sec.c_str());
                            }
                            if (ok) {
                                kf.m_vertices.emplace_back(vals[0], vals[1], vals[2]);
                            }
                            vp = r + 1;
                        }
                    }
                    frame.m_entities.push_back(std::move(kf));
                });
            }
            tmp.m_frames.push_back(std::move(frame));
        });

        if (tmp.m_frames.empty()) {
            return false;
        }
        *this = std::move(tmp);
        return true;
    }

    // Exportación CSV compacta y sin truncamiento de buffer (locale-independent).
    bool exportCsv(const std::string& path) const {
        std::ofstream out(path);
        if (!out.is_open()) {
            return false;
        }
        out.imbue(std::locale::classic());
        out << std::setprecision(7);
        out << "frame,time_sec,step,entity_id,pos_x,pos_y,pos_z,rot_x,rot_y,rot_z,rot_w\n";
        for (VG_Size f = 0; f < m_frames.size(); ++f) {
            const VG_AnimationFrame& frame = m_frames[f];
            for (const VG_EntityKeyframe& kf : frame.m_entities) {
                out << f << ','
                    << frame.m_time_sec << ','
                    << frame.m_step << ','
                    << kf.m_entity_id << ','
                    << kf.m_position.x << ',' << kf.m_position.y << ',' << kf.m_position.z << ','
                    << kf.m_orientation.x << ',' << kf.m_orientation.y << ',' << kf.m_orientation.z << ',' << kf.m_orientation.w << '\n';
            }
        }
        return out.good();
    }
};

} // namespace vg
