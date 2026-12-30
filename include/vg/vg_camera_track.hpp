#pragma once

#include "vg/vg_types.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

namespace vg {

struct VG_CameraKeyframe {
    VG_Real m_time_sec = 0.0f;
    VG_Vec3 m_position{6.0f, 3.5f, 8.0f};
    VG_Vec3 m_target{0.0f, 1.0f, 0.0f};
    VG_Real m_fov_deg = 45.0f;
    VG_Real m_roll_deg = 0.0f;
};

struct VG_CameraSample {
    VG_Vec3 m_position{6.0f, 3.5f, 8.0f};
    VG_Vec3 m_target{0.0f, 1.0f, 0.0f};
    VG_Vec3 m_up{0.0f, 1.0f, 0.0f};
    VG_Real m_fov_deg = 45.0f;
};

// Pista de cámara cinematográfica (puro C++20 + GLM).
// Evalúa posición y objetivo con spline Catmull-Rom uniforme sin asignaciones dinámicas.
class VG_CameraTrack {
public:
    std::vector<VG_CameraKeyframe> m_keyframes;

    bool empty() const { return m_keyframes.empty(); }
    VG_Size keyframeCount() const { return m_keyframes.size(); }

    void clear() { m_keyframes.clear(); }

    VG_Real durationSec() const {
        if (m_keyframes.empty()) return 0.0f;
        return std::max(0.0f, m_keyframes.back().m_time_sec - m_keyframes.front().m_time_sec);
    }

    VG_Real startTimeSec() const {
        return m_keyframes.empty() ? 0.0f : m_keyframes.front().m_time_sec;
    }

    VG_Real endTimeSec() const {
        return m_keyframes.empty() ? 0.0f : m_keyframes.back().m_time_sec;
    }

    // Inserta un keyframe ordenado por tiempo (reemplaza si existe uno a menos de 0.02 s)
    void addKeyframe(const VG_CameraKeyframe& kf) {
        for (VG_CameraKeyframe& existing : m_keyframes) {
            if (std::abs(existing.m_time_sec - kf.m_time_sec) < 0.02f) {
                existing = kf;
                return;
            }
        }
        m_keyframes.push_back(kf);
        std::sort(m_keyframes.begin(), m_keyframes.end(), [](const VG_CameraKeyframe& a, const VG_CameraKeyframe& b) {
            return a.m_time_sec < b.m_time_sec;
        });
    }

    bool removeKeyframe(VG_Size idx) {
        if (idx >= m_keyframes.size()) return false;
        m_keyframes.erase(m_keyframes.begin() + static_cast<std::ptrdiff_t>(idx));
        return true;
    }

    // Evalúa la cámara en time_sec. Cero asignaciones dinámicas.
    bool evaluate(VG_Real time_sec, VG_CameraSample& out_sample) const {
        if (m_keyframes.empty()) return false;

        if (m_keyframes.size() == 1 || time_sec <= m_keyframes.front().m_time_sec) {
            fillFromKeyframe(m_keyframes.front(), out_sample);
            return true;
        }
        if (time_sec >= m_keyframes.back().m_time_sec) {
            fillFromKeyframe(m_keyframes.back(), out_sample);
            return true;
        }

        // Localizar segmento [i1, i2]
        VG_Size i1 = 0;
        for (VG_Size i = 0; i + 1 < m_keyframes.size(); ++i) {
            if (time_sec >= m_keyframes[i].m_time_sec && time_sec <= m_keyframes[i + 1].m_time_sec) {
                i1 = i;
                break;
            }
        }
        const VG_Size i2 = i1 + 1;
        const VG_Size i0 = (i1 > 0) ? (i1 - 1) : i1;
        const VG_Size i3 = (i2 + 1 < m_keyframes.size()) ? (i2 + 1) : i2;

        const VG_CameraKeyframe& k0 = m_keyframes[i0];
        const VG_CameraKeyframe& k1 = m_keyframes[i1];
        const VG_CameraKeyframe& k2 = m_keyframes[i2];
        const VG_CameraKeyframe& k3 = m_keyframes[i3];

        const VG_Real span = k2.m_time_sec - k1.m_time_sec;
        const VG_Real u = (span > 1e-6f) ? std::clamp((time_sec - k1.m_time_sec) / span, 0.0f, 1.0f) : 0.0f;
        const VG_Real smooth_u = u * u * (3.0f - 2.0f * u);

        out_sample.m_position = catmullRom(k0.m_position, k1.m_position, k2.m_position, k3.m_position, u);
        out_sample.m_target = catmullRom(k0.m_target, k1.m_target, k2.m_target, k3.m_target, u);
        out_sample.m_fov_deg = std::clamp(k1.m_fov_deg + (k2.m_fov_deg - k1.m_fov_deg) * smooth_u, 15.0f, 120.0f);
        const VG_Real roll_deg = k1.m_roll_deg + (k2.m_roll_deg - k1.m_roll_deg) * smooth_u;
        out_sample.m_up = computeRolledUp(out_sample.m_position, out_sample.m_target, roll_deg);
        return true;
    }

private:
    static VG_Vec3 catmullRom(
        const VG_Vec3& p0,
        const VG_Vec3& p1,
        const VG_Vec3& p2,
        const VG_Vec3& p3,
        VG_Real t
    ) {
        const VG_Real t2 = t * t;
        const VG_Real t3 = t2 * t;
        return 0.5f * (
            (2.0f * p1) +
            (-p0 + p2) * t +
            (2.0f * p0 - 5.0f * p1 + 4.0f * p2 - p3) * t2 +
            (-p0 + 3.0f * p1 - 3.0f * p2 + p3) * t3
        );
    }

    static VG_Vec3 computeRolledUp(const VG_Vec3& pos, const VG_Vec3& target, VG_Real roll_deg) {
        VG_Vec3 fwd = target - pos;
        const VG_Real flen = glm::length(fwd);
        if (flen <= 1e-6f) {
            return VG_Vec3(0.0f, 1.0f, 0.0f);
        }
        fwd /= flen;
        const VG_Vec3 world_up = (std::abs(fwd.y) > 0.98f) ? VG_Vec3(0.0f, 0.0f, 1.0f) : VG_Vec3(0.0f, 1.0f, 0.0f);
        const VG_Vec3 right = glm::normalize(glm::cross(fwd, world_up));
        const VG_Vec3 base_up = glm::normalize(glm::cross(right, fwd));
        if (std::abs(roll_deg) < 1e-4f) {
            return base_up;
        }
        const VG_Real rad = glm::radians(roll_deg);
        return glm::normalize(base_up * std::cos(rad) + right * std::sin(rad));
    }

    static void fillFromKeyframe(const VG_CameraKeyframe& kf, VG_CameraSample& out_sample) {
        out_sample.m_position = kf.m_position;
        out_sample.m_target = kf.m_target;
        out_sample.m_fov_deg = std::clamp(kf.m_fov_deg, 15.0f, 120.0f);
        out_sample.m_up = computeRolledUp(kf.m_position, kf.m_target, kf.m_roll_deg);
    }
};

// Serialización ligera a JSON para guardar y reutilizar planos cinematográficos
inline bool vg_saveCameraTrackJson(const std::string& path, const VG_CameraTrack& track) {
    std::ofstream out(path);
    if (!out.is_open()) return false;
    out << "{\n  \"format\": \"vg_camera_track\",\n  \"version\": 1,\n  \"keyframes\": [\n";
    for (VG_Size i = 0; i < track.m_keyframes.size(); ++i) {
        const VG_CameraKeyframe& k = track.m_keyframes[i];
        char buf[256];
        std::snprintf(
            buf, sizeof(buf),
            "    {\"t\": %.4f, \"pos\": [%.4f, %.4f, %.4f], \"target\": [%.4f, %.4f, %.4f], \"fov\": %.3f, \"roll\": %.3f}%s\n",
            k.m_time_sec,
            k.m_position.x, k.m_position.y, k.m_position.z,
            k.m_target.x, k.m_target.y, k.m_target.z,
            k.m_fov_deg, k.m_roll_deg,
            (i + 1 < track.m_keyframes.size()) ? "," : ""
        );
        out << buf;
    }
    out << "  ]\n}\n";
    return out.good();
}

inline bool vg_loadCameraTrackJson(const std::string& path, VG_CameraTrack& out_track) {
    std::ifstream in(path);
    if (!in.is_open()) return false;
    std::ostringstream ss;
    ss << in.rdbuf();
    const std::string text = ss.str();

    out_track.clear();
    size_t pos = text.find("\"keyframes\"");
    if (pos == std::string::npos) return false;
    pos = text.find('[', pos);
    if (pos == std::string::npos) return false;

    while (true) {
        const size_t obj_start = text.find('{', pos);
        if (obj_start == std::string::npos) break;
        const size_t obj_end = text.find('}', obj_start);
        if (obj_end == std::string::npos) break;
        const std::string obj = text.substr(obj_start, obj_end - obj_start + 1);
        pos = obj_end + 1;

        VG_CameraKeyframe kf{};
        auto readScalar = [&](const char* key, VG_Real& dst) -> bool {
            const std::string pat = std::string("\"") + key + "\"";
            const size_t p = obj.find(pat);
            if (p == std::string::npos) return false;
            const size_t c = obj.find(':', p + pat.size());
            if (c == std::string::npos) return false;
            char* endp = nullptr;
            const float v = std::strtof(obj.c_str() + c + 1, &endp);
            if (endp == obj.c_str() + c + 1) return false;
            dst = v;
            return true;
        };
        auto readVec3 = [&](const char* key, VG_Vec3& dst) -> bool {
            const std::string pat = std::string("\"") + key + "\"";
            const size_t p = obj.find(pat);
            if (p == std::string::npos) return false;
            const size_t b = obj.find('[', p + pat.size());
            if (b == std::string::npos) return false;
            const char* cur = obj.c_str() + b + 1;
            float vals[3] = {0.0f, 0.0f, 0.0f};
            for (int k = 0; k < 3; ++k) {
                while (*cur == ' ' || *cur == ',' || *cur == '\t') ++cur;
                char* endp = nullptr;
                vals[k] = std::strtof(cur, &endp);
                if (endp == cur) return false;
                cur = endp;
            }
            dst = VG_Vec3(vals[0], vals[1], vals[2]);
            return true;
        };

        if (readScalar("t", kf.m_time_sec) &&
            readVec3("pos", kf.m_position) &&
            readVec3("target", kf.m_target)) {
            readScalar("fov", kf.m_fov_deg);
            readScalar("roll", kf.m_roll_deg);
            out_track.addKeyframe(kf);
        }
    }

    return !out_track.empty();
}

} // namespace vg
