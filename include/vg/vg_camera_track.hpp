#pragma once

#include "vg/vg_skeleton.hpp"
#include "vg/vg_types.hpp"

#include <algorithm>
#include <cctype>
#include <cerrno>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <limits>
#include <locale>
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
// Evalúa posición y objetivo con spline Hermite/Catmull-Rom no uniforme (sin sobre-disparo) y cero allocs.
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

    // Inserta un keyframe ordenado por tiempo (reemplaza el más cercano a < 0.02 s y reordena siempre).
    void addKeyframe(const VG_CameraKeyframe& kf) {
        if (!std::isfinite(kf.m_time_sec) ||
            !std::isfinite(kf.m_position.x) || !std::isfinite(kf.m_position.y) || !std::isfinite(kf.m_position.z) ||
            !std::isfinite(kf.m_target.x) || !std::isfinite(kf.m_target.y) || !std::isfinite(kf.m_target.z) ||
            !std::isfinite(kf.m_fov_deg) || !std::isfinite(kf.m_roll_deg)) {
            return;
        }

        VG_SignedIndex replace_idx = -1;
        VG_Real best_dt = 0.02f;
        for (VG_Size i = 0; i < m_keyframes.size(); ++i) {
            const VG_Real dt = std::abs(m_keyframes[i].m_time_sec - kf.m_time_sec);
            if (dt < best_dt) {
                best_dt = dt;
                replace_idx = static_cast<VG_SignedIndex>(i);
            }
        }
        if (replace_idx >= 0) {
            m_keyframes[static_cast<VG_Size>(replace_idx)] = kf;
        } else {
            m_keyframes.push_back(kf);
        }
        sortKeyframes();
    }

    void sortKeyframes() {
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
        if (m_keyframes.empty() || !std::isfinite(time_sec)) return false;

        if (m_keyframes.size() == 1 || time_sec <= m_keyframes.front().m_time_sec) {
            fillFromKeyframe(m_keyframes.front(), out_sample);
            return true;
        }
        if (time_sec >= m_keyframes.back().m_time_sec) {
            fillFromKeyframe(m_keyframes.back(), out_sample);
            return true;
        }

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

        const VG_Real dt1 = std::max(1e-5f, k2.m_time_sec - k1.m_time_sec);
        const VG_Real u = std::clamp((time_sec - k1.m_time_sec) / dt1, 0.0f, 1.0f);
        const VG_Real smooth_u = u * u * (3.0f - 2.0f * u);

        out_sample.m_position = nonUniformHermite(
            k0.m_position, k0.m_time_sec,
            k1.m_position, k1.m_time_sec,
            k2.m_position, k2.m_time_sec,
            k3.m_position, k3.m_time_sec,
            u
        );
        out_sample.m_target = nonUniformHermite(
            k0.m_target, k0.m_time_sec,
            k1.m_target, k1.m_time_sec,
            k2.m_target, k2.m_time_sec,
            k3.m_target, k3.m_time_sec,
            u
        );
        out_sample.m_fov_deg = std::clamp(k1.m_fov_deg + (k2.m_fov_deg - k1.m_fov_deg) * smooth_u, 15.0f, 120.0f);
        const VG_Real roll_deg = k1.m_roll_deg + (k2.m_roll_deg - k1.m_roll_deg) * smooth_u;
        out_sample.m_up = computeRolledUp(out_sample.m_position, out_sample.m_target, roll_deg);
        return true;
    }

private:
    // Interpolación cúbica Hermite con tangentes ponderadas en tiempo (continuidad C1 sin sobre-disparo)
    static VG_Vec3 nonUniformHermite(
        const VG_Vec3& p0, VG_Real t0,
        const VG_Vec3& p1, VG_Real t1,
        const VG_Vec3& p2, VG_Real t2,
        const VG_Vec3& p3, VG_Real t3,
        VG_Real u
    ) {
        const VG_Real dt1 = std::max(1e-5f, t2 - t1);
        const VG_Vec3 v12 = (p2 - p1) / dt1;

        const VG_Vec3 vel1 = (t1 - t0 > 1e-5f)
            ? (0.5f * ((p1 - p0) / (t1 - t0) + v12))
            : v12;
        const VG_Vec3 vel2 = (t3 - t2 > 1e-5f)
            ? (0.5f * (v12 + (p3 - p2) / (t3 - t2)))
            : v12;

        // Acotar magnitud de tangentes para eliminar oscilación entre tramos largos y cortos
        const VG_Real max_vel = glm::length(v12) * 2.0f + 1e-4f;
        const VG_Vec3 m1 = (glm::length(vel1) > max_vel ? (glm::normalize(vel1) * max_vel) : vel1) * dt1;
        const VG_Vec3 m2 = (glm::length(vel2) > max_vel ? (glm::normalize(vel2) * max_vel) : vel2) * dt1;

        const VG_Real u2 = u * u;
        const VG_Real u3 = u2 * u;
        const VG_Real h00 =  2.0f * u3 - 3.0f * u2 + 1.0f;
        const VG_Real h10 =         u3 - 2.0f * u2 + u;
        const VG_Real h01 = -2.0f * u3 + 3.0f * u2;
        const VG_Real h11 =         u3 -        u2;
        return h00 * p1 + h10 * m1 + h01 * p2 + h11 * m2;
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

// Serialización ligera a JSON sin truncamiento de buffer y locale-independent
inline bool vg_saveCameraTrackJson(const std::string& path, const VG_CameraTrack& track) {
    std::ofstream out(path);
    if (!out.is_open()) return false;
    out.imbue(std::locale::classic());
    out << std::setprecision(7);

    auto sF = [](VG_Real v) -> VG_Real { return std::isfinite(v) ? v : 0.0f; };

    out << "{\n  \"format\": \"vg_camera_track\",\n  \"version\": 1,\n  \"keyframes\": [\n";
    for (VG_Size i = 0; i < track.m_keyframes.size(); ++i) {
        const VG_CameraKeyframe& k = track.m_keyframes[i];
        out << "    {\"t\": " << sF(k.m_time_sec)
            << ", \"pos\": [" << sF(k.m_position.x) << ", " << sF(k.m_position.y) << ", " << sF(k.m_position.z) << "]"
            << ", \"target\": [" << sF(k.m_target.x) << ", " << sF(k.m_target.y) << ", " << sF(k.m_target.z) << "]"
            << ", \"fov\": " << sF(k.m_fov_deg)
            << ", \"roll\": " << sF(k.m_roll_deg) << "}"
            << ((i + 1 < track.m_keyframes.size()) ? "," : "") << "\n";
    }
    out << "  ]\n}\n";
    return out.good();
}

// Carga segura (acepta arrays multilínea, pistas 60 FPS sin deduplicación UI, pistas vacías válidas y rechaza NaN)
inline bool vg_loadCameraTrackJson(const std::string& path, VG_CameraTrack& out_track) {
    std::ifstream in(path);
    if (!in.is_open()) return false;
    std::ostringstream ss;
    ss << in.rdbuf();
    const std::string text = ss.str();

    std::string kf_sec;
    if (!detail::skel_io::extractArraySection(text, "keyframes", kf_sec)) {
        return false;
    }

    VG_CameraTrack tmp;
    detail::skel_io::forEachObjectInArray(kf_sec, [&](const std::string& obj) {
        VG_CameraKeyframe kf{};
        if (detail::skel_io::findTopLevelKeyColon(obj, "t") == std::string::npos ||
            detail::skel_io::findTopLevelKeyColon(obj, "pos") == std::string::npos ||
            detail::skel_io::findTopLevelKeyColon(obj, "target") == std::string::npos) {
            return;
        }
        kf.m_time_sec = detail::skel_io::extractFloat(obj, "t", std::numeric_limits<VG_Real>::quiet_NaN());
        if (!std::isfinite(kf.m_time_sec)) return;
        kf.m_position = detail::skel_io::extractVec3(obj, "pos", VG_Vec3(0.0f));
        kf.m_target = detail::skel_io::extractVec3(obj, "target", VG_Vec3(0.0f));
        kf.m_fov_deg = std::clamp(detail::skel_io::extractFloat(obj, "fov", 45.0f), 15.0f, 120.0f);
        kf.m_roll_deg = detail::skel_io::extractFloat(obj, "roll", 0.0f);
        // Preservar todos los keyframes (incluso >50 FPS) sin aplicar el umbral de dedup de UI
        tmp.m_keyframes.push_back(kf);
    });

    tmp.sortKeyframes();
    out_track = std::move(tmp);
    return true;
}

} // namespace vg
