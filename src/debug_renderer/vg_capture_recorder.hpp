#pragma once

#include "vg/vg_particle_system.hpp"
#include "vg/vg_rigid_body.hpp"
#include "vg/vg_types.hpp"

#include <raylib.h>
#include <rlgl.h>

#include <algorithm>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

namespace vg {

// Grabador integrado de sesiones de depuración visual (ráfaga PNG en RAM + telemetría CSV).
// Mantiene cero escritura a disco durante la grabación para no alterar los FPS ni la física.
class VG_CaptureRecorder {
public:
    ~VG_CaptureRecorder() {
        clearBufferedFrames();
    }

    bool isRecording() const {
        return m_is_recording;
    }

    void toggleSession(VG_Real duration_sec = 4.0f, VG_Real sample_fps = 10.0f) {
        if (m_is_recording) {
            stopAndExport();
            return;
        }

        clearBufferedFrames();
        m_csv_lines.clear();
        m_duration_sec = duration_sec;
        m_sample_interval_sec = (sample_fps > 0.5f) ? (1.0f / sample_fps) : 0.1f;
        m_elapsed_sec = 0.0f;
        m_sample_accum_sec = m_sample_interval_sec; // Capturar frame 0 de inmediato
        m_is_recording = true;
        m_status_msg.clear();

        const VG_Size expected_frames = static_cast<VG_Size>(duration_sec * sample_fps) + 4;
        m_frames.reserve(expected_frames);
        m_frame_times.reserve(expected_frames);
        m_csv_lines.reserve(1024);
        m_csv_lines.emplace_back(
            "time_sec,physics_step,kind,index,pos_x,pos_y,pos_z,vel_x,vel_y,vel_z,omega_x,omega_y,omega_z"
        );
    }

    void captureSingleShot() {
        namespace fs = std::filesystem;
        fs::create_directories("captures");

        const int32_t shot_id = nextAvailableIndex("captures", "shot_", ".png");
        char filename[128];
        std::snprintf(filename, sizeof(filename), "captures/shot_%03d.png", shot_id);

        rlDrawRenderBatchActive();
        Image img = LoadImageFromScreen();
        const bool ok = ExportImage(img, filename);
        UnloadImage(img);

        if (ok) {
            m_status_msg = std::string("Foto guardada: ") + filename;
            m_status_timer_sec = 4.0f;
        }
    }

    void recordPhysicsStep(
        uint64_t physics_step,
        int scene_mode,
        const VG_ParticleSystem& particles,
        const VG_RigidBodySystem& rigid_bodies
    ) {
        if (!m_is_recording) {
            return;
        }

        char row[256];
        if (scene_mode == 5) {
            for (VG_Size i = 0; i < rigid_bodies.size(); ++i) {
                const VG_Vec3& p = rigid_bodies.m_positions[i];
                const VG_Vec3& v = rigid_bodies.m_linear_velocities[i];
                const VG_Vec3& w = rigid_bodies.m_angular_velocities[i];
                std::snprintf(
                    row,
                    sizeof(row),
                    "%.4f,%llu,rigid,%zu,%.7f,%.7f,%.7f,%.7f,%.7f,%.7f,%.7f,%.7f,%.7f",
                    m_elapsed_sec,
                    static_cast<unsigned long long>(physics_step),
                    i,
                    p.x, p.y, p.z,
                    v.x, v.y, v.z,
                    w.x, w.y, w.z
                );
                m_csv_lines.emplace_back(row);
            }
        } else {
            const VG_Size limit = std::min<VG_Size>(particles.size(), 16);
            for (VG_Size i = 0; i < limit; ++i) {
                const VG_Vec3& p = particles.m_positions[i];
                const VG_Vec3& v = particles.m_velocities[i];
                std::snprintf(
                    row,
                    sizeof(row),
                    "%.4f,%llu,particle,%zu,%.7f,%.7f,%.7f,%.7f,%.7f,%.7f,0.0,0.0,0.0",
                    m_elapsed_sec,
                    static_cast<unsigned long long>(physics_step),
                    i,
                    p.x, p.y, p.z,
                    v.x, v.y, v.z
                );
                m_csv_lines.emplace_back(row);
            }
        }
    }

    // Llamar justo después de dibujar la escena/HUD principal y antes de EndDrawing().
    void updateAndCaptureFrame(VG_Real frame_dt_sec) {
        if (m_status_timer_sec > 0.0f) {
            m_status_timer_sec = std::max(0.0f, m_status_timer_sec - frame_dt_sec);
        }

        if (!m_is_recording) {
            return;
        }

        m_elapsed_sec += frame_dt_sec;
        m_sample_accum_sec += frame_dt_sec;

        if (m_sample_accum_sec >= m_sample_interval_sec) {
            m_sample_accum_sec -= m_sample_interval_sec;
            rlDrawRenderBatchActive();
            m_frames.push_back(LoadImageFromScreen());
            m_frame_times.push_back(m_elapsed_sec);
        }

        if (m_elapsed_sec >= m_duration_sec) {
            stopAndExport();
        }
    }

    void drawOverlay(int32_t window_width) const {
        const int32_t box_w = 360;
        const int32_t box_x = window_width - box_w - 14;
        const int32_t box_y = 12;

        DrawRectangle(box_x, box_y, box_w, 34, {16, 18, 24, 200});

        if (m_is_recording) {
            const bool blink = (static_cast<int>(GetTime() * 4.0) % 2) == 0;
            if (blink) {
                DrawCircle(box_x + 16, box_y + 17, 6.0f, RED);
            }
            char rec_text[128];
            std::snprintf(
                rec_text,
                sizeof(rec_text),
                "REC %.1f / %.1fs (%zu PNG) [F9] Parar",
                m_elapsed_sec,
                m_duration_sec,
                m_frames.size()
            );
            DrawText(rec_text, box_x + 30, box_y + 9, 16, {255, 110, 110, 255});
        } else {
            DrawText("[F9] 4s | [Shift+F9] 10s | [F10] Foto", box_x + 14, box_y + 9, 16, LIGHTGRAY);
        }

        if (m_status_timer_sec > 0.0f && !m_status_msg.empty()) {
            DrawRectangle(box_x - 70, box_y + 40, box_w + 70, 28, {20, 55, 32, 220});
            DrawText(m_status_msg.c_str(), box_x - 60, box_y + 46, 15, {140, 245, 165, 255});
        }
    }

private:
    static int32_t nextAvailableIndex(const char* dir, const char* prefix, const char* suffix) {
        namespace fs = std::filesystem;
        for (int32_t idx = 1; idx < 10000; ++idx) {
            char candidate[160];
            std::snprintf(candidate, sizeof(candidate), "%s/%s%03d%s", dir, prefix, idx, suffix);
            if (!fs::exists(candidate)) {
                return idx;
            }
        }
        return 9999;
    }

    void stopAndExport() {
        namespace fs = std::filesystem;
        m_is_recording = false;

        fs::create_directories("captures");
        const int32_t session_id = nextAvailableIndex("captures", "session_", "");

        char session_dir[128];
        std::snprintf(session_dir, sizeof(session_dir), "captures/session_%03d", session_id);
        fs::create_directories(session_dir);

        for (VG_Size i = 0; i < m_frames.size(); ++i) {
            char frame_path[192];
            std::snprintf(
                frame_path,
                sizeof(frame_path),
                "%s/frame_%03zu.png",
                session_dir,
                i
            );
            ExportImage(m_frames[i], frame_path);
        }

        // Guardar índice de tiempos de cada PNG + telemetría física completa
        {
            std::ofstream frames_csv(std::string(session_dir) + "/frames.csv");
            frames_csv << "frame_idx,time_sec\n";
            for (VG_Size i = 0; i < m_frame_times.size(); ++i) {
                char line[64];
                std::snprintf(line, sizeof(line), "%zu,%.4f\n", i, m_frame_times[i]);
                frames_csv << line;
            }
        }
        {
            std::ofstream telemetry_csv(std::string(session_dir) + "/telemetry.csv");
            for (const std::string& line : m_csv_lines) {
                telemetry_csv << line << '\n';
            }
        }

        const VG_Size saved_count = m_frames.size();
        clearBufferedFrames();
        m_csv_lines.clear();

        char msg[192];
        std::snprintf(
            msg,
            sizeof(msg),
            "Guardado: %s (%zu PNG + telemetry.csv)",
            session_dir,
            saved_count
        );
        m_status_msg = msg;
        m_status_timer_sec = 6.0f;
    }

    void clearBufferedFrames() {
        for (Image& img : m_frames) {
            UnloadImage(img);
        }
        m_frames.clear();
        m_frame_times.clear();
    }

    bool m_is_recording = false;
    VG_Real m_duration_sec = 4.0f;
    VG_Real m_sample_interval_sec = 0.1f;
    VG_Real m_elapsed_sec = 0.0f;
    VG_Real m_sample_accum_sec = 0.0f;

    std::vector<Image> m_frames;
    std::vector<VG_Real> m_frame_times;
    std::vector<std::string> m_csv_lines;

    std::string m_status_msg;
    VG_Real m_status_timer_sec = 0.0f;
};

} // namespace vg
