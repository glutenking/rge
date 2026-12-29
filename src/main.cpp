#include "vg/vg_types.hpp"

#include <raylib.h>

#include <algorithm>
#include <cstdio>

int main() {
    constexpr int32_t window_width = 1280;
    constexpr int32_t window_height = 720;

    InitWindow(window_width, window_height, "motorvg — Sandbox (Hito 0)");
    SetTargetFPS(120);

    Camera3D camera{};
    camera.position = {4.0f, 3.0f, 6.0f};
    camera.target = {0.0f, 0.5f, 0.0f};
    camera.up = {0.0f, 1.0f, 0.0f};
    camera.fovy = 45.0f;
    camera.projection = CAMERA_PERSPECTIVE;

    const vg::VG_Real fixed_dt_sec = vg::VG_DEFAULT_FIXED_DT_SEC;
    const vg::VG_Index substeps = vg::VG_DEFAULT_SUBSTEPS;
    const vg::VG_Real substep_dt_sec = fixed_dt_sec / static_cast<vg::VG_Real>(substeps);

    vg::VG_Real accumulator_sec = 0.0f;
    uint64_t physics_steps = 0;

    while (!WindowShouldClose()) {
        // Clamp para evitar spiral of death al depurar o mover la ventana
        const vg::VG_Real frame_dt_sec = std::min(GetFrameTime(), 0.25f);
        accumulator_sec += frame_dt_sec;

        while (accumulator_sec >= fixed_dt_sec) {
            // Hito 1: aquí irá world.step(fixed_dt_sec, substeps)
            accumulator_sec -= fixed_dt_sec;
            ++physics_steps;
        }

        BeginDrawing();
        ClearBackground({24, 26, 32, 255});

        BeginMode3D(camera);
        DrawGrid(10, 1.0f);
        DrawLine3D({0.0f, 0.0f, 0.0f}, {1.0f, 0.0f, 0.0f}, RED);
        DrawLine3D({0.0f, 0.0f, 0.0f}, {0.0f, 1.0f, 0.0f}, GREEN);
        DrawLine3D({0.0f, 0.0f, 0.0f}, {0.0f, 0.0f, 1.0f}, BLUE);
        EndMode3D();

        char hud[256];
        std::snprintf(
            hud,
            sizeof(hud),
            "Hito 0 | Fixed dt: %.4f s | Substeps: %u (h = %.5f s) | Steps: %llu",
            fixed_dt_sec,
            substeps,
            substep_dt_sec,
            static_cast<unsigned long long>(physics_steps)
        );
        DrawText(hud, 16, 16, 18, RAYWHITE);
        DrawFPS(16, 42);

        EndDrawing();
    }

    CloseWindow();
    return 0;
}
