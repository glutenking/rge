# Flujo de Trabajo y Aprendizajes Técnicos — motorvg

## 1. Flujo de Ramas Git (Obligatorio)
Todo nuevo *feature*, corrección o actualización de documentación debe desarrollarse en su propia rama antes de fusionarse en `main`:

```powershell
# Crear rama para un nuevo feature
git checkout main
git checkout -b feat/nombre-del-feature

# Al validar compilación y pruebas visuales
git add .
git commit -m "feat: descripción breve"
git checkout main
git merge --no-ff feat/nombre-del-feature
```

Convención de nombres de rama:
- `feat/<descripcion>` — Nuevas funcionalidades o hitos (`feat/hito2-volume-constraint`).
- `fix/<descripcion>` — Correcciones de bugs (`fix/stress-heatmap-strain`).
- `docs/<descripcion>` — Cambios en documentación (`docs/ai-workflow`).

## 2. Entorno de Compilación (Windows)
- **Compilador:** MSVC 19.52 (Visual Studio 18 2026) con CMake 4.5+.
- **Dependencias (`FetchContent`):**
  - `glm` (`1.0.1`) — Enlazada `PUBLIC` a `vg_engine`.
  - `raylib` (`5.5`) — Enlazada `PRIVATE` únicamente a `vg_sandbox`.
- **Comandos:**
  ```powershell
  cmake -B build
  cmake --build build
  .\build\Debug\vg_sandbox.exe
  ```
- **Nota sobre warnings:** `add_compile_options(/W4)` en `CMakeLists.txt` es global y genera warnings `C4244`/`C4100` en archivos C internos de Raylib (`stb_vorbis.c`, `raudio.c`, `rcore.c`). Conviene moverlo a `target_compile_options` solo para `vg_engine` y `vg_sandbox` en una tarea de limpieza.

## 3. Aprendizajes XPBD
- **Mapa de calor de tensión:** No usar `|lambda|` sin escalar para colorear aristas, ya que con `substeps = 8` (`h = 1/480 s`) el término $\tilde{\alpha} = \alpha / h^2$ hace que `lambda` sea muy pequeño y apenas se vea cambio de color. Usar **deformación relativa (*strain*)** `|dist - rest_length| / rest_length`, que es independiente de `compliance` y `substeps`.
- **Fricción por substep:** Aplicar `dx *= (1 - friction)` con un valor alto como `0.5f` en cada substep elimina el 99.6% de la velocidad horizontal en un solo frame (`(1 - 0.5)^8 ≈ 0.004`). Usar valores mucho menores (`0.02f`–`0.05f`) para que las esferas y cuerpos blandos se deslicen de forma natural.
- **Sincronización en `VG_JobSystem`:** Proteger siempre `m_generation`, `m_current_fn`, `m_count`, `m_chunk` y `m_active_workers` con `m_mutex` y esperar con `m_done_cv`. Sin mutex, el despacho repetido por color en escenas grandes (`>= 128` restricciones) produce condiciones de carrera y deadlock.
- **Benchmark estrés 11.5K (`16x16x16` = 4.096 partículas, 11.520 restricciones, Release, RTX 4060):**
  - Con `solveSphereCollisions()` activo (1 hilo, 27 celdas × 8 substeps): `~60–70 ms` (`2 FPS`).
  - Con `solveSphereCollisions()` paralelo (Jacobi + `VG_JobSystem`): **`~10–20 ms`** (~**4x–6x mejora** sin deadlocks).
  - Con `solveSphereCollisions()` desactivado (`[C]`): **`~5 ms` (`110 FPS`)** — ~`0.6 ms` por substep para 11.520 restricciones paralelas.
- **Contacto multi-esquina en cuerpos rígidos (`VG_RigidBodySystem`):** Resolver las 8 esquinas de una caja en orden fijo Gauss-Seidel inclina ligeramente la orientación en la primera esquina (`0`), desplazando horizontalmente las esquinas posteriores (`+X/+Z`) y provocando una deriva constante (~`5 mm/s`) aunque `vel_xz = 0`. Acumular los contactos normales y la fricción generalizada de Coulomb (`r × t` + cono `mu_s * lambda_n`) de forma **simétrica estilo Jacobi** sobre todas las esquinas apoyadas, combinado con umbral de **Sleep** (`m_is_sleeping`), elimina el sesgo direccional y clava las cajas en reposo.
- **Depuración visual integrada (`VG_CaptureRecorder`):** En `vg_sandbox`, `[F9]` graba 4 s (o `[Shift+F9]` 10 s) en RAM sin frenar los FPS y exporta `captures/session_NNN/frame_*.png` + `telemetry.csv`; `[F10]` toma una captura instantánea. En `vg_editor`, los controles viven en la barra superior (`Rec 4s [F9]`, `Rec 10s`, `Captura [F10]` e indicador `[REC]`) sin overlay sobre el panel derecho.

## 4. Comportamiento y Convenciones de `vg_editor` (Clysm Physics Studio)
- **Layout & UI (Dear ImGui docking + rlImGui):**
  - El panel *Inspector* usa `ImGui::PushItemWidth(-FLT_MIN)` con etiquetas encima de cada control y `ImGui::TextWrapped(...)` para evitar textos cortados a cualquier ancho.
  - La selección en el *Viewport* se resalta con un contorno de caja ajustado y hacer clic izquierdo en el vacío deselecciona la entidad.
- **Gizmos 3D (`ImGuizmo`):**
  - En CMake (`FetchContent`), `ImGuizmo.cpp` e `ImGuizmo.h` se encuentran en `${imguizmo_SOURCE_DIR}/src`.
  - Atajos sin clic derecho: **`W`** (Mover), **`E`** (Rotar), **`R`** (Escalar); **`Shift+R`** reinicia la escena.
  - Para **soft-bodies**, aplicar siempre **`delta_mat`** (6.º parámetro de `ImGuizmo::Manipulate`) en lugar de la escala absoluta acumulada, acotar `d_scale` y recalcular `m_rest_length_m` y `m_rest_volume_m3` para evitar explosiones exponenciales.
- **Play Mode Snapshot (`[EDIT]` / `[PLAY]`):**
  - El editor arranca en modo **`[EDIT]`** para colocar y ajustar entidades antes de simular.
  - Al pulsar **`Play`** (`Space`) desde `[EDIT]`, se guarda automáticamente un snapshot en RAM (`VG_Scene`, `VG_ParticleSystem`, `VG_RigidBodySystem` y restricciones XPBD).
  - **`Stop/Restore`** detiene la simulación y restaura exactamente el estado previo a `Play`.
- **Spawn no solapado:** Los botones **`+ Rigid Box`** y **`+ Soft Cube`** usan búsqueda en espiral (`findSpawnPosition`) para evitar que entidades consecutivas nazcan unas dentro de otras.
- **Formato `.jton` (Animaciones para Clysm):**
  - Estructuralmente es JSON estándar, con extensión `.jton` para filtrar clips de animación física al instante.
  - `Export .jton (Clysm)` guarda con numeración automática en `exports/clysm_anim_NNN.jton` (incluyendo transforms rígidos y caché de vértices de *soft-bodies*); `Import .jton...` lista los archivos disponibles en `exports/`.
