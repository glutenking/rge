# motorvg — Contexto del Proyecto

> **Propósito de este archivo:** Referencia ultra-compacta para asistentes de IA (Antigravity). Leer antes de generar código para mantener coherencia arquitectónica y minimizar el consumo de tokens.

## Visión
Motor de videojuegos en **C++20** con enfoque **physics-first** inspirado en arquitecturas tipo **RAGE (Rockstar) + Euphoria**: físicas e interacciones biomecánicas hiperrealistas (esqueleto, ligamentos, musculatura activa, tejidos blandos y entornos) combinadas con un renderizador PBR en tiempo real desacoplado del núcleo físico. Prioridad absoluta al rendimiento en CPU/PC modestos mediante **Diseño Orientado a Datos (DOD)** y **XPBD**.

**Uso práctico actual:** estudio de diseño de niveles/escenas, simulación biomecánica, iluminación profunda y generación/exportación de animaciones hiperrealistas para el juego **Clysm**, evolucionando de forma incremental hacia un motor completo capaz de correr videojuegos como base.

## Stack Tecnológico
- **Lenguaje:** C++20 (sin excepciones ni RTTI en el núcleo físico).
- **Build System:** CMake (3.20+).
- **Física y Biomecánica:** **XPBD** unificado para partículas, soft-bodies, cuerpos rígidos (OBB SAT + Split-Impulse + Sleep), colisión de niveles estáticos **BVH**, articulaciones anatómicas (`Hinge`/`ConeTwist`), ligamentos, tendones, músculos contráctiles activos, tejido blando (`VG_FleshLayer`) y **Active Ragdoll** estilo Euphoria.
- **Matemáticas:** `GLM` (alias `VG_Vec2/3/4`, `VG_Quat`, `VG_Mat4`).
- **Render / Editor:** **Raylib + Dear ImGui (docking) + rlImGui + ImGuizmo** con módulo PBR desacoplado (`src/renderer/vg_pbr_renderer.hpp`: Cook-Torrance GGX, Normal Maps TBN, Metallic-Roughness/AO, Subsurface Scattering, 16-tap Poisson PCF Soft Shadows 2048×2048, IBL hemisférico y ACES).

## Separación de Targets (Obligatoria)
- **`vg_engine`** *(librería estática)*: núcleo físico y biomecánico puro en C++20 (XPBD, cuerpos rígidos, colisiones, BVH de niveles, biomecánica, Active Ragdoll en `vg_active_ragdoll.hpp` con *Arm Reach*, *Hit Reactions* direccionales y *Reach-for-Ground*, pistas de cámara, cámara *spring-arm* BVH/OBB `vg_spring_arm.hpp`, eventos de Timeline, volúmenes trigger `vg_trigger_volume.hpp`, agarre/lanzamiento físico `vg_object_grabber.hpp`, serialización integral de escena `vg_scene_io.hpp`, cargadores `.obj`/`.glb` con *Armature*, materiales PBR y animaciones, y exportador binario `.glb` animado + `.jton` v2). **Prohibido** depender de Raylib, Dear ImGui o cualquier librería gráfica/de ventana.
- **`vg_editor`** *(ejecutable)*: estudio visual estilo Unity/RAGE basado en **Raylib + Dear ImGui (docking)** con *Viewport 3D* PBR embebido en `RenderTexture`, *Hierarchy*, *Inspector*, *Assets*, *Timeline* cinematográfico (exportación `.glb` animado, `.jton` v2 biomecánico, CSV y secuencias PNG HQ) y showcase de Humano Anatómico 3D.
- **`vg_sandbox`** *(ejecutable ligero)*: banco de pruebas rápido de escenas físicas (`[1]`–`[6]`).
- **`vg_unit_tests`** *(ejecutable headless)*: suite de tests automáticos ejecutables vía `ctest` (64/64 tests activos).

## Reglas Estrictas de Código
1. **Separación de Núcleo:** El módulo `core_physics` / `vg_engine` **NO** puede depender de ninguna librería gráfica ni de ventana. Debe compilar como librería estática pura.
2. **Data-Oriented Design (SoA):** Usar *Structure of Arrays* (`std::vector<Vec3> positions`, `std::vector<float> inv_masses`, etc.) en lugar de *Array of Structures* (`struct Particle { ... }`) para maximizar la caché de la CPU.
3. **Fixed Timestep:** La física corre con un $\Delta t$ fijo y *substeps* (ej. $dt = 1/60$ s, $substeps = 8 \implies h = dt / substeps$). Prohibido acoplar física a los FPS de render.
4. **Cero asignaciones dinámicas en el bucle:** Prohibido usar `new`, `malloc`, o `push_back` dentro de `step()` o `solve()`. Pre-alocar toda la memoria al inicializar o al crear cuerpos.
5. **Nomenclatura:** `VG_PascalCase` para tipos/structs, `vg_camelCase`/`camelCase` para funciones/métodos, `m_snake_case` para miembros y `snake_case` para variables locales.

## Estructura de Directorios Actual
```text
motorvg/
├── CMakeLists.txt
├── AGENTS.md
├── assets/                # Escenas, vehículos, niveles .glb y anatomical_human.glb
├── docs/ai/               # CONTEXT, ARCHITECTURE, ROADMAP, WORKFLOW
├── include/vg/            # API pública de vg_engine (puro C++20 + GLM)
├── src/
│   ├── core/              # Núcleo base de vg_engine
│   ├── physics/           # Solver XPBD, colisiones y cuerpos rígidos
│   ├── renderer/          # Renderizador PBR + Normal Maps + SSS + Shadow Mapping
│   ├── debug_renderer/    # Renderizado de depuración Raylib y captura visual
│   ├── editor/            # vg_editor (Raylib + Dear ImGui docking + ImGuizmo)
│   └── main.cpp           # Punto de entrada de vg_sandbox
└── tests/                 # Tests unitarios headless (64/64 ctest)
```