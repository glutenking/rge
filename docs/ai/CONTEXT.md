# motorvg — Contexto del Proyecto

> **Propósito de este archivo:** Referencia ultra-compacta para asistentes de IA (Antigravity). Leer antes de generar código para mantener coherencia arquitectónica y minimizar el consumo de tokens.

## Visión
Motor de videojuegos en **C++20** con enfoque **physics-first** inspirado en arquitecturas tipo **RAGE (Rockstar) + Euphoria**: físicas e interacciones biomecánicas hiperrealistas (esqueleto, ligamentos, musculatura activa, tejidos blandos y entornos) combinadas con un renderizador PBR en tiempo real desacoplado del núcleo físico. Prioridad absoluta al rendimiento en CPU/PC modestos mediante **Diseño Orientado a Datos (DOD)** y **XPBD**.

**Uso práctico actual:** estudio de diseño de niveles/escenas, simulación biomecánica, iluminación profunda y generación/exportación de animaciones hiperrealistas para el juego **Clysm**, evolucionando de forma incremental hacia un motor completo capaz de correr videojuegos como base.

## Stack Tecnológico
- **Lenguaje:** C++20 (sin excepciones ni RTTI en el núcleo físico).
- **Build System:** CMake (3.20+).
- **Física:** **XPBD** (Extended Position Based Dynamics) unificado para partículas, restricciones de distancia/volumen (soft-body) y cuerpos rígidos.
- **Matemáticas:** `GLM` (o implementación propia SIMD-friendly en el futuro).
- **Render / Editor:** **Raylib + Dear ImGui (docking) + rlImGui** enfocado en *Debug Rendering* (nodos, vigas, vectores de fuerza, mapas de calor de tensión) y edición visual estilo Unity.

## Separación de Targets (Obligatoria)
- **`vg_engine`** *(librería estática)*: núcleo físico puro en C++20 (XPBD, cuerpos rígidos, colisiones, entidades y cargador `.obj`). **Prohibido** depender de Raylib, Dear ImGui o cualquier librería gráfica/de ventana.
- **`vg_editor`** *(ejecutable)*: editor visual estilo Unity basado en **Raylib + Dear ImGui (docking)** con *Viewport 3D* embebido en un `RenderTexture`, *Hierarchy*, *Inspector*, *Assets* y *Timeline* para Clysm.
- **`vg_sandbox`** *(ejecutable ligero)*: banco de pruebas rápido de escenas físicas (`[1]`–`[6]`).
- **`vg_unit_tests`** *(ejecutable headless)*: suite de tests automáticos ejecutables vía `ctest`.

## Reglas Estrictas de Código
1. **Separación de Núcleo:** El módulo `core_physics` **NO** puede depender de ninguna librería gráfica ni de ventana. Debe compilar como librería estática pura.
2. **Data-Oriented Design (SoA):** Usar *Structure of Arrays* (`std::vector<Vec3> positions`, `std::vector<float> inv_masses`, etc.) en lugar de *Array of Structures* (`struct Particle { ... }`) para maximizar la caché de la CPU.
3. **Fixed Timestep:** La física corre con un $\Delta t$ fijo y *substeps* (ej. $dt = 1/60$ s, $substeps = 8 \implies h = dt / substeps$). Prohibido acoplar física a los FPS de render.
4. **Cero asignaciones dinámicas en el bucle:** Prohibido usar `new`, `malloc`, o `push_back` dentro de `step()`. Pre-alocar toda la memoria al inicializar o al crear cuerpos.
5. **Nomenclatura:** `PascalCase` para tipos/structs, `camelCase` para funciones/métodos, `snake_case` para variables locales y miembros (`m_snake_case` opcional).

## Estructura de Directorios Objetivo
```text
motorvg/
├── CMakeLists.txt
├── AGENTS.md
├── docs/ai/               # CONTEXT, ARCHITECTURE, ROADMAP, WORKFLOW
├── include/vg/            # API pública de vg_engine (puro C++20 + GLM)
├── src/
│   ├── core/              # Núcleo base de vg_engine
│   ├── physics/           # Solver XPBD, colisiones y cuerpos rígidos
│   ├── debug_renderer/    # Renderizador ligero Raylib y captura visual
│   ├── editor/            # vg_editor (Raylib + Dear ImGui docking)
│   └── main.cpp           # Punto de entrada de vg_sandbox
└── tests/                 # Tests unitarios headless (ctest)
```