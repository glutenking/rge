# Hoja de Ruta — motorvg

Guía incremental para construir el motor desde cero. Cada hito debe compilar y verificarse visualmente antes de pasar al siguiente.

## Hito 0: Cimientos y Entorno (Completado)
- [x] Configurar proyecto CMake con C++20.
- [x] Separar `core_physics` (librería estática) de `app` (ejecutable).
- [x] Integrar `GLM` (matemáticas) y una librería ligera de ventana/debug (Raylib).
- [x] Validar el bucle de *Fixed Timestep* en pantalla.

## Hito 1: Núcleo XPBD Básico (Partículas y Resortes) (Completado)
- [x] Implementar `ParticleSystem` con arquitectura SoA.
- [x] Implementar gravedad e integración con *substeps*.
- [x] Añadir plano de suelo infinito ($y = 0$) con colisión y fricción básica.
- [x] Implementar `DistanceConstraint` con `compliance` (XPBD real).
- [x] **Prueba de validación:** Simular una cadena/cuerda y un cubo deformable (8 vértices conectados por vigas y diagonales) cayendo y rebotando.

## Hito 2: Soft-Body 3D Real (Tetraedros) (Completado)
- [x] Implementar `VolumeConstraint` para evitar que los cuerpos blandos colapsen (se aplasten como papel).
- [x] Cargar una malla 3D simple (un cubo tetraédrico).
- [x] Añadir visualización de mapa de calor de tensión en las aristas (verde = reposo, rojo = estrés máximo).

## Hito 3: Colisiones y Broadphase (Completado)
- [x] Implementar `SpatialHashGrid` para detección rápida de pares cercanos.
- [x] Implementar colisión esfera-esfera y partícula-plano.
- [x] Añadir resolución de colisiones con fricción estática y dinámica dentro del solver XPBD.

## Hito 4: Rendimiento y Escalabilidad (Completado)
- [x] Perfilar tiempos de ejecución en `step()` (objetivo: $< 2\text{ ms}$ para 10,000 restricciones en 1 hilo).
- [x] Paralelizar la resolución de restricciones usando *Graph Coloring* (para evitar condiciones de carrera sin mutexes) y un *Job System* simple (base de coloreado lista).

## Hito 5: Optimización, Debug Renderer y Mallas Cerradas (Completado)
- [x] `feat/parallel-collisions`: paralelizar `solveSphereCollisions()` con `VG_JobSystem` (estilo Jacobi sin mutexes) para acelerar la escena `11.5K`.
- [x] `feat/debug-renderer`: extraer el renderizado de depuración de `main.cpp` a `src/debug_renderer/` con soporte para caras sólidas/translúcidas.
- [x] `feat/volume-obj`: añadir restricciones de volumen automáticas a mallas `.obj` cerradas para que no colapsen.

## Hito 6: Interacción, Materiales y Cuerpos Rígidos (Completado)
- [x] `feat/mouse-picking`: agarrar y arrastrar/lanzar partículas en tiempo real con el ratón (raycast).
- [x] `feat/material-tuning`: presets de material (gelatina, goma, rígido) y ajuste preciso en vivo de `compliance`, `volume_compliance`, `friction` y `damping`.
- [x] `feat/rigid-body`: base de cuerpos rígidos XPBD (`VG_RigidBodySystem`) con orientación por cuaternión, colisión OBB-OBB (SAT 15 ejes + manifold), *Split-Impulse* y *Sleep*.

## Hito 7: Acoplamiento Rígido-Blando y Tests Automáticos (Completado)
- [x] `feat/rigid-picking`: agarrar, arrastrar y lanzar cajas rígidas con el ratón en **`[5]`** (despertándolas del *Sleep* por islas).
- [x] `feat/rigid-soft-coupling`: colisión y acoplamiento entre cuerpos rígidos y partículas/soft-bodies en la misma escena.
- [x] `feat/unit-tests`: tests unitarios headless con `ctest` (deriva cero, no-explosión, conservación de volumen).

## Hito 8: Base del Editor Visual (Estilo Unity) (Completado)
- [x] `feat/editor-imgui-docking`: integrar Dear ImGui (docking) + rlImGui en un target `vg_editor` con Viewport 3D embebido en un `RenderTexture`.
- [x] `feat/scene-entities`: sistema ligero de Escena y Entidades (`VG_Scene`, `VG_Entity`) con jerarquía, selección en viewport y panel *Hierarchy*.
- [x] `feat/inspector-panel`: panel *Inspector* para editar en vivo transformaciones, materiales XPBD (`compliance`, fricción, masa) y estado de cuerpos rígidos/blandos.
- [x] `feat/asset-browser-serialization`: panel *Assets* (carga de `.obj`/mallas) y guardado/carga de escenas en formato JSON.

## Hito 9: Pipeline de Animación para Clysm (Completado)
- [x] `feat/timeline-playback`: controles Play / Pause / Step / Reset de simulación y línea de tiempo (*Timeline*) con grabación de keyframes físicos en RAM.
- [x] `feat/animation-export`: exportación/importación de las trayectorias/deformaciones simuladas a formato **`.jton`** (JSON interno) y CSV para Clysm.

## Hito 10: Usabilidad del Editor y Coreografía de Animaciones (Completado)
- [x] `feat/editor-gizmos`: integrar `ImGuizmo` sobre el `Viewport` 3D para trasladar, rotar y escalar entidades seleccionadas con el ratón (atajos `W`/`E`/`R`).
- [x] `feat/play-mode-snapshot`: guardar automáticamente un snapshot del estado inicial de la escena al pulsar `Play` y restaurarlo al pulsar `Stop`/`Reset` para iterar simulaciones sin recolocar entidades.
- [x] `feat/editor-solid-shading`: añadir renderizado sólido con iluminación direccional básica (*flat shading*) a los cuerpos rígidos para mejorar la percepción de profundidad y rotación.
- [x] `feat/timeline-impulses`: permitir programar eventos de fuerza/impulso (y cambios de gravedad) en frames concretos del `Timeline` para coreografiar animaciones reproducibles para Clysm.

## Hito 11: Vigas estilo BeamNG (Plasticidad y Rotura)
- [x] `feat/beam-plasticity-break`: deformación plástica permanente (*yield*) y fractura/rotura (*break*) en `VG_DistanceConstraint`, preset `vg_materialCrashMetal()`, constructor `addBeamFrame()`, mapa de calor de abolladuras y escena *Crash Test* en `vg_editor`.

## Hito 12: Esqueletos y Assets (Flexbodies)
- [x] `feat/skeleton-format`: formato `.vgskel` (JSON estilo JBeam ligero) con nodos, vigas por grupos y triángulos de colisión.
- [x] `feat/flexbody-skinning`: importar assets `.obj`/`.gltf` como malla visual vinculada a un esqueleto Node-Beam (*cage skinning*).
- [x] `feat/skeleton-editor`: herramienta visual en `vg_editor` para crear, conectar, editar y borrar nodos/vigas en el viewport.

## Hito 13: Colisiones e Interacciones BeamNG
- [x] `feat/tri-collision-broadphase`: acelerar `solveVertexTriangleCollisions` con `VG_SpatialHashGrid`, paralelismo y fricción tangencial.
- [x] `feat/node-grabber`: agarrar, arrastrar y anclar nodos individuales de esqueletos durante `[PLAY]` en `vg_editor`.

## Hito 14: Assets Modernos (glTF/GLB) y Vehículos Conducibles (Completado)
- [x] `feat/gltf-glb-loader`: importador puro C++20 de mallas `.glb` (glTF 2.0 binario) y dispatcher unificado `vg_loadMesh` en `vg_engine` + panel *Assets* en `vg_editor`.
- [x] `feat/vehicle-drive-ramps`: tracción/ruedas conducibles (`WASD` / flechas en `[PLAY]`) y rampas/obstáculos para pruebas de choque interactivas.

## Hito 15: Pipeline Blender Completo (`.glb` PBR + Armature) y Escenarios (Completado)
- [x] `feat/blender-glb-rig-pbr`: extender el cargador `.glb` puro C++20 en `vg_engine` para leer normales (`NORMAL`), UVs (`TEXCOORD_0`), materiales/texturas PBR embebidas y esqueleto de Blender (`skins`, `nodes`/huesos, `inverseBindMatrices`, `JOINTS_0`, `WEIGHTS_0`).
- [x] `feat/level-bvh-backgrounds`: entidades de nivel/escenario estático con colisión acelerada por BVH de triángulos (para niveles grandes desde Blender) y fondos de entorno (*skybox* / HDRI).

## Hito 16: Iluminación Profunda en Tiempo Real (PBR + Sombras + Cámaras) (Completado)
- [x] `feat/pbr-lighting-shadows`: módulo de render PBR desacoplado (`src/renderer/`) con shaders GLSL (albedo, normal map, metallic/roughness), iluminación direccional/puntual con *Shadow Mapping*, luz ambiental IBL/HDRI y post-procesado (tone mapping ACES, SSAO/bloom).
- [x] `feat/cinematic-cameras`: cámaras animables en el *Timeline* y captura directa de secuencias/frames en alta calidad desde `vg_editor`.

## Hito 17: Biomecánica XPBD (Esqueleto Articulado, Ligamentos y Musculatura) (Completado)
- [x] `feat/articulated-joints-ligaments`: restricciones articulares XPBD (`VG_JointConstraint`) entre cuerpos rígidos con límites anatómicos (bisagra, cono esférico) y ligamentos de tensión con límite de distensión/rotura.
- [x] `feat/active-muscles-flesh`: fibras musculares contráctiles ($L_0(a)$ gobernado por activación $a(t) \in [0, 1]$) que generan torque real sobre los huesos + capa de tejido blando/carne acoplada al esqueleto y músculos.

## Hito 18: Movimiento Real (*Active Ragdoll* estilo Euphoria) y Exportación (Completado)
- [x] `feat/active-ragdoll-control`: controladores físicos de postura/equilibrio/marcha guiados por poses o eventos del *Timeline* (`feat/timeline-impulses`), con reacción orgánica a impactos y al terreno.
- [x] `feat/animation-pipeline-export`: exportación de animaciones biomecánicas (esqueleto + deformación de malla / `.glb` animado / `.jton` v2 / CSV / secuencias PNG HQ) listas para integrar en el juego.

## Hito 19: Motion Graph (Grafo de Estados y Composición de Movimientos) (Completado)
- [x] `feat/motion-graph`: runtime `VG_MotionGraph` en `vg_engine` (estados con duración/bucle, transiciones con *cross-fade*, modificadores de postura por capas, composición/derivación de nuevos movimientos y serialización `.vggraph`) + tab interactivo `Motion Graph` contiguo a `Viewport` en `vg_editor` con botón *Play & Record Graph*.

## Hito 20: Sistema de Input y Mapeo de Teclas (Completado)
- [x] `feat/input-action-map`: sistema `VG_InputMap` en `vg_engine` (sin dependencias gráficas) con acciones/ejes abstractos, contextos (`OnFoot`, `Vehicle`, `Object`), serialización JSON y ventana de remapeo de teclas en `vg_editor`.

## Hito 21: Modo Playtest y Control de Entidades (Completado)
- [x] `feat/entity-possession-playtest`: modo `[POSSESS]` en `vg_editor` que aísla el foco (bloquea gizmos `W/E/R`), añade cámara de seguimiento con colisión BVH y permite controlar en vivo personajes (`VG_ActiveRagdollController` / `VG_MotionGraph`), vehículos (`vg_vehicle.hpp`) y objetos físicos mediante `VG_InputMap`.

## Hito 22: Pipeline de Importación de Assets (Blender / Estándar) (Completado)
- [x] `feat/asset-importer-dragdrop`: soporte Drag & Drop de `.glb`/`.gltf`/`.obj` en `vg_editor` con copia a `assets/imported/`, ajustes de escala/orientación y refresco automático del panel Assets.
- [x] `feat/rig-retargeting-prefabs`: tabla de alias de huesos en `vg_buildBiomechRigFromArmature()` para rigs estándar de Blender Rigify y Mixamo, y guardado/carga de entidades configuradas (`.vgprefab`, `include/vg/vg_prefab.hpp`: entidades físicas y `CharacterRig`; botones `Save Prefab` / `Save Rig Prefab` y sección `Prefabs` en el panel Assets).

## Hito 23: Consolidación y Modularización del Editor (Completado)
- [x] `refactor/editor-panels`: extraer los paneles ImGui de `vg_editor_main.cpp` a headers dedicados en `src/editor/` (`vg_panel_controls.hpp`, `vg_panel_assets.hpp`, `vg_panel_timeline.hpp`, `vg_panel_motion_graph.hpp`, `vg_panel_inspector.hpp`) sin alterar funcionalidad ni tocar `vg_engine`.

## Hito 24: Captura Física en Vivo ([POSSESS] -> Timeline para Clysm) (Completado)
- [x] `feat/possess-to-timeline`: acción remapeable `RecordToggle` en `VG_InputMap`, recorte `VG_AnimationClip::trim()` con renormalización temporal, grabación directa desde `[POSSESS]` con HUD REC, controles In/Out en Timeline y muestreo opcional de `VG_CameraTrack`.

## Hito 25: Interacciones de Gameplay y Soporte Gamepad (Completado)
- [x] `feat/gameplay-interactions`: soporte Gamepad + stick derecho en `VG_InputMap` (`vg_input.hpp`), volúmenes trigger de colisión (`vg_trigger_volume.hpp`) y agarre/lanzamiento de objetos físicos en `[POSSESS]` (`vg_object_grabber.hpp`).

## Hito 26: Escena Jugable Completa (Spring-Arm BVH y Escena Integral) (Completado)
- [x] `feat/playable-scene-camera`: cámara *spring-arm* con colisión BVH/OBB y suavizado asimétrico en `[POSSESS]`, más serialización integral de escena (`.json`/`.vgscene`) con triggers, nivel estático, entorno y gravedad.

## Hito 27: Euphoria / Biomecánica 2.0 (Agarre con Brazos y Hit Reactions) (Completado)
- [x] `feat/euphoria-biomech-v2`: acople de `VG_ObjectGrabber` con pose de brazos del *Active Ragdoll*, reacciones direccionales a impactos y *reach-for-ground* al caer.

## Hito 28: Multi-Personaje y Producción Clysm
- [ ] `feat/multi-character-rig`: múltiples *Active Ragdolls* independientes en escena con interacción física entre personajes y exportación combinada al *Timeline*.

