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
  - `raylib` (`5.5`), `imgui` (`docking`), `rlImGui`, `ImGuizmo` — Enlazadas únicamente a `vg_editor` / `vg_sandbox` (nunca a `vg_engine`).
- **Comandos de compilación (importante):**
  ```powershell
  cmake -B build
  cmake --build build --target vg_engine vg_editor vg_sandbox vg_unit_tests
  .\build\Debug\vg_unit_tests.exe
  .\build\Debug\vg_editor.exe
  ```
- **Nota sobre `ALL_BUILD` e `ImGuizmo`:** Evitar `cmake --build build` sin `--target`, porque el subproyecto huérfano `imguizmo.vcxproj` de `FetchContent` falla al buscar `imgui.h` (`CMakeLists.txt` compila `ImGuizmo.cpp` directamente dentro de `vg_imgui_rl`). Compilar siempre indicando `--target vg_engine vg_editor vg_sandbox vg_unit_tests`.
- **Nota sobre sandbox en Windows:** La compilación con MSVC y las operaciones `git` deben ejecutarse fuera del sandbox (por detección de Visual Studio y bloqueo de `.git/index.lock`).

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
  - Los paneles de `vg_editor` se organizan como headers en `src/editor/vg_panel_*.hpp`.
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
- **Regla estricta de etiquetas en el panel *Inspector*:** Como el *Inspector* aplica `ImGui::PushItemWidth(-FLT_MIN)`, **nunca** pasar texto visible como primer parámetro de `SliderFloat`, `DragFloat*`, `Combo` o `ColorEdit3` (se recorta fuera del borde derecho). Usar siempre `ImGui::TextDisabled("Etiqueta");` encima y `"##IdUnico"` en el widget.

## 5. Aprendizajes de Biomecánica, Active Ragdoll y Render PBR (Hitos 15–18)
- **Orden de restricciones vs. suelo (fin del deslizamiento indefinido):** En `vg_stepRigidBodiesWithConstraints()`, ejecutar **todos** los pases de `solve_constraints()` (articulaciones, ligamentos, tendones y músculos) **antes** del contacto y fricción de Coulomb contra el suelo. Si un pase de articulaciones corre después del suelo y antes de derivar velocidades, los micro-desplazamientos laterales nunca se frenan y el ragdoll desliza indefinidamente.
- **No despertar el *Sleep* con tono muscular en reposo:** Un músculo activo solo debe llamar a `wakeBody()` cuando exista error real de contracción (`dist > target_len + 0.004f`), y los huesos articulados (`m_no_collide_group >= 0`) usan rebote bajo (`0.04`) y amortiguación tangencial en suelo para asentarse de forma natural.
- **Regla de la mano derecha en bisagras XPBD (`VG_JointConstraint::Hinge`):** Con el eje óseo apuntando hacia abajo `(0, -1, 0)`, flexionar hacia atrás (`-Z`, rodilla) rota positivamente alrededor de **`+X`**, mientras que flexionar hacia delante (`+Z`, codo) rota positivamente alrededor de **`-X`**.
- **Soporte axial en `VG_ActiveRagdollController`:** En un humano de ~74 kg, aplicar soporte vertical únicamente a la pelvis (`11 kg`) hace que el torso y cabeza (`~28 kg`) se plieguen hacia delante. Distribuir el soporte postural a lo largo de la cadena axial (`Pelvis`, `Spine`, `Chest`, `Head`) modulado por `m_balance_health` permite mantenerse erguido, caminar con estabilidad y desplomarse orgánicamente al perder equilibrio tras un impacto fuerte.
- **Normal Maps TBN + SSS en Raylib 5.5 (`VG_PbrRenderer`):** Raylib `Matrix` guarda filas en los campos `m0, m4, m8, m12...` y transpone al subir; usar `vg_glmToRaylibMatrix()` para `uLightVP` y `DrawMesh()`. Subir `mesh.tangents` (`4 * vertexCount` floats) al crear mallas GPU habilita `vertexTangent` para Normal Mapping TBN tanto en `assets/anatomical_human.glb` como en cualquier `.glb` importado de Blender.
- **Preservación de compresión en `VG_FleshLayer`:** El límite de desplazamiento máximo de inercia del tejido blando debe aplicarse *antes* de la proyección contra suelo/BVH; aplicarlo después anularía la compresión real contra la superficie.
- **Marcha bípeda realista con motores angulares XPBD (`solvePoseMotorsXPBD`):**
  - Aplicar únicamente pares PD en velocidad antes del solver de articulaciones hace que el avance de la pelvis arrastre las piernas hacia atrás. Resolver los objetivos de postura (curvas biomecánicas de Winter de 7 puntos) como **motores angulares XPBD** dentro del callback de restricciones (`solvePoseMotorsXPBD` justo antes de `biomech.solve`) elimina el retraso de arrastre, es incondicionalmente estable y sigue cediendo físicamente ante impactos.
  - **Amortiguamiento angular escalado al substep (`h_sec`):** Nunca aplicar `m_angular_damping` constante sin escalar por `h_sec` en `VG_BiomechSystem::solve()` (aplicarlo 16×/frame con `0.04` frena la articulación al 52% por frame). Escalar con `std::clamp(j.m_angular_damping * h_sec * 40.0f, 0.0f, 0.25f)`.
  - **Excursión fisiológica de tendones y eje de codo en A-pose:** Los tendones (`PatellarTendon`, `AchillesTendon`) unidos directamente hueso-a-hueso necesitan holgura de excursión (~`1.48x` + `compliance >= 0.0012`) para permitir flexión natural de rodilla (`~66°`) y rodadura de tobillo sin bloquear las piernas rectas; y las bisagras de codo deben detectar automáticamente si el brazo nace en A-pose (`(-1, 0, 0)`) o T-pose (`(0, ±1, 0)`).

## 6. Auditoría Integral y QA Visual GPU (`fix/full-audit-and-visual-qa`)
- **Precisión IEEE en CMake:** Se reemplazó `/fp:fast` / `-ffast-math` por `/fp:precise` / `-fno-math-errno -fno-trapping-math` para evitar que el compilador optimice fuera los guardas `std::isfinite` / `std::isnan`. Además, AVX2/FMA quedó tras la opción `VG_ENABLE_AVX2`, el target huérfano `imguizmo` se marcó `EXCLUDE_FROM_ALL`, y `ctest` fija `WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}`.
- **Sombras reales y shading PBR en Raylib 5.5:** El `m_shadow_fbo` necesita un attachment de color mínimo (`RL_PIXELFORMAT_UNCOMPRESSED_GRAYSCALE`) para completitud OpenGL 3.3 y se debe re-enlazar `uShadowMap` (slot 10) antes de cada `DrawMesh` (`ensureShadowMapBound()`). La textura procedural de músculo pasó a luminancia cálida neutra para evitar saturación roja al multiplicarse por el albedo del material.
- **Winding e iluminación de `assets/anatomical_human.glb`:** Los 172 componentes conexos (18 168 triángulos en las 4 capas) estaban invertidos hacia dentro (volumen con signo negativo y normales internas), por lo que OpenGL ocultaba el frente de piel, músculos, huesos y tendones. Se repararon los índices (`i1, i2`) y se invirtieron las normales (`-n`) y sus `min/max`. Además, en modo `Solid PBR Skin` se ocultan las capas internas (salvo con fibras de depuración) para evitar *z-fighting*.
- **Biomecánica, vehículos y BVH:**
  - Amortiguamiento angular XPBD real sobre delta-orientación relativa en `VG_JointConstraint` (eliminando el código muerto en velocidad); pelvis relajada durante `bracing` para evitar auto-enderezamiento artificial contra empujones.
  - Offsets anatómicos por articulación para ligamentos colaterales (sin cilindros amarillos sobresaliendo en hombros/muñecas) y detección automática del signo de bajada Z para brazos en T-pose (`humanoid_rig.glb`).
  - `vg_vehicle.hpp` escala la tracción y dirección en nodos inferiores apoyados según la relación `dyn_count / grounded_bottom` (aceleración y par realistas sobre la masa total del vehículo), bloqueando tracción en aire/volcado y giro en parado.
  - `vg_triangle_bvh.hpp` evita succión de cara trasera (`center_side <= 0`), soporta escala negativa con inversión de winding, usa prueba slab exacta por eje y muestrea 8 esquinas + 6 centros de cara en OBB.
  - `vg_rigid_body.hpp` elimina el límite de 256 cuerpos con buffers SoA pre-alocados y corrige la atenuación 4×–8× de la fricción de Coulomb.
- **Modo de auditoría visual GPU (`--visual-audit <dir>`):** Permite ejecutar `vg_editor.exe` en la GPU real y exportar 15 capturas PNG cubriendo escena inicial, humano Écorché / Solid Skin / X-Ray, marcha, giro yaw 90°, empujón, Low-G, arena BVH, maniquí T-pose, choques de coches, arena BeamNG y cambio limpio de escena.
- **Inspector sin recorte:** Contadores y nombres largos de músculos usan `ImGui::TextWrapped` con etiquetas compactas (`Mats`, `Imgs`) para mantenerse dentro del margen derecho.
- **Pipeline de exportación biomecánica (`feat/animation-pipeline-export`):**
  - En `vg_glb_exporter.hpp` (glTF 2.0 binario puro C++20), compactar los atributos de vértice por primitiva/submesh **preservando el orden ascendente original** evita multiplicar vértices $N\times$ al reimportar en loaders por primitiva y mantiene correspondencia 1:1 en tests de skinning.
  - Alinear cada chunk JSON (`0x20`) y BIN (`0x00`) y cada `bufferView` a 4 bytes; omitir `"target"` en `bufferViews` de `inverseBindMatrices`, animaciones e imágenes; descomponer `m_rest_local_matrix` en TRS (respeta ancestros no-joint de Blender); y forzar continuidad de hemisferio (`dot(q, prev_q) >= 0`) en canales de rotación.
  - En `vg_editor`, evaluar `seq_exporting` (cámara y `anim_clip.applyFrame(...)` con soporte biomecánico/flesh) **antes** del skinning CPU/GPU elimina el lag de 1 frame en secuencias PNG HQ y permite exportar secuencias aunque no existan keyframes de cámara.
- **Anti-deslizamiento del pie de apoyo (`fix/stance-foot-planting`):** En marcha activa con soporte postural axial, la fuerza normal sobre el pie (1.1 kg) es menor que el peso total y el pie patina en XZ si no se ancla. `VG_ActiveRagdollController` registra anclas de planta por pie (`m_foot_l_anchor`/`m_foot_r_anchor`) durante *stance* (`u < 0.56`, solo con `m_balance_health >= 0.65` y `shock_speed <= 1.8`), sincroniza la cadencia (`phase_rate = 4.95 * walk_mag`), limita el *swing-assist* a la pierna libre y aplica una restricción XPBD acotada (`<= 4 mm/substep`) con liberación física (*breakaway* `> 0.18 m` o empujón) para eliminar el deslizamiento sin rigidizar caídas.
- **Motion Graph (`feat/motion-graph`):** `VG_MotionGraph` (`include/vg/vg_motion_graph.hpp`) evalúa estados físicos sin asignaciones dinámicas, interpola suavemente (`smoothstep`) velocidad, `yaw`, fuerza motora y `VG_RagdollPoseModifiers` (agachado, zancada, cadencia, torso, cabeza, brazos y *upper-body override*) entre transiciones, permite derivar nuevos movimientos combinando tren inferior + tren superior (`createDerivedBlendedState`) y se dockea automáticamente como tab contiguo a `Viewport` en `vg_editor`.
- **Importador de Assets y transformación de semejanza en Armatures (`feat/asset-importer-dragdrop`):**
  - `vg_loadGlbAsset()` soporta tanto `.glb` binarios como `.gltf` JSON con buffers/imágenes en `data:...;base64,...` o archivos `.bin`/texturas relativos al directorio origen.
  - Al aplicar escala uniforme $s > 0$, rotación $R \in SO(3)$ y desplazamiento $t$ ($M = T(t) R S(s)$) sobre un personaje con `Armature`, conjugar las matrices globales de reposo como $G'_b = M \cdot G_b \cdot S(1/s)$ e $\text{IBM}'_b = S(s) \cdot \text{IBM}_b \cdot M^{-1}$ mantiene escala ósea unitaria `(1, 1, 1)` para los cuerpos rígidos XPBD y cumple $G'_b \cdot \text{IBM}'_b \cdot (M p_{\text{bind}}) = M (G_b \cdot \text{IBM}_b \cdot p_{\text{bind}})$ sin distorsión de skinning.
