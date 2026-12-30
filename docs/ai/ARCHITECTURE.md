# Arquitectura Técnica — motorvg

## 1. Paradigma Físico: XPBD (Extended Position Based Dynamics)
XPBD introduce **elasticidad física real (compliance $\alpha$)** independiente del paso de tiempo y del número de iteraciones, unificando partículas, *soft-bodies*, vehículos *Node-Beam*, cuerpos rígidos y biomecánica articulada.

### Variables de Estado (SoA)
- **Partículas (`VG_ParticleSystem`):** `m_positions`, `m_prev_positions`, `m_velocities`, `m_inv_masses`, `m_frictions`.
- **Cuerpos Rígidos (`VG_RigidBodySystem`):** `m_positions`, `m_prev_positions`, `m_orientations`, `m_prev_orientations`, `m_linear_velocities`, `m_angular_velocities`, `m_inv_masses`, `m_inv_inertias`, `m_half_extents`, `m_is_sleeping`, `m_no_collide_group`.

### Algoritmo del Paso de Simulación (Substep $h = \Delta t / N_{\text{substeps}}$)
1. **Predicción:** integración explícita de gravedad, posición y cuaternión de orientación.
2. **Restricciones XPBD:**
   $$\Delta\lambda = \frac{-C(x) - \tilde{\alpha}\lambda}{\sum w_i |\nabla C_i(x)|^2 + \tilde{\alpha}}, \quad \tilde{\alpha} = \frac{\alpha}{h^2}$$
   - Partículas: `VG_DistanceConstraint` (con plasticidad/abolladura `yield` y fractura `break`, paralelizado por *Graph Coloring*), `VG_VolumeConstraint`, colisiones esfera-esfera (Jacobi paralelo), vértice-triángulo (`VG_SpatialHashGrid`) y malla estática BVH.
   - Rígidos (`vg_stepRigidBodiesWithConstraints`): OBB-OBB (SAT 15 ejes + manifold Jacobi + Split-Impulse) $\rightarrow$ **2 pases de `VG_BiomechSystem::solve()`** $\rightarrow$ contacto y fricción de Coulomb en el suelo/BVH (la fricción siempre tiene la última palabra para evitar deslizamiento residual) $\rightarrow$ derivación de velocidades y *Sleep*.

## 2. Estructuras y Módulos del Núcleo (`include/vg/`)
- **Núcleo XPBD y Escena:** `vg_particle_system.hpp`, `vg_xpbd_solver.hpp`, `vg_rigid_body.hpp`, `vg_spatial_hash_grid.hpp`, `vg_job_system.hpp`, `vg_scene.hpp`, `vg_entity.hpp`, `vg_scene_io.hpp`.
- **Vehículos y Flexbodies (BeamNG-like):** `vg_skeleton.hpp` (`.vgskel`), `vg_flexbody.hpp` (*cage skinning* con detección de desgarros), `vg_vehicle.hpp`.
- **Pipeline Blender glTF 2.0 (`.glb`):**
  - `vg_asset_types.hpp` y `vg_gltf_loader.hpp`: cargador puro C++20 sin dependencias externas que lee `POSITION`, `NORMAL`, `TEXCOORD_0`, `TANGENT`, `JOINTS_0`, `WEIGHTS_0`, submallas, materiales `pbrMetallicRoughness`, imágenes embebidas, jerarquía de `nodes`, `skins` (`inverseBindMatrices`) y ejecuta FK topológico $O(N)$ + *Linear Blend Skinning* (`vg_skinMeshCpu`) sin asignaciones en el bucle.
- **Escenarios Estáticos BVH:** `vg_triangle_bvh.hpp` — BVH plano cache-friendly (`VG_BvhNode`, 32 bytes) con consultas iterativas sin heap (`querySphere`, `queryAabb`, `raycast` Möller–Trumbore) y resolución de colisiones contra partículas y OBBs rígidas.
- **Biomecánica XPBD (`vg_biomechanics.hpp`):**
  - `VG_JointConstraint`: pivote de posición XPBD + límites anatómicos **`Hinge`** (rodillas/codos/tobillos) y **`ConeTwist`** (hombros/caderas/columna/cuello) con amortiguamiento capsular.
  - `VG_LigamentConstraint`: fibras unilaterales de tracción con holgura fisiológica, *strain* y rotura.
  - `VG_TendonConstraint`: tendones de colágeno rígidos-elásticos (Aquiles, rotuliano, bicipital, etc.).
  - `VG_MuscleFiberConstraint`: unidades músculo-tendón Hill-type cuya longitud objetivo $L_{\text{target}} = L_0(1 - \gamma a)$ y *compliance* $\alpha_{\text{eff}} = \alpha_{\text{peak}}/\max(a, 0.02)$ generan torque real sobre los huesos.
  - `VG_FleshLayer`: capa SoA de tejido blando secundaria (inercia viscoelástica, abultamiento muscular y compresión contra suelo/BVH).
  - `vg_buildBiomechRigFromArmature()`: construye automáticamente huesos rígidos, articulaciones, ligamentos, tendones y músculos a partir de cualquier `VG_Armature` de Blender.
- **Movimiento Activo y Coreografía (`vg_active_ragdoll.hpp`):**
  - `VG_ActiveRagdollController`: controlador estilo Euphoria con modos `Passive`, `StandBalance`, `WalkCycle` e `ImpactBrace`, soporte postural axial, motores PD angulares por hueso, `m_balance_health` y sincronización automática de activación muscular.
  - `VG_TimelineEventTrack`: eventos deterministas en el *Timeline* (impulsos, cambios de comportamiento y gravedad).
- **Cámaras y Animación:** `vg_camera_track.hpp` (splines Catmull-Rom + JSON), `vg_animation_clip.hpp` (`.jton` / CSV).

## 3. Renderizado PBR Desacoplado (`src/renderer/` y `src/debug_renderer/`)
- **`VG_PbrRenderer` (`src/renderer/vg_pbr_renderer.hpp`):** módulo gráfico 100 % separado de `vg_engine` basado en shaders GLSL 330:
  - BRDF **Cook-Torrance GGX** + **Normal Maps en espacio tangente (TBN)** + mapas `metallicRoughness` y `occlusion` (AO).
  - **Subsurface Scattering (SSS)** en tiempo real (*wrap diffuse* + translucidez en contraluz) para piel y tejido muscular.
  - **Shadow Mapping 2048×2048** en FBO dedicado con filtrado suave **16-tap Poisson Disk PCF**.
  - **IBL hemisférico procedural** (cenit/horizonte/suelo), luz puntual cálida de estudio, **luz de contorno trasera (3-point rim)** y *tone mapping* fílmico **ACES**.
  - Texturas anatómicas PBR + Normal Maps 256×256 generadas en GPU (miofibrillas estriadas, hueso poroso, colágeno tendinoso y micro-poros de piel), dando prioridad siempre a texturas embebidas de Blender `.glb`.
- **`src/debug_renderer/`:** domo atmosférico procedural, depuración de nodos/vigas/esfuerzos, trayectoria de cámara y grabación visual (`VG_CaptureRecorder`).
