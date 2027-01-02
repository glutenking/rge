# motorvg — Clysm Physics Studio

Motor de videojuegos y estudio de simulación **physics-first** en **C++20** (XPBD + Diseño Orientado a Datos SoA) orientado a físicas biomecánicas, *Active Ragdoll* estilo Euphoria/RAGE, destrucción estructural estilo BeamNG y render PBR en tiempo real.

> **Nota de mantenimiento:** Este `README.md` es la guía viva de usuario de `motorvg`. Debe actualizarse siempre que se añadan, eliminen o cambien controles, paneles, formatos o flujos de uso en el motor o en el editor.

---

## 1. Arquitectura / Ejecutables

| Target | Tipo | Descripción |
| :--- | :--- | :--- |
| `vg_engine` | Librería estática | Núcleo físico y biomecánico puro en C++20 + GLM (XPBD, cuerpos rígidos, BVH, biomecánica, Active Ragdoll, Motion Graph, cargadores `.obj`/`.glb` y exportadores `.glb`/`.jton`/CSV). Sin dependencias gráficas. |
| `vg_editor` | Ejecutable | **Clysm Physics Studio** (Raylib + Dear ImGui docking + ImGuizmo): editor visual 3D PBR, *Hierarchy*, *Inspector*, *Assets*, *Timeline*, *Motion Graph* y exportación de animaciones. |
| `vg_sandbox` | Ejecutable | Banco de pruebas ligero de escenas físicas (`[1]`–`[6]`). |
| `vg_unit_tests` | Ejecutable | Suite headless de tests automáticos (`ctest`, **64/64** tests). |

---

## 2. Requisitos y Compilación (Windows)

- **CMake 3.20+**
- **MSVC (Visual Studio 2022 / 2026)** con soporte **C++20**
- Las dependencias (`glm`, `raylib 5.5`, `imgui docking`, `rlImGui`, `ImGuizmo`) se descargan automáticamente con `FetchContent`.

```powershell
# 1. Configurar proyecto
cmake -B build

# 2. Compilar en Debug o Release (siempre indicar --target)
cmake --build build --config Release --target vg_engine vg_editor vg_sandbox vg_unit_tests
# o en Debug:
cmake --build build --config Debug --target vg_engine vg_editor vg_sandbox vg_unit_tests
```

> **Importante:** Evita `cmake --build build` sin `--target`, ya que el subproyecto huérfano `imguizmo` de `FetchContent` está excluido de `ALL_BUILD` porque `ImGuizmo.cpp` se compila dentro de `vg_imgui_rl`.

---

## 3. Ejecución Rápida

```powershell
# Abrir el editor visual (recomendado en Release para máximos FPS)
.\build\Release\vg_editor.exe

# Abrir el sandbox ligero de físicas
.\build\Release\vg_sandbox.exe

# Ejecutar tests unitarios headless
.\build\Release\vg_unit_tests.exe
ctest --test-dir build -C Release --output-on-failure

# Auditoría visual GPU automática (genera 15 capturas PNG)
.\build\Release\vg_editor.exe --visual-audit captures/audit
```

---

## 4. Guía de Uso de `vg_editor`

### 4.1 Controles y Atajos Globales

| Acción | Control |
| :--- | :--- |
| **Play / Pause** simulación | `Space` o botón **`Play`** / **`Stop/Restore`** |
| **Modo Gizmo:** Mover / Rotar / Escalar | **`W`** / **`E`** / **`R`** |
| **Reiniciar escena inicial** | **`Shift + R`** o botón **`Reset`** |
| **Borrar entidad seleccionada** | **`Supr` (`Delete`)**, clic derecho → **`Delete`**, o botón **`x`** en *Hierarchy* |
| **Mover cámara orbital** | Mantener **clic derecho** + arrastrar ratón |
| **Zoom de cámara** | **Rueda del ratón** |
| **Desplazar cámara (pan)** | **`W` / `A` / `S` / `D`** (con el ratón sobre *Viewport*) |
| **Conducir vehículo seleccionado** | **`W`/`A`/`S`/`D`** o **Flechas** + **`B`/`Space`** (freno de mano, vía `VG_InputMap`) con *Drive Selected Car* activo |
| **Modo `[POSSESS]` (Playtest en vivo)** | Botón **`Possess`** / **`Possess Vehicle`** / **`Possess Character`** en *Inspector*; salir con **`Esc`**. Bloquea `ImGuizmo` (`W/E/R`) y selección por clic, activa cámara 3ª persona *Spring-Arm* (`VG_SpringArmCamera`) con colisión BVH/OBB estático y suavizado asimétrico (rotable con ratón o **stick derecho** del mando) y en **`OnFoot`** permite agarrar/soltar (**`E` / `X`**) y lanzar (**`Q` / `RB`**) objetos físicos con `VG_BODY_FLAG_PICKABLE` acoplando automáticamente la pose física de brazos (*Arm Reach*) del *Active Ragdoll* (con HUD en *Viewport* y guía cian 3D). |
| **Agarrar / arrastrar en `[PLAY]`** | **Clic izquierdo** + arrastrar sobre cajas rígidas o nodos (`[P]` para anclar nodo) |
| **Grabar clip visual de depuración** | **`F9`** (4 s), **`Shift + F9`** (10 s) en `captures/session_NNN/` |
| **Captura instantánea PNG** | **`F10`** o botón **`Captura [F10]`** |
| **Remapear teclas (`VG_InputMap`)** | Botón **`Controls / Keybindings`** en la barra superior (guarda en `config/input_bindings.json`, contextos `Global` / `OnFoot` / `Vehicle` / `Object`). Soporta **mando (Gamepad 0)**: 4.ª columna `Gamepad`, stick izquierdo de movimiento y **stick derecho** de cámara (`getLookAxis2D`) con deadzone, gatillos analógicos en vehículo y acciones `Grab [E / X]` / `Throw [Q / RB]` en `OnFoot` |
| **Importar assets por Drag & Drop** | Arrastrar archivos **`.glb` / `.gltf` / `.obj`** sobre la ventana de `vg_editor` (o botón **`Import Asset...`** en *Assets*) → copia/convierte en **`assets/imported/`** con ajustes de escala/orientación y refresco automático |

El editor arranca en modo **`[EDIT]`** para colocar objetos y ajustar poses. Al pulsar **`Play`** se guarda un *snapshot* automático; **`Stop/Restore`** devuelve la escena exactamente a como estaba antes de simular.

---

### 4.2 Escena y Objetos (*Hierarchy*)

En el panel izquierdo (**Hierarchy**) puedes crear y gestionar los objetos de la escena:
- **`+ Rigid Box`**: caja rígida con colisión OBB, *Split-Impulse* y *Sleep*.
- **`+ Soft Cube`**: cubo deformable tetraédrico XPBD.
- **`+ Beam Frame`**: estructura deformable con plasticidad y rotura estilo BeamNG.
- **`+ Skeleton`**: esqueleto Node-Beam editable en el *Viewport*.
- **`+ Ramp`**: rampa estática para pruebas de vehículos o física.
- **`+ Trigger` (`VG_TriggerVolume`)**: volumen trigger de colisión (`Box` orientado o `Sphere`) visible en *Viewport* y editable en *Inspector* (acciones `Impulse`, `GravityChange`, `MotionGraphTransition`, modo `one_shot` y reset automático al restaurar `[PLAY]`).
- **Borrar elementos:**
  - Cualquier entidad rígida, soft-body o esqueleto: botón **`x`** a la derecha, **clic derecho → `Delete`**, o tecla **`Supr` (`Delete`)**.
  - Personaje con esqueleto (`[Rig]`): botón **`x`** en su fila.
  - Nivel estático BVH (`[BVH] Static Level`): botón **`x`** en su fila.

---

### 4.3 Importar Modelos, Niveles y Personajes (Blender / Mixamo / CLYSM)

Puedes **arrastrar y soltar (*Drag & Drop*)** archivos **`.glb`**, **`.gltf`** o **`.obj`** directamente sobre la ventana de `vg_editor` (o pulsar **`Import Asset...`** en el panel **Assets**):
- **Destino automático:** se copian/empaquetan en **`assets/imported/`** y el panel **Assets** se refresca automáticamente mostrando los assets importados arriba (**`[NEW]`**).
- **Ajustes de escala y orientación:** presets de escala (`1.0 m`, `0.01 cm -> m` para FBX/Mixamo, `0.1`, `10`, `100` o valor libre), conversión de ejes (`Y-Up` estándar glTF, `Z-Up -> Y-Up (-90° X)`, `Invertir Frente (+180° Y)`, rotación XYZ adicional), `Apoyar base en suelo (Y = 0)` y empaquetado automático de `.gltf` (con `.bin` y texturas externas) a `.glb` binario autocontenido, con previsualización en vivo de dimensiones finales en metros.
- **Modo `Auto-Drop`:** activa la casilla **`Auto-Drop`** en el panel **Assets** para que futuros *Drag & Drop* se importen instantáneamente sin abrir el diálogo.

También puedes colocar archivos directamente en **`assets/`** o **`assets/imported/`** y pulsar **`Refresh`**.

| Tipo de archivo | Botones disponibles | Qué hace |
| :--- | :--- | :--- |
| **`.glb` / `.gltf` con `Armature`** (Blender / CLYSM) | **`Spawn`** / **`Rig`** | Carga el personaje con materiales PBR o colores de vértice **`COLOR_0`**, construye el esqueleto biomecánico físico, activa **Active Ragdoll** y aplica automáticamente el perfil companion **`<nombre>.json`** si existe (ej. `brisa.json` con `springs` para pelo, falda y bufanda). |
| **`.glb` / `.gltf` / `.obj` sin esqueleto** | **`Spawn`** | Lo crea como *SoftBody* (mallas de ≤ 2 000 vértices). |
| **`.glb` / `.gltf` / `.obj`** | **`Flexbody`** | Genera un esqueleto Node-Beam deformable alrededor de la malla visual (coches, estructuras). |
| **`.glb` / `.gltf`** | **`Level`** | Lo carga como escenario estático acelerado con colisión **BVH**. |
| **`.vgskel`** | **`Spawn`** | Carga un esqueleto deformable en formato JBeam ligero. |
| **`.json` / `.vgscene`** *(escena)* | **`Load`** | Carga o guarda (`File -> Save/Load Scene` y panel *Assets*) la escena jugable integral v2: entidades y jerarquías, volúmenes trigger, nivel estático BVH, rig de personaje, entorno/sol, gravedad y suelo (retrocompatible con `.json` v1). Los `.json` con el mismo nombre que un `.glb` se marcan como **`[CLYSM] ... (auto con Rig)`** y se aplican solos al pulsar `Rig`/`Spawn`. |

Ejemplo incluido: **`assets/brisa.glb`** + **`assets/brisa.json`** (pulsa **`Rig`** o **`Spawn`** en `brisa.glb`).

#### Prefabs (`.vgprefab`)

Un *prefab* guarda una entidad ya configurada (material XPBD completo, flags, geometría, rutas de malla/esqueleto, contexto de entrada) o un personaje con rig (ruta `.glb`/`.gltf` + parámetros de `VG_ActiveRagdollController`) en **`assets/prefabs/<nombre>.vgprefab`** (JSON, independiente de locale):
- **`Save Prefab`** (Inspector de la entidad seleccionada): guarda la entidad (caja rígida, soft-body, malla blanda, *beam frame* o esqueleto; los esqueletos sin `.vgskel` se exportan a `assets/prefabs/`).
- **`Save Rig Prefab`** (Inspector *Blender GLB Rig & PBR*): guarda el personaje activo con su `.glb`, comportamiento del ragdoll, velocidad de marcha y fuerza muscular.
- Panel **Assets** → sección **`Prefabs (assets/prefabs/)`** con etiqueta **`[PREFAB]`** y botón **`Spawn`**: instancia la entidad física en la escena o recarga el `CharacterRig` aplicando los parámetros guardados. Un `.vgprefab` corrupto o sin `kind`/`name` se rechaza sin tocar la escena.

---

### 4.4 Humano Anatómico y Capas PBR

Pulsa **`Anatomical Human`** en la barra superior para cargar el humano biomecánico completo (17 huesos, 16 articulaciones, 32 ligamentos, 13 tendones y 32 músculos activos).

Desde el **Inspector → `Blender GLB Rig & PBR`** puedes:
- Cambiar **Skin Layer**: `Hidden (Ecorche)`, `X-Ray Wireframe` o `Solid PBR Skin`.
- Mostrar/ocultar huesos de marfil, músculos volumétricos, tendones, ligamentos, fibras XPBD y *hitboxes*.
- Activar simulación de tejido blando (**Soft Tissue / Flesh Simulation**).
- Controlar el **Active Ragdoll**: `Passive (Limp)`, `Stand & Balance`, `Walk Cycle` o `Impact Brace`, además de velocidad, dirección (`Facing Heading`), fuerza motora, reacciones direccionales a impactos (*Hit Reactions* automáticas y manuales), reflejo *Reach-for-Ground* al caer, pose de brazos al agarrar (*Arm Reach*), botones **`Push Chest`**, **`Push Front`**, **`Push Side`** y **`Push Back`**, y telemetría en vivo (`Hit React | Fall Reach | Arm Reach`).

---

### 4.5 Grafo de Estados (*Motion Graph*) y Animaciones Básicas

El tab **`Motion Graph`** está junto a **`Viewport`** y permite encadenar, mezclar y crear movimientos físicos reales:

- **Añadir estados:** elige un preset en el desplegable y pulsa **`+ Add State`**:
  - Locomoción: `Stand`, `Walk`, `Jog`, `Sneak`, `Guard Walk`, `Turn 90`.
  - Básicas: `Wave` (saludar con mano oscilando), `Sit` (sentarse), `Lie Down` (tumbarse), `Jump` (saltar), `Crouch Idle` (agachado), `Cheer` (brazos arriba).
  - Reacciones físicas: `Shove Hit`, `Limp Ragdoll`.
- **Ordenar, conectar y eliminar estados/transiciones:**
  - Arrastra un **nodo** para colocarlo donde quieras.
  - Arrastra desde el **puerto naranja** (derecha de un nodo) hasta otro nodo para crear una transición.
  - **Eliminar un estado:** pulsa el botón **`[x]`** en la esquina superior derecha del nodo, haz **clic derecho** sobre el nodo → **`Delete State`**, pulsa la tecla **`Supr` (`Delete`)** con el estado seleccionado, o usa el botón rojo **`Delete State`** (en la barra superior de *Motion Graph* o arriba del todo en el inspector derecho). Puedes borrar cualquier estado, incluso el último, o vaciar todo de golpe con **`Clear All`**.
  - **Eliminar una transición:** haz clic sobre la etiqueta de segundos en mitad de la curva y pulsa **`Supr` (`Delete`)** o **`Delete Selected Transition`** (o **`Remove Transition`** en *Outgoing Transitions*).
  - Clic derecho/medio y arrastrar sobre el fondo para mover el lienzo.
- **Editar un estado o transición (panel derecho del tab):**
  - Nombre, comportamiento base, duración, `Loop State`, velocidad, giro (`Facing Yaw`), fuerza motora, impulso de entrada y *override* de gravedad.
  - **Pose Modifiers:** agachado (`Crouch Depth`), altura de pelvis, escala de zancada/cadencia, inclinación de torso, giro de cabeza, brazos, codos, caderas, rodillas y oscilación de saludo.
  - **Condiciones de transición:** `After Duration`, `On Balance Lost`, `On Impact` y `Manual`, con tiempo de *cross-fade* (`Blend`).
- **Crear nuevos movimientos combinando otros (`Derive / Blend New Motion`):**
  - Selecciona el estado base (piernas/locomoción), elige el estado de origen del tren superior (*Upper-Body Source State*), ajusta el peso (*Blend Weight*) y pulsa **`Create Blended State`**.
  - También puedes usar **`Duplicate`** para derivar variantes (ej. `Walk` → `Injured Walk` o `Fast Jog`).
- **Demo incluida (`Square Patrol Demo`):**
  - Pulsa **`Square Patrol Demo`** para cargar el grafo de ejemplo (4× caminar 3 s + giro 90° izquierda, parar, agacharse y caminar agachado 3 s) con **`Follow Doll`** activado automáticamente.
- **Guardar / cargar grafos:** botones **`Save`** y **`Load`** (`assets/motion_graph.vggraph`).
- **Grabar la secuencia completa:** pulsa **`Play & Record Graph`** — ejecuta el grafo entero, graba automáticamente en *Timeline* y se detiene al terminar.

---

### 4.6 Crear Nuevos Movimientos Moviendo Extremidades

1. Carga un personaje con **`Rig`** o **`Spawn`** (ej. `brisa.glb` o `Anatomical Human`) en modo **`[EDIT]`**.
2. Haz **clic izquierdo directamente en la extremidad** del personaje dentro del **`Viewport`** (brazo, antebrazo, pierna, pecho, cabeza...) o elígela en la lista *Select Bone* del *Inspector*.
3. Arrastra el **ImGuizmo 3D** que aparece sobre el hueso (`E` para rotar, `W` para mover) o ajusta los sliders `Bone Rot Z / X`.
4. Pulsa **`Capture Pose -> Graph`** (en *Inspector*) o **`+ Capture Pose`** (en *Motion Graph*) para convertir esa postura en un nuevo estado animable (`Custom Pose #N`).
5. *(Opcional)* Para actualizar un estado ya existente con tu nueva pose, selecciónalo en el *Motion Graph* y pulsa **`Overwrite from Current Pose`**.
6. Usa **`Reset Pose`** para volver a la postura de reposo del rig.

---

### 4.7 Grabar y Exportar Animaciones (*Timeline*)

En el panel inferior **Timeline**:

1. Pulsa **`Rec Keyframes`** (o **`Play & Record Graph`** desde *Motion Graph*).
   - *(Opcional)* Marca **`Flesh Deltas`** antes de grabar si quieres incluir los desplazamientos de tejido blando por vértice en `.jton`.
   - *(Opcional)* Marca **`Rec Cam Track`** para muestrear la cámara cada 0.25 s en la pista *Cinematic Camera*.
   - Atajo global **`RecordToggle [F8]`** (remapeable en *Controls*): inicia/detiene la grabación, también dentro de `[POSSESS]`. **`Possess & Record`** entra en posesión (personaje, entidad seleccionada o humano anatómico) y graba; con HUD rojo **`REC`** en el *Viewport* e indicador `[REC CLIP]` en la barra superior.
2. Pulsa **`Stop Rec`** cuando quieras terminar (puedes revisar con **`Playback`** o el slider **`Scrub Frame`**).
3. Exporta con un clic:
   - **`Export .glb (Animated)`** → `exports/clysm_biomech_NNN.glb` (malla + materiales/colores `COLOR_0` + esqueleto + animación listos para **Godot / Blender / Clysm**).
   - **`Export .jton (Clysm)`** → `exports/clysm_anim_NNN.jton` (formato JSON v2 con huesos locales/rígidos, activaciones/tensiones musculares, rotura de ligamentos/tendones, estado de *Active Ragdoll* y deltas opcionales de carne).
   - **`Export CSV`** → `exports/clysm_anim.csv` (tabla de trayectorias de entidades o huesos).
   - **`Trim Clip In/Out`**: con un clip grabado, ajusta **`Set In`/`Set Out`** (o los campos `In`/`Out`) y pulsa **`Trim Clip`** para recortarlo antes de exportar.
   - **`Export HQ PNG Sequence`** → `exports/cinematic_NNN/frame_0000.png...` (a 30 o 60 FPS, siguiendo tu pista de **Cinematic Camera** si tiene keyframes o la cámara actual).

---

## 5. Estructura de Carpetas

```text
motorvg/
├── CMakeLists.txt
├── README.md              # Guía de ejecución y uso para usuarios (este archivo)
├── AGENTS.md              # Convenciones y reglas para asistentes de IA
├── assets/                # Personajes (.glb/.json), niveles, escenas y grafos (.vggraph)
├── docs/ai/               # CONTEXT, ARCHITECTURE, ROADMAP y WORKFLOW
├── include/vg/            # API pública de vg_engine (puro C++20 + GLM)
├── src/
│   ├── core/              # Núcleo base
│   ├── physics/           # Solver XPBD
│   ├── renderer/          # Renderizador PBR + Normal Maps + SSS + Shadow Mapping + COLOR_0
│   ├── debug_renderer/    # Render de depuración Raylib y grabadora de capturas
│   ├── editor/            # vg_editor (Clysm Physics Studio + vg_panel_*.hpp)
│   └── main.cpp           # vg_sandbox
├── tests/                 # Suite de tests headless (64/64 ctest)
├── exports/               # Salida de animaciones exportadas (.glb, .jton, .csv, secuencias PNG) [gitignored]
└── captures/              # Capturas y sesiones de depuración [F9]/[F10] [gitignored]
```
