# AGENTS.md — Instrucciones para Asistentes de IA (motorvg)

> **Regla de oro para agentes (Antigravity):** Este archivo es el punto de entrada obligatorio. Antes de generar o modificar código, consulta **únicamente** el documento necesario en `/docs/ai/` para ahorrar contexto y tokens.

## 1. Mapa de Documentación (`/docs/ai/`)
- **`/docs/ai/CONTEXT.md`** — Visión del motor, stack tecnológico (C++20, XPBD, DOD/SoA) y reglas estrictas de arquitectura. *(Leer siempre al iniciar una tarea nueva).*
- **`/docs/ai/ARCHITECTURE.md`** — Fórmulas matemáticas del solver XPBD, estructuras de datos y bucle de simulación. *(Leer solo al tocar `core_physics`).*
- **`/docs/ai/ROADMAP.md`** — Lista de hitos y criterios de validación. *(Leer para verificar el estado actual y el siguiente paso).*

## 2. Convenciones de Nomenclatura (Estrictas)

Todo símbolo propio del motor debe usar el prefijo **`VG`** (en mayúsculas o minúsculas según el tipo) para evitar colisiones con librerías externas (`glm`, `std`, etc.) y hacer evidente qué pertenece al núcleo de `motorvg`.

| Categoría | Formato | Ejemplo |
| :--- | :--- | :--- |
| **Namespace principal** | `vg` | `namespace vg { ... }` |
| **Clases y Structs** | `VG_PascalCase` | `VG_ParticleSystem`, `VG_DistanceConstraint` |
| **Componentes (ECS / Física)** | `VG_Feature` (`VG_PascalCase`) | `VG_Transform`, `VG_SoftBody`, `VG_RigidBody` |
| **Variables globales / de motor** | `vg_snake_case` | `vg_fixed_dt`, `vg_substeps`, `vg_gravity` |
| **Variables locales y parámetros** | `snake_case` | `delta_time`, `inv_mass`, `rest_length` |
| **Miembros de clase / struct** | `m_snake_case` | `m_positions`, `m_inv_masses`, `m_compliance` |
| **Funciones y Métodos** | `vg_camelCase` (libres) / `camelCase` (métodos) | `vg_initPhysics()`, `world.step()`, `solver.solve()` |
| **Constantes / `constexpr`** | `VG_SCREAMING_SNAKE_CASE` | `VG_MAX_PARTICLES`, `VG_DEFAULT_SUBSTEPS` |
| **Macros / Preprocesador** | `VG_SCREAMING_SNAKE_CASE` | `VG_ASSERT(x)`, `VG_ENABLE_PROFILING` |
| **Archivos (`.h` / `.cpp`)** | `vg_snake_case` | `vg_particle_system.h`, `vg_xpbd_solver.cpp` |
| **Carpetas de módulos** | `snake_case` | `src/core_physics/`, `src/debug_renderer/` |

### Reglas Adicionales de Estilo
1. **Tipos de tamaño fijo:** Usar `<cstdint>` (`uint32_t`, `int32_t`, `size_t`) para índices de partículas y restricciones. Prohibido usar `long` o `unsigned int` genérico.
2. **Matemáticas:** En el código, usar los tipos de `GLM` con alias propios del motor si se abstraen (`using VG_Vec3 = glm::vec3;`, `using VG_Quat = glm::quat;`).
3. **Sufijos de unidades (opcional pero recomendado):** Cuando una variable represente una magnitud física crítica, añadir sufijo claro (`_sec`, `_hz`, `_rad`, `_kg`, `_m`). Ejemplo: `vg_fixed_dt_sec = 1.0f / 60.0f;`.

## 3. Protocolo de Trabajo para el Agente
1. **Confirmar el Hito:** Indicar brevemente en qué hito de `ROADMAP.md` encaja el cambio.
2. **Respetar DOD/SoA:** No introducir `std::vector<VG_Particle>` (AoS) ni asignaciones dinámicas (`new`/`malloc`/`push_back`) dentro de `step()`.
3. **Mantener `core_physics` puro:** Prohibido incluir headers gráficos, de ventana o de sistema operativo dentro de `src/core_physics/`.
4. **Cambios atómicos:** Generar código mínimo, compilable y fácil de probar antes de añadir características extra.