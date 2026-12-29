# Arquitectura Técnica — motorvg

## 1. Paradigma Físico: XPBD (Extended Position Based Dynamics)
XPBD resuelve las limitaciones del PBD clásico introduciendo la **elasticidad física real (compliance $\alpha$)** independiente del paso de tiempo y del número de iteraciones.

### Variables de Estado (SoA)
Para cada partícula $i$:
- `x[i]`: Posición actual (`Vec3`)
- `prev_x[i]`: Posición previa (`Vec3`)
- `v[i]`: Velocidad lineal (`Vec3`)
- `inv_mass[i]`: Inversa de la masa ($1/m$, $0$ para objetos estáticos) (`float`)

### Algoritmo del Paso de Simulación (Substep $h$)
Para cada *substep* $s = 1 \dots N_{\text{substeps}}$ con $h = \Delta t / N_{\text{substeps}}$:
1. **Predicción (Integración explícita):**
   $$v_i \leftarrow v_i + h \cdot g$$
   $$x_{\text{prev}, i} \leftarrow x_i$$
   $$x_i \leftarrow x_i + h \cdot v_i$$
2. **Resolución de Restricciones (Constraint Projection):**
   Iterar sobre todas las restricciones activas (distancia, volumen, colisión) actualizando $x_i$ usando el multiplicador de Lagrange $\Delta\lambda$:
   $$\Delta\lambda = \frac{-C(x) - \tilde{\alpha}\lambda}{\sum w_i |\nabla C_i(x)|^2 + \tilde{\alpha}}, \quad \tilde{\alpha} = \frac{\alpha}{h^2}$$
   $$x_i \leftarrow x_i + w_i \Delta\lambda \nabla C_i(x)$$
3. **Actualización de Velocidades:**
   $$v_i \leftarrow \frac{x_i - x_{\text{prev}, i}}{h}$$
4. **Amortiguamiento (Damping) opcional:** Aplicar amortiguamiento global o por restricción para evitar oscilaciones numéricas.

## 2. Estructuras de Datos Clave
- **`ParticleSystem`**: Contenedor SoA de todas las partículas del mundo físico.
- **`DistanceConstraint`**: Indices `(idx_a, idx_b)`, longitud en reposo `rest_length`, elasticidad `compliance`, acumulador `lambda`.
- **`VolumeConstraint` (Soft-Body 3D)**: Indices de tetraedro `(a, b, c, d)`, volumen en reposo `rest_volume`, `compliance`.
- **`SpatialHashGrid`**: Estructura de *Broadphase* ligera y rápida para detectar colisiones entre miles de partículas o primitivas sin depender inicialmente de árboles complejos.

## 3. Bucle de Simulación Desacoplado
```cpp
// Pseudocódigo en src/app/main.cpp
double accumulator = 0.0;
const double fixedDt = 1.0 / 60.0;

while (running) {
    double frameTime = getDeltaTime();
    accumulator += std::min(frameTime, 0.25); // Evitar "spiral of death"

    while (accumulator >= fixedDt) {
        physicsWorld.step(fixedDt, /*substeps=*/8);
        accumulator -= fixedDt;
    }

    float alpha = static_cast<float>(accumulator / fixedDt);
    renderer.renderDebug(physicsWorld, alpha);
}
```

## 4. Debug Renderer (Estrategia Minimalista)
En lugar de materiales PBR, el renderizador expone primitivas de depuración:
- `drawPoint(pos, color, size)` — Para nodos físicos.
- `drawLine(a, b, color)` — Para restricciones de distancia/vigas (coloreadas de verde a rojo según su tensión $|\Delta\lambda|$).
- `drawWireMesh(vertices, indices, color)` — Para visualizar la deformación de cuerpos blandos.