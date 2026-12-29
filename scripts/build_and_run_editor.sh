#!/usr/bin/env bash
# Compila vg_editor en Release y lo ejecuta (macOS / Ubuntu)
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT_DIR"

echo "[motorvg] Configurando CMake (Release)..."
cmake -B build -DCMAKE_BUILD_TYPE=Release

echo "[motorvg] Compilando vg_editor..."
if command -v nproc >/dev/null 2>&1; then
    JOBS="$(nproc)"
else
    JOBS="$(sysctl -n hw.ncpu 2>/dev/null || echo 4)"
fi
cmake --build build --config Release --target vg_editor -j "$JOBS"

echo "[motorvg] Arrancando vg_editor..."
./build/vg_editor
