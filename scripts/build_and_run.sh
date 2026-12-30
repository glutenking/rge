#!/usr/bin/env bash
# Compila motorvg en Release y ejecuta vg_sandbox (macOS / Ubuntu)
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT_DIR"

echo "[motorvg] Configurando CMake (Release)..."
cmake -B build -DCMAKE_BUILD_TYPE=Release

echo "[motorvg] Compilando..."
if command -v nproc >/dev/null 2>&1; then
    JOBS="$(nproc)"
else
    JOBS="$(sysctl -n hw.ncpu 2>/dev/null || echo 4)"
fi
cmake --build build --config Release --target vg_sandbox -j "$JOBS"

echo "[motorvg] Arrancando vg_sandbox..."
./build/vg_sandbox
