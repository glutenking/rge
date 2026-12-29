#!/usr/bin/env bash
# Ejecuta vg_sandbox sin recompilar (macOS / Ubuntu)
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT_DIR"

BIN="./build/vg_sandbox"
if [[ ! -x "$BIN" ]]; then
    echo "[motorvg] No se encontro $BIN. Ejecuta primero ./scripts/build_and_run.sh" >&2
    exit 1
fi

echo "[motorvg] Arrancando $BIN..."
"$BIN"
