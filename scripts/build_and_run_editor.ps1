# Compila vg_editor en Release y lo ejecuta (Windows)
$ErrorActionPreference = "Stop"

$RootDir = Split-Path -Parent $PSScriptRoot
Push-Location $RootDir
try {
    Write-Host "[motorvg] Configurando CMake..." -ForegroundColor Cyan
    cmake -B build
    if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }

    Write-Host "[motorvg] Compilando vg_editor (Release)..." -ForegroundColor Cyan
    cmake --build build --config Release --target vg_editor
    if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }

    Write-Host "[motorvg] Arrancando vg_editor..." -ForegroundColor Green
    .\build\Release\vg_editor.exe
}
finally {
    Pop-Location
}
