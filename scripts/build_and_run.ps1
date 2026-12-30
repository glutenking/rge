# Compila motorvg en Release y ejecuta vg_sandbox (Windows)
$ErrorActionPreference = "Stop"

$RootDir = Split-Path -Parent $PSScriptRoot
Push-Location $RootDir
try {
    Write-Host "[motorvg] Configurando CMake..." -ForegroundColor Cyan
    cmake -B build
    if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }

    Write-Host "[motorvg] Compilando Release..." -ForegroundColor Cyan
    cmake --build build --config Release --target vg_sandbox
    if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }

    Write-Host "[motorvg] Arrancando vg_sandbox..." -ForegroundColor Green
    .\build\Release\vg_sandbox.exe
}
finally {
    Pop-Location
}
