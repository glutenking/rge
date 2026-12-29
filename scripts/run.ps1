# Ejecuta vg_sandbox sin recompilar (Windows)
$ErrorActionPreference = "Stop"

$RootDir = Split-Path -Parent $PSScriptRoot
Push-Location $RootDir
try {
    $Exe = ".\build\Release\vg_sandbox.exe"
    if (-not (Test-Path $Exe)) {
        $Exe = ".\build\Debug\vg_sandbox.exe"
    }
    if (-not (Test-Path $Exe)) {
        Write-Error "[motorvg] No se encontro vg_sandbox.exe. Ejecuta primero .\scripts\build_and_run.ps1"
        exit 1
    }

    Write-Host "[motorvg] Arrancando $Exe..." -ForegroundColor Green
    & $Exe
}
finally {
    Pop-Location
}
