# Ejecuta vg_editor sin recompilar (Windows)
$ErrorActionPreference = "Stop"

$RootDir = Split-Path -Parent $PSScriptRoot
Push-Location $RootDir
try {
    $Exe = ".\build\Release\vg_editor.exe"
    if (-not (Test-Path $Exe)) {
        $Exe = ".\build\Debug\vg_editor.exe"
    }
    if (-not (Test-Path $Exe)) {
        Write-Error "[motorvg] No se encontro vg_editor.exe. Ejecuta primero .\scripts\build_and_run_editor.ps1"
        exit 1
    }

    Write-Host "[motorvg] Arrancando $Exe..." -ForegroundColor Green
    & $Exe
}
finally {
    Pop-Location
}
