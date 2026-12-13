# Launch the Tier-2 Native Quadrinator-Orca Desktop Slicer GUI via WSL2 (WSLg)
# Includes native "Quadrinator 4-Quad" option group under Process -> Quality.
param(
    [string]$ModelPath = ""
)

$ErrorActionPreference = "Stop"

if ($ModelPath -and (Test-Path $ModelPath)) {
    $abs = (Resolve-Path $ModelPath).Path
    Start-Process -FilePath "wscript.exe" -ArgumentList "`"$PSScriptRoot\launch_quadrinator_orca.vbs`" `"$abs`""
} else {
    Start-Process -FilePath "wscript.exe" -ArgumentList "`"$PSScriptRoot\launch_quadrinator_orca.vbs`""
}
