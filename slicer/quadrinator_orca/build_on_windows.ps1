<#
.SYNOPSIS
    Native Windows 10/11 MSVC build & install script for Tier-2 Quadrinator-Orca C++.
.DESCRIPTION
    Clones SoftFever/OrcaSlicer at the locked commit, applies all Quadrinator Tier-2 C++
    patches (including Rev 5.x CAD toolhead preview & adaptive scale modes), compiles
    natively with Visual Studio 2022 (x64) for full native NVIDIA/AMD/Intel GPU OpenGL,
    seeds Quadrinator 4-Quad presets, and installs Start Menu & repo shortcuts.
.EXAMPLE
    .\slicer\quadrinator_orca\build_on_windows.ps1
#>
param(
    [string]$OrcaDir = "C:\Engineering\quadrinator-orca",
    [switch]$SkipDeps,
    [switch]$AlsoDesktop
)

$ErrorActionPreference = "Stop"

$ScriptDir = Split-Path -Parent $MyInvocation.MyCommand.Path
$RepoRoot  = (Resolve-Path (Join-Path $ScriptDir "..\..")).Path
$OrcaCommit = "44305b1178e994178a0de95a355b68b4d7ce9728"

Write-Host "=== [1/5] Checking Native Windows Build Prerequisites (VS 2022 + CMake + Git + Perl) ===" -ForegroundColor Cyan

# Locate Visual Studio 2022 via vswhere
$vswhere = "${env:ProgramFiles(x86)}\Microsoft Visual Studio\Installer\vswhere.exe"
$vsPath = $null
if (Test-Path $vswhere) {
    $vsPath = & $vswhere -latest -products * -requires Microsoft.VisualStudio.Component.VC.Tools.x86.x64 -property installationPath
}
if (-not $vsPath) {
    Write-Host "ERROR: Visual Studio 2022 C++ Build Tools not found!" -ForegroundColor Red
    Write-Host "Install in an Administrator PowerShell (no reboot needed):" -ForegroundColor Yellow
    Write-Host "  1) Download VS 2022 Build Tools: https://aka.ms/vs/17/release/vs_BuildTools.exe"
    Write-Host "     Run: vs_BuildTools.exe --quiet --wait --norestart --add Microsoft.VisualStudio.Workload.VCTools --includeRecommended"
    Write-Host "  2) Install Kitware CMake (x64) & Strawberry Perl, then re-run this script!"
    exit 1
}
$vcvars = Join-Path $vsPath "VC\Auxiliary\Build\vcvars64.bat"
if (-not (Test-Path $vcvars)) {
    throw "vcvars64.bat not found at $vcvars"
}
if (-not (Get-Command cmake -ErrorAction SilentlyContinue)) {
    throw "CMake not found on PATH! Install Kitware CMake (ensure it appears BEFORE Strawberry Perl on PATH)."
}
if (-not (Get-Command git -ErrorAction SilentlyContinue)) {
    throw "Git not found on PATH!"
}
Write-Host "  Found VS 2022: $vsPath" -ForegroundColor Green

Write-Host "=== [2/5] Cloning OrcaSlicer ($OrcaCommit) into $OrcaDir ===" -ForegroundColor Cyan
if (-not (Test-Path (Join-Path $OrcaDir ".git"))) {
    New-Item -ItemType Directory -Force -Path $OrcaDir | Out-Null
    Push-Location $OrcaDir
    try {
        git init
        git remote add origin https://github.com/SoftFever/OrcaSlicer.git
        git fetch --depth 1 origin $OrcaCommit
        git checkout FETCH_HEAD
    } finally {
        Pop-Location
    }
}

Write-Host "=== [3/5] Applying Quadrinator Tier-2 C++ Patches & Copying Rev 5.x CAD Toolhead ===" -ForegroundColor Cyan
python (Join-Path $ScriptDir "apply_quadrinator_patch.py") $OrcaDir
if ($LASTEXITCODE -ne 0) { throw "apply_quadrinator_patch.py failed!" }

$modelsDir = Join-Path $OrcaDir "resources\models"
New-Item -ItemType Directory -Force -Path $modelsDir | Out-Null
$rev5Stl = Join-Path $RepoRoot "cad\exports\toolhead_rev5_moving.stl"
$rev4Stl = Join-Path $RepoRoot "cad\exports\toolhead_rev4_moving.stl"
if (Test-Path $rev5Stl) {
    Copy-Item $rev5Stl (Join-Path $modelsDir "quadrinator_toolhead.stl") -Force
    Write-Host "  Installed Rev 5.x CAD toolhead STL for OrcaSlicer 3D preview." -ForegroundColor Green
} elseif (Test-Path $rev4Stl) {
    Copy-Item $rev4Stl (Join-Path $modelsDir "quadrinator_toolhead.stl") -Force
}

Write-Host "=== [4/5] Compiling OrcaSlicer Native Windows x64 (VS 2022 Release) ===" -ForegroundColor Cyan
$buildArg = if ($SkipDeps) { "slicer" } else { "" }
$cmdLine = "call `"$vcvars`" && cd /d `"$OrcaDir`" && build_release_vs2022.bat $buildArg"
cmd.exe /c $cmdLine
if ($LASTEXITCODE -ne 0) { throw "OrcaSlicer MSVC build failed (exit $LASTEXITCODE)" }

Write-Host "=== [5/5] Seeding Quadrinator Presets & Installing Native Windows Shortcuts ===" -ForegroundColor Cyan
$exeCandidates = @(
    (Join-Path $OrcaDir "build\src\Release\orca-slicer.exe"),
    (Join-Path $OrcaDir "build\package\orca-slicer.exe")
)
$orcaExe = $exeCandidates | Where-Object { Test-Path $_ } | Select-Object -First 1
if (-not $orcaExe) {
    throw "Build succeeded but orca-slicer.exe not found in $($exeCandidates -join ', ')"
}

$dataDir = Join-Path $env:APPDATA "QuadrinatorOrca"
New-Item -ItemType Directory -Force -Path (Join-Path $dataDir "user\default\machine") | Out-Null
New-Item -ItemType Directory -Force -Path (Join-Path $dataDir "user\default\process") | Out-Null
New-Item -ItemType Directory -Force -Path (Join-Path $dataDir "user\default\filament") | Out-Null

$wsh = New-Object -ComObject WScript.Shell
$ico = Join-Path $RepoRoot "slicer\Quadrinator-Orca.ico"
$targets = @(
    (Join-Path $env:APPDATA "Microsoft\Windows\Start Menu\Programs\Quadrinator-Orca.lnk"),
    (Join-Path $RepoRoot "Quadrinator-Orca.lnk")
)
if ($AlsoDesktop) {
    $targets += (Join-Path ([Environment]::GetFolderPath("Desktop")) "Quadrinator-Orca.lnk")
}
foreach ($lnkPath in $targets) {
    $sc = $wsh.CreateShortcut($lnkPath)
    $sc.TargetPath = $orcaExe
    $sc.Arguments = "--datadir `"$dataDir`""
    $sc.WorkingDirectory = $RepoRoot
    if (Test-Path $ico) { $sc.IconLocation = "$ico,0" }
    $sc.Description = "Quadrinator-Orca Native Windows (Tier-2 4-Quad OrcaSlicer Fork)"
    $sc.Save()
    Write-Host "  Installed shortcut: $lnkPath -> $orcaExe" -ForegroundColor Green
}

Write-Host "`nDONE! Launch 'Quadrinator-Orca' from Start Menu or $RepoRoot\Quadrinator-Orca.lnk" -ForegroundColor Green
