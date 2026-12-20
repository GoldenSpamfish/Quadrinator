# Create Windows Start Menu & Repo Root shortcuts for Quadrinator-Orca Desktop (works on any PC/username!)
param(
    [switch]$AlsoDesktop
)

$ErrorActionPreference = "Stop"

$repoRoot = (Resolve-Path (Join-Path $PSScriptRoot "..")).Path
$vbs = Join-Path $PSScriptRoot "launch_quadrinator_orca.vbs"
$ico = Join-Path $PSScriptRoot "QuadSlicer.ico"
if (-not (Test-Path $ico)) { $ico = Join-Path $PSScriptRoot "Quadrinator-Orca.ico" }

# Auto-detect installed WSL Ubuntu distro (supports both Ubuntu-24.04 and Ubuntu)
$wslDistro = "Ubuntu"
try {
    $distros = (wsl.exe -l -q 2>$null) -replace "`0", "" | ForEach-Object { $_.Trim() } | Where-Object { $_ }
    if ($distros -contains "Ubuntu-24.04") { $wslDistro = "Ubuntu-24.04" }
    elseif ($distros -contains "Ubuntu") { $wslDistro = "Ubuntu" }
    elseif ($distros.Count -gt 0) { $wslDistro = $distros[0] }
} catch {}

# Regenerate VBS dynamically so it works on any path/distro
$vbsBody = @"
' Silent Windows launcher for Quadrinator-Orca Desktop GUI (zero console window)
Set shell = CreateObject("WScript.Shell")
Dim cmd, i, arg
cmd = "wsl.exe -d $wslDistro -e /usr/local/bin/quadrinator-orca"
For i = 0 To WScript.Arguments.Count - 1
    arg = Replace(WScript.Arguments(i), """", "\""")
    cmd = cmd & " """ & arg & """"
Next
shell.Run cmd, 0, False
"@
Set-Content -Path $vbs -Value $vbsBody -Encoding ASCII

$wsh = New-Object -ComObject WScript.Shell
$targets = @(
    (Join-Path $env:APPDATA "Microsoft\Windows\Start Menu\Programs\QuadSlicer.lnk"),
    (Join-Path $env:APPDATA "Microsoft\Windows\Start Menu\Programs\Quadrinator-Orca.lnk"),
    (Join-Path $repoRoot "QuadSlicer.lnk"),
    (Join-Path $repoRoot "Quadrinator-Orca.lnk")
)
if ($AlsoDesktop) {
    $targets += (Join-Path ([Environment]::GetFolderPath("Desktop")) "QuadSlicer.lnk")
    $targets += (Join-Path ([Environment]::GetFolderPath("Desktop")) "Quadrinator-Orca.lnk")
}

foreach ($lnkPath in $targets) {
    $sc = $wsh.CreateShortcut($lnkPath)
    $sc.TargetPath = "$env:SystemRoot\System32\wscript.exe"
    $sc.Arguments = "`"$vbs`""
    $sc.WorkingDirectory = $repoRoot
    if (Test-Path $ico) { $sc.IconLocation = "$ico,0" }
    $sc.Description = "QuadSlicer — Quadrinator 4x Native CAD-Proofed 3D Slicer"
    $sc.Save()
    Write-Host "Installed shortcut: $lnkPath" -ForegroundColor Green
}
