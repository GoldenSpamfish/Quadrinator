# Create Windows Start Menu & Repo Root shortcuts for Quadrinator-Orca Desktop (works on any PC/username!)
param(
    [switch]$AlsoDesktop
)

$ErrorActionPreference = "Stop"

$repoRoot = (Resolve-Path (Join-Path $PSScriptRoot "..")).Path
$vbs = Join-Path $PSScriptRoot "launch_quadrinator_orca.vbs"
$ico = Join-Path $PSScriptRoot "Quadrinator-Orca.ico"

# Regenerate VBS dynamically so it works on any path/distro
$vbsBody = @"
' Silent Windows launcher for Quadrinator-Orca Desktop GUI (zero console window)
Set shell = CreateObject("WScript.Shell")
Dim cmd, i, arg
cmd = "wsl.exe -d Ubuntu-24.04 -e /usr/local/bin/quadrinator-orca"
For i = 0 To WScript.Arguments.Count - 1
    arg = Replace(WScript.Arguments(i), """", "\""")
    cmd = cmd & " """ & arg & """"
Next
shell.Run cmd, 0, False
"@
Set-Content -Path $vbs -Value $vbsBody -Encoding ASCII

$wsh = New-Object -ComObject WScript.Shell
$targets = @(
    (Join-Path $env:APPDATA "Microsoft\Windows\Start Menu\Programs\Quadrinator-Orca.lnk"),
    (Join-Path $repoRoot "Quadrinator-Orca.lnk")
)
if ($AlsoDesktop) {
    $targets += (Join-Path ([Environment]::GetFolderPath("Desktop")) "Quadrinator-Orca.lnk")
}

foreach ($lnkPath in $targets) {
    $sc = $wsh.CreateShortcut($lnkPath)
    $sc.TargetPath = "$env:SystemRoot\System32\wscript.exe"
    $sc.Arguments = "`"$vbs`""
    $sc.WorkingDirectory = $repoRoot
    if (Test-Path $ico) { $sc.IconLocation = "$ico,0" }
    $sc.Description = "Quadrinator-Orca (Tier-2 Native 4-Quad OrcaSlicer Fork)"
    $sc.Save()
    Write-Host "Installed shortcut: $lnkPath" -ForegroundColor Green
}
