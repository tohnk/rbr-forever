<#
.SYNOPSIS
Packages RSF-RBR as a portable Windows desktop distribution under out\dist\.

.DESCRIPTION
Builds `rbr-viewer` with `--features gui-subsystem` (suppressing the console window on
Explorer double-click unless `-Console` is specified), generates a multi-size Windows `.ico`,
stages `rsf-rbr.exe`, `rsf-rbr.ico`, `LicenseDejaVu.txt`, `README.txt` (and optional
`portable.txt`), runs isolated `C:\` smoke checks, and produces a portable `.zip`.
#>
[CmdletBinding()]
param(
    [switch]$SkipBuild,
    [switch]$Console,
    [switch]$Portable,
    [switch]$NoZip,
    [switch]$NoSmoke,
    [string]$Arch = "x64",
    [string]$OutDir = ""
)

$ErrorActionPreference = "Stop"

$ScriptDir = Split-Path -Parent $MyInvocation.MyCommand.Path
$RepoRoot = (Resolve-Path (Join-Path $ScriptDir "..\..")).Path
if ([string]::IsNullOrWhiteSpace($OutDir)) {
    $OutDir = Join-Path $RepoRoot "out\dist"
}
New-Item -ItemType Directory -Force -Path $OutDir | Out-Null
$OutDir = (Resolve-Path $OutDir).Path

if (-not $SkipBuild) {
    Write-Host "==> Building release rbr-viewer..."
    Push-Location $RepoRoot
    try {
        if ($Console) {
            & cargo build --release -p rbr-viewer
        } else {
            & cargo build --release -p rbr-viewer --features gui-subsystem
        }
        if ($LASTEXITCODE -ne 0) {
            throw "cargo build failed with exit code $LASTEXITCODE"
        }
    } finally {
        Pop-Location
    }
}

$BinSrc = Join-Path $RepoRoot "target\release\rbr-viewer.exe"
if (-not (Test-Path -LiteralPath $BinSrc)) {
    throw "Release binary not found at $BinSrc"
}

$IconDir = Join-Path $OutDir "icons"
Write-Host "==> Generating multi-size Windows icon..."
$Python = Get-Command python -ErrorAction SilentlyContinue
if (-not $Python) { $Python = Get-Command py -ErrorAction SilentlyContinue }
if (-not $Python) { throw "Python 3 is required to generate rsf-rbr.ico" }
& $Python.Source -B (Join-Path $RepoRoot "packaging\icons\generate_icons.py") --out-dir $IconDir --ico
if ($LASTEXITCODE -ne 0) {
    throw "generate_icons.py failed with exit code $LASTEXITCODE"
}

$StageName = "rsf-rbr-windows-$Arch"
$StageDir = Join-Path $OutDir $StageName
if (Test-Path -LiteralPath $StageDir) {
    Remove-Item -Recurse -Force -LiteralPath $StageDir
}
New-Item -ItemType Directory -Force -Path $StageDir | Out-Null

Copy-Item -LiteralPath $BinSrc -Destination (Join-Path $StageDir "rsf-rbr.exe")
Copy-Item -LiteralPath (Join-Path $IconDir "rsf-rbr.ico") -Destination (Join-Path $StageDir "rsf-rbr.ico")
Copy-Item -LiteralPath (Join-Path $RepoRoot "crates\rbr-render\assets\fonts\LicenseDejaVu.txt") -Destination (Join-Path $StageDir "LicenseDejaVu.txt")

if ($Portable) {
    Set-Content -Path (Join-Path $StageDir "portable.txt") -Value "Portable mode enabled: config and saves are stored in this folder." -Encoding UTF8
}

$ReadmeText = @"
RSF-RBR Native Rally Simulator (Windows Portable Build)
=======================================================

Quick Start:
  1. Double-click rsf-rbr.exe to launch directly into the Game-Folder Setup screen.
  2. Click "BROWSE...", drag-and-drop your RallySimFans RBR folder onto the window,
     or paste the path (Ctrl+V), then press Enter to launch into the menu.

Optional Desktop Shortcut with Icon (PowerShell):
  `$ws = New-Object -ComObject WScript.Shell
  `$sc = `$ws.CreateShortcut("`$env:USERPROFILE\Desktop\RSF-RBR.lnk")
  `$sc.TargetPath = (Resolve-Path .\rsf-rbr.exe).Path
  `$sc.IconLocation = (Resolve-Path .\rsf-rbr.ico).Path
  `$sc.Save()

Runtime Prerequisites:
  - DirectX 12 or Vulkan capable GPU driver
  - Microsoft Visual C++ Redistributable (vcruntime140.dll)

Config & Saves Paths:
  - Default config/saves: %APPDATA%\RSF-RBR\{app_config.ini, saves\}
  - Portable mode:        create an empty portable.txt next to rsf-rbr.exe
  - Env overrides:        RBR_GAME_ROOT, RBR_SAVES_DIR, RBR_CONFIG_DIR
  - CLI tip (GUI build):  pipe stdout/stderr (`.\rsf-rbr.exe --help 2>&1 | Out-Host`)
                          or package with `-Console` for console-attached CLI output.
"@
Set-Content -Path (Join-Path $StageDir "README.txt") -Value $ReadmeText -Encoding UTF8

if (-not $NoSmoke) {
    Write-Host "==> Running isolated C:\ smoke checks..."
    $SmokeTmp = Join-Path ([System.IO.Path]::GetTempPath()) ("rsf_rbr_smoke_" + [System.Guid]::NewGuid().ToString("N"))
    New-Item -ItemType Directory -Force -Path $SmokeTmp | Out-Null
    $OldCfg = $env:RBR_CONFIG_DIR
    $OldSaves = $env:RBR_SAVES_DIR
    $env:RBR_CONFIG_DIR = Join-Path $SmokeTmp "cfg"
    $env:RBR_SAVES_DIR = Join-Path $SmokeTmp "saves"
    $ExePath = Join-Path $StageDir "rsf-rbr.exe"
    Push-Location "$env:SystemDrive\"
    try {
        $HelpOut = (& $ExePath --help 2>&1 | Out-String)
        if ($LASTEXITCODE -ne 0 -or $HelpOut -notmatch "Usage:") {
            throw "--help smoke check failed (exit=$LASTEXITCODE)"
        }
        $null = (& $ExePath --list-inputs 2>&1)
        if ($LASTEXITCODE -ne 0) {
            throw "--list-inputs smoke check failed (exit=$LASTEXITCODE)"
        }
    } finally {
        Pop-Location
        $env:RBR_CONFIG_DIR = $OldCfg
        $env:RBR_SAVES_DIR = $OldSaves
        Remove-Item -Recurse -Force -LiteralPath $SmokeTmp -ErrorAction SilentlyContinue
    }
}

if (-not $NoZip) {
    $ZipOut = Join-Path $OutDir "$StageName.zip"
    if (Test-Path -LiteralPath $ZipOut) {
        Remove-Item -Force -LiteralPath $ZipOut
    }
    Write-Host "==> Creating ZIP archive: $ZipOut"
    Compress-Archive -Path $StageDir -DestinationPath $ZipOut -Force
}

Write-Host "==> Packaged Windows bundle successfully: $StageDir"
