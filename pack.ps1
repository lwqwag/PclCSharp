<#
.SYNOPSIS
    Package PclCSharp build outputs into runtime / lib / demo zip archives.

.DESCRIPTION
    Produces three zip archives that correspond to the three publish components:

      runtime-<Version>-win-x64.zip  – native C++ DLLs + PCL/VTK/Boost runtime DLLs
      lib-<Version>.zip              – .NET algorithm and point cloud wrapper DLLs
      demo-<Version>-win-x64.zip    – WpfHelixDemo self-contained publish + runtime DLLs

    The script is idempotent: it can be run multiple times and will overwrite
    any previously created archives.

.PARAMETER Version
    Version string to embed in the archive names (e.g. "1.0.0").
    Defaults to the GITHUB_REF_NAME environment variable (with a leading "v"
    stripped), or "0.0.0" if neither is set.

.PARAMETER OutDir
    Directory to write the zip archives into.  Defaults to "dist" under the
    repository root.

.PARAMETER RepoRoot
    Repository root directory.  Defaults to the directory that contains this
    script.

.EXAMPLE
    .\pack.ps1 -Version 1.2.3

.EXAMPLE
    .\pack.ps1 -Version 1.2.3 -OutDir C:\publish
#>
[CmdletBinding()]
param(
    [string] $Version  = "",
    [string] $OutDir   = "dist",
    [string] $RepoRoot = ""
)

Set-StrictMode -Version Latest
$ErrorActionPreference = "Stop"

# ---------------------------------------------------------------------------
# Helpers
# ---------------------------------------------------------------------------
function Write-Step([string]$msg) {
    Write-Host ""
    Write-Host "==> $msg" -ForegroundColor Cyan
}

function New-ZipFrom([string]$srcDir, [string]$zipPath) {
    if (Test-Path $zipPath) { Remove-Item $zipPath -Force }
    Add-Type -AssemblyName System.IO.Compression.FileSystem
    [System.IO.Compression.ZipFile]::CreateFromDirectory($srcDir, $zipPath)
    $size = (Get-Item $zipPath).Length / 1MB
    Write-Host ("  Created: {0}  ({1:N1} MB)" -f $zipPath, $size)
}

# ---------------------------------------------------------------------------
# Resolve paths / version
# ---------------------------------------------------------------------------
if (-not $RepoRoot) { $RepoRoot = $PSScriptRoot }
$RepoRoot = (Resolve-Path $RepoRoot).Path

if (-not $Version) {
    $ref = $env:GITHUB_REF_NAME
    if ($ref) { $Version = $ref -replace '^v', '' }
    else       { $Version = "0.0.0" }
}

$OutDir = Join-Path $RepoRoot $OutDir
if (-not (Test-Path $OutDir)) { New-Item -ItemType Directory -Path $OutDir | Out-Null }
$OutDir = (Resolve-Path $OutDir).Path

Write-Host "Version  : $Version"
Write-Host "RepoRoot : $RepoRoot"
Write-Host "OutDir   : $OutDir"

$binDir      = Join-Path $RepoRoot "bin"
$dependDir   = Join-Path $RepoRoot "depend\x64"
$demoPublish = Join-Path $RepoRoot "samples\WpfHelixDemo\publish"

$nativeDllNames = @("PclCSharp.Native.Algorithms.dll", "PclCSharp.Native.PointCloud.dll")
$managedDllNames = @("PclCSharp.Algorithms.dll", "PclCSharp.PointCloud.dll")
$managedPdbNames = $managedDllNames | ForEach-Object { [IO.Path]::ChangeExtension($_, ".pdb") }
$legacyDllNames = @(
    "PclCSharp.dll", "PointCloudSharpDll.dll", "PclDll.dll", "PointCloudDll.dll"
)
$wrapperDllNames = $nativeDllNames + $managedDllNames + $legacyDllNames
$demoExcludedDllNames = $nativeDllNames + $legacyDllNames
$nativeDlls = @(if (Test-Path $binDir) {
    Get-ChildItem $binDir -Filter "*.dll" -File | Where-Object { $_.Name -in $nativeDllNames }
})
$runtimeDependencies = @(if (Test-Path $dependDir) {
    Get-ChildItem $dependDir -Filter "*.dll" -File | Where-Object { $_.Name -notin $wrapperDllNames }
})

# ===========================================================================
# 1. runtime-<version>-win-x64.zip
#    Contents: native C++ wrapper DLLs + PCL/VTK/Boost/FLANN runtime DLLs
# ===========================================================================
Write-Step "Packaging runtime"

$runtimeStage = Join-Path $env:TEMP "pclcsharp-runtime-$Version"
if (Test-Path $runtimeStage) { Remove-Item $runtimeStage -Recurse -Force }
New-Item -ItemType Directory -Path $runtimeStage | Out-Null

$nativeDlls | Copy-Item -Destination $runtimeStage -Force
$runtimeDependencies | Copy-Item -Destination $runtimeStage -Force

# Third-party attribution for the redistributed runtime binaries.
$noticeFile = Join-Path $RepoRoot "depend\THIRD-PARTY-NOTICES.md"
if (Test-Path $noticeFile) { Copy-Item $noticeFile -Destination $runtimeStage -Force }
$licenseDir = Join-Path $RepoRoot "depend\licenses"
if (Test-Path $licenseDir) {
    $stageLicenses = Join-Path $runtimeStage "licenses"
    New-Item -ItemType Directory -Force -Path $stageLicenses | Out-Null
    Get-ChildItem $licenseDir -Filter *.txt -File | Copy-Item -Destination $stageLicenses -Force
}

Write-Host "  Files in runtime package: $((Get-ChildItem $runtimeStage).Count)"
$runtimeZip = Join-Path $OutDir "runtime-$Version-win-x64.zip"
New-ZipFrom $runtimeStage $runtimeZip
Remove-Item $runtimeStage -Recurse -Force

# ===========================================================================
# 2. lib-<version>.zip
#    Contents: managed algorithm and point cloud DLLs with optional PDBs
# ===========================================================================
Write-Step "Packaging lib"

$libStage = Join-Path $env:TEMP "pclcsharp-lib-$Version"
if (Test-Path $libStage) { Remove-Item $libStage -Recurse -Force }
New-Item -ItemType Directory -Path $libStage | Out-Null

if (Test-Path $binDir) {
    Get-ChildItem $binDir -File |
        Where-Object { $_.Name -in $managedDllNames -or $_.Name -in $managedPdbNames } |
        Copy-Item -Destination $libStage -Force
}

Write-Host "  Files in lib package: $((Get-ChildItem $libStage).Count)"
$libZip = Join-Path $OutDir "lib-$Version.zip"
New-ZipFrom $libStage $libZip
Remove-Item $libStage -Recurse -Force

# ===========================================================================
# 3. demo-<version>-win-x64.zip
#    Contents: WpfHelixDemo self-contained publish output + runtime DLLs
# ===========================================================================
Write-Step "Packaging demo"

$demoStage = Join-Path $env:TEMP "pclcsharp-demo-$Version"
if (Test-Path $demoStage) { Remove-Item $demoStage -Recurse -Force }
New-Item -ItemType Directory -Path $demoStage | Out-Null

# Self-contained dotnet publish output for WpfHelixDemo
if (Test-Path $demoPublish) {
    Get-ChildItem $demoPublish | Where-Object { $_.PSIsContainer -or $_.Name -notin $demoExcludedDllNames } |
        Copy-Item -Destination $demoStage -Recurse -Force
} else {
    Write-Warning "Demo publish output not found at: $demoPublish"
}

# Copy native C++ DLLs into the demo package so it is self-contained
$nativeDlls | Copy-Item -Destination $demoStage -Force

# Copy PCL/VTK/Boost runtime DLLs so the demo runs without separate installation
$runtimeDependencies | Copy-Item -Destination $demoStage -Force

if (Test-Path $noticeFile) { Copy-Item $noticeFile -Destination $demoStage -Force }
if (Test-Path $licenseDir) {
    $stageLicenses = Join-Path $demoStage "licenses"
    New-Item -ItemType Directory -Force -Path $stageLicenses | Out-Null
    Get-ChildItem $licenseDir -Filter *.txt -File | Copy-Item -Destination $stageLicenses -Force
}

Write-Host "  Files in demo package: $((Get-ChildItem $demoStage).Count)"
$demoZip = Join-Path $OutDir "demo-$Version-win-x64.zip"
New-ZipFrom $demoStage $demoZip
Remove-Item $demoStage -Recurse -Force

# ===========================================================================
# Summary
# ===========================================================================
Write-Host ""
Write-Host "Release packages written to: $OutDir" -ForegroundColor Green
Get-ChildItem $OutDir -Filter "*.zip" |
    Select-Object Name, @{N="Size (MB)"; E={ "{0:N1}" -f ($_.Length / 1MB) }} |
    Format-Table -AutoSize
