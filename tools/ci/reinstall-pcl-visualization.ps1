param(
    [string] $VcpkgRoot = "D:\pkg",
    [string] $Triplet = "x64-windows-release",
    [string] $RepoRoot = "D:\Github\PclCSharp",
    [switch] $KeepExisting,
    [switch] $SkipProjectBuild
)

Set-StrictMode -Version Latest
$ErrorActionPreference = "Stop"

function Write-Step([string] $Message) {
    Write-Host ""
    Write-Host "==> $Message" -ForegroundColor Cyan
}

$vcpkg = Join-Path $VcpkgRoot "vcpkg.exe"
if (-not (Test-Path $vcpkg)) {
    throw "vcpkg.exe not found: $vcpkg"
}

$overlay = Join-Path $RepoRoot "tools\vcpkg\triplets"
if (-not (Test-Path $overlay)) {
    throw "overlay triplet directory not found: $overlay"
}

$installed = Join-Path $VcpkgRoot "installed\$Triplet"
$visualizationDll = Join-Path $installed "bin\pcl_visualization.dll"
$visualizationLib = Join-Path $installed "lib\pcl_visualization.lib"
$visualizationHeader = Join-Path $installed "include\pcl\visualization\range_image_visualizer.h"
$nurbsHeader = Join-Path $installed "include\pcl\surface\on_nurbs\fitting_surface_pdm.h"

Write-Step "PCL visualization reinstall"
Write-Host "  vcpkg   : $vcpkg"
Write-Host "  triplet : $Triplet"
Write-Host "  overlay : $overlay"
Write-Host "  Note    : this can rebuild PCL and VTK and take 20-60+ minutes."

if (-not $KeepExisting) {
    Write-Step "Removing the existing PCL package"
    & $vcpkg remove "pcl:$Triplet" --overlay-triplets="$overlay"
    if ($LASTEXITCODE -ne 0) {
        Write-Warning "vcpkg remove returned $LASTEXITCODE; continuing with install."
    }
}

Write-Step "Installing pcl[visualization,surface-on-nurbs]"
$installArgs = @(
    "install",
    "pcl[visualization,surface-on-nurbs]:$Triplet",
    "--overlay-triplets=$overlay",
    "--recurse",
    "--clean-after-build"
)
& $vcpkg @installArgs
if ($LASTEXITCODE -ne 0) {
    throw "vcpkg install failed with exit code $LASTEXITCODE"
}

Write-Step "Verifying the visualization payload"
$missing = @()
foreach ($path in @($visualizationDll, $visualizationLib, $visualizationHeader, $nurbsHeader)) {
    if (Test-Path $path) {
        Write-Host "  OK  $path"
    }
    else {
        Write-Host "  MISSING  $path" -ForegroundColor Red
        $missing += $path
    }
}
if ($missing.Count -gt 0) {
    throw "PCL was installed but pcl_visualization files are missing."
}

if ($SkipProjectBuild) {
    Write-Step "Done (project rebuild skipped)"
    Write-Host "  Run: .\build.ps1 -VcpkgRoot `"$VcpkgRoot`" -VcpkgTriplet $Triplet -SkipInstallDeps"
    exit 0
}

Write-Step "Rebuilding PclCSharp"
Push-Location $RepoRoot
try {
    # The previous local build may have cached PCLCSHARP_ENABLE_VISUALIZATION=OFF.
    $cmakeCache = Join-Path $RepoRoot "build\CMakeCache.txt"
    if (Test-Path $cmakeCache) {
        Remove-Item $cmakeCache -Force
        Write-Host "  Removed stale CMakeCache.txt"
    }

    & pwsh -NoProfile -File (Join-Path $RepoRoot "build.ps1") `
        -VcpkgRoot $VcpkgRoot `
        -VcpkgTriplet $Triplet `
        -SkipInstallDeps
    if ($LASTEXITCODE -ne 0) {
        throw "build.ps1 failed with exit code $LASTEXITCODE"
    }
}
finally {
    Pop-Location
}

Write-Step "Done"
Write-Host "  pcl_visualization : $visualizationDll"
Write-Host "  Managed API       : RangeImageVisualizer.Show"
