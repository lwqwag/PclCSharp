<#
.SYNOPSIS
    Local build script for PclCSharp (Windows x64, vcpkg based).

.DESCRIPTION
    Mirrors CI behavior using vcpkg as the dependency source.
    Steps performed:
      1. Locate and activate an MSVC x64 toolchain.
      2. Resolve (or clone/bootstrap) vcpkg.
      3. Install required dependencies with vcpkg (pcl and vtk).
      4. Configure and build the C++ DLLs with CMake + Ninja + vcpkg toolchain.
      5. Build the SDK-style .NET wrapper libraries with dotnet.
      6. Collect runtime DLLs into depend\x64 and their third-party license notices.

.PARAMETER VcpkgRoot
    Path to an existing vcpkg root folder.
    Defaults to VCPKG_ROOT env var, then common local paths.

.PARAMETER VcpkgTriplet
    vcpkg triplet. Default: x64-windows.
    Use x64-windows-release to install release binaries only (the CI triplet).

.PARAMETER VcpkgOverlayTriplets
    Overlay triplet directory. Defaults to tools\vcpkg\triplets when present,
    which contains the release-only x64-windows-release triplet.

.PARAMETER Config
    CMake / MSBuild build configuration. Default: Release.

.PARAMETER SkipInstallDeps
    Skip the vcpkg install step.

.PARAMETER SkipCpp
    Skip the CMake configure + build step (C++ DLLs).

.PARAMETER SkipDotNet
    Skip building the .NET wrapper libraries.

.PARAMETER SkipCollect
    Skip collecting runtime DLLs into depend\x64.

.EXAMPLE
    # Full build, auto-locate or clone vcpkg if needed:
    .\build.ps1

.EXAMPLE
    # Use a custom vcpkg root and triplet:
    .\build.ps1 -VcpkgRoot D:\pkg -VcpkgTriplet x64-windows

.EXAMPLE
    # Only rebuild the C++ layer:
    .\build.ps1 -SkipDotNet -SkipCollect
#>
[CmdletBinding()]
param(
    [string] $VcpkgRoot      = "",
    [string] $VcpkgTriplet   = "x64-windows",
    [string] $VcpkgOverlayTriplets = "",
    [string] $BuildDir       = "build",
    [string] $Config         = "Release",
    [switch] $SkipInstallDeps,
    [switch] $SkipCpp,
    [switch] $SkipDotNet,
    [switch] $SkipCollect,
    [switch] $NoVisualization,
    [string[]] $CMakeArgs = @()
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

function Find-File([string]$root, [string]$filter) {
    Get-ChildItem $root -Recurse -Filter $filter -ErrorAction SilentlyContinue |
        Select-Object -First 1
}

function Resolve-Vcpkg([string]$RepoRoot, [string]$VcpkgRootArg) {
    $roots = @()
    if ($VcpkgRootArg) { $roots += $VcpkgRootArg }
    if ($env:VCPKG_ROOT) { $roots += $env:VCPKG_ROOT }
    $roots += @(
        (Join-Path $RepoRoot ".vcpkg"),
        (Join-Path $RepoRoot "vcpkg"),
        "D:\pkg",
        "C:\vcpkg"
    )

    $roots = $roots | Where-Object { $_ } | Select-Object -Unique

    foreach ($r in $roots) {
        $exe = Join-Path $r "vcpkg.exe"
        if (Test-Path $exe) {
            return @{
                Root = $r
                Exe = $exe
                Toolchain = (Join-Path $r "scripts\buildsystems\vcpkg.cmake")
            }
        }
    }

    # Auto clone vcpkg into repo-local .vcpkg if not found.
    $cloneRoot = Join-Path $RepoRoot ".vcpkg"
    if (-not (Test-Path $cloneRoot)) {
        if (-not (Get-Command git -ErrorAction SilentlyContinue)) {
            Write-Error "vcpkg 未找到，且 git 不可用，无法自动拉取 vcpkg。请安装 git 或手动指定 -VcpkgRoot。"
            exit 1
        }
        Write-Step "Cloning vcpkg into $cloneRoot"
        git clone https://github.com/microsoft/vcpkg $cloneRoot
        if ($LASTEXITCODE -ne 0) {
            Write-Error "git clone vcpkg 失败。"
            exit 1
        }
    }

    $bootstrap = Join-Path $cloneRoot "bootstrap-vcpkg.bat"
    $exe = Join-Path $cloneRoot "vcpkg.exe"
    if (-not (Test-Path $exe)) {
        if (-not (Test-Path $bootstrap)) {
            Write-Error "无法在 $cloneRoot 找到 bootstrap-vcpkg.bat。"
            exit 1
        }
        Write-Step "Bootstrapping vcpkg"
        cmd.exe /c "`"$bootstrap`""
        if ($LASTEXITCODE -ne 0 -or -not (Test-Path $exe)) {
            Write-Error "vcpkg bootstrap 失败。"
            exit 1
        }
    }

    return @{
        Root = $cloneRoot
        Exe = $exe
        Toolchain = (Join-Path $cloneRoot "scripts\buildsystems\vcpkg.cmake")
    }
}

# ---------------------------------------------------------------------------
# Resolve repository root (script lives at repo root)
# ---------------------------------------------------------------------------
$RepoRoot = $PSScriptRoot
if (-not $RepoRoot) { $RepoRoot = (Get-Location).Path }

# ---------------------------------------------------------------------------
# Step 1 – Activate MSVC x64 toolchain
# ---------------------------------------------------------------------------
Write-Step "Setting up MSVC x64 environment"

if (-not (Get-Command "cl.exe" -ErrorAction SilentlyContinue)) {
    # Search for vcvarsall.bat in common VS install locations
    $vswherePath = "${env:ProgramFiles(x86)}\Microsoft Visual Studio\Installer\vswhere.exe"
    if (Test-Path $vswherePath) {
        $vsPath = & $vswherePath -latest -products * -requires Microsoft.VisualStudio.Component.VC.Tools.x86.x64 -property installationPath 2>$null
    } else {
        $vsPath = $null
    }

    $vcvarsall = $null
    if ($vsPath) {
        $candidate = Join-Path $vsPath "VC\Auxiliary\Build\vcvarsall.bat"
        if (Test-Path $candidate) { $vcvarsall = $candidate }
    }

    if (-not $vcvarsall) {
        # Fallback: scan common VS paths
        $fallbacks = @(
            "${env:ProgramFiles}\Microsoft Visual Studio\2022\Enterprise\VC\Auxiliary\Build\vcvarsall.bat",
            "${env:ProgramFiles}\Microsoft Visual Studio\2022\Professional\VC\Auxiliary\Build\vcvarsall.bat",
            "${env:ProgramFiles}\Microsoft Visual Studio\2022\Community\VC\Auxiliary\Build\vcvarsall.bat",
            "${env:ProgramFiles(x86)}\Microsoft Visual Studio\2019\Enterprise\VC\Auxiliary\Build\vcvarsall.bat",
            "${env:ProgramFiles(x86)}\Microsoft Visual Studio\2019\Professional\VC\Auxiliary\Build\vcvarsall.bat",
            "${env:ProgramFiles(x86)}\Microsoft Visual Studio\2019\Community\VC\Auxiliary\Build\vcvarsall.bat"
        )
        foreach ($fb in $fallbacks) {
            if (Test-Path $fb) { $vcvarsall = $fb; break }
        }
    }

    if (-not $vcvarsall) {
        Write-Error "Could not locate vcvarsall.bat. Please open a 'Developer Command Prompt for VS' or install Visual Studio with C++ workload."
        exit 1
    }

    Write-Host "  Found vcvarsall.bat: $vcvarsall"
    Write-Host "  Activating x64 toolchain..."

    # Invoke vcvarsall and capture the resulting environment variables
    $envDump = cmd.exe /c "`"$vcvarsall`" x64 > NUL 2>&1 && set"
    foreach ($line in $envDump) {
        if ($line -match "^([^=]+)=(.*)$") {
            [System.Environment]::SetEnvironmentVariable($Matches[1], $Matches[2], "Process")
        }
    }
    Write-Host "  MSVC x64 environment activated."
} else {
    Write-Host "  cl.exe already in PATH – skipping vcvarsall.bat."
}

# Verify Ninja is available
if (-not (Get-Command "ninja" -ErrorAction SilentlyContinue)) {
    Write-Warning "ninja not found in PATH. Attempting to install via winget..."
    winget install --id Ninja-build.Ninja -e --silent 2>$null
    if (-not (Get-Command "ninja" -ErrorAction SilentlyContinue)) {
        Write-Error "Ninja is required but could not be found or installed.`nInstall it from https://ninja-build.org/ or via: choco install ninja"
        exit 1
    }
}
Write-Host "  Ninja: $(ninja --version)"

# ---------------------------------------------------------------------------
# Step 2 – Resolve vcpkg
# ---------------------------------------------------------------------------
Write-Step "Resolving vcpkg"
$vcpkg = Resolve-Vcpkg -RepoRoot $RepoRoot -VcpkgRootArg $VcpkgRoot

if (-not (Test-Path $vcpkg.Toolchain)) {
    Write-Error "vcpkg toolchain 文件不存在: $($vcpkg.Toolchain)"
    exit 1
}

$VcpkgRoot = $vcpkg.Root
$env:VCPKG_ROOT = $VcpkgRoot

if (-not $VcpkgOverlayTriplets) {
    $defaultOverlay = Join-Path $RepoRoot "tools\vcpkg\triplets"
    if (Test-Path $defaultOverlay) { $VcpkgOverlayTriplets = $defaultOverlay }
}

Write-Host "  VCPKG_ROOT = $VcpkgRoot"
Write-Host "  vcpkg.exe  = $($vcpkg.Exe)"
Write-Host "  triplet    = $VcpkgTriplet"
if ($VcpkgOverlayTriplets) { Write-Host "  overlay    = $VcpkgOverlayTriplets" }

# ---------------------------------------------------------------------------
# Step 3 – Install dependencies with vcpkg
# ---------------------------------------------------------------------------
if (-not $SkipInstallDeps) {
    Write-Step "Installing dependencies via vcpkg"
    $installArgs = @("install", "pcl[visualization,surface-on-nurbs]", "--triplet", $VcpkgTriplet, "--recurse")
    if ($VcpkgOverlayTriplets) { $installArgs += "--overlay-triplets=$VcpkgOverlayTriplets" }
    & $vcpkg.Exe @installArgs
    if ($LASTEXITCODE -ne 0) {
        Write-Error "vcpkg install 失败。"
        exit 1
    }
} else {
    Write-Host "  [SkipInstallDeps] Skipping vcpkg dependency installation."
}

# ---------------------------------------------------------------------------
# Step 4 – Configure & build C++ DLLs with CMake
# ---------------------------------------------------------------------------
if (-not $SkipCpp) {
    Write-Step "Configuring C++ projects with CMake"

    if ([System.IO.Path]::IsPathRooted($BuildDir)) {
        $buildDir = $BuildDir
    } else {
        $buildDir = Join-Path $RepoRoot $BuildDir
    }

    # 如果已有缓存不是 Ninja 生成器，自动切换到独立目录，避免冲突。
    $cachePath = Join-Path $buildDir "CMakeCache.txt"
    if (Test-Path $cachePath) {
        $cacheLine = Get-Content $cachePath -ErrorAction SilentlyContinue |
            Where-Object { $_ -like "CMAKE_GENERATOR:*" } |
            Select-Object -First 1

        if ($cacheLine -and $cacheLine -match "=(.*)$") {
            $existingGenerator = $Matches[1].Trim()
            if ($existingGenerator -ne "Ninja") {
                $fallbackBuildDir = Join-Path $RepoRoot "build-ninja"
                Write-Warning "Detected existing generator '$existingGenerator' in '$buildDir'. Switching to '$fallbackBuildDir' for Ninja build."
                $buildDir = $fallbackBuildDir
            }
        }
    }

    Write-Host "  CMake binary dir: $buildDir"
    $cmakeArgs = @(
        "-S", $RepoRoot,
        "-B", $buildDir,
        "-G", "Ninja",
        "-DCMAKE_BUILD_TYPE=$Config",
        "-DCMAKE_TOOLCHAIN_FILE=$($vcpkg.Toolchain)",
        "-DVCPKG_TARGET_TRIPLET=$VcpkgTriplet",
        "-DVCPKG_APPLOCAL_DEPS=ON"
    )
    if ($VcpkgOverlayTriplets) { $cmakeArgs += "-DVCPKG_OVERLAY_TRIPLETS=$VcpkgOverlayTriplets" }
    if ($NoVisualization) { $cmakeArgs += "-DPCLCSHARP_ENABLE_VISUALIZATION=OFF" }
    $cmakeArgs += $CMakeArgs
    cmake @cmakeArgs
    if ($LASTEXITCODE -ne 0) { Write-Error "CMake configure failed."; exit 1 }

    Write-Step "Building C++ DLLs"
    cmake --build $buildDir --config $Config --parallel
    if ($LASTEXITCODE -ne 0) { Write-Error "CMake build failed."; exit 1 }

    Write-Host "  C++ DLLs built → $(Join-Path $RepoRoot 'bin')"
} else {
    Write-Host "  [SkipCpp] Skipping CMake configure + build."
}

# ---------------------------------------------------------------------------
# Step 5 – Build SDK-style .NET wrapper libraries
# ---------------------------------------------------------------------------
if (-not $SkipDotNet) {
    Write-Step "Building .NET wrapper libraries"

    $dotnet = Get-Command "dotnet.exe" -ErrorAction SilentlyContinue
    if (-not $dotnet) {
        Write-Error "dotnet not found. Install the .NET 8 SDK or newer."
        exit 1
    }

    $project = Join-Path $RepoRoot "src\managed\PclCSharp.Algorithms\PclCSharp.csproj"
    & $dotnet.Source build $project --configuration $Config -p:Platform=x64 --verbosity minimal
    if ($LASTEXITCODE -ne 0) { Write-Error "The .NET wrapper build failed."; exit 1 }
} else {
    Write-Host "  [SkipDotNet] Skipping .NET wrapper build."
}

# ---------------------------------------------------------------------------
# Step 6 – Collect runtime DLLs into depend\x64
# ---------------------------------------------------------------------------
if (-not $SkipCollect) {
    Write-Step "Collecting runtime DLLs into depend\x64"

    # Shared with CI so local and release packages contain the same DLLs.
    $collector = Join-Path $RepoRoot "tools\ci\collect-runtime-dlls.ps1"
    try {
        & $collector `
            -VcpkgRoot $VcpkgRoot `
            -Triplet $VcpkgTriplet `
            -Destination (Join-Path $RepoRoot "depend\x64") `
            -BinDir (Join-Path $RepoRoot "bin") `
            -Configuration $Config `
            -Clean
    } catch {
        Write-Error "Collecting runtime DLLs failed: $_"
        exit 1
    }

    $licenseCollector = Join-Path $RepoRoot "tools\ci\collect-runtime-licenses.ps1"
    try {
        & $licenseCollector `
            -VcpkgRoot $VcpkgRoot `
            -Triplet $VcpkgTriplet `
            -DllDir (Join-Path $RepoRoot "depend\x64") `
            -OutDir (Join-Path $RepoRoot "depend")
    } catch {
        Write-Error "Collecting runtime license notices failed: $_"
        exit 1
    }
} else {
    Write-Host "  [SkipCollect] Skipping DLL collection step."
}

# ---------------------------------------------------------------------------
# Done
# ---------------------------------------------------------------------------
Write-Host ""
Write-Host "Build complete!" -ForegroundColor Green
Write-Host "  C++ DLLs  : $(Join-Path $RepoRoot 'bin')"
Write-Host "  depend\x64: $(Join-Path $RepoRoot 'depend\x64')"
