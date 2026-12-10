<#
.SYNOPSIS
    Collects the PCL/VTK runtime DLLs that ship with the release packages.

.DESCRIPTION
    Copies the runtime DLLs needed by the native wrappers into depend\x64:

      * a whitelist of PCL/VTK/Boost/FLANN/Qhull/image-library DLLs taken
        from the vcpkg bin of the selected configuration, and
      * the applocal dependencies that CMake placed next to the built DLLs
        in bin\, provided the same DLL name exists in the vcpkg release (or
        debug) tree. This keeps stale copies and debug artifacts from older
        builds out of the package.

    A shared vcpkg installation may contain packages for other projects
    (OpenCV, PyTorch, ...), so nothing outside the whitelist/applocal set is
    copied. -Clean drops stale DLLs from an earlier collection.

    build.ps1 and the GitHub workflows call this script so local and CI
    packages contain the same runtime set.

.PARAMETER VcpkgRoot
    vcpkg root, i.e. the directory that contains installed\<triplet>\bin.

.PARAMETER Triplet
    vcpkg triplet. Default: x64-windows.

.PARAMETER Destination
    Output directory. Default: depend\x64.

.PARAMETER BinDir
    Directory with the built native DLLs and their applocal dependencies.
    Default: bin.

.PARAMETER Configuration
    Build configuration: Release copies release DLLs, Debug copies debug DLLs.
    Default: Release.

.PARAMETER Clean
    Remove existing *.dll files from the destination before collecting.
#>
[CmdletBinding()]
param(
    [Parameter(Mandatory = $true)] [string] $VcpkgRoot,
    [string] $Triplet = 'x64-windows',
    [string] $Destination = 'depend\x64',
    [string] $BinDir = 'bin',
    [ValidateSet('Debug', 'Release')] [string] $Configuration = 'Release',
    [switch] $Clean
)

Set-StrictMode -Version Latest
$ErrorActionPreference = 'Stop'

$sourceBin = if ($Configuration -eq 'Release') {
    Join-Path $VcpkgRoot "installed\$Triplet\bin"
} else {
    Join-Path $VcpkgRoot "installed\$Triplet\debug\bin"
}

if (-not (Test-Path $sourceBin)) {
    throw "vcpkg $Configuration bin directory not found: $sourceBin"
}

# Runtime DLLs the PCL/VTK stack needs at load time.
$patterns = @(
    'pcl_*.dll',
    'vtk*.dll',
    'boost_*.dll',
    'flann_cpp*.dll',
    'qhull*.dll',
    'zlib*.dll',
    'lz4*.dll',
    'lzma*.dll',
    'zstd*.dll',
    'bz2*.dll',
    'tbb*.dll',
    'libpng*.dll',
    'libjpeg*.dll',
    'jpeg*.dll',
    'libtiff*.dll',
    'tiff*.dll',
    'freetype*.dll',
    'libexpat*.dll',
    'double-conversion*.dll',
    'fmt*.dll',
    'pugixml*.dll',
    'verdict*.dll',
    'OpenNI2*.dll'
)

# The wrapper and managed assemblies are packaged separately by pack.ps1.
$wrapperNames = @(
    'PclCSharp.dll',
    'PointCloudSharpDll.dll',
    'PclDll.dll',
    'PointCloudDll.dll',
    'PclCSharp.Algorithms.dll',
    'PclCSharp.PointCloud.dll',
    'PclCSharp.Native.Algorithms.dll',
    'PclCSharp.Native.PointCloud.dll'
)

$sourceNames = @{}
Get-ChildItem $sourceBin -Filter '*.dll' -File | ForEach-Object { $sourceNames[$_.Name] = $true }

function Test-Wrapper([string] $Name) {
    return $Name -like 'PclCSharp*' -or $wrapperNames -contains $Name
}

function Test-Whitelist([string] $Name) {
    foreach ($pattern in $patterns) {
        if ($Name -like $pattern) { return $true }
    }
    return $false
}

if (-not (Test-Path $Destination)) {
    New-Item -ItemType Directory -Path $Destination -Force | Out-Null
}

if ($Clean) {
    Get-ChildItem $Destination -Filter '*.dll' -File | Remove-Item -Force
}

$fromVcpkg = 0
foreach ($file in Get-ChildItem $sourceBin -Filter '*.dll' -File) {
    if ((Test-Wrapper $file.Name) -or (-not (Test-Whitelist $file.Name))) { continue }
    Copy-Item -LiteralPath $file.FullName -Destination $Destination -Force
    $fromVcpkg++
}

$fromBin = 0
if (Test-Path $BinDir) {
    foreach ($file in Get-ChildItem $BinDir -Filter '*.dll' -File) {
        if (Test-Wrapper $file.Name) { continue }
        # Accept only applocal copies of DLLs from the matching vcpkg tree;
        # this drops stale copies and debug artifacts from older builds.
        if (-not $sourceNames.ContainsKey($file.Name)) { continue }
        Copy-Item -LiteralPath $file.FullName -Destination $Destination -Force
        $fromBin++
    }
} else {
    Write-Warning "Build output directory not found, skipping applocal DLLs: $BinDir"
}

$files = @(Get-ChildItem $Destination -Filter '*.dll' -File)
$totalSize = 0
if ($files.Count -gt 0) {
    $totalSize = ($files | Measure-Object Length -Sum).Sum
}

Write-Host ("Collected {0} DLL(s), {1:N1} MB into {2}" -f $files.Count, ($totalSize / 1MB), $Destination)
Write-Host ("  from vcpkg {0} bin: {1}" -f $Configuration, $fromVcpkg)
Write-Host ("  from applocal bin : {0}" -f $fromBin)
Write-Host ""
Write-Host "Runtime DLLs in ${Destination}:"
foreach ($file in $files | Sort-Object Name) { Write-Host "  $($file.Name)" }
