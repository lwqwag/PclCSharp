<#
.SYNOPSIS
    Collects third-party license texts for the bundled PCL/VTK runtime DLLs.

.DESCRIPTION
    Maps every DLL in depend\x64 to the vcpkg package that installed it (using
    the installed\vcpkg\info\<package>_<triplet>.list files), copies each
    package's copyright file into depend\licenses\, and writes
    depend\THIRD-PARTY-NOTICES.md.

    The notices and license texts are packed into PclCSharp.Runtime.win-x64 so
    the redistributed binaries carry their upstream attribution.

.PARAMETER VcpkgRoot
    vcpkg root, i.e. the directory that contains installed\.

.PARAMETER Triplet
    vcpkg triplet. Default: x64-windows-release.

.PARAMETER DllDir
    Directory with the collected runtime DLLs. Default: depend\x64.

.PARAMETER OutDir
    Output directory for THIRD-PARTY-NOTICES.md and licenses\. Default: depend.
#>
[CmdletBinding()]
param(
    [Parameter(Mandatory = $true)] [string] $VcpkgRoot,
    [string] $Triplet = 'x64-windows-release',
    [string] $DllDir = 'depend\x64',
    [string] $OutDir = 'depend'
)

Set-StrictMode -Version Latest
$ErrorActionPreference = 'Stop'

$infoDir = Join-Path $VcpkgRoot 'installed\vcpkg\info'
if (-not (Test-Path $infoDir)) {
    throw "vcpkg info directory not found: $infoDir"
}
if (-not (Test-Path $DllDir)) {
    throw "Runtime DLL directory not found: $DllDir"
}

# DLL name -> vcpkg package(s) that installed it.
$owners = @{}
Get-ChildItem $infoDir -Filter "*_$Triplet.list" -File | ForEach-Object {
    $base = $_.BaseName.Substring(0, $_.BaseName.Length - ("_$Triplet").Length)
    $package = $base.Substring(0, $base.LastIndexOf('_'))
    foreach ($line in Get-Content -LiteralPath $_.FullName) {
        $name = Split-Path $line.Trim() -Leaf
        if ($name -like '*.dll') {
            if (-not $owners.ContainsKey($name)) {
                $owners[$name] = New-Object 'System.Collections.Generic.HashSet[string]'
            }
            [void] $owners[$name].Add($package)
        }
    }
}

$dlls = @(Get-ChildItem $DllDir -Filter '*.dll' -File)
if ($dlls.Count -eq 0) {
    throw "No runtime DLLs found in $DllDir"
}

$packages = @{}
$unmapped = @()
foreach ($dll in $dlls) {
    if ($owners.ContainsKey($dll.Name)) {
        foreach ($package in $owners[$dll.Name]) { $packages[$package] = $true }
    } else {
        $unmapped += $dll.Name
    }
}

$licenseDir = Join-Path $OutDir 'licenses'
New-Item -ItemType Directory -Force -Path $licenseDir | Out-Null
Get-ChildItem $licenseDir -Filter '*.txt' -File -ErrorAction SilentlyContinue | Remove-Item -Force

$shareDir = Join-Path $VcpkgRoot "installed\$Triplet\share"
$rows = @()
$missing = @()
foreach ($package in ($packages.Keys | Sort-Object)) {
    $copyright = Join-Path $shareDir "$package\copyright"
    if (Test-Path $copyright) {
        Copy-Item -LiteralPath $copyright -Destination (Join-Path $licenseDir "$package.txt") -Force
        $rows += "| $package | [licenses/$package.txt](licenses/$package.txt) |"
    } else {
        $missing += $package
        $rows += "| $package | not installed by vcpkg |"
    }
}

$notices = @(
    '# Third-Party Notices',
    '',
    '`PclCSharp.Runtime.win-x64` redistributes the following third-party binaries.',
    'The full license text for each component is included in the `licenses/` directory',
    '(also shipped alongside this file inside the package).',
    '',
    '| Component | License text |',
    '| --- | --- |'
) + $rows + @(
    '',
    'The PclCSharp wrapper binaries themselves are distributed under GPL-3.0-only;',
    'see the repository LICENSE for details.'
)

if ($unmapped.Count -gt 0) {
    $notices += ''
    $notices += 'Binaries without a vcpkg package mapping: ' + ($unmapped -join ', ')
}

$noticesPath = Join-Path $OutDir 'THIRD-PARTY-NOTICES.md'
$notices | Set-Content -LiteralPath $noticesPath -Encoding utf8

Write-Host ("Collected {0} license file(s) for {1} component(s) into {2}" -f `
    (($rows | Measure-Object).Count - $missing.Count), $packages.Count, $licenseDir)
Write-Host "  notices: $noticesPath"
if ($missing.Count -gt 0) {
    Write-Warning ("No copyright file installed for: {0}" -f ($missing -join ', '))
}
if ($unmapped.Count -gt 0) {
    Write-Warning ("No vcpkg package found for: {0}" -f ($unmapped -join ', '))
}
