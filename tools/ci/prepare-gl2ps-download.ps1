[CmdletBinding()]
param(
    [Parameter(Mandatory)]
    [string] $VcpkgRoot
)

$portDirectory = Join-Path $VcpkgRoot 'ports/gl2ps'
$manifest = Get-Content -LiteralPath (Join-Path $portDirectory 'vcpkg.json') -Raw | ConvertFrom-Json
if ($manifest.version -ne '1.4.2') {
    return
}

$portfile = Get-Content -LiteralPath (Join-Path $portDirectory 'portfile.cmake') -Raw
if ($portfile -notmatch '(?im)^\s*SHA512\s+([0-9a-f]{128})\s*$') {
    Write-Warning 'Could not read the gl2ps checksum. vcpkg will use its regular download process.'
    return
}
$sha512 = $Matches[1]

$downloads = if ($env:VCPKG_DOWNLOADS) { $env:VCPKG_DOWNLOADS } else { Join-Path $VcpkgRoot 'downloads' }
$downloads = (New-Item -ItemType Directory -Path $downloads -Force).FullName
$archive = Join-Path $downloads 'gl2ps-1.4.2.tgz'
if ((Test-Path -LiteralPath $archive -PathType Leaf) -and
    (Get-FileHash -LiteralPath $archive -Algorithm SHA512).Hash -eq $sha512) {
    Write-Host 'Using the SHA512-verified gl2ps archive from the vcpkg downloads cache.'
    return
}

# VTK depends on gl2ps even without its optional OpenGL modules. Seed vcpkg's
# source cache with the same archive and checksum expected by the pinned port.
$PSNativeCommandUseErrorActionPreference = $false
& (Join-Path $VcpkgRoot 'vcpkg.exe') x-download $archive "--sha512=$sha512" `
    '--url=https://distfiles.macports.org/gl2ps/gl2ps-1.4.2.tgz' `
    '--url=https://distfiles.gentoo.org/distfiles/04/gl2ps-1.4.2.tgz'
if ($LASTEXITCODE -ne 0) {
    Write-Warning 'gl2ps mirrors were unavailable or did not match the port checksum. vcpkg will try its usual caches and source URL.'
}
