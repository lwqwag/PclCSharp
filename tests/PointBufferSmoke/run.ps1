param([switch] $Measure)

$ErrorActionPreference = 'Stop'
$root = (Resolve-Path "$PSScriptRoot/../..").Path
$previousPath = $env:PATH
try {
    $env:PATH = "$root/bin;$root/depend/x64;$previousPath"
    dotnet build "$PSScriptRoot/PointBufferSmoke.csproj" -c Release -p:Platform=x64 --verbosity minimal
    if ($LASTEXITCODE -ne 0) { throw 'Point buffer test build failed.' }

    $output = "$PSScriptRoot/bin/x64/Release"
    & "$output/net48/PointBufferSmoke.exe"
    if ($LASTEXITCODE -ne 0) { throw 'Point buffer tests failed on .NET Framework 4.8.' }

    $options = @()
    if ($Measure) { $options += '--measure' }
    dotnet "$output/net8.0/PointBufferSmoke.dll" @options
    if ($LASTEXITCODE -ne 0) { throw 'Point buffer tests failed on .NET 8.' }
}
finally {
    $env:PATH = $previousPath
}
