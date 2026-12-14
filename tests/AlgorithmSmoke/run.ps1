param([string]$TableScene)

$ErrorActionPreference = 'Stop'
$testArgs = @()
if ($TableScene) { $testArgs += (Resolve-Path -LiteralPath $TableScene).Path }
$root = (Resolve-Path "$PSScriptRoot/../..").Path
$previousPath = $env:PATH
try {
    $env:PATH = "$root/bin;$root/depend/x64;$previousPath"
    dotnet build "$PSScriptRoot/AlgorithmSmoke.csproj" -c Release -p:Platform=x64 --verbosity minimal
    if ($LASTEXITCODE -ne 0) { throw 'Algorithm test build failed.' }

    $output = "$PSScriptRoot/bin/x64/Release"
    & "$output/net48/AlgorithmSmoke.exe" @testArgs
    if ($LASTEXITCODE -ne 0) { throw 'Algorithm tests failed on .NET Framework 4.8.' }
    dotnet "$output/net8.0/AlgorithmSmoke.dll" @testArgs
    if ($LASTEXITCODE -ne 0) { throw 'Algorithm tests failed on .NET 8.' }
}
finally {
    $env:PATH = $previousPath
}
