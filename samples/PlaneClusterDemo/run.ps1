[CmdletBinding(PositionalBinding = $false)]
param(
    [ValidateSet('net48', 'net8.0')] [string]$Framework = 'net8.0',
    [switch]$NoBuild,
    [Parameter(ValueFromRemainingArguments)] [string[]]$DemoArguments
)

$ErrorActionPreference = 'Stop'
$root = (Resolve-Path "$PSScriptRoot/../..").Path
$previousPath = $env:PATH
try {
    $env:PATH = "$root/bin;$root/depend/x64;$previousPath"
    $dotnetArgs = @('run', '--project', "$PSScriptRoot/PlaneClusterDemo.csproj", '--configuration', 'Release',
        '-p:Platform=x64', '--framework', $Framework)
    if ($NoBuild) { $dotnetArgs += '--no-build' }
    dotnet @dotnetArgs -- @DemoArguments
    exit $LASTEXITCODE
}
finally {
    $env:PATH = $previousPath
}
