# Rebuild the simulator in Debug and Release using desktop MSBuild.
param(
    [string]$MSBuild = 'D:\BuildTools\MSBuild\Current\Bin\MSBuild.exe',
    [string]$ReferenceRoot = (Join-Path $env:LOCALAPPDATA 'OpenBVE\BuildPacks\net461-1.0.3\build')
)

$ErrorActionPreference = 'Stop'
$project = Join-Path $PSScriptRoot 'source\OpenBVE\OpenBve.csproj'
foreach ($config in 'Debug', 'Release') {
    Write-Host "Rebuilding OpenBVE ($config, AnyCPU)"
    & $MSBuild $project /t:Rebuild "/p:Configuration=$config" /p:Platform=AnyCPU `
        "/p:TargetFrameworkRootPath=$ReferenceRoot" "/p:SolutionDir=$PSScriptRoot/" /nologo /v:minimal '/clp:ErrorsOnly;Summary'
    if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }
}