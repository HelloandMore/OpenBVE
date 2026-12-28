# No OpenBVE dependencies or game needed. Run from PowerShell on Windows.
$ErrorActionPreference = 'Stop'
$root = Resolve-Path (Join-Path $PSScriptRoot '..\..')
$core = Join-Path $root 'source\OpenBVE\Game\AI\AI.AfbPowerManager.cs'
$test = Join-Path $PSScriptRoot 'AfbRegression.cs'
$vectors = Join-Path $PSScriptRoot 'reference_vectors.csv'
$csc = Get-Command csc.exe -ErrorAction SilentlyContinue
if ($csc) { $compiler = $csc.Source } else { $compiler = Join-Path $env:WINDIR 'Microsoft.NET\Framework64\v4.0.30319\csc.exe' }
if (!(Test-Path $compiler)) { $compiler = Join-Path $env:WINDIR 'Microsoft.NET\Framework\v4.0.30319\csc.exe' }
if (!(Test-Path $compiler)) { throw 'C# compiler missing. Use a Visual Studio Developer PowerShell.' }
$out = Join-Path ([System.IO.Path]::GetTempPath()) ('OpenBVE-AfbRegression-' + [Guid]::NewGuid().ToString() + '.exe')
try {
    & $compiler /nologo /target:exe "/out:$out" $core $test
    if ($LASTEXITCODE -ne 0) { throw 'C# compilation failed' }
    & $out $vectors
    if ($LASTEXITCODE -ne 0) { throw 'AFB regression tests failed' }
} finally { Remove-Item $out -ErrorAction SilentlyContinue }
