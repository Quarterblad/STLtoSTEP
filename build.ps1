$ErrorActionPreference = 'Stop'
$compiler = Join-Path $env:WINDIR 'Microsoft.NET\Framework64\v4.0.30319\csc.exe'
if (-not (Test-Path -LiteralPath $compiler)) {
    throw 'The Windows .NET Framework 4.x compiler was not found.'
}
$output = Join-Path $PSScriptRoot 'bin'
New-Item -ItemType Directory -Force -Path $output | Out-Null
$sources = @(Get-ChildItem -LiteralPath (Join-Path $PSScriptRoot 'src') -Filter '*.cs' | ForEach-Object FullName)
$common = @('/nologo', '/optimize+', '/unsafe', '/platform:x64', '/codepage:65001', '/r:System.Windows.Forms.dll', '/r:System.Drawing.dll')
foreach ($build in @(@{Name='StlToStep'; Target='winexe'}, @{Name='StlToStep.Cli'; Target='exe'})) {
    $exe = Join-Path $output ($build.Name + '.exe')
    & $compiler @common "/target:$($build.Target)" "/out:$exe" @sources
    if ($LASTEXITCODE -ne 0) { throw "Compilation failed for $($build.Name)." }
}
