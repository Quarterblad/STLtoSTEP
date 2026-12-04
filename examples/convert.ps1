param(
    [string]$OutputDirectory = (Join-Path $PSScriptRoot 'output'),
    [string]$Converter = (Join-Path $PSScriptRoot '..\bin\StlToStep.Cli.exe')
)

$ErrorActionPreference = 'Stop'
if (-not (Test-Path -LiteralPath $Converter -PathType Leaf)) {
    throw 'Build the converter with build.ps1 or pass -Converter.'
}
$Converter = (Resolve-Path -LiteralPath $Converter).Path
New-Item -ItemType Directory -Force -Path $OutputDirectory | Out-Null
$OutputDirectory = (Resolve-Path -LiteralPath $OutputDirectory).Path
$inputs = Join-Path $PSScriptRoot 'inputs'

$cases = @(
    @{ Model = 'subdivided-cube'; Result = 'subdivided-cube-mesh'; Options = @('--mode', 'mesh') },
    @{ Model = 'subdivided-cube'; Result = 'subdivided-cube-cad'; Options = @('--mode', 'cad', '--reduce', 'on') },
    @{ Model = 'rounded-block'; Result = 'rounded-block'; Options = @('--mode', 'cad', '--fit', 'on', '--reduce', 'on') },
    @{ Model = 'conical-chamfer'; Result = 'conical-chamfer'; Options = @('--mode', 'cad', '--fit', 'on', '--single-face', 'on') },
    @{ Model = 'elliptical-fillet'; Result = 'elliptical-fillet'; Options = @('--mode', 'cad', '--fit', 'on', '--single-face', 'on') }
)

foreach ($case in $cases) {
    $source = Join-Path $inputs ($case.Model + '.stl')
    $target = Join-Path $OutputDirectory ($case.Result + '.step')
    $options = $case.Options
    Write-Output $case.Result
    & $Converter $source $target --units mm --compute cpu @options
    if ($LASTEXITCODE -ne 0) { throw "Conversion failed for $($case.Result)." }
}
