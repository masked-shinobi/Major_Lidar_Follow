$ErrorActionPreference = 'Stop'
$projectRoot = (Resolve-Path -LiteralPath (Join-Path $PSScriptRoot '..\..')).Path
$python = Join-Path $projectRoot '.venv\Scripts\python.exe'
Push-Location -LiteralPath $projectRoot
try {
    & $python -B -m apps.interactive_robot_sim @args
    $result = $LASTEXITCODE
}
finally {
    Pop-Location
}
exit $result
