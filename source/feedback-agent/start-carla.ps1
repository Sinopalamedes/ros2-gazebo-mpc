param([int]$Port=33154,[switch]$Open)
$ErrorActionPreference='Stop'
Push-Location -LiteralPath $PSScriptRoot
try {
    $arguments=@('-m','feedback_agent.demo.carla_console','--port',"$Port")
    if ($Open) {$arguments+='--open'}
    & python @arguments
    $code=$LASTEXITCODE
} finally { Pop-Location }
exit $code
