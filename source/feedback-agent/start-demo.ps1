param(
    [int]$Port = 0,
    [ValidateSet('p1', 'script')][string]$Backend = 'p1',
    [switch]$Open
)
$ErrorActionPreference = 'Stop'
Push-Location -LiteralPath $PSScriptRoot
try {
    $demoArguments = @('-m', 'feedback_agent.demo', '--port', $Port, '--backend', $Backend)
    if ($Open) { $demoArguments += '--open' }
    & python @demoArguments
    $demoExit = $LASTEXITCODE
} finally {
    Pop-Location
}
exit $demoExit
