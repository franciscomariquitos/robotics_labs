param(
    [ValidateSet('Offline', 'Inspect', 'PrepareSim')]
    [string]$Stage = 'Offline',
    [string]$RobotIp,
    [string]$Config,
    [string]$Output
)
$ErrorActionPreference = 'Stop'
$labRoot = (Resolve-Path -LiteralPath (Join-Path $PSScriptRoot '..')).Path
$pythonCandidates = @((Join-Path $labRoot '.venv\Scripts\python.exe'),
                      (Join-Path $labRoot '..\.venv\Scripts\python.exe'))
$pythonLab = $pythonCandidates | Where-Object { Test-Path -LiteralPath $_ } | Select-Object -First 1
if (-not $pythonLab) { throw 'Ambiente Python nao encontrado; preparar antes de ir ao laboratorio.' }
if (-not $Config) { $Config = Join-Path $labRoot 'config\fast_session_config.local.json' }
if (-not $Output) {
    $stampLab = Get-Date -Format 'yyyyMMdd-HHmmss-fff'
    $Output = Join-Path $labRoot "results\lab_day\$stampLab-$Stage.json"
}
if (Test-Path -LiteralPath $Output) { throw "Output ja existe: $Output" }
Push-Location $labRoot
try {
    switch ($Stage) {
        'Offline' {
            & $pythonLab scripts\prepare_lab_day.py --output $Output
        }
        'Inspect' {
            if (-not $RobotIp) { throw 'Indicar -RobotIp confirmado na bancada; nao e adivinhado.' }
            & $pythonLab scripts\lab_session_probe.py --connect --ip $RobotIp --config $Config --output $Output
        }
        'PrepareSim' {
            if (-not $RobotIp) { throw 'Indicar -RobotIp confirmado na bancada.' }
            $configLab = Get-Content -LiteralPath $Config -Raw | ConvertFrom-Json
            if ($configLab.robot_ip -ne $RobotIp) { throw 'IP e configuracao discordam.' }
            & $pythonLab scripts\studio_standby.py --config $Config --prepare --address --output $Output
        }
    }
    $stageExitLab = $LASTEXITCODE
    if ($stageExitLab -ne 0) { throw "Etapa falhou (codigo $stageExitLab). Ver $Output" }
    Write-Host "Resultado: $Output"
} finally {
    Pop-Location
}
