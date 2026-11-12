param(
    # O nome antigo continua a apontar para a mesma unica trajetoria.
    [ValidateSet('selected','candidato')][string]$Perfil = 'selected',
    [ValidateSet('real','sim')][string]$Acao = 'real'
)
$ErrorActionPreference = 'Stop'
# Resolve os caminhos a partir do projeto, mesmo quando chamado de outra pasta.
Push-Location -LiteralPath $PSScriptRoot
try {
    $registryPath = '.\config\workflow.json'
    $registry = Get-Content -LiteralPath $registryPath -Raw | ConvertFrom-Json
    $selected = $registry.selected
    $pythonPath = '..\.venv\Scripts\python.exe'
    $config = Get-Content -LiteralPath $selected.config -Raw | ConvertFrom-Json
    $ipAddress = $config.robot_ip
    $stamp = Get-Date -Format 'yyyyMMdd-HHmmss-fff'
    $outputPath = '.\results\physical\workflow\selected-' + $Acao + '-' + $stamp + '.json'
    if ($Acao -eq 'sim') {
        & $pythonPath .\scripts\buffered_golf_session.py record-sim `
            --trajectory $selected.trajectory --config $selected.config `
            --ip $ipAddress --connect --execute --duration 20 --max-total-s 120 --output $outputPath
        if ($LASTEXITCODE -ne 0) { throw 'Captura Sim rejeitada; revisao anterior conservada.' }
        # Substitui a revisao apenas depois de a nova captura ser aceite.
        $selected.review = $outputPath
        $registry | ConvertTo-Json -Depth 10 | Set-Content -LiteralPath $registryPath -Encoding UTF8
    } else {
        # A captura tem de corresponder exatamente a esta fila.
        if (-not $selected.review -or -not (Test-Path -LiteralPath $selected.review)) {
            throw 'Falta revisao desta fila no controlador: selecionar Sim e executar -Acao sim primeiro.'
        }
        & $pythonPath .\scripts\prepare_empty_controller.py `
            --config $selected.config --ip $ipAddress --prepare-ready
        if ($LASTEXITCODE -ne 0) { throw 'Controlador nao preparado; nenhum movimento iniciado.' }
        & $pythonPath .\scripts\buffered_golf_session.py run `
            --trajectory $selected.trajectory --config $selected.config `
            --ip $ipAddress --connect --execute --duration 20 --max-total-s 120 `
            --review $selected.review --output $outputPath
        if ($LASTEXITCODE -ne 0) { throw ('Ensaio interrompido. Consultar registo: ' + $outputPath) }
    }
} finally {
    Pop-Location
}
