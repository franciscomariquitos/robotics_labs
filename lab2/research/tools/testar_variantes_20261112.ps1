param(
    [Parameter(Mandatory=$true)]
    [ValidateSet('rapida','golfe')][string]$Versao,
    [ValidateSet('sim','real')][string]$Acao = 'real'
)
$ErrorActionPreference = 'Stop'
$labPath = Split-Path -Parent $PSScriptRoot
Push-Location -LiteralPath $labPath
try {
    $pythonPath = '..\.venv\Scripts\python.exe'
    $configPath = '.\config\bench_20261112_fast.local.json'
    $candidatePath = if ($Versao -eq 'rapida') {
        '.\experiments\docker_virtual\20261112-fast-active-zero-v2'
    } else {
        '.\experiments\docker_virtual\20261112-golfer-active-zero'
    }
    $resultsPath = '.\results\physical\fast-trials-20261112'
    $pointerPath = Join-Path $resultsPath ($Versao + '-review-path.txt')
    $stamp = Get-Date -Format 'yyyyMMdd-HHmmss-fff'
    $outputPath = Join-Path $resultsPath ($Versao + '-' + $Acao + '-' + $stamp + '.json')
    if ($Acao -eq 'sim') {
        & $pythonPath .\scripts\buffered_golf_session.py record-sim `
            --candidate $candidatePath --config $configPath `
            --ip 192.168.1.158 --connect --execute `
            --duration 20 --max-total-s 120 --output $outputPath
        if ($LASTEXITCODE -ne 0) { throw 'Captura Sim nao aprovada; sem alterar revisao para o real.' }
        Set-Content -LiteralPath $pointerPath -Value $outputPath -Encoding UTF8
    } else {
        if (-not (Test-Path -LiteralPath $pointerPath)) {
            throw 'Falta a revisao desta versao no controlador. Executar primeiro com -Acao sim e Sim selecionado.'
        }
        $reviewPath = (Get-Content -LiteralPath $pointerPath -Raw).Trim()
        if (-not (Test-Path -LiteralPath $reviewPath)) { throw 'Revisao guardada nao encontrada.' }
        & $pythonPath .\scripts\prepare_empty_controller.py `
            --config $configPath --ip 192.168.1.158 --prepare-ready
        if ($LASTEXITCODE -ne 0) { throw 'Controlador nao preparado; movimento nao iniciado.' }
        & $pythonPath .\scripts\buffered_golf_session.py run `
            --candidate $candidatePath --config $configPath `
            --ip 192.168.1.158 --connect --execute `
            --duration 20 --max-total-s 120 --review $reviewPath --output $outputPath
        if ($LASTEXITCODE -ne 0) { throw ('Ensaio interrompido. Registo: ' + $outputPath) }
    }
} finally {
    Pop-Location
}
