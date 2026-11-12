param([switch]$CheckOnly)
# Falhar imediatamente: uma instalação parcial não deve parecer validada.
$ErrorActionPreference = 'Stop'
$labRoot = $PSScriptRoot
# No workspace usa-se o ambiente partilhado. Um ZIP autónomo
# continua instalável: nesse caso a pasta .venv fica junto deste script.
$labEnvironment = Join-Path $labRoot '.venv'
$labWorkspace = Split-Path -Parent $labRoot
if ((Test-Path -LiteralPath (Join-Path $labWorkspace 'entrega')) -and
    ((Test-Path -LiteralPath (Join-Path $labWorkspace '.venv')) -or
     (Test-Path -LiteralPath (Join-Path $labWorkspace 'lab_2_2026.pdf')))) {
    $labEnvironment = Join-Path $labWorkspace '.venv'
}
$labPython = Join-Path $labEnvironment 'Scripts\python.exe'
# CheckOnly nunca instala dependências nem descarrega o modelo.
if (-not (Test-Path -LiteralPath $labPython)) {
    if ($CheckOnly) { throw 'Lab 2 environment is missing. Run setup_lab.ps1 without -CheckOnly.' }
    py -3.12 -m venv $labEnvironment
    if ($LASTEXITCODE -ne 0) { throw 'Install CPython 3.12 for Windows, including the py launcher.' }
}
if (-not $CheckOnly) {
    # Versões fixadas e modelo identificado por hash: não atualizar tacitamente.
    & $labPython -m pip install -r (Join-Path $labRoot 'requirements-lock.txt')
    if ($LASTEXITCODE -ne 0) { throw 'Dependency installation failed.' }
    & $labPython (Join-Path $labRoot 'scripts\fetch_model.py')
    if ($LASTEXITCODE -ne 0) { throw 'Pinned model retrieval/integrity check failed.' }
}
# A verificação usa apenas o simulador; não abre uma ligação ao controlador.
& $labPython (Join-Path $labRoot 'scripts\prepare_lab.py') --render
if ($LASTEXITCODE -ne 0) { throw 'Readiness checks failed; inspect the messages above.' }
