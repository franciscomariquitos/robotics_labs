param([switch]$CheckOnly)
$ErrorActionPreference = 'Stop'
$labRoot = $PSScriptRoot
$labPython = Join-Path $labRoot '.venv\Scripts\python.exe'
if (-not (Test-Path -LiteralPath $labPython)) {
    if ($CheckOnly) { throw 'Lab 2 environment is missing. Run setup_lab.ps1 without -CheckOnly.' }
    py -3.12 -m venv (Join-Path $labRoot '.venv')
    if ($LASTEXITCODE -ne 0) { throw 'Install CPython 3.12 for Windows, including the py launcher.' }
}
if (-not $CheckOnly) {
    & $labPython -m pip install -r (Join-Path $labRoot 'requirements-lock.txt')
    if ($LASTEXITCODE -ne 0) { throw 'Dependency installation failed.' }
    & $labPython (Join-Path $labRoot 'fetch_model.py')
    if ($LASTEXITCODE -ne 0) { throw 'Pinned model retrieval/integrity check failed.' }
}
& $labPython (Join-Path $labRoot 'prepare_lab.py') --render
if ($LASTEXITCODE -ne 0) { throw 'Readiness checks failed; inspect the messages above.' }
