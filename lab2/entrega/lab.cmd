@echo off
rem Prefer the shared environment; a standalone copy uses its own .venv.
setlocal
set "LAB_PYTHON=%~dp0..\.venv\Scripts\python.exe"
if not exist "%LAB_PYTHON%" set "LAB_PYTHON=%~dp0.venv\Scripts\python.exe"
if not exist "%LAB_PYTHON%" (
    echo Falta o ambiente Python. Executa setup_lab.ps1 nesta versao.
    exit /b 1
)
rem The Python entry point resolves all inputs against this version, not cwd.
"%LAB_PYTHON%" "%~dp0golf.py" %*
exit /b %errorlevel%
