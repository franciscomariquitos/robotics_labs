@echo off
if not exist "%~dp0.venv\Scripts\python.exe" (
    echo Falta lab2/.venv. Consulta START_HERE.md para instalar o ambiente.
    exit /b 1
)
"%~dp0.venv\Scripts\python.exe" "%~dp0golf.py" %*
exit /b %errorlevel%
