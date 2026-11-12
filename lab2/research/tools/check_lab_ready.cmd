@echo off
setlocal
set "LAB_ROOT=%~dp0.."
set "LAB_PY=%LAB_ROOT%\.venv\Scripts\python.exe"
if not exist "%LAB_PY%" set "LAB_PY=%LAB_ROOT%\..\.venv\Scripts\python.exe"
if not exist "%LAB_PY%" (
  echo Ambiente Python nao encontrado. Preparar antes do laboratorio.
  exit /b 2
)
pushd "%LAB_ROOT%"
"%LAB_PY%" scripts\prepare_lab_day.py %*
set "LAB_EXIT=%ERRORLEVEL%"
popd
exit /b %LAB_EXIT%
