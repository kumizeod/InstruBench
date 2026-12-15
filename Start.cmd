@echo off
setlocal
set "OPENBLAS_NUM_THREADS=1"
set "OMP_NUM_THREADS=4"
cd /d "%~dp0"
set "PY=python"
set "VIEWER_DEV="
if exist ".venv\Scripts\python.exe" (
 set "PY=.venv\Scripts\python.exe"
)
"%PY%" -B workbench.py
pause
