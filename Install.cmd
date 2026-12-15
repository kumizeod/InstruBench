@echo off
cd /d "%~dp0"
python -m venv .venv
if errorlevel 1 goto end
.venv\Scripts\python.exe -m pip install -r requirements.txt cadquery-ocp-novtk==8.0.1.1.0
:end
pause
