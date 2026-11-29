@echo off
setlocal
cd /d "%~dp0"
if not defined USV_PYTHON_EXE set "USV_PYTHON_EXE=python"
"%USV_PYTHON_EXE%" main.py %*
if errorlevel 1 pause
