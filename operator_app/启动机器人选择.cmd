@echo off
setlocal
pushd "%~dp0"
if errorlevel 1 exit /b 1

if not defined USV_PYTHON_EXE if exist ".venv\Scripts\python.exe" set "USV_PYTHON_EXE=.venv\Scripts\python.exe"
if not defined USV_PYTHON_EXE (
    where python.exe >nul 2>&1
    if not errorlevel 1 set "USV_PYTHON_EXE=python.exe"
)

if defined USV_PYTHON_EXE (
    "%USV_PYTHON_EXE%" main.py %*
) else (
    py -3 main.py %*
)
set "USV_LAUNCH_EXIT=%errorlevel%"
popd

if not "%USV_LAUNCH_EXIT%"=="0" (
    echo.
    echo The operator app exited with code %USV_LAUNCH_EXIT%. See the error above.
    pause
)
exit /b %USV_LAUNCH_EXIT%
