@echo off
setlocal
cd /d "%~dp0"
if exist "scene\physics\server.py" cd scene
set "PYTHONUTF8=1"
set "OPENBLAS_NUM_THREADS=1"
set "OMP_NUM_THREADS=1"
set "MKL_NUM_THREADS=1"
set "PYTHONDONTWRITEBYTECODE=1"
set "PY=python"
if exist "..\.venv\Scripts\python.exe" set "PY=..\.venv\Scripts\python.exe"
if exist ".venv\Scripts\python.exe" set "PY=.venv\Scripts\python.exe"
if defined CYBERDOG_PYTHON set "PY=%CYBERDOG_PYTHON%"
"%PY%" -c "import cv2,numpy,mujoco,glfw,aiohttp,yaml; assert mujoco.__version__=='3.2.7'" >nul 2>&1
if errorlevel 1 goto missing
if /i "%~1"=="native" goto native
echo CyberDog 2 / MuJoCo. Keep this window open. Press Ctrl+C to stop.
"%PY%" -u -m physics.server --play --open
if errorlevel 1 goto error
exit /b 0
:native
"%PY%" -u -m physics.viewer --stage 3 --curve --single
if errorlevel 1 goto error
exit /b 0
:missing
echo This computer needs Python and the MuJoCo dependencies.
echo From this folder, run the following commands once.
echo cd /d "%CD%"
echo python -m venv .venv
echo .venv\Scripts\python.exe -m pip install -r requirements-mujoco.txt
:error
pause
exit /b 1
