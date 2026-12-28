@echo off
setlocal
pushd "%~dp0"
set "PYTHONUTF8=1"
set "P=.venv\Scripts\python.exe"
where uv >nul 2>nul
if errorlevel 1 goto native
if not exist "%P%" (
  if exist ".runtime\cpython-3.12-windows-x86_64-none\python.exe" (
    uv venv --relocatable --python ".runtime\cpython-3.12-windows-x86_64-none\python.exe" .venv
  ) else (
    uv venv --relocatable --python 3.12 .venv
  )
  if errorlevel 1 goto failed
)
uv pip install --python "%P%" -r requirements.txt
if errorlevel 1 goto failed
goto check
:native
if not exist "%P%" (
  where py >nul 2>nul
  if errorlevel 1 goto nopython
  py -3.12 -m venv .venv
  if errorlevel 1 goto failed
)
"%P%" -m pip install -r requirements.txt
if errorlevel 1 goto failed
:check
"%P%" -c "import numpy,cv2,mujoco,scipy,imageio_ffmpeg,PIL; print('MuJoCo',mujoco.__version__)"
if errorlevel 1 goto failed
where gcc >nul 2>nul
if not errorlevel 1 goto success
where clang >nul 2>nul
if not errorlevel 1 goto success
echo A C99 compiler is required. Add 64-bit MinGW-w64 GCC to PATH.
goto failed
:nopython
echo Install uv or Python 3.12 with py.exe. See README.md.
goto failed
:success
echo Ready. Start the simulator or run .venv\Scripts\python.exe verify.py
popd
exit /b 0
:failed
echo Setup failed. See README.md.
popd
exit /b 1
