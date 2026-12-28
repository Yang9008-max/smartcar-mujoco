@echo off
setlocal
pushd "%~dp0"
chcp 65001 >nul
set "PYTHONUTF8=1"
set "P=.venv\Scripts\python.exe"
if not exist "%P%" (
  call setup.cmd
  if errorlevel 1 goto failed
)
"%P%" -X utf8 launch.py %*
if errorlevel 1 goto failed
popd
exit /b 0
:failed
echo.
echo Please check README.md or run setup.cmd.
if "%~1"=="" pause
popd
exit /b 1
