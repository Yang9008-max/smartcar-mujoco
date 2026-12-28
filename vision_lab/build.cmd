@echo off
setlocal
pushd "%~dp0"
where gcc >nul 2>nul
if errorlevel 1 (
  echo GCC is not on PATH. You can still run the offline HTML lab.
  popd
  exit /b 1
)
if not exist "build" mkdir "build"
set "OPTIONS=-std=c99 -O2 -Wall -Wextra -pedantic"
gcc %OPTIONS% vision.c scenes.c demo.c -o build\demo.exe
if errorlevel 1 goto failed
gcc %OPTIONS% vision.c scenes.c trace.c ground.c handoff.c width_fit.c tests.c -o build\tests.exe
if errorlevel 1 goto failed
build\tests.exe
if errorlevel 1 goto failed
echo.
build\demo.exe
if errorlevel 1 goto failed
popd
exit /b 0

:failed
echo Build or test failed.
popd
exit /b 1
