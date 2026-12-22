@echo off
rem Builds kinebrick-render on Windows: tools\cycles\build-windows.bat <cycles checkout> <build dir> <install dir> [extra cmake args]
rem Batch arguments split at "=", so -DNAME=VALUE settings go in KB_CMAKE_ARGS instead.
rem Needs Visual Studio 2022 (C++), CMake and Ninja; the Cycles checkout from tools/cycles/fetch.py.
setlocal
set CYCLES=%~1
set BUILD=%~2
set OUT=%~3
if "%OUT%"=="" (
  echo usage: build-windows.bat ^<cycles checkout^> ^<build dir^> ^<install dir^> [cmake args]
  exit /b 2
)
set "VSWHERE=%ProgramFiles(x86)%\Microsoft Visual Studio\Installer\vswhere.exe"
if not exist "%VSWHERE%" set "VSWHERE=C:\Program Files (x86)\Microsoft Visual Studio\Installer\vswhere.exe"
"%VSWHERE%" -latest -products * -requires Microsoft.VisualStudio.Component.VC.Tools.x86.x64 -property installationPath > "%TEMP%\kb_vs_path.txt" || exit /b 1
set /p VS=<"%TEMP%\kb_vs_path.txt"
call "%VS%\VC\Auxiliary\Build\vcvars64.bat" >nul || exit /b 1
cmake -S "%~dp0." -B "%BUILD%" -G Ninja -DCMAKE_BUILD_TYPE=Release -DCYCLES_DIR="%CYCLES%" -DCMAKE_INSTALL_PREFIX="%OUT%" %4 %5 %6 %7 %8 %9 %KB_CMAKE_ARGS% || exit /b 1
cmake --build "%BUILD%" || exit /b 1
cmake --install "%BUILD%" || exit /b 1
