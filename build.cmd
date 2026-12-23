@echo off
rem Builds voyage.exe (Release). Needs Visual Studio 2022, CMake + Ninja and the CUDA toolkit.
setlocal
set "VSW=%ProgramFiles(x86)%\Microsoft Visual Studio\Installer\vswhere.exe"
for /f "usebackq delims=" %%i in (`"%VSW%" -latest -products * -requires Microsoft.VisualStudio.Component.VC.Tools.x86.x64 -property installationPath`) do set "VS=%%i"
if not defined VCINSTALLDIR call "%VS%\VC\Auxiliary\Build\vcvars64.bat" >nul 2>nul
cd /d "%~dp0"
call cmake -S . -B build -G Ninja "-DCMAKE_BUILD_TYPE=Release" %* || exit /b 1
call cmake --build build || exit /b 1
