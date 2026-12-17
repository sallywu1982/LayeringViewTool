@echo off
rem LayeringViewTool build script for VS 2022 x64.
rem Usage: build_vs2022.bat [debug^|relwithdebinfo^|release]
rem   VSROOT       optional, Visual Studio 2022 install root (else probed, then vswhere)
rem   VS_INSTANCE  optional, passed to CMake as CMAKE_GENERATOR_INSTANCE
rem                (default: VSROOT,version=<devenv.exe version>)
rem   DEP_ROOT     optional, third-party root (default E:\dependency)
rem   CMAKE_EXE    optional, full path of cmake.exe (default: look under DEP_ROOT, then PATH)
setlocal

set "PRESETNAME=%~1"
if "%PRESETNAME%"=="" set "PRESETNAME=relwithdebinfo"

if not defined DEP_ROOT set "DEP_ROOT=E:\dependency"

rem --- locate VS 2022 (17.x). VS 2026 is also installed, so never take "latest".
rem     An explicit VSROOT wins; then known install paths; then vswhere (through a temp
rem     file, because its path contains spaces and parentheses).
if defined VSROOT goto :gotvs
set "VSROOT="
if exist "%ProgramFiles%\Microsoft Visual Studio\2022\Enterprise\VC\Auxiliary\Build\vcvars64.bat" set "VSROOT=%ProgramFiles%\Microsoft Visual Studio\2022\Enterprise"
if exist "%ProgramFiles%\Microsoft Visual Studio\2022\Professional\VC\Auxiliary\Build\vcvars64.bat" set "VSROOT=%ProgramFiles%\Microsoft Visual Studio\2022\Professional"
if exist "%ProgramFiles%\Microsoft Visual Studio\2022\Community\VC\Auxiliary\Build\vcvars64.bat" set "VSROOT=%ProgramFiles%\Microsoft Visual Studio\2022\Community"
if exist "%ProgramFiles(x86)%\Microsoft Visual Studio\2022\BuildTools\VC\Auxiliary\Build\vcvars64.bat" set "VSROOT=%ProgramFiles(x86)%\Microsoft Visual Studio\2022\BuildTools"
if defined VSROOT goto :gotvs
set "VSWHERE=%ProgramFiles(x86)%\Microsoft Visual Studio\Installer\vswhere.exe"
set "VSTMP=%TEMP%\layeringviewer_vsroot.txt"
if not exist "%VSWHERE%" goto :novs
"%VSWHERE%" -version "[17.0,18.0)" -products * -property installationPath > "%VSTMP%" 2>nul
set /p VSROOT=<"%VSTMP%"
del /q "%VSTMP%" >nul 2>&1
if not defined VSROOT goto :novs

:gotvs
echo [vs] %VSROOT%
call "%VSROOT%\VC\Auxiliary\Build\vcvars64.bat" >nul 2>&1
if errorlevel 1 goto :novs

rem --- tell CMake which VS instance to use. vswhere may not list VS 2022 while VS 2026 is
rem     present; CMake then accepts the instance only together with its four-component
rem     version, which is read from devenv.exe (Build Tools have no devenv.exe).
if defined VS_INSTANCE goto :gotinstance
set "VSVERSION="
set "VSTMP=%TEMP%\layeringviewer_vsversion.txt"
if not exist "%VSROOT%\Common7\IDE\devenv.exe" goto :noversion
powershell -NoProfile -Command "(Get-Item '%VSROOT%\Common7\IDE\devenv.exe').VersionInfo | ForEach-Object { '{0}.{1}.{2}.{3}' -f $_.FileMajorPart, $_.FileMinorPart, $_.FileBuildPart, $_.FilePrivatePart }" > "%VSTMP%" 2>nul
set /p VSVERSION=<"%VSTMP%"
del /q "%VSTMP%" >nul 2>&1
:noversion
set "VS_INSTANCE=%VSROOT%"
if defined VSVERSION set "VS_INSTANCE=%VSROOT%,version=%VSVERSION%"
:gotinstance

rem --- locate cmake
if not defined CMAKE_EXE (
    if exist "%DEP_ROOT%\cmake-3.30.5\cmake-3.30.5-windows-x86_64\bin\cmake.exe" (
        set "CMAKE_EXE=%DEP_ROOT%\cmake-3.30.5\cmake-3.30.5-windows-x86_64\bin\cmake.exe"
    ) else (
        set "CMAKE_EXE=cmake"
    )
)

echo [configure] "%CMAKE_EXE%" --preset vs2022
"%CMAKE_EXE%" --preset vs2022 "-DCMAKE_GENERATOR_INSTANCE:STRING=%VS_INSTANCE%"
if errorlevel 1 goto :fail

echo [build] "%CMAKE_EXE%" --build --preset %PRESETNAME%
"%CMAKE_EXE%" --build --preset %PRESETNAME%
if errorlevel 1 goto :fail

rem the preset names are lower-case; the output directory uses the configuration name
set "CONFNAME=%PRESETNAME%"
if /i "%PRESETNAME%"=="debug" set "CONFNAME=Debug"
if /i "%PRESETNAME%"=="release" set "CONFNAME=Release"
if /i "%PRESETNAME%"=="relwithdebinfo" set "CONFNAME=RelWithDebInfo"
echo [done] build\%CONFNAME%\LayeringViewer.exe
endlocal & exit /b 0

:novs
echo [ERROR] Visual Studio 2022 (17.x) not found or vcvars64.bat failed
endlocal & exit /b 1

:fail
echo [ERROR] build failed
endlocal & exit /b 1
