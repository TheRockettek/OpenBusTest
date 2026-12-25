@echo off
setlocal
pushd "%~dp0"
if errorlevel 1 exit /b 1

tasklist /FI "IMAGENAME eq OpenBus.exe" /NH | findstr /I /C:"OpenBus.exe" >nul
if not errorlevel 1 goto :already_running

call "%~dp0windows_clang_env.bat"
if errorlevel 1 goto :failed

set "OPENBUS_VSYNC=off"

@REM  General settings for OpenBus
set "OPENBUS_MAP_AI_COUNT=100"
set "OPENBUS_MAP_BUS_COUNT=20"
set "OPENBUS_MAP_HUMAN_COUNT=100"
set "OPENBUS_MAP_TRAFFIC_DENSITY_MULTIPLIER=1"
set "OPENBUS_MAP_AI_SPAWN_DIAGNOSTICS=1"
set "OPENBUS_MAP_AI_SPAWN_VISIBLE=0"
set "OPENBUS_MAP_SURFACE_HEIGHT_FALLBACK=1"

@REM  Performance settings for OpenBus
set "OPENBUS_ASSET_WORKERS=24"
set "OPENBUS_FRUSTUM_CULLING=1"
set "OPENBUS_MATERIAL_BATCHING=1"

@REM  Rendering settings for OpenBus
set "OPENBUS_MIN_OBJECT_SIZE_MIRRORS_PERCENT=10"
set "OPENBUS_MIN_OBJECT_SIZE_MAIN_VIEW_PERCENT=1"

@REM  Audio settings for OpenBus
set "OPENBUS_DOPPLER=1"

@REM  Reflection settings for OpenBus
set "OPENBUS_REFLECTION_SIZE=1024"
set "OPENBUS_REFLECTION_INTERVAL=4"
set "OPENBUS_REFLECTION_TRANSPARENT=1"

@REM  Physics settings for OpenBus
set "OPENBUS_WHEELS_FROM_ODE=0"

@REM  Script settings for OpenBus
set "OPENBUS_SCRIPT_BACKEND=native"
set "OPENBUS_SCRIPT_HZ=60"

@REM  Trace settings for OpenBus
set "OPENBUS_TRACE=1"
set "OPENBUS_TRACE_FILE=openbus_trace.json"
set "OPENBUS_TRACE_MAX_EVENTS=10000000"
set "OPENBUS_TRACE_MIN_US=10"
set "OPENBUS_TRACE_SAMPLE_EVERY_N_FRAMES=1"

cmake --preset windows-clang-benchmark
if errorlevel 1 goto :failed
cmake --build --preset windows-clang-benchmark --target OpenBus
if errorlevel 1 goto :failed
"%~dp0build-benchmark-ninja\OpenBus.exe"
set "RESULT=%ERRORLEVEL%"
goto :cleanup

:already_running
echo OpenBus.exe is already running. Close it before using this helper.
set "RESULT=1"
goto :cleanup

:failed
set "RESULT=%ERRORLEVEL%"
if "%RESULT%"=="0" set "RESULT=1"

:cleanup
popd
exit /b %RESULT%
