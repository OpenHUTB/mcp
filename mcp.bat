@echo off
setlocal EnableExtensions DisableDelayedExpansion
cd /d "%~dp0" || exit /b 1
set "PROJECT_ROOT=%CD%"
set "VENV_PATH=%CD%\dependencies\prerequisites\miniconda3\envs\hutb_3.10"
set "MAIN_AI_PY=%CD%\llm\main_ai.py"
set "PYTHONUTF8=1"
set "PYTHONNOUSERSITE=1"
set "PYTHONHOME="
set "PYTHONPATH="
set "PIP_DISABLE_PIP_VERSION_CHECK=1"
set "PIP_TARGET="
set "PIP_PREFIX="
set "PIP_USER="
set "SUMO_HOME=%CD%\hutb\sumo"
set "SHIPPING=hutb\CarlaUE4\Binaries\Win64\CarlaUE4-Win64-Shipping.exe"
if /i "%~1"=="--no-sim" goto :web
if not exist "%SHIPPING%" if not exist "hutb\CarlaUE4.exe" (
    if exist "hutb" (
        echo Incomplete hutb folder. Check hutb\CarlaUE4.exe.
        goto :failed
    )
    call :download hutb || goto :failed
    if not exist "%SHIPPING%" if not exist "hutb\CarlaUE4.exe" goto :failed
)

:web
REM Prefer an existing web environment. The VLN worker has its own interpreter.
if exist ".venv\Scripts\python.exe" goto :webvenv
if exist "%VENV_PATH%\python.exe" goto :conda
py -3.10 -c "import sys; assert sys.maxsize > 2**32" >nul 2>&1
if errorlevel 1 goto :bundle
py -3.10 -m venv .venv || goto :failed
:webvenv
set "VENV_PATH=%CD%\.venv"
set "PYTHON_EXE=%VENV_PATH%\Scripts\python.exe"
goto :preflight

:bundle
if not exist "dependencies\prerequisites\miniconda3.zip" (
    call :download dependencies || goto :failed
)
if not exist "dependencies\prerequisites\miniconda3.zip" goto :failed
if not exist "dependencies\prerequisites\7zip\7z.exe" (
    powershell -NoProfile -Command "$ErrorActionPreference='Stop'; Import-Module ($PSHOME+'\Modules\Microsoft.PowerShell.Archive'); Expand-Archive -LiteralPath 'dependencies\prerequisites\7zip.zip' -DestinationPath 'dependencies\prerequisites' -Force" || goto :failed
)
"dependencies\prerequisites\7zip\7z.exe" x "dependencies\prerequisites\miniconda3.zip" -o"dependencies\prerequisites" -y >nul || goto :failed
:conda
set "PYTHON_EXE=%VENV_PATH%\python.exe"
:preflight
if not exist "%PYTHON_EXE%" goto :failed
set "PATH=%VENV_PATH%\Scripts;%VENV_PATH%;%SUMO_HOME%\bin;%PATH%"
set "VIRTUAL_ENV=%VENV_PATH%"
echo Web Python: "%PYTHON_EXE%"
"%PYTHON_EXE%" -X utf8 llm\tools\prepare_web.py || goto :failed
if /i "%~1"=="--setup-only" exit /b 0

REM Don't open a stale page or attach to another project's service.
set "PORTS_SELECTED="
for /f "tokens=1,2" %%A in ('""%PYTHON_EXE%" -X utf8 llm\src\sim_process.py --pick-ports"') do (
    set "MCP_WEB_PORT=%%A"
    set "MCP_SSE_PORT=%%B"
    set "PORTS_SELECTED=1"
)
if not defined PORTS_SELECTED goto :busy
echo Web: http://127.0.0.1:%MCP_WEB_PORT%/  SSE: %MCP_SSE_PORT%
if /i not "%~1"=="--no-sim" (
    "%PYTHON_EXE%" -X utf8 llm\src\sim_process.py
    if errorlevel 1 echo Warning: simulator startup failed. Existing sessions have been preserved.
)
set "START_FLAGS="
if defined MCP_NO_BROWSER set "START_FLAGS=/b"
start "main_ai_sse" %START_FLAGS% "%PYTHON_EXE%" -X utf8 "%MAIN_AI_PY%" sse
start "main_ai" %START_FLAGS% "%PYTHON_EXE%" -X utf8 "%MAIN_AI_PY%"
for /l %%i in (1,1,60) do (
    curl.exe -fsS --noproxy "*" --max-time 2 -o NUL http://127.0.0.1:%MCP_WEB_PORT%/vln/state 2>nul && goto :ready
    powershell.exe -NoProfile -NonInteractive -Command "Start-Sleep -Milliseconds 800" >nul
)
echo Web service did not start. Check the main_ai window.
goto :failed
:ready
if not defined MCP_NO_BROWSER start "" "http://127.0.0.1:%MCP_WEB_PORT%/"
exit /b 0
:busy
echo Set MCP_WEB_PORT and MCP_SSE_PORT to two available ports.
goto :failed

:download
REM Scope the upstream helper's Git writes to a disposable config, never the user's.
setlocal
set "GIT_CONFIG_GLOBAL=%TEMP%\hutb-git-%RANDOM%-%RANDOM%.config"
set "GIT_CONFIG_COUNT=2"
set "GIT_CONFIG_KEY_0=http.sslVerify"
set "GIT_CONFIG_VALUE_0=true"
set "GIT_CONFIG_KEY_1=http.sslBackend"
set "GIT_CONFIG_VALUE_1=schannel"
if not exist "hutb_downloader.exe" (
    curl.exe -fL --retry 2 -o hutb_downloader.exe.part https://gitee.com/OpenHUTB/sw/releases/download/up/hutb_downloader.exe || exit /b 1
    ren hutb_downloader.exe.part hutb_downloader.exe || exit /b 1
)
powershell -NoProfile -Command "if ((Get-FileHash -LiteralPath 'hutb_downloader.exe').Hash -ne 'EC6F2820B4F70D6A88848D702170A9FB1130BBFA1680930BFFA9C84CB6E7AF1D') { Write-Error 'Unrecognized downloader. Verify the upstream release or prepare HUTB manually.'; exit 1 }" || exit /b 1
if "%~1"=="dependencies" (
    ".\hutb_downloader.exe" --repository dependencies
) else (
    ".\hutb_downloader.exe"
)
exit /b %errorlevel%

:failed
echo MCP startup failed. Check the Web Python environment, HUTB installation and README.md.
if /i not "%~1"=="--setup-only" pause
exit /b 1
