@echo off
setlocal EnableExtensions DisableDelayedExpansion
cd /d "%~dp0" || exit /b 1
set "PYTHONHOME="
set "PYTHONPATH="
set "PYTHONNOUSERSITE=1"
set "PYTHONUTF8=1"
set "PIP_DISABLE_PIP_VERSION_CHECK=1"
if not "%~1"=="" goto :args
py -3.10 -X utf8 vln\install.py --menu
set "result=%errorlevel%"
if not "%result%"=="0" echo VLN setup failed. Check Python 3.10 x64 and the error above.
pause
exit /b %result%
:args
py -3.10 -X utf8 vln\install.py %*
exit /b %errorlevel%
