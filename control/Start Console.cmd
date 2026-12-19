@echo off
setlocal
cd /d "%~dp0"
set "PY=%USERPROFILE%\anaconda3\envs\neutronics-control\python.exe"
if exist "%PY%" (
    "%PY%" app.py
) else (
    call conda run --no-capture-output -n neutronics-control python app.py
)
if errorlevel 1 pause
