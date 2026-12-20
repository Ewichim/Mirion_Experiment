@echo off
setlocal
cd /d "%~dp0"
set "PY=%USERPROFILE%\miniconda3\envs\neutronics-control\python.exe"
if exist "%PY%" (
    "%PY%" app.py
) else (
    call "%USERPROFILE%\miniconda3\condabin\conda.bat" run --no-capture-output -n neutronics-control python app.py
)
if errorlevel 1 pause
