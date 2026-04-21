@echo off
setlocal
cd /d "%~dp0"

set "PY=.venv\Scripts\python.exe"
set "PIP=.venv\Scripts\python.exe -m pip"

if not exist "%PY%" (
  echo Creating virtual environment...
  py -3 -m venv .venv 2>nul || python -m venv .venv
  if errorlevel 1 (
    echo Failed to create .venv. Close other programs using this folder and try again.
    exit /b 1
  )
)

echo Installing dependencies into .venv ...
"%PY%" -m pip install --upgrade pip -q
"%PY%" -m pip install -r requirements.txt
if errorlevel 1 exit /b 1

echo Starting DeXia...
"%PY%" dexia_robot_interface\main.py
