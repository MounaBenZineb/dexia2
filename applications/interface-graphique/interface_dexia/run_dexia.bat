@echo off
setlocal
cd /d "%~dp0"

set "PY="
where py >nul 2>nul && set "PY=py -3"
if not defined PY (
  where python >nul 2>nul && set "PY=python"
)

if not defined PY (
  echo Python not found in PATH.
  echo Install Python 3.10+ and reopen terminal.
  exit /b 1
)

echo Installing dependencies into system Python...
%PY% -m pip install --upgrade pip -q
%PY% -m pip install -r requirements.txt
if errorlevel 1 exit /b 1

echo Starting DeXia...
%PY% dexia_robot_interface\main.py
