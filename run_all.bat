@echo off
set PYTHONUTF8=1
chcp 65001 >nul
cd /d "%~dp0"
py -3 run_all.py
pause
