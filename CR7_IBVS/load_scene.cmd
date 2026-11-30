@echo off
cd /d "%~dp0"
".venv\Scripts\python.exe" fixed_ibvs.py load-scene
pause
