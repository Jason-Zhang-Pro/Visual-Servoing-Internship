@echo off
cd /d "%~dp0"
if not exist ".venv\Scripts\python.exe" goto missing
".venv\Scripts\python.exe" fixed_ibvs.py run
pause
exit /b
:missing
echo Run setup.cmd first.
pause
