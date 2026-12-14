@echo off
setlocal
cd /d "%~dp0"
echo [Axiom Arm Cell] Checking / building arm-demo.exe (incremental)...
powershell.exe -NoProfile -Command "if (Test-Path ..\rust_learn\scripts\env.ps1) { . ..\rust_learn\scripts\env.ps1 }; cargo build -p arm-demo; exit $LASTEXITCODE"
if errorlevel 1 (
    echo Build failed. Make sure any previous arm-demo.exe window is closed.
    pause
    exit /b 1
)
if not exist "data" mkdir "data"
echo [Axiom Arm Cell] Launching 6-DOF FANUC M-10iA Digital Twin Workcell...
"target\debug\arm-demo.exe" --db data\arm-cell.sqlite --pack content\arm-cell play --start
if errorlevel 1 pause
