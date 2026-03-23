@echo off
REM Simple run script for circle_motor_control (standalone version)

echo ========================================
echo Circle Motor Control
echo ========================================
echo.

REM Check if the executable exists
if not exist "build\Release\circle_motor_control.exe" (
    echo [ERROR] Program not built yet!
    echo.
    echo Please build first using: build_standalone.bat
    echo.
    pause
    exit /b 1
)

REM Run the program
cd build\Release
echo Starting program...
echo.
echo Controls:
echo - Move Touch device to position inside blue circle
echo - Motor will follow angle automatically
echo - Close window to exit
echo.
circle_motor_control.exe

echo.
echo Program terminated.
pause
