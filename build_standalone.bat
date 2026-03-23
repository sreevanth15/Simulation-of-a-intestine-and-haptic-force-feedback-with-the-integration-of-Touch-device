@echo off
REM Build script for circle_motor_control without ROS2 (standalone)

echo ========================================
echo Circle Motor Control - Standalone Build
echo ========================================
echo.

REM Create build directory
if not exist build mkdir build
cd build

REM Configure without ROS2
cmake -G "Visual Studio 17 2022" -A x64 -DUSE_ROS2=OFF ..
if %ERRORLEVEL% neq 0 (
    echo [ERROR] CMake configuration failed
    pause
    exit /b 1
)

REM Build Release
cmake --build . --config Release
if %ERRORLEVEL% neq 0 (
    echo [ERROR] Build failed
    pause
    exit /b 1
)

echo.
echo ========================================
echo Build completed successfully!
echo ========================================
echo Executables:
echo - build\Release\circle_motor_control.exe  (main program)
echo - build\Release\scan_motor.exe            (motor scanner)
echo - build\Release\test_motor_simple.exe     (motor test)
echo.
echo Run with: cd build\Release ^&^& circle_motor_control.exe
echo.
pause
