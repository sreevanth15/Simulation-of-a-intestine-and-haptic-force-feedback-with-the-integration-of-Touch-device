@echo off
REM Run Haptic-Dynamixel Integration System
REM This script launches the complete system

echo ================================================
echo Haptic-Dynamixel Integration System
echo ================================================
echo.

REM Check if built
if not exist "build\Release\haptic_dynamixel_node.exe" (
    echo ERROR: System not built!
    echo Please run build.bat first
    pause
    exit /b 1
)

REM Source ROS2 environment
echo Setting up ROS2 environment...
call "C:\Users\vanth\Desktop\ros2-jazzy-20260128-windows-release-amd64\ros2-windows\local_setup.bat"
if %ERRORLEVEL% NEQ 0 (
    echo ERROR: Failed to source ROS2 environment
    pause
    exit /b 1
)

echo.
echo Starting Haptic-Dynamixel Integration...
echo.
echo This will launch:
echo   1. haptic_dynamixel_node (motor control)
echo   2. HapticTest (touch device - in new window)
echo.
echo Configuration from: config\dynamixel_params.yaml
echo.
echo Press Ctrl+C to stop all processes
echo.
pause

REM Launch Dynamixel node in this window
echo.
echo ================================================
echo Starting Dynamixel Control Node
echo ================================================
echo.

REM Start HapticTest in a new window
start "Touch Device" /D "%CD%\build\Release" HapticTest.exe

REM Run dynamixel node with parameters from config
cd build\Release
haptic_dynamixel_node.exe --ros-args --params-file ..\..\config\dynamixel_params.yaml

cd ..\..
