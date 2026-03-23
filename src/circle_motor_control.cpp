/*
 * Circle Motor Control - Simple Touch Device to Dynamixel Integration
 * 
 * Visualizes a circle, reads touch device position, and controls Dynamixel motor
 * to rotate based on position in the circle.
 * 
 * Optional ROS2 integration: Publishes position and angle to ROS2 topics
 * Build with -DUSE_ROS2=ON to enable ROS2 features
 */

#define _USE_MATH_DEFINES
#include <cmath>
#include <iostream>
#include <sstream>
#include <iomanip>
#include <windows.h>

// OpenHaptics
#include <HD/hd.h>

// OpenGL (using Windows built-in)
#include <gl/GL.h>
#include <gl/GLU.h>

// Dynamixel SDK
#include "dynamixel_sdk.h"

// ROS2 (optional)
#ifdef USE_ROS2
#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/point.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_msgs/msg/int32.hpp>
#include <memory>
#endif

//==============================================================================
// Dynamixel Settings
//==============================================================================
#define ADDR_TORQUE_ENABLE    64
#define ADDR_GOAL_POSITION    116
#define ADDR_PRESENT_POSITION 132
#define PROTOCOL_VERSION      2.0
#define DXL_ID                1
#define BAUDRATE              57600
#define DEVICE_NAME           "COM3"

//==============================================================================
// Global Variables
//==============================================================================
HDSchedulerHandle hHD;
HHD hHapticDevice = HD_INVALID_HANDLE;

// Dynamixel communication
dynamixel::PortHandler *portHandler = nullptr;
dynamixel::PacketHandler *packetHandler = nullptr;
bool motorConnected = false;

// Touch device state
HDdouble currentPosition[3] = {0, 0, 0};
HDdouble centerPosition[3] = {0, 0, 0};
bool centerCalibrated = false;

// Circle tracking
double currentAngle = 0.0;        // 0-360 degrees
double currentRadius = 0.0;       // Distance from center in mm
int motorPosition = 0;            // Dynamixel position 0-4095

#ifdef USE_ROS2
// ROS2 node and publishers
std::shared_ptr<rclcpp::Node> ros_node;
rclcpp::Publisher<geometry_msgs::msg::Point>::SharedPtr pub_position;
rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr pub_angle;
rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr pub_motor;
#endif

// Display
const double CIRCLE_RADIUS_MM = 50.0;  // Circle radius in mm
int windowWidth = 800;
int windowHeight = 600;

//==============================================================================
// Haptic Callback
//==============================================================================
HDCallbackCode HDCALLBACK updateDeviceCallback(void *pUserData)
{
    hdBeginFrame(hHapticDevice);
    
    // Get current position
    hdGetDoublev(HD_CURRENT_POSITION, currentPosition);
    
    // Auto-calibrate center on first read
    if (!centerCalibrated) {
        centerPosition[0] = currentPosition[0];
        centerPosition[1] = currentPosition[1];
        centerPosition[2] = currentPosition[2];
        centerCalibrated = true;
        std::cout << "✓ Center calibrated at (" 
                  << std::fixed << std::setprecision(1)
                  << centerPosition[0] << ", " 
                  << centerPosition[1] << ", "
                  << centerPosition[2] << ")" << std::endl;
    }
    
    // Calculate relative position
    double dx = currentPosition[0] - centerPosition[0];
    double dy = currentPosition[1] - centerPosition[1];
    
    // Calculate angle (0-360 degrees, 0° = right, 90° = up)
    double angleRad = std::atan2(dy, dx);
    currentAngle = angleRad * 180.0 / M_PI;
    if (currentAngle < 0) currentAngle += 360.0;
    
    // Calculate radius
    currentRadius = std::sqrt(dx*dx + dy*dy);
    
    // Convert angle to motor position (0-4095)
    // Only if radius > 5mm (ignore small movements)
    if (currentRadius > 5.0 && motorConnected) {
        motorPosition = static_cast<int>((currentAngle / 360.0) * 4095.0);
        
        // Send to motor
        uint8_t dxl_error = 0;
        packetHandler->write4ByteTxRx(
            portHandler, DXL_ID, ADDR_GOAL_POSITION, motorPosition, &dxl_error);
    }
    
#ifdef USE_ROS2
    // Publish to ROS2 topics (optional - only if built with ROS2)
    if (ros_node) {
        // Publish position
        geometry_msgs::msg::Point pos_msg;
        pos_msg.x = currentPosition[0];
        pos_msg.y = currentPosition[1];
        pos_msg.z = currentPosition[2];
        pub_position->publish(pos_msg);
        
        // Publish angle
        std_msgs::msg::Float64 angle_msg;
        angle_msg.data = currentAngle;
        pub_angle->publish(angle_msg);
        
        // Publish motor position
        std_msgs::msg::Int32 motor_msg;
        motor_msg.data = motorPosition;
        pub_motor->publish(motor_msg);
    }
#endif
    
    hdEndFrame(hHapticDevice);
    
    return HD_CALLBACK_CONTINUE;
}

//==============================================================================
// OpenGL Rendering
//==============================================================================
void drawCircle(float centerX, float centerY, float radius, bool filled = false)
{
    int segments = 100;
    if (filled) glBegin(GL_TRIANGLE_FAN);
    else glBegin(GL_LINE_LOOP);
    
    for (int i = 0; i < segments; i++) {
        float angle = 2.0f * M_PI * i / segments;
        float x = centerX + radius * cos(angle);
        float y = centerY + radius * sin(angle);
        glVertex2f(x, y);
    }
    glEnd();
}

void drawText(float x, float y, const char* text)
{
    glRasterPos2f(x, y);
    // Note: Simple text rendering would require GLUT or similar
    // For now, we'll skip text rendering to keep dependencies minimal
}

void display()
{
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    glLoadIdentity();
    
    // Set up 2D orthographic view
    glMatrixMode(GL_PROJECTION);
    glLoadIdentity();
    gluOrtho2D(-100, 100, -100, 100);
    glMatrixMode(GL_MODELVIEW);
    
    // Draw background
    glClearColor(0.1f, 0.1f, 0.15f, 1.0f);
    
    // Draw reference circle (50mm radius in light blue)
    glColor3f(0.2f, 0.4f, 0.6f);
    glLineWidth(2.0f);
    drawCircle(0, 0, CIRCLE_RADIUS_MM, false);
    
    // Draw crosshair at center
    glColor3f(0.4f, 0.4f, 0.4f);
    glBegin(GL_LINES);
    glVertex2f(-10, 0); glVertex2f(10, 0);
    glVertex2f(0, -10); glVertex2f(0, 10);
    glEnd();
    
    // Calculate touch position relative to center
    double dx = currentPosition[0] - centerPosition[0];
    double dy = currentPosition[1] - centerPosition[1];
    
    // Draw touch device position (white dot)
    glColor3f(1.0f, 1.0f, 1.0f);
    glPointSize(10.0f);
    glBegin(GL_POINTS);
    glVertex2f((float)dx, (float)dy);
    glEnd();
    
    // Draw line from center to touch position
    glColor3f(0.8f, 0.8f, 0.2f);
    glLineWidth(2.0f);
    glBegin(GL_LINES);
    glVertex2f(0, 0);
    glVertex2f((float)dx, (float)dy);
    glEnd();
    
    // Draw angle indicator (arc)
    if (currentRadius > 5.0) {
        glColor3f(0.2f, 0.8f, 0.2f);
        glLineWidth(3.0f);
        glBegin(GL_LINE_STRIP);
        for (int i = 0; i <= 20; i++) {
            float angle = (i / 20.0f) * (currentAngle * M_PI / 180.0f);
            float x = 30.0f * cos(angle);
            float y = 30.0f * sin(angle);
            glVertex2f(x, y);
        }
        glEnd();
    }
    
    // Draw motor position indicator (on outer circle)
    if (motorConnected && currentRadius > 5.0) {
        float motorAngleRad = (currentAngle * M_PI / 180.0f);
        float mx = CIRCLE_RADIUS_MM * cos(motorAngleRad);
        float my = CIRCLE_RADIUS_MM * sin(motorAngleRad);
        
        glColor3f(1.0f, 0.2f, 0.2f);
        glPointSize(15.0f);
        glBegin(GL_POINTS);
        glVertex2f(mx, my);
        glEnd();
    }
    
    glFlush();
    SwapBuffers(wglGetCurrentDC());
}

void reshape(int w, int h)
{
    windowWidth = w;
    windowHeight = h;
    glViewport(0, 0, w, h);
}

void idle()
{
    // Redraw continuously
    display();
}

//==============================================================================
// Initialize Dynamixel
//==============================================================================
bool initializeDynamixel()
{
    std::cout << "\n[Initializing Dynamixel Motor...]" << std::endl;
    
    portHandler = dynamixel::PortHandler::getPortHandler(DEVICE_NAME);
    packetHandler = dynamixel::PacketHandler::getPacketHandler(PROTOCOL_VERSION);
    
    // Open port
    if (!portHandler->openPort()) {
        std::cout << "❌ Failed to open " << DEVICE_NAME << std::endl;
        std::cout << "   Motor control will be disabled" << std::endl;
        return false;
    }
    std::cout << "✓ Opened port " << DEVICE_NAME << std::endl;
    
    // Set baudrate
    if (!portHandler->setBaudRate(BAUDRATE)) {
        std::cout << "❌ Failed to set baudrate" << std::endl;
        portHandler->closePort();
        return false;
    }
    std::cout << "✓ Set baudrate to " << BAUDRATE << std::endl;
    
    // Ping motor
    uint8_t dxl_error = 0;
    int result = packetHandler->ping(portHandler, DXL_ID, &dxl_error);
    if (result != COMM_SUCCESS) {
        std::cout << "❌ Motor ID " << DXL_ID << " not responding" << std::endl;
        std::cout << "   Check: Power, ID, connections" << std::endl;
        portHandler->closePort();
        return false;
    }
    std::cout << "✓ Motor ID " << DXL_ID << " is online" << std::endl;
    
    // Enable torque
    result = packetHandler->write1ByteTxRx(
        portHandler, DXL_ID, ADDR_TORQUE_ENABLE, 1, &dxl_error);
    
    if (result != COMM_SUCCESS) {
        std::cout << "❌ Failed to enable torque" << std::endl;
        portHandler->closePort();
        return false;
    }
    std::cout << "✓ Motor torque enabled" << std::endl;
    std::cout << "✓ Motor is READY!\n" << std::endl;
    
    return true;
}

//==============================================================================
// Initialize Haptic Device
//==============================================================================
bool initializeHapticDevice()
{
    std::cout << "\n[Initializing Touch Device...]" << std::endl;
    
    HDErrorInfo error;
    
    hHapticDevice = hdInitDevice(HD_DEFAULT_DEVICE);
    if (HD_DEVICE_ERROR(error = hdGetError())) {
        std::cout << "❌ Failed to initialize haptic device" << std::endl;
        return false;
    }
    
    std::cout << "✓ Touch device initialized" << std::endl;
    
    // Schedule the haptic callback
    hHD = hdScheduleAsynchronous(updateDeviceCallback, 0, HD_MAX_SCHEDULER_PRIORITY);
    
    // Start the servo loop scheduler
    hdStartScheduler();
    if (HD_DEVICE_ERROR(error = hdGetError())) {
        std::cout << "❌ Failed to start scheduler" << std::endl;
        return false;
    }
    
    std::cout << "✓ Touch device is READY!\n" << std::endl;
    
    return true;
}

//==============================================================================
// Cleanup
//==============================================================================
void cleanup()
{
    std::cout << "\n[Shutting down...]" << std::endl;
    
    // Stop haptic device
    if (hHD != HD_INVALID_HANDLE) {
        hdStopScheduler();
        hdUnschedule(hHD);
    }
    if (hHapticDevice != HD_INVALID_HANDLE) {
        hdDisableDevice(hHapticDevice);
    }
    
    // Stop motor
    if (motorConnected && portHandler != nullptr && packetHandler != nullptr) {
        uint8_t dxl_error = 0;
        packetHandler->write1ByteTxRx(
            portHandler, DXL_ID, ADDR_TORQUE_ENABLE, 0, &dxl_error);
        portHandler->closePort();
        std::cout << "✓ Motor stopped" << std::endl;
    }
    
    std::cout << "✓ Cleanup complete" << std::endl;
}

//==============================================================================
// Windows Message Handler
//==============================================================================
LRESULT CALLBACK WindowProc(HWND hwnd, UINT uMsg, WPARAM wParam, LPARAM lParam)
{
    switch (uMsg) {
        case WM_CLOSE:
            cleanup();
            PostQuitMessage(0);
            return 0;
        case WM_SIZE:
            reshape(LOWORD(lParam), HIWORD(lParam));
            return 0;
        case WM_PAINT:
            ValidateRect(hwnd, NULL);
            return 0;
    }
    return DefWindowProc(hwnd, uMsg, wParam, lParam);
}

//==============================================================================
// Main
//==============================================================================
int main(int argc, char* argv[])
{
    std::cout << "========================================" << std::endl;
    std::cout << "  Circle Motor Control" << std::endl;
    std::cout << "========================================" << std::endl;
    std::cout << "\nMove touch device in XY circle" << std::endl;
    std::cout << "Motor rotates to match angle!\n" << std::endl;
    
#ifdef USE_ROS2
    // Initialize ROS2 (optional)
    rclcpp::init(argc, argv);
    ros_node = std::make_shared<rclcpp::Node>("circle_motor_control");
    
    pub_position = ros_node->create_publisher<geometry_msgs::msg::Point>("/haptic/position", 10);
    pub_angle = ros_node->create_publisher<std_msgs::msg::Float64>("/haptic/angle", 10);
    pub_motor = ros_node->create_publisher<std_msgs::msg::Int32>("/motor/position", 10);
    
    std::cout << "✓ ROS2 initialized - publishing topics:\n";
    std::cout << "    /haptic/position\n";
    std::cout << "    /haptic/angle\n";
    std::cout << "    /motor/position\n" << std::endl;
#endif
    
    // Initialize Dynamixel (optional - will work without motor)
    motorConnected = initializeDynamixel();
    
    // Initialize Haptic Device (required)
    if (!initializeHapticDevice()) {
        std::cout << "\n❌ Cannot run without touch device!" << std::endl;
        system("pause");
#ifdef USE_ROS2
        rclcpp::shutdown();
#endif
        return -1;
    }
    
    // Create window
    WNDCLASS wc = {};
    wc.lpfnWndProc = WindowProc;
    wc.hInstance = GetModuleHandle(NULL);
    wc.lpszClassName = "CircleMotorControl";
    wc.hCursor = LoadCursor(NULL, IDC_ARROW);
    
    RegisterClass(&wc);
    
    HWND hwnd = CreateWindowEx(
        0, "CircleMotorControl", "Circle Motor Control - Move Touch Device in Circle",
        WS_OVERLAPPEDWINDOW | WS_VISIBLE,
        CW_USEDEFAULT, CW_USEDEFAULT, windowWidth, windowHeight,
        NULL, NULL, GetModuleHandle(NULL), NULL
    );
    
    if (!hwnd) {
        std::cout << "❌ Failed to create window!" << std::endl;
        cleanup();
        return -1;
    }
    
    // Initialize OpenGL
    HDC hdc = GetDC(hwnd);
    
    PIXELFORMATDESCRIPTOR pfd = {};
    pfd.nSize = sizeof(pfd);
    pfd.nVersion = 1;
    pfd.dwFlags = PFD_DRAW_TO_WINDOW | PFD_SUPPORT_OPENGL | PFD_DOUBLEBUFFER;
    pfd.iPixelType = PFD_TYPE_RGBA;
    pfd.cColorBits = 32;
    pfd.cDepthBits = 24;
    
    int pixelFormat = ChoosePixelFormat(hdc, &pfd);
    SetPixelFormat(hdc, pixelFormat, &pfd);
    
    HGLRC hglrc = wglCreateContext(hdc);
    wglMakeCurrent(hdc, hglrc);
    
    std::cout << "\n✓ OpenGL window created" << std::endl;
    std::cout << "\n[READY]" << std::endl;
    std::cout << "  • White dot = Touch device position" << std::endl;
    std::cout << "  • Blue circle = 50mm reference circle" << std::endl;
    std::cout << "  • Yellow line = Angle indicator" << std::endl;
    if (motorConnected) {
        std::cout << "  • Red dot = Motor position\n" << std::endl;
    }
    std::cout << "Move touch device in circle to control motor!" << std::endl;
    std::cout << "Close window to exit.\n" << std::endl;
    
    // Message loop with OpenGL rendering
    MSG msg;
    bool running = true;
    while (running) {
        while (PeekMessage(&msg, NULL, 0, 0, PM_REMOVE)) {
            if (msg.message == WM_QUIT) {
                running = false;
            }
            TranslateMessage(&msg);
            DispatchMessage(&msg);
        }
        
#ifdef USE_ROS2
        // Spin ROS2 node
        if (ros_node) {
            rclcpp::spin_some(ros_node);
        }
#endif
        
        // Render frame
        display();
        
        // Print status periodically
        static int frameCount = 0;
        if (++frameCount % 100 == 0 && currentRadius > 5.0) {
            std::cout << "[Info] Angle: " << std::fixed << std::setprecision(1) 
                      << currentAngle << "°  Radius: " << currentRadius << "mm";
            if (motorConnected) {
                std::cout << "  Motor: " << motorPosition;
            }
            std::cout << std::endl;
        }
        
        Sleep(16);  // ~60 FPS
    }
    
    // Cleanup
    wglMakeCurrent(NULL, NULL);
    wglDeleteContext(hglrc);
    ReleaseDC(hwnd, hdc);
    
    cleanup();
    
#ifdef USE_ROS2
    rclcpp::shutdown();
#endif
    
    return 0;
}
