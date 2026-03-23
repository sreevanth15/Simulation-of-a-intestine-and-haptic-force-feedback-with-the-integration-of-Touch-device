/*
 * Haptic Master Controller (OpenHaptics)
 * Reads Touch device input and sends commands to robot slave via socket
 * 
 * Button Mapping:
 * - Button 1: Control LOWER section (motors 1,2,3)
 * - Button 2: Control UPPER section (motors 4,5,6)
 * 
 * Force: X/Y movement intensity
 * Buttons: Motion controls which section
 */

#include <iostream>
#include <winsock2.h>
#include <ws2tcpip.h>
#include <windows.h>
#include <cmath>
#include <cstring>
#include <stdio.h>
#define _WINSOCK_DEPRECATED_NO_WARNINGS
#include "hd/hd.h"
#include "hd/hdDevice.h"

#pragma comment(lib, "Ws2_32.lib")
#pragma comment(lib, "hd.lib")
#pragma comment(lib, "opengl32.lib")
#pragma comment(lib, "glu32.lib")
#pragma comment(lib, "setupapi.lib")

// Socket connection parameters
#define SERVER_IP "127.0.0.1"
#define SERVER_PORT 5555
#define MAX_BUFFER 256

// Haptic device setup
HDCallbackCode callback(void *data);
HDSchedulerCallback scheduler_callback = callback;

// Global socket
SOCKET clientSocket = INVALID_SOCKET;

// Haptic device state
struct HapticState {
    double position[3];      // Device position (mm)
    int buttons;             // Button states
    double force[3];         // Force feedback (N)
    int current_motor;       // Currently controlled motor
    double angle_command;    // Angle command for motor
};

HapticState haptic_state = {0};

// Function to send command to Python slave
bool send_motor_command(int button, double x_pos, double y_pos) {
    if (clientSocket == INVALID_SOCKET) return false;
    
    char buffer[MAX_BUFFER];
    snprintf(buffer, MAX_BUFFER, "%.2f,%.2f,%d", x_pos, y_pos, button);
    
    int result = send(clientSocket, buffer, strlen(buffer), 0);
    if (result == SOCKET_ERROR) {
        std::cerr << "Send failed: " << WSAGetLastError() << std::endl;
        return false;
    }
    return true;
}

// HD callback - runs at 1kHz
HDCallbackCode callback(void *data) {
    hdBeginFrame(hdGetCurrentDevice());
    
    // Read device position - validate data
    HDdouble position[3] = {0, 0, 0};
    hdGetDoublev(HD_CURRENT_POSITION, position);
    
    // Only update if position is valid (within ±1 meter = reasonable range)
    if (std::fabs(position[0]) < 1.0 && std::fabs(position[1]) < 1.0) {
        haptic_state.position[0] = position[0] * 1000.0;  // Convert to mm
        haptic_state.position[1] = position[1] * 1000.0;
        haptic_state.position[2] = position[2] * 1000.0;
    }
    
    // Read button state - mask to valid bits
    HDint buttons = 0;
    hdGetIntegerv(HD_CURRENT_BUTTONS, &buttons);
    haptic_state.buttons = (buttons & 0xFF);  // Only lowest 8 bits
    
    // Calculate angle based on ONLY X position
    // X movement: -50 to +50mm range maps to -8 to +8 degrees
    double x_normalized = haptic_state.position[0] / 50.0;  // -1 to +1
    x_normalized = (x_normalized > 1.0) ? 1.0 : (x_normalized < -1.0) ? -1.0 : x_normalized;
    haptic_state.angle_command = x_normalized * 8.0;  // Max ±8 degrees
    
    // Determine which section - ONLY send if button is being pressed clearly
    int section = 0;
    if (haptic_state.buttons == HD_DEVICE_BUTTON_1) {  // Only button 1
        section = 1;  // Lower section (motors 1,2,3)
    } else if (haptic_state.buttons == HD_DEVICE_BUTTON_2) {  // Only button 2
        section = 2;  // Upper section (motors 4,5,6)
    }
    
    // Send to slave ONLY when button is clearly pressed
    if (section > 0) {
        send_motor_command(section, haptic_state.position[0], haptic_state.position[1]);
    }
    
    // Apply force feedback (resistance proportional to command)
    double feedback_force = std::fabs(haptic_state.angle_command) * 0.3;  // Gentle feedback
    HDdouble force[3] = {-feedback_force, 0.0, 0.0};
    hdSetDoublev(HD_CURRENT_FORCE, force);
    
    hdEndFrame(hdGetCurrentDevice());
    return HD_CALLBACK_CONTINUE;
}

// Connect to Python slave
bool connect_to_slave() {
    WSADATA wsaData;
    if (WSAStartup(MAKEWORD(2, 2), &wsaData) != 0) {
        std::cerr << "WSAStartup failed" << std::endl;
        return false;
    }
    
    clientSocket = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
    if (clientSocket == INVALID_SOCKET) {
        std::cerr << "socket failed: " << WSAGetLastError() << std::endl;
        WSACleanup();
        return false;
    }
    
    sockaddr_in serverAddr;
    serverAddr.sin_family = AF_INET;
    serverAddr.sin_port = htons(SERVER_PORT);
    serverAddr.sin_addr.s_addr = inet_addr(SERVER_IP);
    
    std::cout << "Connecting to robot slave at " << SERVER_IP << ":" << SERVER_PORT << "..." << std::endl;
    
    int attempts = 0;
    while (connect(clientSocket, (sockaddr *)&serverAddr, sizeof(serverAddr)) == SOCKET_ERROR && attempts < 10) {
        std::cout << "  Attempt " << (attempts + 1) << "/10..." << std::endl;
        Sleep(500);
        attempts++;
    }
    
    if (attempts >= 10) {
        std::cerr << "Failed to connect to slave - make sure Python server is running!" << std::endl;
        closesocket(clientSocket);
        clientSocket = INVALID_SOCKET;
        WSACleanup();
        return false;
    }
    
    std::cout << "✓ Connected to robot slave!" << std::endl;
    return true;
}

int main(int argc, char *argv[]) {
    std::cout << "========================================" << std::endl;
    std::cout << "  HAPTIC MASTER - TENDON ROBOT SLAVE" << std::endl;
    std::cout << "========================================\n" << std::endl;
    
    // Connect to robot slave
    if (!connect_to_slave()) {
        std::cerr << "Warning: Running without slave connection\n" << std::endl;
    }
    
    // Initialize haptic device
    std::cout << "[1/2] Initializing Touch device..." << std::endl;
    
    HHD hHD = hdInitDevice(HD_DEFAULT_DEVICE);
    if (HD_DEVICE_ERROR(hdGetError())) {
        std::cerr << "❌ Cannot initialize Touch device!" << std::endl;
        return -1;
    }
    std::cout << "✓ Touch device initialized\n" << std::endl;
    
    std::cout << "[2/2] Starting haptic feedback loop..." << std::endl;
    
    // Make this device current
    hdMakeCurrentDevice(hHD);
    
    // Schedule the callback to run at haptic rate (1kHz)
    HDSchedulerHandle hCallback = hdScheduleAsynchronous(callback, nullptr, HD_MAX_SCHEDULER_PRIORITY);
    
    if (HD_DEVICE_ERROR(hdGetError())) {
        std::cerr << "❌ Failed to schedule haptic callback!" << std::endl;
        return -1;
    }
    
    // Start scheduler (this runs the callback continuously)
    hdStartScheduler();
    
    if (HD_DEVICE_ERROR(hdGetError())) {
        std::cerr << "❌ Failed to start scheduler!" << std::endl;
        return -1;
    }
    std::cout << "✓ Haptic loop running at 1kHz\n" << std::endl;
    
    // Display controls
    std::cout << "========================================" << std::endl;
    std::cout << "  CONTROLS" << std::endl;
    std::cout << "========================================" << std::endl;
    std::cout << "Button 1 + Move: LOWER SECTION (motors 1,2,3)" << std::endl;
    std::cout << "Button 2 + Move: UPPER SECTION (motors 4,5,6)" << std::endl;
    std::cout << "X axis (±50mm): ±8° bending" << std::endl;
    std::cout << "Speed: 0.3°/sec (VERY SLOW - tendon safe)" << std::endl;
    std::cout << "\nPress Ctrl+C to exit...\n" << std::endl;
    
    // Main loop - just monitor status, haptic loop runs in background via callback
    bool running = true;
    int loop_count = 0;
    DWORD lastDisplayTime = GetTickCount();
    
    std::cout << "\n✓ Touch device active and monitoring..." << std::endl;
    std::cout << "Move device + press buttons to control robot\n" << std::endl;
    
    while (running) {
        Sleep(500);  // Check every 500ms for device status
        
        // Check if device is still OK
        if (HD_DEVICE_ERROR(hdGetError())) {
            std::cerr << "❌ Device error detected!" << std::endl;
            break;
        }
        
        // Display status every 5 seconds
        DWORD currentTime = GetTickCount();
        if (currentTime - lastDisplayTime >= 5000) {
            loop_count++;
            int button = haptic_state.buttons;
            std::cout << "[" << (loop_count * 5) << "s] ";
            std::cout << "Pos: (" << haptic_state.position[0] << ", " << haptic_state.position[1] << ") ";
            std::cout << "Angle: " << haptic_state.angle_command << "° ";
            if (button & HD_DEVICE_BUTTON_1) std::cout << "[BTN1=LOWER]";
            else if (button & HD_DEVICE_BUTTON_2) std::cout << "[BTN2=UPPER]";
            else std::cout << "[IDLE]";
            std::cout << std::endl;
            lastDisplayTime = currentTime;
        }
    }
    
    // Cleanup
    hdStopScheduler();
    hdDisableDevice(hHD);
    
    if (clientSocket != INVALID_SOCKET) {
        closesocket(clientSocket);
        WSACleanup();
    }
    
    std::cout << "\n✓ Haptic device closed" << std::endl;
    return 0;
}
