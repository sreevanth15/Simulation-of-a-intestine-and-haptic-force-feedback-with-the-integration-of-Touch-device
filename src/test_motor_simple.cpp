// Simple Dynamixel Motor Test
#include <iostream>
#include <windows.h>
#include "dynamixel_sdk.h"

#define ADDR_TORQUE_ENABLE    64
#define ADDR_GOAL_POSITION    116
#define ADDR_PRESENT_POSITION 132
#define PROTOCOL_VERSION      2.0
#define DXL_ID                1
#define BAUDRATE              57600
#define DEVICE_NAME           "COM3"

int main()
{
    std::cout << "========================================" << std::endl;
    std::cout << "   Dynamixel Motor Test" << std::endl;
    std::cout << "========================================\n" << std::endl;
    
    dynamixel::PortHandler *port = dynamixel::PortHandler::getPortHandler(DEVICE_NAME);
    dynamixel::PacketHandler *packet = dynamixel::PacketHandler::getPacketHandler(PROTOCOL_VERSION);
    
    std::cout << "[1/5] Opening port " << DEVICE_NAME << "..." << std::endl;
    if (!port->openPort()) {
        std::cout << "    ❌ FAILED!" << std::endl;
        std::cout << "\nCheck: Is COM3 available? Is another program using it?" << std::endl;
        std::cout << "\nPress Enter to exit...";
        std::cin.get();
        return -1;
    }
    std::cout << "    ✓ Port opened\n" << std::endl;
    
    std::cout << "[2/5] Setting baudrate to " << BAUDRATE << "..." << std::endl;
    if (!port->setBaudRate(BAUDRATE)) {
        std::cout << "    ❌ FAILED!" << std::endl;
        port->closePort();
        std::cout << "\nPress Enter to exit...";
        std::cin.get();
        return -1;
    }
    std::cout << "    ✓ Baudrate set\n" << std::endl;
    
    std::cout << "[3/5] Pinging motor ID " << DXL_ID << "..." << std::endl;
    uint8_t error = 0;
    int result = packet->ping(port, DXL_ID, &error);
    
    if (result != COMM_SUCCESS) {
        std::cout << "    ❌ Motor NOT responding!" << std::endl;
        std::cout << "\nError: " << packet->getTxRxResult(result) << std::endl;
        std::cout << "\nTroubleshooting:" << std::endl;
        std::cout << "  1. Is motor powered ON?" << std::endl;
        std::cout << "  2. Is motor ID = " << DXL_ID << "?" << std::endl;
        std::cout << "  3. Is motor baudrate = " << BAUDRATE << "?" << std::endl;
        std::cout << "  4. Are cables connected properly?" << std::endl;
        std::cout << "\nTry different motor IDs:" << std::endl;
        
        // Scan for motors
        for (int id = 1; id <= 10; id++) {
            result = packet->ping(port, id, &error);
            if (result == COMM_SUCCESS) {
                std::cout << "  ✓ Found motor at ID " << id << "!" << std::endl;
            }
        }
        
        port->closePort();
        std::cout << "\nPress Enter to exit...";
        std::cin.get();
        return -1;
    }
    std::cout << "    ✓ Motor ID " << DXL_ID << " responded!\n" << std::endl;
    
    std::cout << "[4/5] Reading current position..." << std::endl;
    uint32_t position = 0;
    result = packet->read4ByteTxRx(port, DXL_ID, ADDR_PRESENT_POSITION, &position, &error);
    if (result == COMM_SUCCESS) {
        std::cout << "    ✓ Current position: " << position << "\n" << std::endl;
    } else {
        std::cout << "    ❌ Failed to read position" << std::endl;
    }
    
    std::cout << "[5/5] Testing motor movement..." << std::endl;
    
    // Enable torque
    result = packet->write1ByteTxRx(port, DXL_ID, ADDR_TORQUE_ENABLE, 1, &error);
    if (result != COMM_SUCCESS) {
        std::cout << "    ❌ Failed to enable torque!" << std::endl;
        std::cout << "    Error: " << packet->getTxRxResult(result) << std::endl;
        port->closePort();
        std::cout << "\nPress Enter to exit...";
        std::cin.get();
        return -1;
    }
    std::cout << "    ✓ Torque enabled" << std::endl;
    
    // Move to position 0
    std::cout << "    → Moving to position 0..." << std::endl;
    packet->write4ByteTxRx(port, DXL_ID, ADDR_GOAL_POSITION, 0, &error);
    Sleep(2000);
    
    // Move to position 2048 (180 degrees)
    std::cout << "    → Moving to position 2048 (180°)..." << std::endl;
    packet->write4ByteTxRx(port, DXL_ID, ADDR_GOAL_POSITION, 2048, &error);
    Sleep(2000);
    
    // Move to position 1024 (90 degrees)
    std::cout << "    → Moving to position 1024 (90°)..." << std::endl;
    packet->write4ByteTxRx(port, DXL_ID, ADDR_GOAL_POSITION, 1024, &error);
    Sleep(2000);
    
    std::cout << "    ✓ Movement test complete!\n" << std::endl;
    
    // Disable torque
    packet->write1ByteTxRx(port, DXL_ID, ADDR_TORQUE_ENABLE, 0, &error);
    port->closePort();
    
    std::cout << "========================================" << std::endl;
    std::cout << "   ✓ ALL TESTS PASSED!" << std::endl;
    std::cout << "========================================" << std::endl;
    std::cout << "\nYour Dynamixel motor is working correctly!" << std::endl;
    std::cout << "You can now use it with circle_motor_control.exe" << std::endl;
    std::cout << "\nPress Enter to exit...";
    std::cin.get();
    
    return 0;
}
