// Dynamixel Scanner - Finds motor with any ID/baudrate
#include <iostream>
#include <windows.h>
#include "dynamixel_sdk.h"

#define PROTOCOL_VERSION 2.0

int main()
{
    std::cout << "========================================" << std::endl;
    std::cout << "   Dynamixel Motor Scanner" << std::endl;
    std::cout << "========================================\n" << std::endl;
    
    const char* port_name = "COM3";
    int baudrates[] = {57600, 115200, 1000000, 2000000, 3000000, 4000000};
    int num_baudrates = 6;
    
    dynamixel::PortHandler *port = dynamixel::PortHandler::getPortHandler(port_name);
    dynamixel::PacketHandler *packet = dynamixel::PacketHandler::getPacketHandler(PROTOCOL_VERSION);
    
    if (!port->openPort()) {
        std::cout << "❌ Failed to open " << port_name << std::endl;
        std::cout << "\nPress Enter to exit...";
        std::cin.get();
        return -1;
    }
    std::cout << "✓ Opened " << port_name << "\n" << std::endl;
    
    std::cout << "Scanning for Dynamixel motors..." << std::endl;
    std::cout << "(This may take a minute)\n" << std::endl;
    
    bool found = false;
    
    for (int b = 0; b < num_baudrates; b++) {
        int baudrate = baudrates[b];
        
        if (!port->setBaudRate(baudrate)) {
            continue;
        }
        
        std::cout << "Trying baudrate " << baudrate << "..." << std::endl;
        
        for (int id = 0; id <= 20; id++) {
            uint8_t error = 0;
            uint16_t model_number = 0;
            
            int result = packet->ping(port, id, &model_number, &error);
            
            if (result == COMM_SUCCESS) {
                std::cout << "\n╔════════════════════════════════════╗" << std::endl;
                std::cout << "║  ✓ MOTOR FOUND!                   ║" << std::endl;
                std::cout << "╚════════════════════════════════════╝" << std::endl;
                std::cout << "  Port:     " << port_name << std::endl;
                std::cout << "  ID:       " << id << std::endl;
                std::cout << "  Baudrate: " << baudrate << std::endl;
                std::cout << "  Model:    " << model_number << std::endl;
                std::cout << "\nUse these settings in your program!" << std::endl;
                found = true;
                break;
            }
        }
        
        if (found) break;
    }
    
    if (!found) {
        std::cout << "\n❌ No motors found!" << std::endl;
        std::cout << "\nCheck:" << std::endl;
        std::cout << "  1. Is motor powered ON?" << std::endl;
        std::cout << "  2. Is U2D2/USB2Dynamixel connected?" << std::endl;
        std::cout << "  3. Are cables connected properly?" << std::endl;
        std::cout << "  4. Is " << port_name << " the correct port?" << std::endl;
    }
    
    port->closePort();
    
    std::cout << "\nPress Enter to exit...";
    std::cin.get();
    
    return found ? 0 : -1;
}
