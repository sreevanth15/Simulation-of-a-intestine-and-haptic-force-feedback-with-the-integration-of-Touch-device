cmake_minimum_required(VERSION 3.10)
project(circle_motor_control)

# Option for ROS2 integration
option(USE_ROS2 "Build with ROS2 support" OFF)

# Set C++ standard (C++17 required for ROS2)
if(USE_ROS2)
    set(CMAKE_CXX_STANDARD 17)
    # Add MSVC-specific flags for ROS2 compatibility
    if(MSVC)
        add_compile_options(/permissive- /Zc:__cplusplus)
    endif()
else()
    set(CMAKE_CXX_STANDARD 14)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Find OpenHaptics
set(OpenHaptics_INSTALL_DIR "C:/OpenHaptics/Developer/3.5.0")
set(OH_INCLUDE_DIR "${OpenHaptics_INSTALL_DIR}/include")
set(OH_LIB_DIR "${OpenHaptics_INSTALL_DIR}/lib")
set(OH_ARCH "x64")

# Find Dynamixel SDK (MANDATORY)
set(DYNAMIXEL_SDK_DIR "C:/ros2_ws/src/DynamixelSDK")
set(DYNAMIXEL_INCLUDE_DIR "${DYNAMIXEL_SDK_DIR}/c++/include/dynamixel_sdk")
set(DYNAMIXEL_SRC_DIR "${DYNAMIXEL_SDK_DIR}/c++/src/dynamixel_sdk")

# Check if Dynamixel SDK exists - REQUIRED
if(NOT EXISTS "${DYNAMIXEL_SDK_DIR}")
    message(FATAL_ERROR "Dynamixel SDK NOT FOUND at ${DYNAMIXEL_SDK_DIR}")
endif()

message(STATUS "Found Dynamixel SDK at: ${DYNAMIXEL_SDK_DIR}")

# Collect Dynamixel source files
file(GLOB DYNAMIXEL_SOURCES 
    "${DYNAMIXEL_SRC_DIR}/*.cpp"
    "${DYNAMIXEL_SRC_DIR}/protocol1_packet_handler.cpp"
    "${DYNAMIXEL_SRC_DIR}/protocol2_packet_handler.cpp"
)

# ROS2 integration (optional)
if(USE_ROS2)
    message(STATUS "Building with ROS2 support")
    find_package(ament_cmake REQUIRED)
    find_package(rclcpp REQUIRED)
    find_package(geometry_msgs REQUIRED)
    find_package(std_msgs REQUIRED)
endif()

# Create the executable
add_executable(circle_motor_control
    src/circle_motor_control.cpp
    ${DYNAMIXEL_SOURCES}
)

# Include directories
target_include_directories(circle_motor_control PRIVATE 
    ${PROJECT_SOURCE_DIR}/include
    ${OH_INCLUDE_DIR}
    ${DYNAMIXEL_INCLUDE_DIR}
)

# Add ROS2 support if enabled
if(USE_ROS2)
    target_compile_definitions(circle_motor_control PRIVATE USE_ROS2)
    ament_target_dependencies(circle_motor_control rclcpp geometry_msgs std_msgs)
endif()

# Link libraries
target_link_libraries(circle_motor_control
    $<$<CONFIG:Debug>:${OH_LIB_DIR}/${OH_ARCH}/Debug/hd.lib>
    $<$<CONFIG:Release>:${OH_LIB_DIR}/${OH_ARCH}/Release/hd.lib>
    opengl32
    glu32
    setupapi
)

# Copy hd.dll to output directory
add_custom_command(TARGET circle_motor_control POST_BUILD
    COMMAND ${CMAKE_COMMAND} -E copy_if_different
    "${OH_LIB_DIR}/${OH_ARCH}/$<CONFIG>/hd.dll"
    $<TARGET_FILE_DIR:circle_motor_control>
    COMMENT "Copying hd.dll"
)

# Haptic Master executable (Master-Slave teleoperation)
add_executable(haptic_master
    src/haptic_master.cpp
)

target_include_directories(haptic_master PRIVATE 
    ${PROJECT_SOURCE_DIR}/include
    ${OH_INCLUDE_DIR}
)

target_link_libraries(haptic_master
    $<$<CONFIG:Debug>:${OH_LIB_DIR}/${OH_ARCH}/Debug/hd.lib>
    $<$<CONFIG:Release>:${OH_LIB_DIR}/${OH_ARCH}/Release/hd.lib>
    Ws2_32
    opengl32
    glu32
    setupapi
)

add_custom_command(TARGET haptic_master POST_BUILD
    COMMAND ${CMAKE_COMMAND} -E copy_if_different
    "${OH_LIB_DIR}/${OH_ARCH}/$<CONFIG>/hd.dll"
    $<TARGET_FILE_DIR:haptic_master>
    COMMENT "Copying hd.dll"
)

# Motor test executable (standalone - no OpenHaptics needed)
add_executable(test_motor_simple
    src/test_motor_simple.cpp
    ${DYNAMIXEL_SOURCES}
)

target_include_directories(test_motor_simple PRIVATE 
    ${DYNAMIXEL_INCLUDE_DIR}
)

target_link_libraries(test_motor_simple
    setupapi
)

# Motor scanner (finds motor with any ID/baudrate)
add_executable(scan_motor
    src/scan_motor.cpp
    ${DYNAMIXEL_SOURCES}
)

target_include_directories(scan_motor PRIVATE 
    ${DYNAMIXEL_INCLUDE_DIR}
)

target_link_libraries(scan_motor
    setupapi
)

# ========================================
# INTESTINE HAPTIC SIMULATION (main.cpp)
# ========================================
add_executable(haptic_intestine
    src/main.cpp
    ${DYNAMIXEL_SOURCES}
)

target_include_directories(haptic_intestine PRIVATE 
    ${PROJECT_SOURCE_DIR}/include
    ${OH_INCLUDE_DIR}
    ${DYNAMIXEL_INCLUDE_DIR}
)

# Add ROS2 support if enabled
if(USE_ROS2)
    target_compile_definitions(haptic_intestine PRIVATE USE_ROS2)
    ament_target_dependencies(haptic_intestine rclcpp geometry_msgs std_msgs)
endif()

# Link libraries
target_link_libraries(haptic_intestine
    $<$<CONFIG:Debug>:${OH_LIB_DIR}/${OH_ARCH}/Debug/hd.lib>
    $<$<CONFIG:Release>:${OH_LIB_DIR}/${OH_ARCH}/Release/hd.lib>
    opengl32
    glu32
    setupapi
)

add_custom_command(TARGET haptic_intestine POST_BUILD
    COMMAND ${CMAKE_COMMAND} -E copy_if_different
    "${OH_LIB_DIR}/${OH_ARCH}/$<CONFIG>/hd.dll"
    $<TARGET_FILE_DIR:haptic_intestine>
    COMMENT "Copying hd.dll for intestine simulation"
)

message(STATUS "")
message(STATUS "========================================")
message(STATUS "  Circle Motor Control - Build Config")
message(STATUS "========================================")
message(STATUS "OpenHaptics: ${OpenHaptics_INSTALL_DIR}")
message(STATUS "Dynamixel SDK: ${DYNAMIXEL_SDK_DIR}")
message(STATUS "ROS2 Support: ${USE_ROS2}")
message(STATUS "")
