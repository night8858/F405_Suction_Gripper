cmake_minimum_required(VERSION 3.22)

#
# This file is generated only once,
# and is not re-generated if converter is called multiple times.
#
# User is free to modify the file as much as necessary
#

# Setup compiler settings
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS ON)


# Define the build type
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "Debug")
endif()

# Set the project name
set(CMAKE_PROJECT_NAME F405_Suction_Gripper)

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

# Core project settings
project(${CMAKE_PROJECT_NAME})
message("Build type: " ${CMAKE_BUILD_TYPE})

# Enable CMake support for ASM and C languages
enable_language(C ASM)

# Create an executable object type
add_executable(${CMAKE_PROJECT_NAME})

# Add STM32CubeMX generated sources
add_subdirectory(cmake/stm32cubemx)

# Link directories setup
target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined library search paths
)

# Add sources to executable
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    hardware_device/Motor/DM_motor/DM_motor.c
    hardware_device/Motor/DJI_motor/DJI_motor.c
    hardware_device/Servo/FEETECH/SCSLib/SCS.c
    hardware_device/Servo/FEETECH/SCSLib/SCSCL.c
    hardware_device/Servo/FEETECH/SCSLib/SCSerail.c
    hardware_device/Servo/FEETECH/SCSLib/SMS_STS.c
    bsp/can/bsp_can.c
    bsp/usart/bsp_usart.c
    bsp/virtual_serial_port/virtual_serial_port.c
    Application/variables/variables.c
    Application/Gripper/arm_control.c
    Application/Gripper/command_decode.c
    Application/Gripper/planar_Robot_Arm.c
    Application/Gripper/gimbal.c
    Application/Gripper/pneumatic_control.c
    Application/Algorithm/PID.c
    Application/RTOS_TASK/arm_control_task.c
    Application/RTOS_TASK/debug_task.c
    Application/RTOS_TASK/led_indicate_task.c
    Application/RTOS_TASK/pneumatic_control_task.c
    Application/RTOS_TASK/heartLed_task.c

    # Add user sources here
)

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE 
    hardware_device/Motor/DM_motor
    hardware_device/Motor/DJI_motor
    hardware_device/Servo/FEETECH
    hardware_device/Servo/FEETECH/SCSLib
    bsp/can
    bsp/usart
    bsp/virtual_serial_port
    Application/variables
    Application/Gripper
    Application/Algorithm
    # Add user defined include paths
)

# Add project symbols (macros)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined symbols
)

# Remove wrong libob.a library dependency when using cpp files
list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

# Add linked libraries
target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx

    # Add user defined libraries
)
