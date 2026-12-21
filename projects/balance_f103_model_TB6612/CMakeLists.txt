# STM32F103 固件目标：汇集 CubeMX HAL、BSP、协议与控制模块。
# @author hajihong
# @date 2026-11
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
set(CMAKE_PROJECT_NAME balance_f103_model)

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
# Keep control code debuggable and fit the application below the parameter page.
target_compile_options(STM32_Drivers PRIVATE $<$<CONFIG:Debug>:-Os>)

# Link directories setup
target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined library search paths
)

# Add sources to executable
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user sources here
    ${CMAKE_SOURCE_DIR}/BSP/motor.c
    ${CMAKE_SOURCE_DIR}/BSP/motor_tb6612.c
    ${CMAKE_SOURCE_DIR}/BSP/motor_drv8701.c
    ${CMAKE_SOURCE_DIR}/BSP/soft_iic.c
    ${CMAKE_SOURCE_DIR}/BSP/oled.c
    ${CMAKE_SOURCE_DIR}/BSP/mpu6050.c
    ${CMAKE_SOURCE_DIR}/BSP/hc05.c
    ${CMAKE_SOURCE_DIR}/BSP/system_mode.c
    ${CMAKE_SOURCE_DIR}/BSP/encoder.c
    ${CMAKE_SOURCE_DIR}/BSP/telemetry.c
    ${CMAKE_SOURCE_DIR}/BSP/flash_store.c
    ${CMAKE_SOURCE_DIR}/App/protocol.c
    ${CMAKE_SOURCE_DIR}/Control/pid.c
    ${CMAKE_SOURCE_DIR}/Control/attitude.c
    ${CMAKE_SOURCE_DIR}/Control/balance.c
)

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined include paths
    ${CMAKE_SOURCE_DIR}/Control   # 把工程根目录下的 Control 文件夹加入头文件搜索路径，便于直接 #include "pid.h"
    ${CMAKE_SOURCE_DIR}/BSP
    ${CMAKE_SOURCE_DIR}/Config
    ${CMAKE_SOURCE_DIR}/App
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
