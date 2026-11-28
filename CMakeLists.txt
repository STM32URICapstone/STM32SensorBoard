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
set(CMAKE_CXX_STANDARD 23)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS ON)

# Define the build type
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "Debug")
endif()

# Set the project name
set(CMAKE_PROJECT_NAME STM32SensorBoard)

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

# Core project settings
project(${CMAKE_PROJECT_NAME})
message("Build type: " ${CMAKE_BUILD_TYPE})

# Enable CMake support for ASM and C/C++ languages
enable_language(C CXX ASM)

# Create an executable object type
add_executable(${CMAKE_PROJECT_NAME})

# Add STM32CubeMX generated sources
add_subdirectory(cmake/stm32cubemx)

# Link directories setup
target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined library search paths
)

file(GLOB_RECURSE app_sources CONFIGURE_DEPENDS "App/Src/*.cpp")
file(GLOB_RECURSE task_sources CONFIGURE_DEPENDS "App/Src/tasks/*.cpp")
file(GLOB_RECURSE gps_sources CONFIGURE_DEPENDS "Drivers/GPS/Src/*.cpp")
file(GLOB_RECURSE rtc_sources CONFIGURE_DEPENDS "Drivers/RTC/Src/*.cpp")
file(GLOB_RECURSE crc_sources CONFIGURE_DEPENDS "Drivers/CRC/Src/*.cpp")

# Add sources to executable
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    ${app_sources}
    Drivers/UART/Src/uart_wrapper.cpp
    Drivers/IMU/Src/BNO080.c
    Drivers/IMU/Src/bno080_calibration.c
    Drivers/IMU/Src/Quaternion.c
    ${task_sources}
    ${gps_sources}
    ${rtc_sources}
    ${crc_sources}
)

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    App/Inc
    Drivers/UART/Inc
    Drivers/IMU/Inc
    Drivers/GPS/Inc
    Drivers/RTC/Inc
    Drivers/CRC/Inc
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

# This should add float support to project
target_link_options(
    ${CMAKE_PROJECT_NAME} PRIVATE -u _printf_float
)
