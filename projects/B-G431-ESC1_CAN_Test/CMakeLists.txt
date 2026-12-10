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
set(CMAKE_PROJECT_NAME B-G431-ESC1_CAN_Test)

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

# Core project settings
project(${CMAKE_PROJECT_NAME})
message("Build type: " ${CMAKE_BUILD_TYPE})

# Enable CMake support for ASM and C languages
enable_language(C ASM)

# Create an executable object type
add_executable(${CMAKE_PROJECT_NAME})

# Debug symbols and no optimization
set(CMAKE_BUILD_TYPE Debug)

add_compile_options(
    -O0
    -g3
)

add_link_options(
    -g3
)

# Add STM32CubeMX generated sources
add_subdirectory(cmake/stm32cubemx)

# Link directories setup
target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined library search paths
)

# Add sources to executable
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user sources here
)

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined include paths
)

# Add project symbols (macros)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined symbols
)

# Remove wrong libob.a library dependency when using cpp files
list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

add_subdirectory(
    "${CMAKE_CURRENT_SOURCE_DIR}/../../libs/motor_driver_config"
    "${CMAKE_CURRENT_BINARY_DIR}/motor_driver_config"
)

add_subdirectory(
    "${CMAKE_CURRENT_SOURCE_DIR}/../../libs/stm32_can_lib"
    "${CMAKE_CURRENT_BINARY_DIR}/stm32_can_lib"
)

target_compile_definitions(stm32_can_lib PUBLIC
    DEVICE_IS_MASTER
)

target_link_options(${CMAKE_PROJECT_NAME} PRIVATE
    -u _printf_float
)

# Add linked libraries
target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx
    stm32_can_lib
    m
    # Add user defined libraries
)

# target_link_options(${CMAKE_PROJECT_NAME} PRIVATE
#     -Wl,--no-gc-sections
# )
