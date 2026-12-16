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
set(CMAKE_PROJECT_NAME balancin)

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

# Librería DShot bidireccional
add_library(dshot STATIC
    Drivers/dshot/dshot.c
    Drivers/dshot/dshot_decode.c
    Drivers/dshot/timebase.c
)
target_include_directories(dshot PUBLIC Drivers/dshot)
target_link_libraries(dshot PRIVATE stm32cubemx)

# x-io Fusion v1.3.4 (MIT), upstream commit 1c688c3e924e22b3173c4475b334a9f2cf48f551.
add_subdirectory(Drivers/fusion)
target_link_libraries(Fusion PUBLIC m)

# Infineon sensor-xensiv-dps3xx release-v2.0.0 (Apache-2.0), core-lib release-v1.6.0 headers.
add_library(dps310 STATIC Drivers/dps310/xensiv_dps3xx.c)
target_include_directories(dps310 PUBLIC Drivers/dps310 Drivers/dps310/core-lib)

# Link directories setup
target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined library search paths
)

# Código propio: cualquier controller/src/*.c se compila sin tocar este fichero.
file(GLOB CONTROLLER_SOURCES CONFIGURE_DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/controller/src/*.c)

# Add sources to executable
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user sources here
    ${CONTROLLER_SOURCES}
    Drivers/blackbox/src/blackbox.c
    Drivers/blackbox/src/blackbox_flash.c
    Drivers/blackbox/src/blackbox_protocolo.c
    Drivers/bluetooth/src/comunicacion.c
    Drivers/icm42688/src/icm-42688.c
    Drivers/icm42688/src/spi_driver.c
)

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined include paths
    controller/inc
    Drivers/blackbox/inc
    Drivers/bluetooth/inc
    Drivers/icm42688/inc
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
    dshot
    Fusion
    dps310

    # Add user defined libraries
)

# Enable floating-point formatting for the USB orientation telemetry.
target_link_options(${CMAKE_PROJECT_NAME} PRIVATE "LINKER:-u,_printf_float")
