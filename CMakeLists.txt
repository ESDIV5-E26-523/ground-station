# Generated Cmake Pico project file

cmake_minimum_required(VERSION 3.13)

set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# Initialise pico_sdk from installed location
# (note this can come from environment, CMake cache etc)

# == DO NOT EDIT THE FOLLOWING LINES for the Raspberry Pi Pico VS Code Extension to work ==
if(WIN32)
    set(USERHOME $ENV{USERPROFILE})
else()
    set(USERHOME $ENV{HOME})
endif()
set(sdkVersion 2.3.1)
set(toolchainVersion 15_2_Rel1)
set(picotoolVersion 2.3.1)
set(picoVscode ${USERHOME}/.pico-sdk/cmake/pico-vscode.cmake)
if (EXISTS ${picoVscode})
    include(${picoVscode})
endif()
# ====================================================================================
set(PICO_BOARD pico2 CACHE STRING "Board type")

# Pull in Raspberry Pi Pico SDK (must be before project)
include(pico_sdk_import.cmake)

project(ground_station
    VERSION 0.0.0.0
    LANGUAGES C CXX ASM
)

# Pull in FreeRTOS
include(FreeRTOS-port/FreeRTOS_Kernel_import.cmake)

# Initialise the Raspberry Pi Pico SDK
pico_sdk_init()

# Add executable. Default name is the project name, version 0.1

add_executable(ground_station)

pico_set_program_name(ground_station "ground_station")
pico_set_program_version(ground_station "0.1")

# Modify the below lines to enable/disable output over UART/USB
pico_enable_stdio_uart(ground_station 0)
pico_enable_stdio_usb(ground_station 1)

include_directories(Application/)

target_sources(ground_station PRIVATE
    main.cpp
    FreeRTOS-port/idleMemory.c
    # FreeRTOS_port/cppMemory.cpp
    Application/serial/serial_tasks.cpp
    Application/serial/debug_tasks.cpp
    Application/serial/easycom.cpp
    Application/queues/motor_cmd_queue.cpp
    Application/queues/queue_create.cpp
    Application/motor/motor.cpp
    Application/motor/motor_tasks.cpp
    Application/encoder/encoder_tasks.cpp
    Application/stuPID/stuPID.cpp
    Application/motion_profile/motion_profile.cpp
)

target_include_directories(ground_station PRIVATE
    FreeRTOS-port/
    # ${CMAKE_CURRENT_LIST_DIR}
)

# Add project symbols (macros)
target_compile_definitions(ground_station PRIVATE
    # Add user defined symbols
)

# Add the standard library to the build
target_link_libraries(ground_station
    # pico_multicore
    pico_stdlib
    hardware_pwm
    FreeRTOS-Kernel
    FreeRTOS-Kernel-Heap4
)



pico_add_extra_outputs(ground_station)

