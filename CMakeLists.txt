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
cmake_minimum_required(VERSION 3.13)

set(PICO_BOARD pico2_w)
include(pico_sdk_import.cmake)

project(rp2350-freertos-motor-controller C CXX ASM)
set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)

pico_sdk_init()

set(FREERTOS_KERNEL_PATH ${CMAKE_CURRENT_LIST_DIR}/FreeRTOS-Kernel)
include(FreeRTOS_Kernel_import.cmake)

add_executable(rp2350-freertos-motor-controller
    rp2350-freertos-motor-controller.c
)

target_include_directories(rp2350-freertos-motor-controller PRIVATE
    ${CMAKE_CURRENT_LIST_DIR}
)

target_link_libraries(rp2350-freertos-motor-controller
    pico_stdlib
    hardware_pwm
    hardware_timer
    FreeRTOS-Kernel-Heap4
)

# Diagnostics go to both USB CDC and UART0 (GP0 TX / GP1 RX, 115200 8N1)
pico_enable_stdio_usb(rp2350-freertos-motor-controller 1)
pico_enable_stdio_uart(rp2350-freertos-motor-controller 1)

pico_add_extra_outputs(rp2350-freertos-motor-controller)