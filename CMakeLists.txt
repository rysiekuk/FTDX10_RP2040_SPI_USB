cmake_minimum_required(VERSION 3.13)

# Copy pico_sdk_import.cmake from <pico-sdk>/external/ into this folder
include(pico_sdk_import.cmake)

project(ftdx10_spi_bridge C CXX ASM)
set(CMAKE_C_STANDARD 11)

pico_sdk_init()

add_executable(ftdx10_spi_bridge main.c)

pico_generate_pio_header(ftdx10_spi_bridge ${CMAKE_CURRENT_LIST_DIR}/spi_rx.pio)
pico_generate_pio_header(ftdx10_spi_bridge ${CMAKE_CURRENT_LIST_DIR}/la_capture.pio)

target_link_libraries(ftdx10_spi_bridge
    pico_stdlib
    pico_stdio_usb
    hardware_pio
    hardware_dma
)

# CDC virtual COM port only, no UART output
pico_enable_stdio_usb(ftdx10_spi_bridge 1)
pico_enable_stdio_uart(ftdx10_spi_bridge 0)

pico_add_extra_outputs(ftdx10_spi_bridge)
