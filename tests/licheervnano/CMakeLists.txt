cmake_minimum_required(VERSION 3.22)
project(licheervnano_bringup VERSION 1.0.0 LANGUAGES C CXX ASM)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)

add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/../.." "${CMAKE_BINARY_DIR}/mucore")

# Builds licheervnano_bringup.bin (stamped, for upload through µBL over USB), mubl-fip.bin (µBL
# alone, for tools/sg2002_usb_boot.py or the SD card) and licheervnano_bringup-fip.bin (µBL with
# this application after it, for the SD card).
mucore_add_firmware(
    TARGET licheervnano_bringup
    OUTPUT_NAME "licheervnano_bringup"
    BOARD "licheervnano"
    BOARD_DIR "${CMAKE_CURRENT_SOURCE_DIR}"
    BOOTLOADER "mubl"
    CHIP "sg2002"
    DEVICE "SG2002"
    VERSION_MAJOR 1
    VERSION_MINOR 0
    GIT_SHORT "00000000"
    USB_PRODUCT "LicheeRV Nano mucore"
    COMBINED_IMAGE
    SOURCES
        "${CMAKE_CURRENT_SOURCE_DIR}/main.cpp"
        "${CMAKE_CURRENT_SOURCE_DIR}/tpu_suite.cpp"
)
