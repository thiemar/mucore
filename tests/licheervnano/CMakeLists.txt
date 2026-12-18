cmake_minimum_required(VERSION 3.22)
project(licheervnano_bringup VERSION 1.0.0 LANGUAGES C CXX ASM)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)

add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/../.." "${CMAKE_BINARY_DIR}/mucore")

# Produces licheervnano_bringup.bin (stamped for USB upload via µBL),
# mubl-fip.bin (µBL standalone for sg2002_usb_boot.py or SD card), and
# licheervnano_bringup-fip.bin (combined SD-card image).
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

# The TPU suite is most of the image: build it for size (about 33 KiB less than
# at -O2) so the app fits µBL's 160 KiB SRAM staging window
# (MUBL_SG2002_STAGE_SIZE) in licheervnano_bringup-fip.bin. The driver it times
# stays at -O2.
set_source_files_properties("${CMAKE_CURRENT_SOURCE_DIR}/tpu_suite.cpp"
    PROPERTIES COMPILE_OPTIONS "-Os")
