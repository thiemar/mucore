cmake_minimum_required(VERSION 3.22)
project(xiao_esp32c3_bringup VERSION 1.0.0 LANGUAGES C CXX ASM)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)

option(XIAO_ENABLE_WIFI "Build with bare-metal libphy.a + open Wi-Fi MAC/STA" OFF)

add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/../.." "${CMAKE_BINARY_DIR}/mucore")

set(_wifi_flag "")
if(XIAO_ENABLE_WIFI)
    set(_wifi_flag HAS_WIFI)
endif()

mucore_add_firmware(
    TARGET xiao_bringup
    OUTPUT_NAME "xiao_bringup"
    BOARD "xiao-esp32c3"
    BOARD_DIR "${CMAKE_CURRENT_SOURCE_DIR}"
    BOOTLOADER "esp"
    CHIP "esp32c3"
    DEVICE "ESP32C3"
    BOARD_NAME "com.thiemar.xiao-esp32c3-bringup"
    BOARD_ID 3203
    VERSION_MAJOR 1
    VERSION_MINOR 0
    GIT_SHORT "00000000"
    ${_wifi_flag}
    SOURCES
        "${CMAKE_CURRENT_SOURCE_DIR}/main.cpp"
)
