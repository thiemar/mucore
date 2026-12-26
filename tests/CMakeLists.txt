mucore_add_host_test(test_scheduler test_scheduler.cpp)
mucore_add_host_test(test_spsc_ring test_spsc_ring.cpp)
mucore_add_host_test(test_crc_and_flash_store test_crc_and_flash_store.cpp)
mucore_add_host_test(test_can_timing_and_errors test_can_timing_and_errors.cpp)
mucore_add_host_test(test_host_platform test_host_platform.cpp)
mucore_add_host_test(test_stm32_common test_stm32_common.cpp)
mucore_add_host_test(test_esp32c3_twai_codec test_esp32c3_twai_codec.cpp)

# STM32G4 DMA drivers compiled as they are, against a register model. ST's own device header gives
# it the register layout, with each 32-bit register turned into a ModelReg and constants of 32 bits,
# which is what `UL` means on the target. The registers and buffers must have 32-bit addresses, so
# this maps memory at the peripherals' own and is linked low.
if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
    set(_g4_dir "${CMAKE_CURRENT_SOURCE_DIR}/../src/mucore/chip/stm32g4")
    set(_g4_cmsis "${CMAKE_CURRENT_SOURCE_DIR}/../third_party/cmsis-device-g4/Include")
    set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${_g4_cmsis}/stm32g431xx.h")
    file(READ "${_g4_cmsis}/stm32g431xx.h" _g4_header)
    string(REGEX REPLACE "__IO +uint32_t" "ModelReg" _g4_header "${_g4_header}")
    string(REGEX REPLACE "([0-9A-Fa-f])UL" "\\1U" _g4_header "${_g4_header}")
    file(WRITE "${CMAKE_CURRENT_BINARY_DIR}/stm32g4_model/stm32g431xx_model.h" "${_g4_header}")
    mucore_add_host_test(test_stm32g4_dma test_stm32g4_dma.cpp stm32g4_model/model.cpp
        "${_g4_dir}/dma.cpp" "${_g4_dir}/gpio.cpp" "${_g4_dir}/spi.cpp" "${_g4_dir}/spi_dma.cpp"
        "${_g4_dir}/uart.cpp" "${_g4_dir}/uart_dma.cpp")
    target_include_directories(test_stm32g4_dma PRIVATE stm32g4_model "${_g4_dir}")
    target_include_directories(test_stm32g4_dma SYSTEM PRIVATE
        "${CMAKE_CURRENT_BINARY_DIR}/stm32g4_model" "${_g4_cmsis}")
    target_compile_definitions(test_stm32g4_dma PRIVATE STM32G431xx __ARM_ARCH=7)
    target_compile_options(test_stm32g4_dma PRIVATE -fno-pie)
    target_link_options(test_stm32g4_dma PRIVATE -no-pie)
endif()

# ESP32-C3 drivers compiled as they are, against a register model: the headers in esp32c3_model/
# replace the MMIO and interrupt helpers.
function(mucore_add_esp32c3_driver_test NAME)
    mucore_add_host_test(${NAME} ${ARGN})
    target_include_directories(${NAME} BEFORE PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/esp32c3_model")
    target_include_directories(${NAME} SYSTEM PRIVATE
        "${CMAKE_CURRENT_SOURCE_DIR}/../third_party/esp32c3/include")
endfunction()
set(_esp32c3_dir "${CMAKE_CURRENT_SOURCE_DIR}/../src/mucore/chip/esp32c3")
mucore_add_esp32c3_driver_test(test_esp32c3_twai test_esp32c3_twai.cpp "${_esp32c3_dir}/twai.cpp")
mucore_add_esp32c3_driver_test(test_esp32c3_usb_serial test_esp32c3_usb_serial.cpp
    "${_esp32c3_dir}/usb_serial_jtag.cpp")
mucore_add_esp32c3_driver_test(test_esp32c3_wifi_mac test_esp32c3_wifi_mac.cpp
    "${_esp32c3_dir}/wifi_mac.cpp")
mucore_add_esp32c3_driver_test(test_esp32c3_phy test_esp32c3_phy.cpp "${_esp32c3_dir}/phy.cpp")
mucore_add_esp32c3_driver_test(test_esp32c3_aes test_esp32c3_aes.cpp "${_esp32c3_dir}/aes.cpp")
# The chip's own build of the cryptography, which uses that AES driver.
target_sources(test_esp32c3_aes PRIVATE "${_esp32c3_dir}/../../wifi/crypto.cpp")
target_compile_definitions(test_esp32c3_aes PRIVATE MUCORE_ESP32C3=1)

mucore_add_host_test(test_wifi_crypto_and_frames test_wifi_crypto_and_frames.cpp)
target_link_libraries(test_wifi_crypto_and_frames PRIVATE mucore::wifi)
mucore_add_host_test(test_wifi_sta test_wifi_sta.cpp)
target_link_libraries(test_wifi_sta PRIVATE mucore::wifi)
mucore_add_host_test(test_wifi_sta_regressions test_wifi_sta_regressions.cpp)
target_link_libraries(test_wifi_sta_regressions PRIVATE mucore::wifi)

# SG2002 DDR park-block reader test (src/mucore/mubl/sg2002.hpp against
# app/mubl_sg2002.h from third_party/mubl or MUCORE_MUBL_DIR). Omitted if
# neither checkout includes the DDR record.
# An absolute path without "tests/..", which the HeaderFilterRegex of .clang-tidy
# would take for a header of tests/.
get_filename_component(_mubl_app_dir "${CMAKE_CURRENT_SOURCE_DIR}/../third_party/mubl/app" ABSOLUTE)
if(MUCORE_MUBL_DIR)
    set(_mubl_app_dir "${MUCORE_MUBL_DIR}/app")
endif()
set(_sg2002_park_h "${_mubl_app_dir}/mubl_sg2002.h")
if(EXISTS "${_sg2002_park_h}")
    file(STRINGS "${_sg2002_park_h}" _sg2002_ddr_record REGEX "ddr_ticks")
endif()
if(_sg2002_ddr_record)
    mucore_add_host_test(test_sg2002_park test_sg2002_park.cpp)
    target_include_directories(test_sg2002_park PRIVATE "${_mubl_app_dir}")
else()
    message(STATUS "test_sg2002_park left out: no µBL with the SG2002 DDR record (MUCORE_MUBL_DIR)")
endif()

# SG2002 TPU driver host tests (descriptor encoding, batch bookkeeping, and
# runtime state machine against a register model).
set(_sg2002_tpu_dir "${CMAKE_CURRENT_SOURCE_DIR}/../src/mucore/chip/sg2002/tpu")
foreach(_part batch transfer compute runtime)
    mucore_add_host_test(test_sg2002_tpu_${_part} tpu/${_part}_test.c
        "${_sg2002_tpu_dir}/batch.c" "${_sg2002_tpu_dir}/transfer.c"
        "${_sg2002_tpu_dir}/compute.c" "${_sg2002_tpu_dir}/runtime.c")
    target_include_directories(test_sg2002_tpu_${_part} PRIVATE "${_sg2002_tpu_dir}")
endforeach()

# SRAM handover and big-core jobs (src/mucore/chip/sg2002/sram.cpp, with the big
# core as a second thread) and the TPU port. They need the same µBL header as
# test_sg2002_park, and memory mapped at the SRAM's and the registers' own
# addresses, below 4 GiB, which macOS does not allow.
if(_sg2002_ddr_record AND CMAKE_SYSTEM_NAME STREQUAL "Linux")
    find_package(Threads REQUIRED)
    mucore_add_host_test(test_sg2002_sram test_sg2002_sram.cpp
        "${_sg2002_tpu_dir}/../sram.cpp")
    target_link_libraries(test_sg2002_sram PRIVATE Threads::Threads)
    mucore_add_host_test(test_sg2002_tpu_port test_sg2002_tpu_port.cpp
        "${_sg2002_tpu_dir}/../tpu_port.cpp" "${_sg2002_tpu_dir}/runtime.c"
        "${_sg2002_tpu_dir}/batch.c" "${_sg2002_tpu_dir}/transfer.c")
    foreach(_test test_sg2002_sram test_sg2002_tpu_port)
        target_include_directories(${_test} PRIVATE
            "${CMAKE_CURRENT_SOURCE_DIR}/licheervnano" "${_mubl_app_dir}"
            "${_mubl_app_dir}/../src")
    endforeach()
else()
    message(STATUS "test_sg2002_sram and test_sg2002_tpu_port left out: no µBL with the SG2002 DDR record (MUCORE_MUBL_DIR), or not Linux")
endif()

# Loops behind the RV64 memcpy and memset.
mucore_add_host_test(test_riscv64_mem test_riscv64_mem.cpp)

# RV64 fault record and hook. fault.cpp names an ELF section.
if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
    mucore_add_host_test(test_riscv64_fault test_riscv64_fault.cpp
        "${CMAKE_CURRENT_SOURCE_DIR}/../src/mucore/arch/riscv64/fault.cpp")
endif()

find_package(Python3 COMPONENTS Interpreter REQUIRED)
get_filename_component(_cmake_bin_dir "${CMAKE_COMMAND}" DIRECTORY)

add_test(
    NAME test_tools
    COMMAND ${Python3_EXECUTABLE} "${CMAKE_CURRENT_SOURCE_DIR}/test_tools.py"
)

# Tests that need a toolchain or checkout which is not installed exit with this code, so that ctest
# reports them as skipped rather than passed.
set(_skip_exit_code 77)

# One entry per scaffold build so that ctest -j runs them side by side.
file(STRINGS "${CMAKE_CURRENT_SOURCE_DIR}/test_mucore_cli.py" _cli_tests REGEX "^    def test_")
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/test_mucore_cli.py")
foreach(_line IN LISTS _cli_tests)
    string(REGEX REPLACE "^    def test_([a-z0-9_]+).*$" "\\1" _case "${_line}")
    add_test(
        NAME test_mucore_cli_${_case}
        COMMAND ${Python3_EXECUTABLE} "${CMAKE_CURRENT_SOURCE_DIR}/test_mucore_cli.py" MucoreCliTest.test_${_case}
    )
    set_tests_properties(test_mucore_cli_${_case} PROPERTIES
        ENVIRONMENT "PATH=${_cmake_bin_dir}:$ENV{PATH}"
    )
endforeach()

# Compiles every Cortex-M chip layer for each supported device; needs arm-none-eabi-g++.
add_test(
    NAME test_chip_drivers
    COMMAND ${Python3_EXECUTABLE} "${CMAKE_CURRENT_SOURCE_DIR}/run_chip_drivers.py"
)
set_tests_properties(test_chip_drivers PROPERTIES SKIP_RETURN_CODE ${_skip_exit_code})

option(MUCORE_RUN_QEMU_TESTS "Run bare-metal Cortex-M QEMU verification via ctest" ON)
if(MUCORE_RUN_QEMU_TESTS)
    add_test(
        NAME test_qemu_cortex_m23
        COMMAND ${Python3_EXECUTABLE} "${CMAKE_CURRENT_SOURCE_DIR}/qemu/run_qemu.py" --m23
    )
    add_test(
        NAME test_qemu_cortex_m4
        COMMAND ${Python3_EXECUTABLE} "${CMAKE_CURRENT_SOURCE_DIR}/qemu/run_qemu.py"
    )
endif()

option(MUCORE_RUN_ESP32C3_BUILD_TESTS "Run bare-metal ESP32-C3 cross-compilation tests via ctest" ON)
if(MUCORE_RUN_ESP32C3_BUILD_TESTS)
    add_test(
        NAME test_esp32c3_xiao_build
        COMMAND ${Python3_EXECUTABLE} "${CMAKE_CURRENT_SOURCE_DIR}/run_esp32c3_build.py"
    )
    set_tests_properties(test_esp32c3_xiao_build PROPERTIES
        ENVIRONMENT "PATH=${_cmake_bin_dir}:$ENV{PATH}"
        SKIP_RETURN_CODE ${_skip_exit_code}
    )
endif()

# Requires an RV64-capable RISC-V GCC and a µBL checkout with the SG2002 port
# (third_party/mubl or MUCORE_MUBL_DIR); skips if either is unavailable.
option(MUCORE_RUN_SG2002_BUILD_TESTS "Run bare-metal SG2002 (LicheeRV Nano) cross-compilation tests via ctest" ON)
if(MUCORE_RUN_SG2002_BUILD_TESTS)
    add_test(
        NAME test_sg2002_licheervnano_build
        COMMAND ${Python3_EXECUTABLE} "${CMAKE_CURRENT_SOURCE_DIR}/run_sg2002_build.py"
    )
    set(_sg2002_test_env "PATH=${_cmake_bin_dir}:$ENV{PATH}")
    if(MUCORE_MUBL_DIR)
        list(APPEND _sg2002_test_env "MUCORE_MUBL_DIR=${MUCORE_MUBL_DIR}")
    endif()
    set_tests_properties(test_sg2002_licheervnano_build PROPERTIES
        ENVIRONMENT "${_sg2002_test_env}"
        SKIP_RETURN_CODE ${_skip_exit_code}
    )
endif()
