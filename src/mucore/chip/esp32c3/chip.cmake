# ESP32-C3 (RISC-V RV32IMC, 160 MHz, 4 MiB flash, 400 KiB SRAM):
# compiler flags, vendored Apache-2.0 SoC headers, optional libphy.a, drivers, linker script.
set(MUCORE_ARCH "riscv32")
# Linker relaxation is on: it shortens calls and address loads. The linker script defines no
# __global_pointer$, so nothing is addressed relative to gp, which startup does not set.
set(MUCORE_CPU_FLAGS -march=rv32imc_zicsr_zifencei -mabi=ilp32)

if(NOT DEFINED MUCORE_FLASH_SIZE OR "${MUCORE_FLASH_SIZE}" STREQUAL "")
    # Reserve top 64 KiB of 4 MiB flash for persistent config / PHY calibration storage.
    set(MUCORE_FLASH_SIZE 3968K)
endif()
# IRAM and DRAM are one memory seen at two addresses. Without IRAM_SIZE, both regions cover all of
# it, and the linker script starts DRAM where the code in IRAM ends.
set(_esp_dram_offset "${MUCORE_IRAM_SIZE}")
if(NOT DEFINED MUCORE_IRAM_SIZE OR "${MUCORE_IRAM_SIZE}" STREQUAL "")
    set(MUCORE_IRAM_SIZE 0x5C000)
    set(_esp_dram_offset 0)
endif()
if(NOT DEFINED MUCORE_MIN_STACK OR "${MUCORE_MIN_STACK}" STREQUAL "")
    set(MUCORE_MIN_STACK 8K)
endif()

set(MUCORE_CHIP_SYSTEM_INCLUDES
    "${MUCORE_THIRD_PARTY}/esp32c3/include"
)
set(MUCORE_CHIP_INCLUDES
    "${MUCORE_ROOT}/src/mucore/chip/esp32c3"
)
set(MUCORE_CHIP_DEFINES ${MUCORE_DEVICE} MUCORE_ESP32C3=1)
if(MUCORE_HAS_WIFI)
    list(APPEND MUCORE_CHIP_DEFINES MUCORE_HAS_WIFI=1)
endif()

set(MUCORE_CHIP_SOURCES
    "${MUCORE_ROOT}/src/mucore/arch/riscv32/trap.S"
    "${MUCORE_ROOT}/src/mucore/arch/riscv32/startup.cpp"
    "${MUCORE_ROOT}/src/mucore/arch/riscv32/irq.cpp"
    "${MUCORE_ROOT}/src/mucore/arch/riscv32/fault.cpp"
    "${MUCORE_ROOT}/src/mucore/arch/riscv32/sched_backend.cpp"
    "${MUCORE_ROOT}/src/mucore/arch/riscv32/atomics.cpp"
    "${MUCORE_ROOT}/src/mucore/chip/esp32c3/clock.cpp"
    "${MUCORE_ROOT}/src/mucore/chip/esp32c3/gpio.cpp"
    "${MUCORE_ROOT}/src/mucore/chip/esp32c3/platform.cpp"
    "${MUCORE_ROOT}/src/mucore/chip/esp32c3/usb_serial_jtag.cpp"
    "${MUCORE_ROOT}/src/mucore/chip/esp32c3/twai.cpp"
    "${MUCORE_ROOT}/src/mucore/chip/esp32c3/flash.cpp"
    "${MUCORE_ROOT}/src/mucore/chip/esp32c3/aes.cpp"
)

set(MUCORE_CHIP_LINK_OPTIONS
    "-T${MUCORE_THIRD_PARTY}/esp32c3/ld/esp32c3.rom.all.ld"
)

if(MUCORE_HAS_WIFI)
    list(APPEND MUCORE_CHIP_SOURCES
        "${MUCORE_ROOT}/src/mucore/chip/esp32c3/phy.cpp"
        "${MUCORE_ROOT}/src/mucore/chip/esp32c3/wifi_mac.cpp"
        "${MUCORE_ROOT}/src/mucore/wifi/crypto.cpp"
        "${MUCORE_ROOT}/src/mucore/wifi/frame.cpp"
        "${MUCORE_ROOT}/src/mucore/wifi/sta.cpp"
    )
    set(_esp_libphy "${MUCORE_THIRD_PARTY}/esp-phy-lib/esp32c3/libphy.a")
    set(MUCORE_CHIP_LIBRARIES "${_esp_libphy}")
    # libphy.a internally calls 4 soft-double helpers during RF calibration; keep
    # strict float-only enforcement on all µcore and application code while
    # exempting symbols defined inside the precompiled vendor archive.
    set(MUCORE_FLOAT_IGNORE_ARCHIVES "${_esp_libphy}")
endif()

if(NOT MUCORE_MEMORY_INCLUDE)
    set(_esp_mem_ld "${CMAKE_BINARY_DIR}/memory.ld")
    file(WRITE "${_esp_mem_ld}"
        "MEMORY\n{\n"
        "    IROM     (rx)  : ORIGIN = 0x42000000, LENGTH = ${MUCORE_FLASH_SIZE}\n"
        "    DROM     (r)   : ORIGIN = 0x3C000000, LENGTH = ${MUCORE_FLASH_SIZE}\n"
        "    IRAM     (rwx) : ORIGIN = 0x40380000, LENGTH = ${MUCORE_IRAM_SIZE}\n"
        "    DRAM     (rw)  : ORIGIN = 0x3FC80000 + ${_esp_dram_offset}, LENGTH = 0x5C000 - ${_esp_dram_offset}\n"
        "    RTC_FAST (rw)  : ORIGIN = 0x50000000, LENGTH = 8K\n"
        "}\n"
        "_min_stack = ${MUCORE_MIN_STACK};\n")
    set(MUCORE_MEMORY_INCLUDE "INCLUDE \"${_esp_mem_ld}\"")
endif()

configure_file("${MUCORE_ROOT}/src/mucore/chip/esp32c3/esp32c3.ld.in" "${CMAKE_BINARY_DIR}/mucore.ld" @ONLY)
set(MUCORE_LINKER_SCRIPT "${CMAKE_BINARY_DIR}/mucore.ld")
