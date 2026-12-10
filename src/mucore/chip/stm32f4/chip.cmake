# STM32F4 (Cortex-M4F with FPv4-SP): compiler flags, CMSIS headers, chip drivers, linker script.
set(MUCORE_CPU_FLAGS -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard)

if(NOT DEFINED MUCORE_MIN_STACK OR "${MUCORE_MIN_STACK}" STREQUAL "")
    set(MUCORE_MIN_STACK 8K)
endif()
if(NOT DEFINED MUCORE_RAM_SIZE OR "${MUCORE_RAM_SIZE}" STREQUAL "")
    set(MUCORE_RAM_SIZE 128K)
endif()
if(NOT DEFINED MUCORE_RAM_RESERVED OR "${MUCORE_RAM_RESERVED}" STREQUAL "")
    set(MUCORE_RAM_RESERVED 256)
endif()
if(NOT DEFINED MUCORE_VECTORS_REGION OR "${MUCORE_VECTORS_REGION}" STREQUAL "")
    set(MUCORE_VECTORS_REGION FLASH)
endif()
if(NOT DEFINED MUCORE_FLASH_VECTORS_LINE)
    set(MUCORE_FLASH_VECTORS_LINE "")
endif()

set(MUCORE_CHIP_INCLUDES
    "${MUCORE_THIRD_PARTY}/CMSIS_6/CMSIS/Core/Include"
    "${MUCORE_THIRD_PARTY}/cmsis-device-f4/Include"
    "${MUCORE_ROOT}/src/mucore/chip/stm32f4"
)
set(MUCORE_CHIP_DEFINES ${MUCORE_DEVICE})

set(MUCORE_CHIP_SOURCES
    "${MUCORE_ROOT}/src/mucore/arch/cortex_m/fault.cpp"
    "${MUCORE_ROOT}/src/mucore/arch/cortex_m/irq.cpp"
    "${MUCORE_ROOT}/src/mucore/arch/cortex_m/sched_backend.cpp"
    "${MUCORE_ROOT}/src/mucore/arch/cortex_m/startup.cpp"
    "${MUCORE_ROOT}/src/mucore/chip/stm32f4/bxcan.cpp"
    "${MUCORE_ROOT}/src/mucore/chip/stm32f4/clock.cpp"
    "${MUCORE_ROOT}/src/mucore/chip/stm32f4/flash.cpp"
    "${MUCORE_ROOT}/src/mucore/chip/stm32f4/gpio.cpp"
    "${MUCORE_ROOT}/src/mucore/chip/stm32f4/platform.cpp"
    "${MUCORE_ROOT}/src/mucore/chip/stm32f4/spi.cpp"
)

configure_file("${MUCORE_ROOT}/src/mucore/chip/stm32f4/stm32f4.ld.in" "${CMAKE_BINARY_DIR}/mucore.ld" @ONLY)
set(MUCORE_LINKER_SCRIPT "${CMAKE_BINARY_DIR}/mucore.ld")
