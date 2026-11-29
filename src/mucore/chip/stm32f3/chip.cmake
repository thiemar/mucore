# STM32F3 (Cortex-M4F with FPv4-SP): compiler flags, CMSIS headers, chip drivers, linker script.
set(MUCORE_CPU_FLAGS -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard)

if(NOT DEFINED MUCORE_MIN_STACK OR "${MUCORE_MIN_STACK}" STREQUAL "")
    set(MUCORE_MIN_STACK 2K)
endif()

set(MUCORE_CHIP_INCLUDES
    "${MUCORE_THIRD_PARTY}/CMSIS_6/CMSIS/Core/Include"
    "${MUCORE_THIRD_PARTY}/cmsis-device-f3/Include"
    "${MUCORE_ROOT}/src/mucore/chip/stm32f3"
)
set(MUCORE_CHIP_DEFINES ${MUCORE_DEVICE})

set(MUCORE_CHIP_SOURCES
    "${MUCORE_ROOT}/src/mucore/arch/cortex_m/fault.cpp"
    "${MUCORE_ROOT}/src/mucore/arch/cortex_m/irq.cpp"
    "${MUCORE_ROOT}/src/mucore/arch/cortex_m/sched_backend.cpp"
    "${MUCORE_ROOT}/src/mucore/arch/cortex_m/startup.cpp"
    "${MUCORE_ROOT}/src/mucore/chip/stm32f3/bxcan.cpp"
    "${MUCORE_ROOT}/src/mucore/chip/stm32f3/clock.cpp"
    "${MUCORE_ROOT}/src/mucore/chip/stm32f3/flash.cpp"
    "${MUCORE_ROOT}/src/mucore/chip/stm32f3/gpio.cpp"
    "${MUCORE_ROOT}/src/mucore/chip/stm32f3/spi.cpp"
    "${MUCORE_ROOT}/src/mucore/chip/stm32f3/timebase.cpp"
    "${MUCORE_ROOT}/src/mucore/chip/stm32f3/uart.cpp"
)

configure_file("${MUCORE_ROOT}/src/mucore/chip/stm32f3/stm32f3.ld.in" "${CMAKE_BINARY_DIR}/mucore.ld" @ONLY)
set(MUCORE_LINKER_SCRIPT "${CMAKE_BINARY_DIR}/mucore.ld")
