# STM32G4 (Cortex-M4F with FPv4-SP): compiler flags, CMSIS headers, chip drivers, linker script.
set(MUCORE_CPU_FLAGS -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard)
set(MUCORE_TUSB_MCU OPT_MCU_STM32G4)
set(MUCORE_TUSB_SOURCES
    portable/st/stm32_fsdev/dcd_stm32_fsdev.c
    portable/st/stm32_fsdev/fsdev_common.c
)

if(NOT DEFINED MUCORE_MIN_STACK OR "${MUCORE_MIN_STACK}" STREQUAL "")
    set(MUCORE_MIN_STACK 4K)
endif()

set(MUCORE_CHIP_INCLUDES
    "${MUCORE_THIRD_PARTY}/CMSIS_6/CMSIS/Core/Include"
    "${MUCORE_THIRD_PARTY}/cmsis-device-g4/Include"
    "${MUCORE_ROOT}/src/mucore/chip/stm32g4"
)
set(MUCORE_CHIP_DEFINES ${MUCORE_DEVICE})

set(MUCORE_CHIP_SOURCES
    "${MUCORE_ROOT}/src/mucore/arch/cortex_m/fault.cpp"
    "${MUCORE_ROOT}/src/mucore/arch/cortex_m/irq.cpp"
    "${MUCORE_ROOT}/src/mucore/arch/cortex_m/sched_backend.cpp"
    "${MUCORE_ROOT}/src/mucore/arch/cortex_m/startup.cpp"
    "${MUCORE_ROOT}/src/mucore/chip/stm32g4/clock.cpp"
    "${MUCORE_ROOT}/src/mucore/chip/stm32g4/dma.cpp"
    "${MUCORE_ROOT}/src/mucore/chip/stm32g4/flash.cpp"
    "${MUCORE_ROOT}/src/mucore/chip/stm32g4/gpio.cpp"
    "${MUCORE_ROOT}/src/mucore/chip/stm32g4/platform.cpp"
    "${MUCORE_ROOT}/src/mucore/chip/stm32g4/spi.cpp"
    "${MUCORE_ROOT}/src/mucore/chip/stm32g4/spi_dma.cpp"
    "${MUCORE_ROOT}/src/mucore/chip/stm32g4/uart.cpp"
    "${MUCORE_ROOT}/src/mucore/chip/stm32g4/uart_dma.cpp"
)
if(MUCORE_HAS_USB)
    list(APPEND MUCORE_CHIP_SOURCES "${MUCORE_ROOT}/src/mucore/chip/stm32g4/usb.cpp")
endif()

configure_file("${MUCORE_ROOT}/src/mucore/chip/stm32g4/stm32g4.ld.in" "${CMAKE_BINARY_DIR}/mucore.ld" @ONLY)
set(MUCORE_LINKER_SCRIPT "${CMAKE_BINARY_DIR}/mucore.ld")
