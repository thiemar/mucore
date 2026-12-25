# STM32H7 (Cortex-M7 with FPv5-D16): compiler flags, CMSIS headers, chip drivers, linker script.
set(MUCORE_CPU_FLAGS -mcpu=cortex-m7 -mthumb -mfpu=fpv5-d16 -mfloat-abi=hard)
set(MUCORE_TUSB_MCU OPT_MCU_STM32H7)
set(MUCORE_TUSB_SOURCES
    portable/synopsys/dwc2/dcd_dwc2.c
    portable/synopsys/dwc2/dwc2_common.c
)

if(NOT DEFINED MUCORE_DMA_SIZE OR "${MUCORE_DMA_SIZE}" STREQUAL "")
    set(MUCORE_DMA_SIZE 32K)
endif()
if(NOT DEFINED MUCORE_MIN_STACK OR "${MUCORE_MIN_STACK}" STREQUAL "")
    set(MUCORE_MIN_STACK 16K)
endif()
if(NOT DEFINED MUCORE_RAM_RESERVED OR "${MUCORE_RAM_RESERVED}" STREQUAL "")
    set(MUCORE_RAM_RESERVED 256)
endif()
if(NOT DEFINED MUCORE_AXI_SIZE OR "${MUCORE_AXI_SIZE}" STREQUAL "")
    set(MUCORE_AXI_SIZE 320K)
endif()

set(MUCORE_CHIP_INCLUDES
    "${MUCORE_THIRD_PARTY}/CMSIS_6/CMSIS/Core/Include"
    "${MUCORE_THIRD_PARTY}/cmsis-device-h7/Include"
    "${MUCORE_ROOT}/src/mucore/chip/stm32h7"
)
set(MUCORE_CHIP_DEFINES ${MUCORE_DEVICE})

set(MUCORE_CHIP_SOURCES
    "${MUCORE_ROOT}/src/mucore/arch/cortex_m/fault.cpp"
    "${MUCORE_ROOT}/src/mucore/arch/cortex_m/irq.cpp"
    "${MUCORE_ROOT}/src/mucore/arch/cortex_m/sched_backend.cpp"
    "${MUCORE_ROOT}/src/mucore/arch/cortex_m/startup.cpp"
    "${MUCORE_ROOT}/src/mucore/chip/stm32h7/clock.cpp"
    "${MUCORE_ROOT}/src/mucore/chip/stm32h7/fdcan.cpp"
    "${MUCORE_ROOT}/src/mucore/chip/stm32h7/gpio.cpp"
    "${MUCORE_ROOT}/src/mucore/chip/stm32h7/i2c.cpp"
    "${MUCORE_ROOT}/src/mucore/chip/stm32h7/platform.cpp"
    "${MUCORE_ROOT}/src/mucore/chip/stm32h7/sdmmc.cpp"
    "${MUCORE_ROOT}/src/mucore/chip/stm32h7/spi.cpp"
    "${MUCORE_ROOT}/src/mucore/chip/stm32h7/uart.cpp"
)
if(MUCORE_HAS_USB)
    list(APPEND MUCORE_CHIP_SOURCES "${MUCORE_ROOT}/src/mucore/chip/stm32h7/usb.cpp")
endif()

set(MUCORE_AXI_BSS_EXTRA "")
foreach(_axi_pat IN LISTS MUCORE_AXI_BSS_FILES)
    string(APPEND MUCORE_AXI_BSS_EXTRA "        ${_axi_pat}(.bss .bss.* COMMON)\n")
endforeach()

# ITCM_TEXT: linker input section descriptions, e.g. "*(.text._ZN3app4stepEv*)" or
# "*libgcc.a:_aeabi_uldivmod.o(.text .text.*)", for code that cannot carry a section
# attribute: library code, and inline functions under LTO, which drops the attribute.
# LTO gives functions sections of their own only with -ffunction-sections on the link.
set(MUCORE_ITCM_TEXT_EXTRA "")
foreach(_itcm_pat IN LISTS MUCORE_ITCM_TEXT)
    string(APPEND MUCORE_ITCM_TEXT_EXTRA "        ${_itcm_pat}\n")
endforeach()

configure_file("${MUCORE_ROOT}/src/mucore/chip/stm32h7/stm32h7.ld.in" "${CMAKE_BINARY_DIR}/mucore.ld" @ONLY)
set(MUCORE_LINKER_SCRIPT "${CMAKE_BINARY_DIR}/mucore.ld")
