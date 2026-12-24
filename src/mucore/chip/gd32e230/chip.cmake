# GD32E230: Armv8-M Baseline, Cortex-M23 without an FPU.
set(MUCORE_CPU_FLAGS -mcpu=cortex-m23 -mthumb -mfloat-abi=soft)
if(NOT DEFINED MUCORE_MIN_STACK OR "${MUCORE_MIN_STACK}" STREQUAL "")
    set(MUCORE_MIN_STACK 512)
endif()

set(MUCORE_CHIP_INCLUDES
    "${MUCORE_THIRD_PARTY}/CMSIS_6/CMSIS/Core/Include"
    "${CMAKE_CURRENT_LIST_DIR}"
)
set(MUCORE_CHIP_DEFINES ${MUCORE_DEVICE})
set(MUCORE_CHIP_SOURCES
    "${MUCORE_ROOT}/src/mucore/arch/cortex_m/fault.cpp"
    "${MUCORE_ROOT}/src/mucore/arch/cortex_m/irq.cpp"
    "${MUCORE_ROOT}/src/mucore/arch/cortex_m/sched_backend.cpp"
    "${MUCORE_ROOT}/src/mucore/arch/cortex_m/startup.cpp"
    "${CMAKE_CURRENT_LIST_DIR}/clock.cpp"
    "${CMAKE_CURRENT_LIST_DIR}/gpio.cpp"
    "${CMAKE_CURRENT_LIST_DIR}/spi.cpp"
    "${CMAKE_CURRENT_LIST_DIR}/timebase.cpp"
    "${CMAKE_CURRENT_LIST_DIR}/uart.cpp"
)
configure_file("${CMAKE_CURRENT_LIST_DIR}/gd32e230.ld.in" "${CMAKE_BINARY_DIR}/mucore.ld" @ONLY)
set(MUCORE_LINKER_SCRIPT "${CMAKE_BINARY_DIR}/mucore.ld")
