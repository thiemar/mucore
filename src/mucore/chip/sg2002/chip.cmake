# Sophgo SG2002 (small C906, RV64 at 594 MHz, executing from DDR after µBL in SRAM):
# compiler flags, sources, µBL USB CDC-ACM driver, and linker script (memory.ld is generated
# from boards/<board>/mubl/board.h by firmware.cmake).
set(MUCORE_ARCH "riscv64")
# Single-precision F enabled; A omitted so std::atomic uses single-core IRQ-masked helpers (atomics.cpp).
# Linker relaxation is on: it shortens calls and address loads. The linker script defines no
# __global_pointer$, so nothing is addressed relative to gp, which startup does not set.
set(MUCORE_CPU_FLAGS -march=rv64imfc_zicsr_zifencei -mabi=lp64f -mcmodel=medany)
# No RV64 libc in toolchain; libc.cpp provides the required freestanding functions.
set(MUCORE_CHIP_NOSTDLIB TRUE)

if(NOT DEFINED MUCORE_MIN_STACK OR "${MUCORE_MIN_STACK}" STREQUAL "")
    set(MUCORE_MIN_STACK 64K)
endif()

set(MUCORE_CHIP_INCLUDES
    "${MUCORE_ROOT}/src/mucore/chip/sg2002"
)
set(MUCORE_CHIP_DEFINES ${MUCORE_DEVICE} MUCORE_SG2002=1)

set(MUCORE_CHIP_SOURCES
    "${MUCORE_ROOT}/src/mucore/arch/riscv64/trap.S"
    "${MUCORE_ROOT}/src/mucore/arch/riscv64/startup.cpp"
    "${MUCORE_ROOT}/src/mucore/arch/riscv64/irq.cpp"
    "${MUCORE_ROOT}/src/mucore/arch/riscv64/fault.cpp"
    "${MUCORE_ROOT}/src/mucore/arch/riscv64/sched_backend.cpp"
    "${MUCORE_ROOT}/src/mucore/arch/riscv64/atomics.cpp"
    "${MUCORE_ROOT}/src/mucore/arch/riscv64/libc.cpp"
    "${MUCORE_ROOT}/src/mucore/chip/sg2002/platform.cpp"
    "${MUCORE_ROOT}/src/mucore/chip/sg2002/gpio.cpp"
    "${MUCORE_ROOT}/src/mucore/chip/sg2002/usb_serial.cpp"
    "${MUCORE_ROOT}/src/mucore/chip/sg2002/sram.cpp"
    "${MUCORE_ROOT}/src/mucore/chip/sg2002/big_core.S"
    # SG2002 TPU C driver (host-tested) and µcore platform port.
    "${MUCORE_ROOT}/src/mucore/chip/sg2002/tpu_port.cpp"
    "${MUCORE_ROOT}/src/mucore/chip/sg2002/tpu/batch.c"
    "${MUCORE_ROOT}/src/mucore/chip/sg2002/tpu/transfer.c"
    "${MUCORE_ROOT}/src/mucore/chip/sg2002/tpu/compute.c"
    "${MUCORE_ROOT}/src/mucore/chip/sg2002/tpu/runtime.c"
)

# µBL polled USB CDC-ACM device driver built with board settings and the application's
# product string (mubl_usb/board.h); driven by sg2002::UsbSerial.
set(_sg2002_usb "${FW_TARGET}_mubl_usb")
add_library(${_sg2002_usb} STATIC
    "${_mubl_dir}/src/hal/usb/usb_otg.c"
    "${_mubl_dir}/src/hal/usb/usb_cdc.c"
)
target_include_directories(${_sg2002_usb} PRIVATE
    "${MUCORE_ROOT}/src/mucore/chip/sg2002/mubl_usb"
    "${FW_BOARD_DIR}"
    "${_mubl_dir}/src"
    "${_mubl_dir}/src/hal/sg2002"
)
if(FW_USB_PRODUCT)
    target_compile_definitions(${_sg2002_usb} PRIVATE "MUCORE_USB_PRODUCT=\"${FW_USB_PRODUCT}\"")
endif()
target_compile_options(${_sg2002_usb} PRIVATE
    ${MUCORE_CPU_FLAGS} -O2 -g -ffreestanding -ffunction-sections -fdata-sections ${MUCORE_WARNINGS}
)
set(MUCORE_CHIP_LIBRARIES ${_sg2002_usb})

configure_file("${MUCORE_ROOT}/src/mucore/chip/sg2002/sg2002.ld.in" "${CMAKE_BINARY_DIR}/mucore.ld" @ONLY)
set(MUCORE_LINKER_SCRIPT "${CMAKE_BINARY_DIR}/mucore.ld")
