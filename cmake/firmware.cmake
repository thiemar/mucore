# Reusable firmware image builder for µcore projects (STM32F3/F4/G4/H7, GD32E230, ESP32-C3 and SG2002):
#   - Supports boards with local boards/<board>/mubl/board.h (generating memory.ld and optionally
#     building µBL + combined factory image), external µBL metadata in board.cmake, ESP32-C3
#     mask-ROM Direct Boot / 0xE9 builds, and SG2002 applications running in DDR after µBL
#     (the combined image is an SD-card fip.bin whose application µBL copies from SRAM to DDR).
#   - Compiles µcore startup/fault/irq/chip drivers, optional TinyUSB or bare-metal Wi-Fi PHY/MAC,
#     and application sources.
#   - Verifies single-precision float only, fault/trap vectors, and ELF/memory/image boundaries.
#   - Stamps .bin for µBL (or verifies ESP32-C3 Direct Boot .bin), packages .apj, optional
#     DroneCAN-named .bin, and optional combined image.

function(mucore_add_firmware)
    cmake_parse_arguments(FW
        "COMBINED_IMAGE;DRONECAN_IMAGE;HAS_USB;HAS_WIFI;NO_MUBL_BUILD;NO_ITCM_SCHED;US_CLOCK_16BIT"
        "TARGET;OUTPUT_NAME;BOARD;BOARD_DIR;BOOTLOADER;CHIP;DEVICE;VERSION_MAJOR;VERSION_MINOR;GIT_SHORT;USB_PRODUCT;BOOTLOADER_NAME;BOOTLOADER_MAX_SIZE;COMBINED_APP_OFFSET;BOARD_ID;BOARD_NAME;HW_VERSION_MAJOR;HW_VERSION_MINOR;MUBL_HANDOFF_ADDR;FLASH_ORIGIN;FLASH_SIZE;FLASH_ORIGIN_NO_BL;FLASH_SIZE_NO_BL;FLASH_VECTORS_ORIGIN_NO_BL;FLASH_VECTORS_SIZE_NO_BL;CONFIG_ORIGIN;CONFIG_SIZE;RAM_SIZE;RAM_RESERVED;IRAM_SIZE;AXI_SIZE;DMA_SIZE;MIN_STACK;TINYUSB_DIR;TINYUSB_CONFIG_DIR"
        "SOURCES;LIBRARIES;INCLUDE_DIRS;DEFINES;EXTRA_FLOAT_CHECK_OBJECTS;EXTRA_DEPENDENCIES;REQUIRE_SYMBOL_REGIONS;AXI_BSS_FILES;ITCM_TEXT"
        ${ARGN}
    )

    if(NOT FW_TARGET)
        message(FATAL_ERROR "mucore_add_firmware: TARGET is required")
    endif()
    if(NOT FW_OUTPUT_NAME)
        set(FW_OUTPUT_NAME "${FW_TARGET}")
    endif()
    if(NOT FW_CHIP)
        set(FW_CHIP "${MUCORE_CHIP}")
    endif()
    if(NOT FW_BOOTLOADER)
        if(FW_CHIP STREQUAL "esp32c3")
            set(FW_BOOTLOADER "esp")
        elseif(FW_CHIP STREQUAL "gd32e230")
            set(FW_BOOTLOADER "none")
        else()
            set(FW_BOOTLOADER "mubl")
        endif()
    endif()
    if(NOT FW_BOOTLOADER STREQUAL "mubl" AND NOT FW_BOOTLOADER STREQUAL "none" AND NOT FW_BOOTLOADER STREQUAL "esp")
        message(FATAL_ERROR "mucore_add_firmware: BOOTLOADER must be mubl, none, or esp (got '${FW_BOOTLOADER}')")
    endif()
    if(FW_CHIP STREQUAL "gd32e230" AND FW_BOOTLOADER STREQUAL "esp")
        message(FATAL_ERROR "GD32E230 supports BOOTLOADER none or mubl")
    endif()
    if(NOT FW_DEVICE)
        set(FW_DEVICE "${MUCORE_DEVICE}")
    endif()
    if(NOT FW_CONFIG_SIZE)
        set(FW_CONFIG_SIZE "4K")
    endif()
    if(NOT FW_BOOTLOADER_NAME)
        set(FW_BOOTLOADER_NAME "mubl")
    endif()
    if(NOT FW_GIT_SHORT)
        set(FW_GIT_SHORT "00000000")
    endif()

    find_package(Python3 COMPONENTS Interpreter REQUIRED)

    # MUCORE_MUBL_DIR overrides the third_party/mubl submodule path.
    set(_mubl_dir "${MUCORE_THIRD_PARTY}/mubl")
    if(MUCORE_MUBL_DIR)
        set(_mubl_dir "${MUCORE_MUBL_DIR}")
    endif()
    set(_mubl_board_dir "${FW_BOARD_DIR}/mubl")
    set(_has_mubl_board_h FALSE)
    if(EXISTS "${_mubl_board_dir}/board.h")
        set(_has_mubl_board_h TRUE)
        set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${_mubl_board_dir}/board.h")
        file(STRINGS "${_mubl_board_dir}/board.h" _mubl_lines
             REGEX "^#define MUBL_(BOARD_NAME|BOARD_ID|HW_VERSION_MAJOR|HW_VERSION_MINOR) ")
        foreach(_line IN LISTS _mubl_lines)
            if(_line MATCHES "^#define (MUBL_[A-Z_]+) +\"?([^\" ]+)\"?")
                set(_fw_${CMAKE_MATCH_1} "${CMAKE_MATCH_2}")
            endif()
        endforeach()
    endif()

    # Allow explicit board metadata args when mubl/board.h is absent (or to override).
    if(DEFINED FW_BOARD_ID)
        set(_fw_MUBL_BOARD_ID "${FW_BOARD_ID}")
    endif()
    if(DEFINED FW_BOARD_NAME)
        set(_fw_MUBL_BOARD_NAME "${FW_BOARD_NAME}")
    elseif(NOT DEFINED _fw_MUBL_BOARD_NAME)
        set(_fw_MUBL_BOARD_NAME "${FW_BOARD}")
    endif()
    if(DEFINED FW_HW_VERSION_MAJOR)
        set(_fw_MUBL_HW_VERSION_MAJOR "${FW_HW_VERSION_MAJOR}")
    elseif(NOT DEFINED _fw_MUBL_HW_VERSION_MAJOR)
        set(_fw_MUBL_HW_VERSION_MAJOR 0)
    endif()
    if(DEFINED FW_HW_VERSION_MINOR)
        set(_fw_MUBL_HW_VERSION_MINOR "${FW_HW_VERSION_MINOR}")
    elseif(NOT DEFINED _fw_MUBL_HW_VERSION_MINOR)
        set(_fw_MUBL_HW_VERSION_MINOR 0)
    endif()

    if(FW_BOOTLOADER STREQUAL "mubl")
        if(NOT EXISTS "${_mubl_dir}/app/mubl_app.h")
            message(FATAL_ERROR "mucore third_party/mubl is missing: run git submodule update --init --recursive")
        endif()
        if(FW_CHIP STREQUAL "sg2002" AND NOT EXISTS "${_mubl_dir}/app/mubl_sg2002.h")
            message(FATAL_ERROR "${_mubl_dir} has no SG2002 port (app/mubl_sg2002.h): update the mubl submodule or set MUCORE_MUBL_DIR")
        endif()
        if(NOT DEFINED _fw_MUBL_BOARD_ID)
            message(FATAL_ERROR "mucore_add_firmware: BOARD_ID or boards/${FW_BOARD}/mubl/board.h with MUBL_BOARD_ID is required")
        endif()
    endif()

    # Resolve chip-specific linker variables before including chip.cmake.
    set(MUCORE_ARCH "cortex_m")
    set(MUCORE_CHIP_NOSTDLIB FALSE)
    set(MUCORE_CHIP_SYSTEM_INCLUDES "")
    set(MUCORE_CHIP_LINK_OPTIONS "")
    set(MUCORE_CHIP_LIBRARIES "")
    set(MUCORE_FLOAT_IGNORE_ARCHIVES "")
    set(MUCORE_DEVICE "${FW_DEVICE}")
    set(MUCORE_MIN_STACK "${FW_MIN_STACK}")
    set(MUCORE_RAM_SIZE "${FW_RAM_SIZE}")
    set(MUCORE_IRAM_SIZE "${FW_IRAM_SIZE}")
    set(MUCORE_AXI_SIZE "${FW_AXI_SIZE}")
    set(MUCORE_DMA_SIZE "${FW_DMA_SIZE}")
    set(MUCORE_AXI_BSS_FILES "${FW_AXI_BSS_FILES}")
    set(MUCORE_ITCM_TEXT "${FW_ITCM_TEXT}")
    set(MUCORE_NO_ITCM_SCHED "${FW_NO_ITCM_SCHED}")
    if(FW_TINYUSB_DIR)
        set(FW_HAS_USB TRUE)
    endif()
    set(MUCORE_HAS_USB ${FW_HAS_USB})
    set(MUCORE_HAS_WIFI ${FW_HAS_WIFI})

    set(MUCORE_FLASH_VECTORS_LINE "")
    set(MUCORE_VECTORS_REGION "FLASH")
    set(_split_no_bl FALSE)
    if(FW_BOOTLOADER STREQUAL "none" OR FW_BOOTLOADER STREQUAL "esp")
        if(FW_FLASH_ORIGIN_NO_BL)
            set(MUCORE_FLASH_ORIGIN "${FW_FLASH_ORIGIN_NO_BL}")
        elseif(FW_FLASH_ORIGIN)
            set(MUCORE_FLASH_ORIGIN "${FW_FLASH_ORIGIN}")
        elseif(NOT FW_CHIP STREQUAL "esp32c3")
            set(MUCORE_FLASH_ORIGIN "0x08000000")
        endif()
        if(FW_FLASH_SIZE_NO_BL)
            set(MUCORE_FLASH_SIZE "${FW_FLASH_SIZE_NO_BL}")
        else()
            set(MUCORE_FLASH_SIZE "${FW_FLASH_SIZE}")
        endif()
        if(FW_BOOTLOADER STREQUAL "none" AND FW_FLASH_VECTORS_ORIGIN_NO_BL AND FW_FLASH_VECTORS_SIZE_NO_BL)
            set(MUCORE_FLASH_VECTORS_LINE
                "FLASH_VECTORS (rx) : ORIGIN = ${FW_FLASH_VECTORS_ORIGIN_NO_BL}, LENGTH = ${FW_FLASH_VECTORS_SIZE_NO_BL}")
            set(MUCORE_VECTORS_REGION "FLASH_VECTORS")
            set(_split_no_bl TRUE)
        endif()
        set(MUCORE_RAM_RESERVED 0)
        set(MUCORE_NOINIT_OFFSET 0)
    else()
        set(MUCORE_FLASH_ORIGIN "${FW_FLASH_ORIGIN}")
        set(MUCORE_FLASH_SIZE "${FW_FLASH_SIZE}")
        if(DEFINED FW_RAM_RESERVED)
            set(MUCORE_RAM_RESERVED "${FW_RAM_RESERVED}")
        else()
            set(MUCORE_RAM_RESERVED 256)
        endif()
        # A reset runs µBL first. Its data takes up to 2.7 KB from the start of RAM, its stack up
        # to 1 KB from the end. Fault records must lie between them to survive.
        set(MUCORE_NOINIT_OFFSET 3K)
    endif()

    # Generate memory.ld for chips whose linker script includes it.
    set(_memory_ld "${CMAKE_BINARY_DIR}/memory.ld")
    set(_use_memory_ld FALSE)
    set(_need_memory_ld_dep FALSE)
    set(MUCORE_MEMORY_INCLUDE "")
    if(FW_CHIP STREQUAL "stm32f3" OR FW_CHIP STREQUAL "stm32g4")
        set(_use_memory_ld TRUE)
        if(FW_BOOTLOADER STREQUAL "mubl" AND _has_mubl_board_h AND NOT FW_FLASH_ORIGIN)
            add_custom_command(OUTPUT "${_memory_ld}"
                COMMAND ${CMAKE_C_COMPILER} -E -P -x c
                        -DMUCORE_CONFIG_FLASH_SIZE=${FW_CONFIG_SIZE}
                        -I "${_mubl_board_dir}"
                        -I "${_mubl_dir}/src"
                        "${MUCORE_ROOT}/cmake/memory.ld.S"
                        -o "${_memory_ld}"
                DEPENDS "${MUCORE_ROOT}/cmake/memory.ld.S"
                        "${_mubl_board_dir}/board.h"
                        "${_mubl_dir}/src/mubl_config.h"
                        "${_mubl_dir}/src/mubl_defs.h"
                COMMENT "Generating memory.ld from ${FW_BOARD}/mubl/board.h"
                VERBATIM
            )
            add_custom_target(${FW_TARGET}_memory_ld DEPENDS "${_memory_ld}")
            set(_need_memory_ld_dep TRUE)
        else()
            file(WRITE "${_memory_ld}"
                "MEMORY\n{\n"
                "    FLASH        (rx) : ORIGIN = ${MUCORE_FLASH_ORIGIN}, LENGTH = ${MUCORE_FLASH_SIZE}\n"
                "    CONFIG_FLASH (r)  : ORIGIN = ${FW_CONFIG_ORIGIN}, LENGTH = ${FW_CONFIG_SIZE}\n"
                "    RAM          (rw) : ORIGIN = 0x20000000 + ${MUCORE_RAM_RESERVED}, LENGTH = ${MUCORE_RAM_SIZE} - ${MUCORE_RAM_RESERVED}\n"
                "}\n")
        endif()
        set(MUCORE_MEMORY_INCLUDE "INCLUDE \"${_memory_ld}\"")
    elseif(FW_CHIP MATCHES "^(gd32e230|esp32c3|stm32f4|stm32h7)$")
        set(_use_memory_ld TRUE)
        set(_memory_cpp_args "")
        set(_memory_from_header FALSE)
        if(FW_CHIP STREQUAL "esp32c3" AND _has_mubl_board_h AND NOT FW_FLASH_SIZE AND NOT FW_IRAM_SIZE)
            set(_memory_from_header TRUE)
            set(_memory_cpp_args -DMUCORE_HAS_WIFI=$<BOOL:${MUCORE_HAS_WIFI}>)
        elseif(FW_CHIP STREQUAL "gd32e230")
            if(FW_BOOTLOADER STREQUAL "mubl")
                if(NOT _has_mubl_board_h OR MUCORE_FLASH_SIZE OR MUCORE_RAM_SIZE OR FW_FLASH_ORIGIN OR DEFINED FW_RAM_RESERVED)
                    message(FATAL_ERROR "GD32E230 µBL layouts derive flash and RAM exclusively from boards/${FW_BOARD}/mubl/board.h")
                endif()
                set(_memory_from_header TRUE)
                set(_memory_cpp_args -DMUCORE_WITH_MUBL=1)
            elseif(MUCORE_FLASH_SIZE AND MUCORE_RAM_SIZE)
                file(WRITE "${_memory_ld}"
                    "MEMORY\n{\n"
                    "    FLASH (rx) : ORIGIN = ${MUCORE_FLASH_ORIGIN}, LENGTH = ${MUCORE_FLASH_SIZE}\n"
                    "    RAM   (rw) : ORIGIN = 0x20000000, LENGTH = ${MUCORE_RAM_SIZE}\n"
                    "}\n")
                set(MUCORE_MEMORY_INCLUDE "INCLUDE \"${_memory_ld}\"")
            elseif(_has_mubl_board_h AND NOT MUCORE_FLASH_SIZE AND NOT MUCORE_RAM_SIZE)
                set(_memory_from_header TRUE)
            else()
                message(FATAL_ERROR "GD32E230 needs boards/${FW_BOARD}/mubl/board.h or both FLASH_SIZE and RAM_SIZE")
            endif()
            if(_memory_from_header)
                list(APPEND _memory_cpp_args -I "${_mubl_dir}/src")
            endif()
        endif()
        if(FW_CHIP STREQUAL "stm32f4" OR FW_CHIP STREQUAL "stm32h7")
            # An explicit FLASH_ORIGIN (or a build without µBL) fills in the chip's own MEMORY block.
            if(FW_BOOTLOADER STREQUAL "mubl" AND _has_mubl_board_h AND NOT FW_FLASH_ORIGIN)
                set(_memory_from_header TRUE)
                set(_memory_cpp_args -I "${_mubl_dir}/src")
                if(FW_CHIP STREQUAL "stm32h7")
                    if(NOT MUCORE_AXI_SIZE)
                        set(MUCORE_AXI_SIZE 320K)
                    endif()
                    list(APPEND _memory_cpp_args -DMUCORE_AXI_SIZE=${MUCORE_AXI_SIZE})
                endif()
            else()
                set(_use_memory_ld FALSE)
            endif()
        endif()
        if(_memory_from_header)
            set(_memory_source "${MUCORE_ROOT}/src/mucore/chip/${FW_CHIP}/memory.ld.S")
            add_custom_command(OUTPUT "${_memory_ld}"
                COMMAND ${CMAKE_C_COMPILER} -E -P -x c ${_memory_cpp_args}
                        -MMD -MF "${_memory_ld}.d" -MT "${_memory_ld}"
                        -I "${_mubl_board_dir}" "${_memory_source}" -o "${_memory_ld}"
                DEPENDS "${_memory_source}" "${_mubl_board_dir}/board.h"
                DEPFILE "${_memory_ld}.d"
                COMMENT "Generating memory.ld from ${FW_BOARD}/mubl/board.h"
                VERBATIM
            )
            add_custom_target(${FW_TARGET}_memory_ld DEPENDS "${_memory_ld}")
            set(_need_memory_ld_dep TRUE)
            set(MUCORE_MEMORY_INCLUDE "INCLUDE \"${_memory_ld}\"")
        endif()
    elseif(FW_CHIP STREQUAL "sg2002")
        # SG2002 applications share µBL's SRAM/DDR memory map from mubl/board.h.
        if(NOT FW_BOOTLOADER STREQUAL "mubl" OR NOT _has_mubl_board_h)
            message(FATAL_ERROR "mucore_add_firmware: SG2002 applications run after µBL and need boards/${FW_BOARD}/mubl/board.h")
        endif()
        set(_use_memory_ld TRUE)
        set(_sg_mem_cpp_args "")
        if(MUCORE_MIN_STACK)
            list(APPEND _sg_mem_cpp_args "-DMUCORE_MIN_STACK_SIZE=${MUCORE_MIN_STACK}")
        endif()
        add_custom_command(OUTPUT "${_memory_ld}"
            COMMAND ${CMAKE_C_COMPILER} -E -P -x c
                    ${_sg_mem_cpp_args}
                    -I "${_mubl_board_dir}"
                    -I "${_mubl_dir}/src"
                    "${MUCORE_ROOT}/src/mucore/chip/sg2002/memory.ld.S"
                    -o "${_memory_ld}"
            DEPENDS "${MUCORE_ROOT}/src/mucore/chip/sg2002/memory.ld.S"
                    "${_mubl_board_dir}/board.h"
                    "${_mubl_dir}/src/mubl_config.h"
                    "${_mubl_dir}/src/mubl_defs.h"
            COMMENT "Generating memory.ld from ${FW_BOARD}/mubl/board.h"
            VERBATIM
        )
        add_custom_target(${FW_TARGET}_memory_ld DEPENDS "${_memory_ld}")
        set(_need_memory_ld_dep TRUE)
        set(MUCORE_MEMORY_INCLUDE "INCLUDE \"${_memory_ld}\"")
    endif()

    if((FW_ITCM_TEXT OR FW_NO_ITCM_SCHED) AND NOT FW_CHIP STREQUAL "stm32h7")
        message(FATAL_ERROR "mucore_add_firmware: ITCM_TEXT and NO_ITCM_SCHED need an STM32H7, the only chip here with ITCM")
    endif()
    # The microsecond clock on TIM12 and TIM13, for a board that needs TIM5 for its pins.
    if(FW_US_CLOCK_16BIT AND NOT FW_CHIP STREQUAL "stm32h7")
        message(FATAL_ERROR "mucore_add_firmware: US_CLOCK_16BIT is for the STM32H7 only")
    endif()

    include("${MUCORE_ROOT}/src/mucore/chip/${FW_CHIP}/chip.cmake")

    set(_fw_opt_flags "")
    if(NOT CMAKE_BUILD_TYPE)
        set(_fw_opt_flags -O2 -g)
    endif()
    set(_fw_common_flags ${MUCORE_CPU_FLAGS} ${_fw_opt_flags} -ffunction-sections -fdata-sections -fno-common -fno-math-errno)
    set(_fw_cxx_flags -fno-exceptions -fno-rtti -fno-threadsafe-statics -fno-use-cxa-atexit)

    # Apply Cortex-M flags to mucore_core and any caller-supplied static libraries.
    target_compile_options(mucore_core PRIVATE ${_fw_common_flags}
                           $<$<COMPILE_LANGUAGE:CXX>:${_fw_cxx_flags}>)
    foreach(_lib IN LISTS FW_LIBRARIES FW_EXTRA_DEPENDENCIES)
        if(TARGET ${_lib})
            get_target_property(_lib_type ${_lib} TYPE)
            if(NOT _lib_type STREQUAL "INTERFACE_LIBRARY")
                target_compile_options(${_lib} PRIVATE ${_fw_common_flags}
                                       $<$<COMPILE_LANGUAGE:CXX>:${_fw_cxx_flags}>)
            endif()
        endif()
    endforeach()

    # Optional TinyUSB device stack compiled with chip-appropriate DCD sources.
    set(_tusb_lib "")
    if(FW_TINYUSB_DIR)
        set(_tusb_src "${FW_TINYUSB_DIR}/src")
        set(_tusb_lib "${FW_TARGET}_tinyusb")
        add_library(${_tusb_lib} STATIC
            "${_tusb_src}/tusb.c"
            "${_tusb_src}/common/tusb_fifo.c"
            "${_tusb_src}/device/usbd.c"
            "${_tusb_src}/class/cdc/cdc_device.c"
        )
        foreach(_src IN LISTS MUCORE_TUSB_SOURCES)
            target_sources(${_tusb_lib} PRIVATE "${_tusb_src}/${_src}")
        endforeach()
        target_include_directories(${_tusb_lib} SYSTEM PUBLIC "${_tusb_src}")
        target_include_directories(${_tusb_lib} PUBLIC "${FW_TINYUSB_CONFIG_DIR}" ${MUCORE_CHIP_INCLUDES})
        target_compile_definitions(${_tusb_lib} PUBLIC CFG_TUSB_MCU=${MUCORE_TUSB_MCU} ${MUCORE_CHIP_DEFINES})
        target_compile_options(${_tusb_lib} PRIVATE ${_fw_common_flags})
    endif()

    set(_mubl_cpp "${MUCORE_ROOT}/src/mucore/mubl/none.cpp")
    if(FW_BOOTLOADER STREQUAL "mubl")
        set(_mubl_cpp "${MUCORE_ROOT}/src/mucore/mubl/mubl.cpp")
    endif()

    add_executable(${FW_TARGET}
        ${MUCORE_CHIP_SOURCES}
        "${_mubl_cpp}"
        ${FW_SOURCES}
    )
    set(_link_deps "${MUCORE_LINKER_SCRIPT}")
    if(_use_memory_ld)
        list(APPEND _link_deps "${_memory_ld}")
    endif()
    set_target_properties(${FW_TARGET} PROPERTIES
        OUTPUT_NAME "${FW_OUTPUT_NAME}"
        SUFFIX .elf
        LINK_DEPENDS "${_link_deps}"
    )

    target_include_directories(${FW_TARGET} PRIVATE
        "${FW_BOARD_DIR}"
        ${FW_INCLUDE_DIRS}
        ${MUCORE_CHIP_INCLUDES}
    )
    if(MUCORE_CHIP_SYSTEM_INCLUDES)
        target_include_directories(${FW_TARGET} SYSTEM PRIVATE
            ${MUCORE_CHIP_SYSTEM_INCLUDES}
        )
    endif()
    if(_need_memory_ld_dep)
        add_dependencies(${FW_TARGET} ${FW_TARGET}_memory_ld)
    endif()
    if(FW_EXTRA_DEPENDENCIES)
        add_dependencies(${FW_TARGET} ${FW_EXTRA_DEPENDENCIES})
    endif()
    if(FW_BOOTLOADER STREQUAL "mubl")
        target_include_directories(${FW_TARGET} PRIVATE
            "${_mubl_dir}/app"
            "${_mubl_dir}/src"
        )
    endif()

    set(_mubl_defs "")
    if(_has_mubl_board_h)
        list(APPEND _mubl_defs MUCORE_HAS_MUBL_BOARD_H=1)
    else()
        if(DEFINED FW_MUBL_HANDOFF_ADDR)
            list(APPEND _mubl_defs MUBL_HANDOFF_ADDR=${FW_MUBL_HANDOFF_ADDR})
        endif()
        if(DEFINED _fw_MUBL_BOARD_ID)
            list(APPEND _mubl_defs MUBL_BOARD_ID=${_fw_MUBL_BOARD_ID})
        endif()
        list(APPEND _mubl_defs
            "MUBL_BOARD_NAME=\"${_fw_MUBL_BOARD_NAME}\""
            MUBL_HW_VERSION_MAJOR=${_fw_MUBL_HW_VERSION_MAJOR}
            MUBL_HW_VERSION_MINOR=${_fw_MUBL_HW_VERSION_MINOR}
        )
    endif()

    math(EXPR _git_hash_val "0x${FW_GIT_SHORT}" OUTPUT_FORMAT HEXADECIMAL)
    target_compile_definitions(${FW_TARGET} PRIVATE
        ${MUCORE_CHIP_DEFINES}
        ${_mubl_defs}
        ${FW_DEFINES}
        MUCORE_APP_VERSION_MAJOR=${FW_VERSION_MAJOR}
        MUCORE_APP_VERSION_MINOR=${FW_VERSION_MINOR}
        MUCORE_APP_GIT_HASH=${_git_hash_val}U
        $<$<NOT:$<STREQUAL:${FW_BOOTLOADER},mubl>>:MUCORE_NO_BOOTLOADER=1>
        $<$<BOOL:${FW_US_CLOCK_16BIT}>:MUCORE_US_CLOCK_16BIT=1>
    )
    target_compile_options(${FW_TARGET} PRIVATE
        ${_fw_common_flags}
        ${MUCORE_WARNINGS}
        $<$<COMPILE_LANGUAGE:CXX>:${_fw_cxx_flags}>
    )
    # Chips without a target C library (MUCORE_CHIP_NOSTDLIB) link with -nostdlib.
    if(MUCORE_CHIP_NOSTDLIB)
        set(_fw_libc_link_options -nostdlib)
        set(_fw_libm "")
    else()
        set(_fw_libc_link_options --specs=nano.specs --specs=nosys.specs)
        set(_fw_libm m)
    endif()
    target_link_options(${FW_TARGET} PRIVATE
        ${MUCORE_CPU_FLAGS}
        -T${MUCORE_LINKER_SCRIPT}
        -L${CMAKE_BINARY_DIR}
        ${MUCORE_CHIP_LINK_OPTIONS}
        -nostartfiles
        ${_fw_libc_link_options}
        -Wl,--gc-sections
        -Wl,--no-warn-rwx-segments
        -Wl,-Map=${CMAKE_BINARY_DIR}/${FW_OUTPUT_NAME}.map
        -Wl,--print-memory-usage
    )
    target_link_libraries(${FW_TARGET} PRIVATE mucore_core ${FW_LIBRARIES} ${_tusb_lib} ${MUCORE_CHIP_LIBRARIES} ${_fw_libm})

    set(_app_bin "${CMAKE_BINARY_DIR}/${FW_OUTPUT_NAME}.bin")
    set(_mem_check_ld "${MUCORE_LINKER_SCRIPT}")
    if(_use_memory_ld)
        set(_mem_check_ld "${_memory_ld}")
    endif()

    set(_float_ignore_args "")
    foreach(_ign IN LISTS MUCORE_FLOAT_IGNORE_ARCHIVES)
        list(APPEND _float_ignore_args --ignore-archive "${_ign}")
    endforeach()

    # Post-build static ELF checks (float-only and fault/trap vectors).
    add_custom_command(TARGET ${FW_TARGET} POST_BUILD
        COMMAND ${Python3_EXECUTABLE} "${MUCORE_ROOT}/tools/check_float_only.py"
                --objdump "${CMAKE_OBJDUMP}" --nm "${CMAKE_NM}" ${_float_ignore_args}
                $<TARGET_FILE:${FW_TARGET}> ${FW_EXTRA_FLOAT_CHECK_OBJECTS}
        COMMAND ${Python3_EXECUTABLE} "${MUCORE_ROOT}/tools/check_fault_vectors.py"
                --arch "${MUCORE_ARCH}" --objdump "${CMAKE_OBJDUMP}" --nm "${CMAKE_NM}" $<TARGET_FILE:${FW_TARGET}>
        COMMENT "Checking ${FW_OUTPUT_NAME}.elf for double precision and fault vectors"
        VERBATIM
    )

    set(_noload_check_inputs $<TARGET_OBJECTS:${FW_TARGET}>)
    foreach(_lib IN LISTS FW_LIBRARIES)
        if(TARGET ${_lib})
            get_target_property(_lib_type ${_lib} TYPE)
            if(_lib_type STREQUAL "STATIC_LIBRARY")
                list(APPEND _noload_check_inputs $<TARGET_FILE:${_lib}>)
            endif()
        endif()
    endforeach()
    set(_region_check_args "")
    foreach(_rule IN LISTS FW_REQUIRE_SYMBOL_REGIONS)
        list(APPEND _region_check_args --require-region-if-present "${_rule}")
    endforeach()

    if(FW_BOOTLOADER STREQUAL "esp")
        set(_esp_min_stack_args "")
        if(FW_MIN_STACK OR NOT _need_memory_ld_dep)
            set(_esp_min_stack_args --min-stack "${MUCORE_MIN_STACK}")
        endif()
        add_custom_command(TARGET ${FW_TARGET} POST_BUILD
            COMMAND ${CMAKE_OBJCOPY} -O binary $<TARGET_FILE:${FW_TARGET}> "${_app_bin}"
            COMMAND ${Python3_EXECUTABLE} "${MUCORE_ROOT}/tools/check_firmware.py"
                    --arch "${MUCORE_ARCH}" --nm "${CMAKE_NM}" --objdump "${CMAKE_OBJDUMP}"
                    --elf $<TARGET_FILE:${FW_TARGET}>
                    --esp-direct-bin "${_app_bin}"
                    --memory-ld "${_mem_check_ld}" ${_esp_min_stack_args}
                    --noload-check-obj ${_noload_check_inputs}
                    ${_region_check_args}
            COMMAND ${CMAKE_SIZE} $<TARGET_FILE:${FW_TARGET}>
            BYPRODUCTS "${_app_bin}"
            COMMENT "${FW_OUTPUT_NAME}.bin (ESP32-C3 Direct Boot image for flash offset 0x0)"
            COMMAND_EXPAND_LISTS
            VERBATIM
        )
        return()
    endif()

    if(FW_BOOTLOADER STREQUAL "none")
        set(_app_hex "${CMAKE_BINARY_DIR}/${FW_OUTPUT_NAME}.hex")
        if(_split_no_bl)
            # Split layout straddles reserved persistent-config flash sectors:
            # emit a sparse Intel HEX (skipping the reserved gap completely)
            # plus non-overlapping vector/app binary segments instead of a
            # gap-filled monolithic .bin that could erase config sectors.
            set(_vec_bin "${CMAKE_BINARY_DIR}/${FW_OUTPUT_NAME}-vectors.bin")
            set(_seg_app_bin "${CMAKE_BINARY_DIR}/${FW_OUTPUT_NAME}-app.bin")
            add_custom_command(TARGET ${FW_TARGET} POST_BUILD
                COMMAND ${CMAKE_OBJCOPY} -O ihex $<TARGET_FILE:${FW_TARGET}> "${_app_hex}"
                COMMAND ${CMAKE_OBJCOPY} -O binary -j .isr_vector -j .app_descriptor $<TARGET_FILE:${FW_TARGET}> "${_vec_bin}"
                COMMAND ${CMAKE_OBJCOPY} -O binary -R .isr_vector -R .app_descriptor $<TARGET_FILE:${FW_TARGET}> "${_seg_app_bin}"
                COMMAND ${Python3_EXECUTABLE} "${MUCORE_ROOT}/tools/check_firmware.py"
                        --arch "${MUCORE_ARCH}" --nm "${CMAKE_NM}" --objdump "${CMAKE_OBJDUMP}" --elf $<TARGET_FILE:${FW_TARGET}>
                        --memory-ld "${_mem_check_ld}" --min-stack "${MUCORE_MIN_STACK}"
                        --hex "${_app_hex}"
                        --forbid-hex-range "${FW_FLASH_VECTORS_ORIGIN_NO_BL}+${FW_FLASH_VECTORS_SIZE_NO_BL}:${MUCORE_FLASH_ORIGIN}"
                        --noload-check-obj ${_noload_check_inputs}
                        ${_region_check_args}
                COMMAND ${CMAKE_SIZE} $<TARGET_FILE:${FW_TARGET}>
                BYPRODUCTS "${_app_hex}" "${_vec_bin}" "${_seg_app_bin}"
                COMMENT "${FW_OUTPUT_NAME}.hex and split -vectors/-app .bin (preserving reserved config sectors)"
                COMMAND_EXPAND_LISTS
                VERBATIM
            )
        else()
            add_custom_command(TARGET ${FW_TARGET} POST_BUILD
                COMMAND ${CMAKE_OBJCOPY} -O binary --gap-fill 0xFF $<TARGET_FILE:${FW_TARGET}> "${_app_bin}"
                COMMAND ${CMAKE_OBJCOPY} -O ihex $<TARGET_FILE:${FW_TARGET}> "${_app_hex}"
                COMMAND ${Python3_EXECUTABLE} "${MUCORE_ROOT}/tools/check_firmware.py"
                        --arch "${MUCORE_ARCH}" --nm "${CMAKE_NM}" --objdump "${CMAKE_OBJDUMP}" --elf $<TARGET_FILE:${FW_TARGET}>
                        --memory-ld "${_mem_check_ld}" --min-stack "${MUCORE_MIN_STACK}"
                        --noload-check-obj ${_noload_check_inputs}
                        ${_region_check_args}
                COMMAND ${CMAKE_SIZE} $<TARGET_FILE:${FW_TARGET}>
                BYPRODUCTS "${_app_bin}" "${_app_hex}"
                COMMENT "${FW_OUTPUT_NAME}.bin/.hex for 0x08000000 (no bootloader)"
                COMMAND_EXPAND_LISTS
                VERBATIM
            )
        endif()
        return()
    endif()

    set(_mubl_image "${_mubl_dir}/tools/mubl_image.py")
    set(_app_apj "${CMAKE_BINARY_DIR}/${FW_OUTPUT_NAME}.apj")
    set(_post_byproducts "${_app_bin}" "${_app_apj}")
    set(_extra_cmds "")
    if(FW_DRONECAN_IMAGE)
        set(_dc_image "${CMAKE_BINARY_DIR}/${_fw_MUBL_BOARD_NAME}-${_fw_MUBL_HW_VERSION_MAJOR}.${_fw_MUBL_HW_VERSION_MINOR}-${FW_VERSION_MAJOR}.${FW_VERSION_MINOR}.${FW_GIT_SHORT}.bin")
        list(APPEND _post_byproducts "${_dc_image}")
        list(APPEND _extra_cmds COMMAND ${CMAKE_COMMAND} -E copy "${_app_bin}" "${_dc_image}")
    endif()

    add_custom_command(TARGET ${FW_TARGET} POST_BUILD
        COMMAND ${CMAKE_OBJCOPY} -O binary $<TARGET_FILE:${FW_TARGET}> "${_app_bin}"
        COMMAND ${Python3_EXECUTABLE} "${_mubl_image}" stamp "${_app_bin}"
        COMMAND ${Python3_EXECUTABLE} "${MUCORE_ROOT}/tools/check_firmware.py"
                --arch "${MUCORE_ARCH}" --nm "${CMAKE_NM}" --objdump "${CMAKE_OBJDUMP}" --elf $<TARGET_FILE:${FW_TARGET}>
                --bin "${_app_bin}" --memory-ld "${_mem_check_ld}"
                --min-stack "${MUCORE_MIN_STACK}" --board-id ${_fw_MUBL_BOARD_ID}
                --noload-check-obj ${_noload_check_inputs}
                ${_region_check_args}
        COMMAND ${Python3_EXECUTABLE} "${_mubl_image}" apj "${_app_bin}"
                --board-id ${_fw_MUBL_BOARD_ID} -o "${_app_apj}"
        ${_extra_cmds}
        COMMAND ${CMAKE_SIZE} $<TARGET_FILE:${FW_TARGET}>
        BYPRODUCTS ${_post_byproducts}
        COMMENT "Stamping ${FW_OUTPUT_NAME}.bin for µBL and packaging ${FW_OUTPUT_NAME}.apj"
        COMMAND_EXPAND_LISTS
        VERBATIM
    )

    # Build µBL bootloader when boards/<board>/mubl/board.h is present and not disabled.
    if(NOT _has_mubl_board_h OR FW_NO_MUBL_BUILD)
        return()
    endif()

    find_program(_make_prog NAMES gmake make REQUIRED)
    string(REGEX REPLACE "gcc(\\.exe)?$" "" _cross "${CMAKE_C_COMPILER}")
    set(_mubl_build "${CMAKE_BINARY_DIR}/mubl")
    set(_bl_max 0)
    if(DEFINED FW_BOOTLOADER_MAX_SIZE)
        set(_bl_max "${FW_BOOTLOADER_MAX_SIZE}")
    endif()
    # SG2002: µBL is packaged as BL2 in fip.bin for boot ROM loading (SD card or USB).
    set(_bl_extra_cmds "")
    set(_bl_extra_byproducts "")
    if(FW_CHIP STREQUAL "sg2002")
        set(_bl_fip "${CMAKE_BINARY_DIR}/${FW_BOOTLOADER_NAME}-fip.bin")
        list(APPEND _bl_extra_cmds COMMAND ${CMAKE_COMMAND} -E copy "${_mubl_build}/fip.bin" "${_bl_fip}")
        list(APPEND _bl_extra_byproducts "${_bl_fip}")
    endif()

    add_custom_target(bootloader ALL
        COMMAND ${_make_prog} --no-print-directory -C "${_mubl_dir}"
                BOARD=${FW_BOARD}
                BOARD_DIR=${_mubl_board_dir}
                BUILD=${_mubl_build}
                CROSS=${_cross}
        COMMAND ${CMAKE_COMMAND} -E copy "${_mubl_build}/mubl.elf" "${CMAKE_BINARY_DIR}/${FW_BOOTLOADER_NAME}.elf"
        COMMAND ${CMAKE_COMMAND} -E copy "${_mubl_build}/mubl.bin" "${CMAKE_BINARY_DIR}/${FW_BOOTLOADER_NAME}.bin"
        COMMAND ${CMAKE_COMMAND} -E copy "${_mubl_build}/mubl.hex" "${CMAKE_BINARY_DIR}/${FW_BOOTLOADER_NAME}.hex"
        COMMAND ${CMAKE_COMMAND} -DFILE=${CMAKE_BINARY_DIR}/${FW_BOOTLOADER_NAME}.bin
                -DMAX_SIZE=${_bl_max} -P "${MUCORE_ROOT}/cmake/check_size.cmake"
        ${_bl_extra_cmds}
        BYPRODUCTS "${CMAKE_BINARY_DIR}/${FW_BOOTLOADER_NAME}.elf"
                   "${CMAKE_BINARY_DIR}/${FW_BOOTLOADER_NAME}.bin"
                   "${CMAKE_BINARY_DIR}/${FW_BOOTLOADER_NAME}.hex"
                   ${_bl_extra_byproducts}
        COMMENT "Building µBL bootloader (${FW_BOOTLOADER_NAME})"
        VERBATIM
    )

    # SG2002: combined image is an SD-card fip.bin containing µBL followed by the application at
    # MUBL_BL_SIZE (or COMBINED_APP_OFFSET) within the 160 KiB SRAM staging window; µBL copies it
    # to DDR on cold boot.
    if(FW_CHIP STREQUAL "sg2002")
        if(FW_COMBINED_IMAGE)
            if(DEFINED FW_COMBINED_APP_OFFSET)
                set(_sg_app_offset "${FW_COMBINED_APP_OFFSET}")
            else()
                file(STRINGS "${_mubl_board_dir}/board.h" _sg_bl_size REGEX "^#define MUBL_BL_SIZE ")
                string(REGEX REPLACE "^#define MUBL_BL_SIZE +([^/]*).*$" "\\1" _sg_bl_size "${_sg_bl_size}")
                string(STRIP "${_sg_bl_size}" _sg_bl_size)
                if(_sg_bl_size STREQUAL "")
                    message(FATAL_ERROR "mucore_add_firmware: no MUBL_BL_SIZE in ${_mubl_board_dir}/board.h")
                endif()
                math(EXPR _sg_app_offset "${_sg_bl_size}" OUTPUT_FORMAT HEXADECIMAL)
            endif()
            set(_sg_app_end_args "")
            file(STRINGS "${_mubl_board_dir}/board.h" _sg_flash_base REGEX "^#define MUBL_FLASH_BASE ")
            file(STRINGS "${_mubl_board_dir}/board.h" _sg_stage_addr REGEX "^#define MUBL_SG2002_STAGE_ADDR ")
            file(STRINGS "${_mubl_board_dir}/board.h" _sg_stage_size REGEX "^#define MUBL_SG2002_STAGE_SIZE ")
            if(_sg_flash_base AND _sg_stage_addr AND _sg_stage_size)
                string(REGEX REPLACE "^#define MUBL_FLASH_BASE +([^/]*).*$" "\\1" _sg_flash_base "${_sg_flash_base}")
                string(REGEX REPLACE "^#define MUBL_SG2002_STAGE_ADDR +([^/]*).*$" "\\1" _sg_stage_addr "${_sg_stage_addr}")
                string(REGEX REPLACE "^#define MUBL_SG2002_STAGE_SIZE +([^/]*).*$" "\\1" _sg_stage_size "${_sg_stage_size}")
                string(STRIP "${_sg_flash_base}" _sg_flash_base)
                string(STRIP "${_sg_stage_addr}" _sg_stage_addr)
                string(STRIP "${_sg_stage_size}" _sg_stage_size)
                math(EXPR _sg_app_end "(${_sg_stage_addr}) - (${_sg_flash_base}) + (${_sg_stage_size})" OUTPUT_FORMAT HEXADECIMAL)
                set(_sg_app_end_args --app-end ${_sg_app_end})
            endif()
            add_custom_target(${FW_TARGET}_combined ALL
                COMMAND ${Python3_EXECUTABLE} "${_mubl_dir}/tools/sg2002_fip.py" make
                        -o "${CMAKE_BINARY_DIR}/${FW_OUTPUT_NAME}-fip.bin"
                        --bl2 "${CMAKE_BINARY_DIR}/${FW_BOOTLOADER_NAME}.bin"
                        --app "${_app_bin}" --app-offset ${_sg_app_offset}
                        ${_sg_app_end_args}
                DEPENDS bootloader ${FW_TARGET}
                BYPRODUCTS "${CMAKE_BINARY_DIR}/${FW_OUTPUT_NAME}-fip.bin"
                COMMENT "Building ${FW_OUTPUT_NAME}-fip.bin (µBL + stamped app, for the SD card)"
                VERBATIM
            )
        endif()
        return()
    endif()

    set(_combined_offset_args "")
    if(FW_CHIP STREQUAL "gd32e230")
        # The GD32 bootloader always jumps to the address defined by its board.
        set(_combined_offset_args --bootloader-layout "${_mubl_build}/mubl.ld")
        if(DEFINED FW_COMBINED_APP_OFFSET)
            list(APPEND _combined_offset_args --app-offset "${FW_COMBINED_APP_OFFSET}")
        endif()
    elseif(_need_memory_ld_dep AND NOT "${FW_COMBINED_APP_OFFSET}" STREQUAL "0")
        # board.h gives the application's address. An offset from the caller has to agree with it.
        set(_combined_offset_args --app-layout "${_memory_ld}")
        if(DEFINED FW_COMBINED_APP_OFFSET)
            list(APPEND _combined_offset_args --app-offset "${FW_COMBINED_APP_OFFSET}")
        endif()
    elseif(DEFINED FW_COMBINED_APP_OFFSET)
        if(FW_COMBINED_APP_OFFSET GREATER 0)
            set(_combined_offset_args --app-offset "${FW_COMBINED_APP_OFFSET}")
        endif()
    elseif(_bl_max GREATER 0)
        set(_combined_offset_args --app-offset "${_bl_max}")
    endif()

    if(FW_COMBINED_IMAGE AND _combined_offset_args)
        add_custom_target(${FW_TARGET}_combined ALL
            COMMAND ${Python3_EXECUTABLE} "${MUCORE_ROOT}/tools/combine_images.py"
                    --bootloader "${CMAKE_BINARY_DIR}/${FW_BOOTLOADER_NAME}.bin"
                    --app "${_app_bin}"
                    ${_combined_offset_args}
                    --output "${CMAKE_BINARY_DIR}/${FW_OUTPUT_NAME}-combined.bin"
            DEPENDS bootloader ${FW_TARGET}
            BYPRODUCTS "${CMAKE_BINARY_DIR}/${FW_OUTPUT_NAME}-combined.bin"
            COMMENT "Building ${FW_OUTPUT_NAME}-combined.bin (mubl + stamped app)"
            VERBATIM
        )
    endif()
endfunction()
