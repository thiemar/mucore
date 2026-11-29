# Reusable firmware image builder for µcore projects:
#   - Generates memory.ld from boards/<board>/mubl/board.h (BOOTLOADER=mubl) or SWD vars (none)
#   - Compiles µcore Cortex-M startup/fault/irq/chip drivers + application sources
#   - Verifies single-precision float only, fault vectors, and ELF/descriptor boundaries
#   - Builds µBL bootloader via third_party/mubl Makefile, stamps .bin, builds .apj,
#     optional DroneCAN-named .bin, and optional combined SWD factory image.

function(mucore_add_firmware)
    cmake_parse_arguments(FW
        "COMBINED_IMAGE;DRONECAN_IMAGE"
        "TARGET;OUTPUT_NAME;BOARD;BOARD_DIR;BOOTLOADER;CHIP;DEVICE;VERSION_MAJOR;VERSION_MINOR;GIT_SHORT;BOOTLOADER_NAME;BOOTLOADER_MAX_SIZE;FLASH_SIZE_NO_BL;CONFIG_ORIGIN;CONFIG_SIZE;RAM_SIZE;MIN_STACK"
        "SOURCES;LIBRARIES;INCLUDE_DIRS;DEFINES"
        ${ARGN}
    )

    if(NOT FW_TARGET)
        message(FATAL_ERROR "mucore_add_firmware: TARGET is required")
    endif()
    if(NOT FW_OUTPUT_NAME)
        set(FW_OUTPUT_NAME "${FW_TARGET}")
    endif()
    if(NOT FW_BOOTLOADER)
        set(FW_BOOTLOADER "mubl")
    endif()
    if(NOT FW_BOOTLOADER STREQUAL "mubl" AND NOT FW_BOOTLOADER STREQUAL "none")
        message(FATAL_ERROR "mucore_add_firmware: BOOTLOADER must be mubl or none (got '${FW_BOOTLOADER}')")
    endif()
    if(NOT FW_CHIP)
        set(FW_CHIP "${MUCORE_CHIP}")
    endif()
    if(NOT FW_DEVICE)
        set(FW_DEVICE "${MUCORE_DEVICE}")
    endif()
    if(NOT FW_CONFIG_SIZE)
        set(FW_CONFIG_SIZE "4K")
    endif()
    if(NOT FW_MIN_STACK)
        set(FW_MIN_STACK "2K")
    endif()
    if(NOT FW_BOOTLOADER_NAME)
        set(FW_BOOTLOADER_NAME "mubl")
    endif()
    if(NOT FW_GIT_SHORT)
        set(FW_GIT_SHORT "00000000")
    endif()

    find_package(Python3 COMPONENTS Interpreter REQUIRED)

    set(_mubl_dir "${MUCORE_THIRD_PARTY}/mubl")
    set(_mubl_board_dir "${FW_BOARD_DIR}/mubl")

    # Parse identity metadata from boards/<board>/mubl/board.h (single source of truth).
    if(EXISTS "${_mubl_board_dir}/board.h")
        file(STRINGS "${_mubl_board_dir}/board.h" _mubl_lines
             REGEX "^#define MUBL_(BOARD_NAME|BOARD_ID|HW_VERSION_MAJOR|HW_VERSION_MINOR) ")
        foreach(_line IN LISTS _mubl_lines)
            if(_line MATCHES "^#define (MUBL_[A-Z_]+) +\"?([^\" ]+)\"?")
                set(_fw_${CMAKE_MATCH_1} "${CMAKE_MATCH_2}")
            endif()
        endforeach()
    endif()

    set(_memory_ld "${CMAKE_BINARY_DIR}/memory.ld")
    if(FW_BOOTLOADER STREQUAL "mubl")
        if(NOT EXISTS "${_mubl_dir}/Makefile")
            message(FATAL_ERROR "mucore third_party/mubl is missing: run git submodule update --init --recursive")
        endif()
        foreach(_req MUBL_BOARD_NAME MUBL_BOARD_ID MUBL_HW_VERSION_MAJOR MUBL_HW_VERSION_MINOR)
            if(NOT DEFINED _fw_${_req})
                message(FATAL_ERROR "${_mubl_board_dir}/board.h does not define ${_req}")
            endif()
        endforeach()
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
    else()
        file(WRITE "${_memory_ld}"
            "MEMORY\n{\n"
            "    FLASH        (rx) : ORIGIN = 0x08000000, LENGTH = ${FW_FLASH_SIZE_NO_BL}\n"
            "    CONFIG_FLASH (r)  : ORIGIN = ${FW_CONFIG_ORIGIN}, LENGTH = ${FW_CONFIG_SIZE}\n"
            "    RAM          (rw) : ORIGIN = 0x20000000, LENGTH = ${FW_RAM_SIZE}\n"
            "}\n")
    endif()

    set(MUCORE_MEMORY_INCLUDE "INCLUDE \"${_memory_ld}\"")
    set(MUCORE_MIN_STACK "${FW_MIN_STACK}")
    set(MUCORE_DEVICE "${FW_DEVICE}")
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
    foreach(_lib IN LISTS FW_LIBRARIES)
        if(TARGET ${_lib})
            get_target_property(_lib_type ${_lib} TYPE)
            if(NOT _lib_type STREQUAL "INTERFACE_LIBRARY")
                target_compile_options(${_lib} PRIVATE ${_fw_common_flags}
                                       $<$<COMPILE_LANGUAGE:CXX>:${_fw_cxx_flags}>)
            endif()
        endif()
    endforeach()

    add_executable(${FW_TARGET}
        ${MUCORE_CHIP_SOURCES}
        "${MUCORE_ROOT}/src/mucore/mubl/${FW_BOOTLOADER}.cpp"
        ${FW_SOURCES}
    )
    set_target_properties(${FW_TARGET} PROPERTIES
        OUTPUT_NAME "${FW_OUTPUT_NAME}"
        SUFFIX .elf
        LINK_DEPENDS "${MUCORE_LINKER_SCRIPT};${_memory_ld}"
    )

    target_include_directories(${FW_TARGET} PRIVATE
        "${FW_BOARD_DIR}"
        ${FW_INCLUDE_DIRS}
        ${MUCORE_CHIP_INCLUDES}
    )
    if(FW_BOOTLOADER STREQUAL "mubl")
        add_dependencies(${FW_TARGET} ${FW_TARGET}_memory_ld)
        target_include_directories(${FW_TARGET} PRIVATE
            "${_mubl_dir}/app"
            "${_mubl_dir}/src"
        )
    endif()

    math(EXPR _git_hash_val "0x${FW_GIT_SHORT}" OUTPUT_FORMAT HEXADECIMAL)
    target_compile_definitions(${FW_TARGET} PRIVATE
        ${MUCORE_CHIP_DEFINES}
        ${FW_DEFINES}
        MUCORE_APP_VERSION_MAJOR=${FW_VERSION_MAJOR}
        MUCORE_APP_VERSION_MINOR=${FW_VERSION_MINOR}
        MUCORE_APP_GIT_HASH=${_git_hash_val}U
    )
    target_compile_options(${FW_TARGET} PRIVATE
        ${_fw_common_flags}
        ${MUCORE_WARNINGS}
        $<$<COMPILE_LANGUAGE:CXX>:${_fw_cxx_flags}>
    )
    target_link_options(${FW_TARGET} PRIVATE
        ${MUCORE_CPU_FLAGS}
        -T${MUCORE_LINKER_SCRIPT}
        -L${CMAKE_BINARY_DIR}
        -nostartfiles
        --specs=nano.specs
        --specs=nosys.specs
        -Wl,--gc-sections
        -Wl,--no-warn-rwx-segments
        -Wl,-Map=${CMAKE_BINARY_DIR}/${FW_OUTPUT_NAME}.map
        -Wl,--print-memory-usage
    )
    target_link_libraries(${FW_TARGET} PRIVATE mucore_core ${FW_LIBRARIES} m)

    set(_app_bin "${CMAKE_BINARY_DIR}/${FW_OUTPUT_NAME}.bin")

    # Post-build static ELF checks (float-only and fault vectors).
    add_custom_command(TARGET ${FW_TARGET} POST_BUILD
        COMMAND ${Python3_EXECUTABLE} "${MUCORE_ROOT}/tools/check_float_only.py"
                --objdump "${CMAKE_OBJDUMP}" $<TARGET_FILE:${FW_TARGET}>
        COMMAND ${Python3_EXECUTABLE} "${MUCORE_ROOT}/tools/check_fault_vectors.py"
                --objdump "${CMAKE_OBJDUMP}" --nm "${CMAKE_NM}" $<TARGET_FILE:${FW_TARGET}>
        COMMENT "Checking ${FW_OUTPUT_NAME}.elf for double precision and fault vectors"
        VERBATIM
    )

    if(FW_BOOTLOADER STREQUAL "none")
        add_custom_command(TARGET ${FW_TARGET} POST_BUILD
            COMMAND ${CMAKE_OBJCOPY} -O binary $<TARGET_FILE:${FW_TARGET}> "${_app_bin}"
            COMMAND ${Python3_EXECUTABLE} "${MUCORE_ROOT}/tools/check_firmware.py"
                    --nm "${CMAKE_NM}" --elf $<TARGET_FILE:${FW_TARGET}>
                    --memory-ld "${_memory_ld}" --min-stack "${FW_MIN_STACK}"
            COMMAND ${CMAKE_SIZE} $<TARGET_FILE:${FW_TARGET}>
            BYPRODUCTS "${_app_bin}"
            COMMENT "${FW_OUTPUT_NAME}.bin for 0x08000000 (no bootloader)"
            VERBATIM
        )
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
                --nm "${CMAKE_NM}" --elf $<TARGET_FILE:${FW_TARGET}>
                --bin "${_app_bin}" --memory-ld "${_memory_ld}"
                --min-stack "${FW_MIN_STACK}" --board-id ${_fw_MUBL_BOARD_ID}
        COMMAND ${Python3_EXECUTABLE} "${_mubl_image}" apj "${_app_bin}"
                --board-id ${_fw_MUBL_BOARD_ID} -o "${_app_apj}"
        ${_extra_cmds}
        COMMAND ${CMAKE_SIZE} $<TARGET_FILE:${FW_TARGET}>
        BYPRODUCTS ${_post_byproducts}
        COMMENT "Stamping ${FW_OUTPUT_NAME}.bin for µBL and packaging ${FW_OUTPUT_NAME}.apj"
        VERBATIM
    )

    # Build µBL bootloader directly using third_party/mubl's Makefile.
    find_program(_make_prog NAMES gmake make REQUIRED)
    string(REGEX REPLACE "gcc(\\.exe)?$" "" _cross "${CMAKE_C_COMPILER}")
    set(_mubl_build "${CMAKE_BINARY_DIR}/mubl")
    set(_bl_max 0)
    if(DEFINED FW_BOOTLOADER_MAX_SIZE)
        set(_bl_max "${FW_BOOTLOADER_MAX_SIZE}")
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
        BYPRODUCTS "${CMAKE_BINARY_DIR}/${FW_BOOTLOADER_NAME}.elf"
                   "${CMAKE_BINARY_DIR}/${FW_BOOTLOADER_NAME}.bin"
                   "${CMAKE_BINARY_DIR}/${FW_BOOTLOADER_NAME}.hex"
        COMMENT "Building µBL bootloader (${FW_BOOTLOADER_NAME})"
        VERBATIM
    )

    if(FW_COMBINED_IMAGE AND _bl_max GREATER 0)
        add_custom_target(${FW_TARGET}_combined ALL
            COMMAND ${Python3_EXECUTABLE} "${MUCORE_ROOT}/tools/combine_images.py"
                    --bootloader "${CMAKE_BINARY_DIR}/${FW_BOOTLOADER_NAME}.bin"
                    --app "${_app_bin}"
                    --app-offset ${_bl_max}
                    --output "${CMAKE_BINARY_DIR}/${FW_OUTPUT_NAME}-combined.bin"
            DEPENDS bootloader ${FW_TARGET}
            BYPRODUCTS "${CMAKE_BINARY_DIR}/${FW_OUTPUT_NAME}-combined.bin"
            COMMENT "Building ${FW_OUTPUT_NAME}-combined.bin (mubl + stamped app)"
            VERBATIM
        )
    endif()
endfunction()
