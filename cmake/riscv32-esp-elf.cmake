# Cross-compilation toolchain for bare-metal ESP32-C3 (RISC-V RV32IMC) targets.
# Finds the Espressif RISC-V GNU Toolchain in nearby toolchains/ or .toolchains/ directories,
# else on PATH.
set(CMAKE_SYSTEM_NAME Generic)
set(CMAKE_SYSTEM_PROCESSOR riscv32)
set(CMAKE_TRY_COMPILE_TARGET_TYPE STATIC_LIBRARY)

set(_prefix riscv32-esp-elf-)
if(NOT DEFINED MUCORE_TOOLCHAIN_DIR)
    set(_search_roots
        "${CMAKE_CURRENT_LIST_DIR}/.."
        "${CMAKE_CURRENT_LIST_DIR}/../.."
        "${CMAKE_CURRENT_LIST_DIR}/../../.."
        "${CMAKE_CURRENT_LIST_DIR}/../../../.."
    )
    foreach(_root IN LISTS _search_roots)
        if(NOT MUCORE_TOOLCHAIN_DIR)
            file(GLOB _candidates
                "${_root}/toolchains/riscv32-esp-elf-*/bin"
                "${_root}/toolchains/riscv32-esp-elf/bin"
            )
            list(SORT _candidates ORDER DESCENDING)
            if(_candidates)
                list(GET _candidates 0 MUCORE_TOOLCHAIN_DIR)
            elseif(EXISTS "${_root}/.toolchains/riscv32-esp-elf/bin/${_prefix}gcc")
                set(MUCORE_TOOLCHAIN_DIR "${_root}/.toolchains/riscv32-esp-elf/bin")
            endif()
        endif()
    endforeach()
endif()

if(MUCORE_TOOLCHAIN_DIR)
    set(_bin "${MUCORE_TOOLCHAIN_DIR}/${_prefix}")
else()
    set(_bin "${_prefix}")
endif()

set(CMAKE_C_COMPILER "${_bin}gcc")
set(CMAKE_CXX_COMPILER "${_bin}g++")
set(CMAKE_ASM_COMPILER "${_bin}gcc")
set(CMAKE_OBJCOPY "${_bin}objcopy" CACHE FILEPATH "")
set(CMAKE_OBJDUMP "${_bin}objdump" CACHE FILEPATH "")
set(CMAKE_NM "${_bin}nm" CACHE FILEPATH "")
set(CMAKE_SIZE "${_bin}size" CACHE FILEPATH "")

set(CMAKE_FIND_ROOT_PATH_MODE_PROGRAM NEVER)
set(CMAKE_FIND_ROOT_PATH_MODE_LIBRARY ONLY)
set(CMAKE_FIND_ROOT_PATH_MODE_INCLUDE ONLY)
