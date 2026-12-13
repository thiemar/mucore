# Cross-compilation toolchain for bare-metal RISC-V RV64 targets (Sophgo SG2002 C906).
# Searches PATH and nearby toolchains/ directories for riscv64-unknown-elf-, riscv-none-elf-,
# or riscv32-esp-elf- (which also generates RV64 code; RV64 targets set MUCORE_CHIP_NOSTDLIB
# and link no target C libraries).
set(CMAKE_SYSTEM_NAME Generic)
set(CMAKE_SYSTEM_PROCESSOR riscv64)
set(CMAKE_TRY_COMPILE_TARGET_TYPE STATIC_LIBRARY)

if(NOT DEFINED MUCORE_TOOLCHAIN_DIR)
    set(_search_roots
        "${CMAKE_CURRENT_LIST_DIR}/.."
        "${CMAKE_CURRENT_LIST_DIR}/../.."
        "${CMAKE_CURRENT_LIST_DIR}/../../.."
        "${CMAKE_CURRENT_LIST_DIR}/../../../.."
    )
    foreach(_prefix riscv64-unknown-elf- riscv-none-elf- riscv32-esp-elf-)
        if(NOT MUCORE_TOOLCHAIN_DIR)
            find_program(_found_gcc "${_prefix}gcc")
            if(_found_gcc)
                get_filename_component(MUCORE_TOOLCHAIN_DIR "${_found_gcc}" DIRECTORY)
                set(MUCORE_TOOLCHAIN_PREFIX "${_prefix}")
            endif()
            unset(_found_gcc CACHE)
        endif()
        foreach(_root IN LISTS _search_roots)
            if(NOT MUCORE_TOOLCHAIN_DIR)
                file(GLOB _candidates "${_root}/toolchains/*/bin/${_prefix}gcc"
                     "${_root}/.toolchains/*/bin/${_prefix}gcc")
                list(SORT _candidates ORDER DESCENDING)
                if(_candidates)
                    list(GET _candidates 0 _gcc)
                    get_filename_component(MUCORE_TOOLCHAIN_DIR "${_gcc}" DIRECTORY)
                    set(MUCORE_TOOLCHAIN_PREFIX "${_prefix}")
                endif()
            endif()
        endforeach()
    endforeach()
endif()
if(NOT MUCORE_TOOLCHAIN_PREFIX)
    set(MUCORE_TOOLCHAIN_PREFIX riscv64-unknown-elf-)
endif()

if(MUCORE_TOOLCHAIN_DIR)
    set(_bin "${MUCORE_TOOLCHAIN_DIR}/${MUCORE_TOOLCHAIN_PREFIX}")
else()
    set(_bin "${MUCORE_TOOLCHAIN_PREFIX}")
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
