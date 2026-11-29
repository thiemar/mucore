# Cross-compilation toolchain for bare-metal ARM Cortex-M targets.
# Finds the Arm GNU Toolchain in nearby toolchains/ or .toolchains/ directories, else on PATH.
set(CMAKE_SYSTEM_NAME Generic)
set(CMAKE_SYSTEM_PROCESSOR arm)
set(CMAKE_TRY_COMPILE_TARGET_TYPE STATIC_LIBRARY)

set(_prefix arm-none-eabi-)
if(NOT DEFINED MUCORE_TOOLCHAIN_DIR)
    # Search upward from the calling project or mucore for toolchains/arm-gnu-toolchain-*/bin.
    set(_search_roots
        "${CMAKE_CURRENT_LIST_DIR}/.."
        "${CMAKE_CURRENT_LIST_DIR}/../.."
        "${CMAKE_CURRENT_LIST_DIR}/../../.."
        "${CMAKE_CURRENT_LIST_DIR}/../../../.."
    )
    foreach(_root IN LISTS _search_roots)
        if(NOT MUCORE_TOOLCHAIN_DIR)
            file(GLOB _candidates "${_root}/toolchains/arm-gnu-toolchain-*-arm-none-eabi/bin")
            list(SORT _candidates ORDER DESCENDING)
            if(_candidates)
                list(GET _candidates 0 MUCORE_TOOLCHAIN_DIR)
            elseif(EXISTS "${_root}/.toolchains/arm-none-eabi/bin/${_prefix}gcc")
                set(MUCORE_TOOLCHAIN_DIR "${_root}/.toolchains/arm-none-eabi/bin")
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
