cmake_minimum_required(VERSION 3.22)
project(mucore VERSION 1.0.0 LANGUAGES C CXX ASM)

set(MUCORE_ROOT "${CMAKE_CURRENT_SOURCE_DIR}" CACHE PATH "Root directory of µcore" FORCE)
set(MUCORE_THIRD_PARTY "${MUCORE_ROOT}/third_party" CACHE PATH "µcore third_party directory" FORCE)
set(MUCORE_WARNINGS -Wall -Wextra -Wpedantic -Wshadow -Wconversion -Wno-sign-conversion -Wdouble-promotion
    CACHE INTERNAL "µcore strict compiler warning flags")
set(MUCORE_HOST_SANITIZERS -fsanitize=address,undefined -fno-omit-frame-pointer
    CACHE INTERNAL "µcore host sanitizer flags")

# Portable µcore runtime (scheduler, CRC-32, rings, flash store, HAL interfaces).
add_library(mucore_core STATIC
    "${MUCORE_ROOT}/src/mucore/core/crc.cpp"
    "${MUCORE_ROOT}/src/mucore/core/scheduler.cpp"
)
target_include_directories(mucore_core PUBLIC "${MUCORE_ROOT}/src")
target_compile_features(mucore_core PUBLIC cxx_std_17)
target_compile_options(mucore_core PRIVATE ${MUCORE_WARNINGS}
                       $<$<COMPILE_LANGUAGE:CXX>:-fno-exceptions>)
add_library(mucore::core ALIAS mucore_core)

# Host test platform stand-in (only compiled on non-cross host builds).
if(NOT CMAKE_CROSSCOMPILING)
    add_library(mucore_host STATIC
        "${MUCORE_ROOT}/src/mucore/chip/host/platform.cpp"
    )
    target_link_libraries(mucore_host PUBLIC mucore_core)
    target_compile_options(mucore_host PRIVATE ${MUCORE_WARNINGS} ${MUCORE_HOST_SANITIZERS}
                           $<$<COMPILE_LANGUAGE:CXX>:-fno-exceptions>)
    target_compile_options(mucore_core PRIVATE ${MUCORE_HOST_SANITIZERS})
    add_library(mucore::host ALIAS mucore_host)

    # Portable zero-heap 802.11g/n WPA2-PSK Wi-Fi stack for host testing.
    add_library(mucore_wifi STATIC
        "${MUCORE_ROOT}/src/mucore/wifi/crypto.cpp"
        "${MUCORE_ROOT}/src/mucore/wifi/frame.cpp"
        "${MUCORE_ROOT}/src/mucore/wifi/sta.cpp"
    )
    target_link_libraries(mucore_wifi PUBLIC mucore_core)
    target_compile_options(mucore_wifi PRIVATE ${MUCORE_WARNINGS} ${MUCORE_HOST_SANITIZERS}
                           $<$<COMPILE_LANGUAGE:CXX>:-fno-exceptions>)
    add_library(mucore::wifi ALIAS mucore_wifi)
endif()

include("${MUCORE_ROOT}/cmake/firmware.cmake")

# Helper for host unit test targets (with ASan/UBSan enabled).
function(mucore_add_host_test name)
    add_executable(${name} ${ARGN})
    target_compile_options(${name} PRIVATE ${MUCORE_WARNINGS} ${MUCORE_HOST_SANITIZERS}
                           $<$<COMPILE_LANGUAGE:CXX>:-fno-exceptions>)
    target_link_options(${name} PRIVATE ${MUCORE_HOST_SANITIZERS})
    target_link_libraries(${name} PRIVATE mucore::host)
    add_test(NAME ${name} COMMAND ${name})
endfunction()

# Build µcore's own host test suite when configured as top-level project.
if(CMAKE_SOURCE_DIR STREQUAL CMAKE_CURRENT_SOURCE_DIR AND NOT CMAKE_CROSSCOMPILING)
    set(CMAKE_CXX_STANDARD 17)
    set(CMAKE_CXX_STANDARD_REQUIRED ON)
    set(CMAKE_CXX_EXTENSIONS OFF)
    set(CMAKE_C_STANDARD 11)
    set(CMAKE_C_STANDARD_REQUIRED ON)
    set(CMAKE_C_EXTENSIONS OFF)
    enable_testing()
    add_subdirectory(tests)
endif()
