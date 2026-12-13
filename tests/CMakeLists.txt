mucore_add_host_test(test_scheduler test_scheduler.cpp)
mucore_add_host_test(test_spsc_ring test_spsc_ring.cpp)
mucore_add_host_test(test_crc_and_flash_store test_crc_and_flash_store.cpp)
mucore_add_host_test(test_can_timing_and_errors test_can_timing_and_errors.cpp)
mucore_add_host_test(test_host_platform test_host_platform.cpp)
mucore_add_host_test(test_esp32c3_twai_codec test_esp32c3_twai_codec.cpp)
mucore_add_host_test(test_wifi_crypto_and_frames test_wifi_crypto_and_frames.cpp)
target_link_libraries(test_wifi_crypto_and_frames PRIVATE mucore::wifi)
mucore_add_host_test(test_wifi_sta test_wifi_sta.cpp)
target_link_libraries(test_wifi_sta PRIVATE mucore::wifi)

# The SG2002 DDR reader (src/mucore/mubl/sg2002.hpp) against µBL's app/mubl_sg2002.h: from
# third_party/mubl, or the checkout MUCORE_MUBL_DIR names.  Left out while neither has the DDR
# record.
set(_mubl_app_dir "${CMAKE_CURRENT_SOURCE_DIR}/../third_party/mubl/app")
if(MUCORE_MUBL_DIR)
    set(_mubl_app_dir "${MUCORE_MUBL_DIR}/app")
endif()
set(_sg2002_park_h "${_mubl_app_dir}/mubl_sg2002.h")
if(EXISTS "${_sg2002_park_h}")
    file(STRINGS "${_sg2002_park_h}" _sg2002_ddr_record REGEX "ddr_ticks")
endif()
if(_sg2002_ddr_record)
    mucore_add_host_test(test_sg2002_park test_sg2002_park.cpp)
    target_include_directories(test_sg2002_park PRIVATE "${_mubl_app_dir}")
else()
    message(STATUS "test_sg2002_park left out: no µBL with the SG2002 DDR record (MUCORE_MUBL_DIR)")
endif()

# The SG2002 TPU driver (src/mucore/chip/sg2002/tpu): its command words, batch bookkeeping and
# job sequencing against a scripted register model.
set(_sg2002_tpu_dir "${CMAKE_CURRENT_SOURCE_DIR}/../src/mucore/chip/sg2002/tpu")
foreach(_part batch transfer compute runtime)
    mucore_add_host_test(test_sg2002_tpu_${_part} tpu/${_part}_test.c
        "${_sg2002_tpu_dir}/batch.c" "${_sg2002_tpu_dir}/transfer.c"
        "${_sg2002_tpu_dir}/compute.c" "${_sg2002_tpu_dir}/runtime.c")
    target_include_directories(test_sg2002_tpu_${_part} PRIVATE "${_sg2002_tpu_dir}")
endforeach()

find_package(Python3 COMPONENTS Interpreter REQUIRED)
get_filename_component(_cmake_bin_dir "${CMAKE_COMMAND}" DIRECTORY)

add_test(
    NAME test_tools
    COMMAND ${Python3_EXECUTABLE} "${CMAKE_CURRENT_SOURCE_DIR}/test_tools.py"
)

add_test(
    NAME test_mucore_cli
    COMMAND ${Python3_EXECUTABLE} "${CMAKE_CURRENT_SOURCE_DIR}/test_mucore_cli.py"
)
set_tests_properties(test_mucore_cli PROPERTIES
    ENVIRONMENT "PATH=${_cmake_bin_dir}:$ENV{PATH}"
)

option(MUCORE_RUN_QEMU_TESTS "Run bare-metal Cortex-M QEMU verification via ctest" ON)
if(MUCORE_RUN_QEMU_TESTS)
    add_test(
        NAME test_qemu_cortex_m23
        COMMAND ${Python3_EXECUTABLE} "${CMAKE_CURRENT_SOURCE_DIR}/qemu/run_qemu.py" --m23
    )
    add_test(
        NAME test_qemu_cortex_m4
        COMMAND ${Python3_EXECUTABLE} "${CMAKE_CURRENT_SOURCE_DIR}/qemu/run_qemu.py"
    )
endif()

option(MUCORE_RUN_ESP32C3_BUILD_TESTS "Run bare-metal ESP32-C3 cross-compilation tests via ctest" ON)
if(MUCORE_RUN_ESP32C3_BUILD_TESTS)
    add_test(
        NAME test_esp32c3_xiao_build
        COMMAND ${Python3_EXECUTABLE} "${CMAKE_CURRENT_SOURCE_DIR}/run_esp32c3_build.py"
    )
    set_tests_properties(test_esp32c3_xiao_build PROPERTIES
        ENVIRONMENT "PATH=${_cmake_bin_dir}:$ENV{PATH}"
    )
endif()

# Needs an RV64-capable RISC-V GCC and a µBL with the SG2002 port: third_party/mubl, or the
# checkout MUCORE_MUBL_DIR names (passed through).  Skips without them.
option(MUCORE_RUN_SG2002_BUILD_TESTS "Run bare-metal SG2002 (LicheeRV Nano) cross-compilation tests via ctest" ON)
if(MUCORE_RUN_SG2002_BUILD_TESTS)
    add_test(
        NAME test_sg2002_licheervnano_build
        COMMAND ${Python3_EXECUTABLE} "${CMAKE_CURRENT_SOURCE_DIR}/run_sg2002_build.py"
    )
    set(_sg2002_test_env "PATH=${_cmake_bin_dir}:$ENV{PATH}")
    if(MUCORE_MUBL_DIR)
        list(APPEND _sg2002_test_env "MUCORE_MUBL_DIR=${MUCORE_MUBL_DIR}")
    endif()
    set_tests_properties(test_sg2002_licheervnano_build PROPERTIES
        ENVIRONMENT "${_sg2002_test_env}"
    )
endif()
