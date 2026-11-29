mucore_add_host_test(test_scheduler test_scheduler.cpp)
mucore_add_host_test(test_spsc_ring test_spsc_ring.cpp)
mucore_add_host_test(test_crc_and_flash_store test_crc_and_flash_store.cpp)
mucore_add_host_test(test_can_timing_and_errors test_can_timing_and_errors.cpp)

find_package(Python3 COMPONENTS Interpreter REQUIRED)
get_filename_component(_cmake_bin_dir "${CMAKE_COMMAND}" DIRECTORY)
add_test(
    NAME test_mucore_cli
    COMMAND ${Python3_EXECUTABLE} "${CMAKE_CURRENT_SOURCE_DIR}/test_mucore_cli.py"
)
set_tests_properties(test_mucore_cli PROPERTIES
    ENVIRONMENT "PATH=${_cmake_bin_dir}:$ENV{PATH}"
)
