# Host-side unit tests for the jrt_laser component.
#
#   cmake -S tests/host -B build
#   cmake --build build
#   ctest --test-dir build --output-on-failure
#
# Only the platform-independent core (jrt_protocol.c, jrt_laser.c) is
# built here; the ESP32 glue compiles exclusively under ESP-IDF.
cmake_minimum_required(VERSION 3.16)
project(jrt_laser_host_tests C)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
add_compile_options(-Wall -Wextra -Werror)

set(JRT_COMPONENT ${CMAKE_CURRENT_SOURCE_DIR}/../../components/jrt_laser)

add_library(jrt_core
    ${JRT_COMPONENT}/src/jrt_protocol.c
    ${JRT_COMPONENT}/src/jrt_laser.c
)
target_include_directories(jrt_core PUBLIC ${JRT_COMPONENT}/include)

add_library(unity unity/unity.c)
target_include_directories(unity PUBLIC unity)
# Unity is vendored; don't fail the build on its warnings.
target_compile_options(unity PRIVATE -Wno-error)

enable_testing()

add_executable(test_protocol test_protocol.c)
target_link_libraries(test_protocol PRIVATE jrt_core unity)
add_test(NAME protocol COMMAND test_protocol)

add_executable(test_laser test_laser.c fake_hal.c)
target_link_libraries(test_laser PRIVATE jrt_core unity)
add_test(NAME laser COMMAND test_laser)
