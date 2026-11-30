# CMakeLists.txt -- AeroVerify, Tier 1 Step 3
#
# Builds one test executable, aeroverify_tests, from the
# firmware sources, the vendored Unity sources and the
# test sources. No FetchContent, no internet dependency:
# Unity v2.7.0 must already be vendored at
# tests/unity/src/unity.c / unity.h / unity_internals.h
# (the user installs it separately; it is not in this zip).
#
# Layout expected at the project root:
#   firmware-c/altitude_hold.c, firmware-c/protocol.c
#   tests/unity/src/unity.c
#   tests/test_runner.c, tests/test_altitude_hold.c,
#   tests/test_protocol.c
#
# Build and run (WSL / any machine with CMake + GCC 14):
#   cmake -S . -B build
#   cmake --build build
#   ctest --test-dir build --output-on-failure

cmake_minimum_required(VERSION 3.20)

project(aerovverify_tests C)

set(CMAKE_C_STANDARD 99)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)

add_executable(aeroverify_tests
    firmware-c/altitude_hold.c
    firmware-c/protocol.c
    tests/unity/src/unity.c
    tests/test_runner.c
    tests/test_altitude_hold.c
    tests/test_protocol.c
)

target_include_directories(aeroverify_tests PRIVATE
    firmware-c
    tests/unity/src
)

target_compile_options(aeroverify_tests PRIVATE
    -std=c99
    -pedantic
    -Wall
    -Wextra
    -Werror
)

enable_testing()

add_test(NAME aeroverify_tests COMMAND aeroverify_tests)
