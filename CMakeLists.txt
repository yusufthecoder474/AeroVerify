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
#
# Coverage (Tier 1 Step 5, GCC 14 only, firmware files only):
#   python3 tools/coverage.py
# which configures build-coverage with
# -DAEROVERIFY_ENABLE_COVERAGE=ON. The option below is OFF
# by default, so a normal build is unchanged.

cmake_minimum_required(VERSION 3.20)

project(aerovverify_tests C)

option(AEROVERIFY_ENABLE_COVERAGE
       "Enable GCC firmware coverage instrumentation"
       OFF)

if(AEROVERIFY_ENABLE_COVERAGE)
    if(NOT CMAKE_C_COMPILER_ID STREQUAL "GNU")
        message(FATAL_ERROR
            "AEROVERIFY_ENABLE_COVERAGE requires GNU GCC, "
            "but the C compiler is ${CMAKE_C_COMPILER_ID}.")
    endif()
    if(CMAKE_C_COMPILER_VERSION VERSION_LESS "14")
        message(FATAL_ERROR
            "AEROVERIFY_ENABLE_COVERAGE requires GCC 14 or newer, "
            "but the compiler is GCC ${CMAKE_C_COMPILER_VERSION}.")
    endif()
endif()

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

# Coverage instrumentation, firmware files ONLY, and only
# when the option is ON. Source-specific compile options,
# never global flags: Unity and the test sources are not
# instrumented, so their lines never enter the totals.
# --coverage adds the profiling instrumentation and the
# .gcno/.gcda files; -fcondition-coverage (GCC 14+) adds
# the condition data gcov reports as masking MC/DC.
if(AEROVERIFY_ENABLE_COVERAGE)
    set_source_files_properties(
        firmware-c/altitude_hold.c
        firmware-c/protocol.c
        PROPERTIES COMPILE_OPTIONS "--coverage;-fcondition-coverage"
    )
    target_link_options(aeroverify_tests PRIVATE --coverage)
endif()

enable_testing()

add_test(NAME aeroverify_tests COMMAND aeroverify_tests)
