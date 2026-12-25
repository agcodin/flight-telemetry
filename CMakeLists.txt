cmake_minimum_required(VERSION 3.20)
project(flight_telemetry LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release)
endif()

option(FT_SANITIZE "Build with AddressSanitizer + UBSanitizer" OFF)
option(FT_LIBFUZZER "Also build the libFuzzer entry point (needs clang with libFuzzer)" OFF)

add_library(ft_warnings INTERFACE)
target_compile_options(ft_warnings INTERFACE -Wall -Wextra -Wpedantic -Wconversion -Wshadow)
if(FT_SANITIZE)
  target_compile_options(ft_warnings INTERFACE -fsanitize=address,undefined -fno-sanitize-recover=undefined -fno-omit-frame-pointer -g)
  target_link_options(ft_warnings INTERFACE -fsanitize=address,undefined)
endif()

add_library(ft_core
  src/packet.cpp
  src/parser.cpp
  src/sim.cpp
  src/estimator.cpp
  src/fsm.cpp
  src/pipeline.cpp
  src/flight.cpp)
target_include_directories(ft_core PUBLIC include)
target_link_libraries(ft_core PUBLIC ft_warnings)

add_executable(flight_sim apps/flight_sim.cpp)
target_link_libraries(flight_sim PRIVATE ft_core)

enable_testing()
add_executable(ft_tests tests/test_main.cpp tests/test_packet.cpp tests/test_parser.cpp
  tests/test_fsm.cpp tests/test_estimator.cpp tests/test_e2e.cpp)
target_link_libraries(ft_tests PRIVATE ft_core)
target_compile_definitions(ft_tests PRIVATE FT_TUNED_PARAMS_FILE="${CMAKE_SOURCE_DIR}/params/tuned.txt")
add_test(NAME unit COMMAND ft_tests)

# Parser fuzzing: random-bytes harness always; libFuzzer entry point on request.
add_executable(parser_fuzz fuzz/parser_fuzz.cpp)
target_link_libraries(parser_fuzz PRIVATE ft_core)
add_test(NAME fuzz_smoke COMMAND parser_fuzz 5000 1)
if(FT_LIBFUZZER)
  add_executable(parser_libfuzzer fuzz/parser_fuzz.cpp)
  target_compile_definitions(parser_libfuzzer PRIVATE FT_LIBFUZZER)
  target_compile_options(parser_libfuzzer PRIVATE -fsanitize=fuzzer,address,undefined)
  target_link_options(parser_libfuzzer PRIVATE -fsanitize=fuzzer,address,undefined)
  target_link_libraries(parser_libfuzzer PRIVATE ft_core)
endif()

add_subdirectory(wasm)
