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
  src/parser.cpp)
target_include_directories(ft_core PUBLIC include)
target_link_libraries(ft_core PUBLIC ft_warnings)

enable_testing()
add_executable(ft_tests tests/test_main.cpp tests/test_packet.cpp tests/test_parser.cpp)
target_link_libraries(ft_tests PRIVATE ft_core)
add_test(NAME unit COMMAND ft_tests)
