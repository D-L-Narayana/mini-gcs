cmake_minimum_required(VERSION 3.16)
project(telemetry_engine VERSION 1.0.0 LANGUAGES CXX
        DESCRIPTION "Multithreaded MAVLink telemetry engine in C++17")

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# Is this the top-level project, or are we being consumed via add_subdirectory / FetchContent?
if(CMAKE_SOURCE_DIR STREQUAL CMAKE_CURRENT_SOURCE_DIR)
  set(TE_IS_TOP_LEVEL ON)
else()
  set(TE_IS_TOP_LEVEL OFF)
endif()

option(TE_BUILD_TESTS "Build unit tests" ${TE_IS_TOP_LEVEL})
option(TE_BUILD_BENCH "Build benchmarks" ${TE_IS_TOP_LEVEL})
option(TE_BUILD_EXAMPLES "Build example programs" ${TE_IS_TOP_LEVEL})
option(TE_BUILD_XVAL "Build cross-validation tests against the reference MAVLink C library (fetched from GitHub)" OFF)
set(TE_SANITIZE "" CACHE STRING "Sanitizer to enable: address, thread or undefined (address also enables undefined)")

if(TE_IS_TOP_LEVEL AND NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "" FORCE)
endif()

find_package(Threads)

add_library(telemetry_engine STATIC
  src/msg_table.cpp
  src/pipeline.cpp
  src/vehicle_state.cpp
  src/tlog.cpp
  src/geo.cpp
  src/timeseries.cpp
  src/sim_vehicle.cpp
)
add_library(te::telemetry_engine ALIAS telemetry_engine)
target_include_directories(telemetry_engine PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_compile_features(telemetry_engine PUBLIC cxx_std_17)
if(Threads_FOUND)
  target_link_libraries(telemetry_engine PUBLIC Threads::Threads)
endif()

if(MSVC)
  target_compile_options(telemetry_engine PRIVATE /W4 /permissive-)
  target_compile_definitions(telemetry_engine PUBLIC _CRT_SECURE_NO_WARNINGS NOMINMAX)
else()
  target_compile_options(telemetry_engine PRIVATE -Wall -Wextra -Wpedantic -Wshadow -Wconversion -Wno-sign-conversion)
endif()

if(TE_SANITIZE AND NOT MSVC)
  if(TE_SANITIZE STREQUAL "address")
    set(TE_SAN_FLAGS -fsanitize=address,undefined -fno-omit-frame-pointer -fno-sanitize-recover=undefined)
  elseif(TE_SANITIZE STREQUAL "thread")
    set(TE_SAN_FLAGS -fsanitize=thread -fno-omit-frame-pointer)
  elseif(TE_SANITIZE STREQUAL "undefined")
    set(TE_SAN_FLAGS -fsanitize=undefined -fno-omit-frame-pointer -fno-sanitize-recover=undefined)
  else()
    message(FATAL_ERROR "Unknown TE_SANITIZE value: ${TE_SANITIZE}")
  endif()
  target_compile_options(telemetry_engine PUBLIC ${TE_SAN_FLAGS})
  target_link_options(telemetry_engine PUBLIC ${TE_SAN_FLAGS})
endif()

# Reference implementation, used only to cross-check ours (tests) and as a benchmark baseline.
# It is never linked into the library. Pinned to the revision generated from the same XML
# definitions as third_party/mavlink-xml so the complete CRC table can be compared.
if(TE_BUILD_XVAL AND NOT MAVLINK_C_LIBRARY_DIR)
  include(FetchContent)
  FetchContent_Declare(mavlink_c_library_v2
    URL https://github.com/mavlink/c_library_v2/archive/17d42c31e8ca30a9e6dd85a8393953878f414bf3.tar.gz)
  FetchContent_MakeAvailable(mavlink_c_library_v2)  # header-only, no CMakeLists: just downloads
  set(MAVLINK_C_LIBRARY_DIR ${mavlink_c_library_v2_SOURCE_DIR})
endif()

if(TE_BUILD_TESTS)
  enable_testing()
  add_subdirectory(tests)
endif()
if(TE_BUILD_BENCH)
  add_subdirectory(bench)
endif()
if(TE_BUILD_EXAMPLES)
  add_subdirectory(examples)
endif()
