cmake_minimum_required(VERSION 3.21)

# Project 2 - STM32G474RE digital asynchronous buck converter, Stage 1 (PC software and simulation).
# Hardware-independent control library (pure C11, float32) + host unit tests.
project(P2Stage1 VERSION 0.1.0 LANGUAGES C)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

list(APPEND CMAKE_MODULE_PATH "${CMAKE_CURRENT_SOURCE_DIR}/cmake")
include(P2Warnings)

option(P2_ENABLE_SANITIZERS "Build host targets with AddressSanitizer + UndefinedBehaviorSanitizer" OFF)
option(P2_BUILD_TESTS "Build host unit tests" ON)

if(CMAKE_CROSSCOMPILING)
  set(P2_BUILD_TESTS OFF)
  if(P2_ENABLE_SANITIZERS)
    message(FATAL_ERROR "Sanitizers are host-only")
  endif()
endif()

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Debug CACHE STRING "Build type" FORCE)
endif()

if(P2_ENABLE_SANITIZERS)
  add_compile_options(-fsanitize=address,undefined -fno-sanitize-recover=all -fno-omit-frame-pointer)
  add_link_options(-fsanitize=address,undefined -fno-sanitize-recover=all)
endif()

# ---------------------------------------------------------------------------------------------
# Hardware-independent control library (pure C11, float32). Built identically for host and MCU.
# ---------------------------------------------------------------------------------------------
add_library(p2_control STATIC
  src/pi.c
  src/ramp.c
  src/meas.c
  src/fault.c
  src/converter.c
)
target_include_directories(p2_control PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
p2_set_warnings(p2_control)

if(CMAKE_CROSSCOMPILING)
  # Portability gate: the archive must not reference soft-double helpers or any libc/libm symbol.
  add_custom_command(TARGET p2_control POST_BUILD
    COMMAND ${CMAKE_COMMAND} -DNM=${P2_ARM_NM} -DLIB=$<TARGET_FILE:p2_control>
            -P ${CMAKE_CURRENT_SOURCE_DIR}/cmake/check_no_double.cmake
    COMMAND ${P2_ARM_SIZE} -t $<TARGET_FILE:p2_control>
    VERBATIM)
endif()

# ---------------------------------------------------------------------------------------------
# PC-only plant simulation (double precision). Never part of p2_control, never cross-compiled.
# ---------------------------------------------------------------------------------------------
if(NOT CMAKE_CROSSCOMPILING)
  add_library(p2_sim STATIC
    simulation/buck_model.c
    simulation/sim_hw.c
    simulation/sim_loop.c
  )
  target_include_directories(p2_sim PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/simulation)
  # p2_control: config.h, and meas_from_adc() for the ADC emulation (public API only)
  target_link_libraries(p2_sim PUBLIC p2_control m)
  p2_set_warnings(p2_sim)

  # S1-9 closed-loop scenario executable (CSV traces + summary)
  add_executable(p2_sim_main simulation/sim_main.c)
  target_link_libraries(p2_sim_main PRIVATE p2_sim)
  p2_set_warnings(p2_sim_main)
endif()

if(P2_BUILD_TESTS)
  enable_testing()
  add_subdirectory(tests)
endif()

message(STATUS "P2: build type=${CMAKE_BUILD_TYPE} cross=${CMAKE_CROSSCOMPILING} sanitizers=${P2_ENABLE_SANITIZERS} tests=${P2_BUILD_TESTS}")
