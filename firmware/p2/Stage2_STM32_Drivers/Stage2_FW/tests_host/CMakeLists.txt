cmake_minimum_required(VERSION 3.21)

# Project 2 - S2-2 host tests: pure S2-2 logic (s22_logic.c, ol_ctrl.c) together with the frozen
# Stage 1 modules it reuses (meas, fault, ramp); S2 closed-loop tick (cl_ctrl.c) with the frozen
# Stage 1 converter/PI. Native compiler, same warning set as the firmware.
#   cmake -S tests_host -B <dir> -G Ninja [-DP2_ENABLE_SANITIZERS=ON] && cmake --build <dir>
#   ctest --test-dir <dir> --output-on-failure
project(P2Stage2HostTests LANGUAGES C)

if(CMAKE_CROSSCOMPILING)
  message(FATAL_ERROR "Host tests must be built with the native compiler")
endif()

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)

set(FW_DIR ${CMAKE_CURRENT_SOURCE_DIR}/..)
list(APPEND CMAKE_MODULE_PATH "${FW_DIR}/cmake")
include(P2Warnings)

set(P2_STAGE1_DIR "${FW_DIR}/../../Stage1_SW_Simulation/Stage1_SW"
    CACHE PATH "Frozen Stage 1 baseline (read-only)")

option(P2_ENABLE_SANITIZERS "AddressSanitizer + UndefinedBehaviorSanitizer" OFF)
if(P2_ENABLE_SANITIZERS)
  add_compile_options(-fsanitize=address,undefined -fno-sanitize-recover=all -fno-omit-frame-pointer)
  add_link_options(-fsanitize=address,undefined -fno-sanitize-recover=all)
endif()

add_library(s22_pure STATIC
  ${FW_DIR}/src/s2_2/s22_logic.c
  ${FW_DIR}/src/s2_2/ol_ctrl.c
  ${P2_STAGE1_DIR}/src/meas.c
  ${P2_STAGE1_DIR}/src/fault.c
  ${P2_STAGE1_DIR}/src/ramp.c
)
target_include_directories(s22_pure PUBLIC ${FW_DIR}/src ${FW_DIR}/src/s2_2 ${P2_STAGE1_DIR}/include)
p2_set_warnings(s22_pure)

add_executable(test_s22 test_s22.c)
target_include_directories(test_s22 PRIVATE ${P2_STAGE1_DIR}/tests)   # test_util.h (Stage 1)
target_link_libraries(test_s22 PRIVATE s22_pure m)
p2_set_warnings(test_s22)

# S2 closed loop: cl_ctrl.c with the frozen Stage 1 converter/PI (and meas/fault/ramp).
add_library(cl_pure STATIC
  ${FW_DIR}/src/s2_cl/cl_ctrl.c
  ${FW_DIR}/src/s2_2/s22_logic.c
  ${P2_STAGE1_DIR}/src/meas.c
  ${P2_STAGE1_DIR}/src/fault.c
  ${P2_STAGE1_DIR}/src/ramp.c
  ${P2_STAGE1_DIR}/src/pi.c
  ${P2_STAGE1_DIR}/src/converter.c
)
target_include_directories(cl_pure PUBLIC ${FW_DIR}/src ${FW_DIR}/src/s2_2 ${FW_DIR}/src/s2_cl
                           ${P2_STAGE1_DIR}/include)
p2_set_warnings(cl_pure)

add_executable(test_cl test_cl.c)
target_include_directories(test_cl PRIVATE ${P2_STAGE1_DIR}/tests)
target_link_libraries(test_cl PRIVATE cl_pure m)
p2_set_warnings(test_cl)

enable_testing()
add_test(NAME test_s22 COMMAND test_s22)
add_test(NAME test_cl COMMAND test_cl)

# =================================================================================================
# Stage 4 supervisor: s4_ctrl.c and s4_iface.c with the production cl_ctrl.c / s22_logic.c and the
# frozen Stage 1 converter, PI, ramp, fault, meas, plus the frozen Stage 1 averaged plant
# (simulation/buck_model.c, unchanged) for plant-in-the-loop checks. Compiled with
# P2_S4_PROFILE=2 only, so s4_profile.h yields the default INTEGRATION configuration.
# =================================================================================================
add_library(s4_pure STATIC
  ${FW_DIR}/src/s4/s4_ctrl.c
  ${FW_DIR}/src/s4/s4_iface.c
  ${FW_DIR}/src/s2_cl/cl_ctrl.c
  ${FW_DIR}/src/s2_2/s22_logic.c
  ${P2_STAGE1_DIR}/src/meas.c
  ${P2_STAGE1_DIR}/src/fault.c
  ${P2_STAGE1_DIR}/src/ramp.c
  ${P2_STAGE1_DIR}/src/pi.c
  ${P2_STAGE1_DIR}/src/converter.c
)
target_include_directories(s4_pure PUBLIC ${FW_DIR}/src ${FW_DIR}/src/s2_2 ${FW_DIR}/src/s2_cl
                           ${FW_DIR}/src/s4 ${P2_STAGE1_DIR}/include)
p2_set_warnings(s4_pure)

# Frozen Stage 1 plant (double precision, PC only), compiled unchanged with its own warning set.
add_library(s4_plant STATIC ${P2_STAGE1_DIR}/simulation/buck_model.c)
target_include_directories(s4_plant PUBLIC ${P2_STAGE1_DIR}/simulation ${P2_STAGE1_DIR}/include)
p2_set_warnings(s4_plant)

add_executable(test_s4 test_s4.c)
target_include_directories(test_s4 PRIVATE ${P2_STAGE1_DIR}/tests)
target_compile_definitions(test_s4 PRIVATE P2_S4_PROFILE=2)
target_link_libraries(test_s4 PRIVATE s4_pure s4_plant m)
p2_set_warnings(test_s4)
add_test(NAME test_s4 COMMAND test_s4)

# Build-profile guards (s4_profile.h): forbidden combinations must not compile.
set(P2_S4_GUARD_INC -I${FW_DIR}/src -I${FW_DIR}/src/s4 -I${P2_STAGE1_DIR}/include)
set(P2_S4_GUARD_SRC ${CMAKE_CURRENT_SOURCE_DIR}/s4_profile_guard.c)
function(p2_s4_guard name will_fail)
  add_test(NAME ${name} COMMAND ${CMAKE_C_COMPILER} -std=c11 -Werror -fsyntax-only
           ${P2_S4_GUARD_INC} ${ARGN} ${P2_S4_GUARD_SRC})
  set_tests_properties(${name} PROPERTIES WILL_FAIL ${will_fail})
endfunction()
p2_s4_guard(s4_guard_ok_integration FALSE -DP2_S4_PROFILE=2)
p2_s4_guard(s4_guard_ok_integration_power FALSE -DP2_S4_PROFILE=2 -DP2_S4_ENABLE_OL=1 -DP2_S4_ENABLE_CL=1)
p2_s4_guard(s4_guard_ok_bench FALSE -DP2_S4_PROFILE=1)
p2_s4_guard(s4_guard_fail_no_profile TRUE)
p2_s4_guard(s4_guard_fail_bad_profile TRUE -DP2_S4_PROFILE=3)
p2_s4_guard(s4_guard_fail_integration_bench_pwm TRUE -DP2_S4_PROFILE=2 -DP2_S4_ENABLE_BENCH_PWM=1)
p2_s4_guard(s4_guard_fail_duty_without_8v TRUE -DP2_S4_PROFILE=2 -DP2_S4_ENABLE_OL=1 -DP2_S4_OL_DUTY_MAX_X1E4=6000)
p2_s4_guard(s4_guard_fail_duty_above_limit TRUE -DP2_S4_PROFILE=1 -DP2_S4_ENABLE_8V=1 -DP2_S4_OL_DUTY_MAX_X1E4=8001)
