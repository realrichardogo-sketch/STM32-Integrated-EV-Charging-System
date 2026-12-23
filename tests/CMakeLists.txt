cmake_minimum_required(VERSION 3.21)
# Project 3 host tests and SIL (native gcc). Nothing here touches hardware.
#   test_p3_unit     adapter / encoding / event log / freeze frame / persistence record (fake converter)
#   test_p3_session  SIL: real p3_app + Project 1 charger + Project 1 VEHICLE node + real Project 2
#                    supervisor and Stage 1 plant (simulated converter)
#   p3_sil           lockstep SIL process driven by the Python vehicle simulator (stdin / stdout)
project(P3HostTests LANGUAGES C)

if(CMAKE_CROSSCOMPILING)
  message(FATAL_ERROR "host tests: native compiler only")
endif()
option(P3_SANITIZE "AddressSanitizer + UBSan" OFF)
if(P3_SANITIZE)
  add_compile_options(-fsanitize=address,undefined -fno-sanitize-recover=all -fno-omit-frame-pointer)
  add_link_options(-fsanitize=address,undefined -fno-sanitize-recover=all)
endif()

get_filename_component(ROOT ${CMAKE_CURRENT_SOURCE_DIR}/.. REALPATH)
set(P1C   ${ROOT}/firmware/p1/Project1_SharedCore)
set(P1R   ${ROOT}/tests/p1_regression)
set(P2FW  ${ROOT}/firmware/p2/Stage2_STM32_Drivers/Stage2_FW)
set(P2S1  ${ROOT}/firmware/p2/Stage1_SW_Simulation/Stage1_SW)
set(INTEG ${ROOT}/firmware/integration)
list(APPEND CMAKE_MODULE_PATH ${P2FW}/cmake)
include(P2Warnings)

# Project 1 protocol core + integration loop + fake HAL (unchanged sources)
add_library(h_p1 STATIC
  ${P1C}/common/gbt_types.c
  ${P1C}/protocol/gbt_ring.c ${P1C}/protocol/gbt_outbox.c ${P1C}/protocol/gbt_timer.c
  ${P1C}/protocol/gbt_id.c ${P1C}/protocol/gbt_codec.c ${P1C}/protocol/gbt_bits.c
  ${P1C}/protocol/gbt_codec_ext.c ${P1C}/protocol/gbt_tp.c ${P1C}/protocol/gbt_safety.c
  ${P1C}/protocol/gbt_charger_sm.c ${P1C}/protocol/gbt_vehicle_sm.c ${P1C}/protocol/gbt_node.c
  ${P1C}/app/gbt_integration.c
  ${P1R}/tests/support/fake_hal.c)
target_include_directories(h_p1 PUBLIC ${P1C} ${P1R})
target_compile_options(h_p1 PRIVATE -std=c99 -Wall -Wextra -Wconversion -Werror)

# Project 2 supervisor + frozen Stage 1 + averaged plant (unchanged sources)
add_library(h_p2 STATIC
  ${P2FW}/src/s4/s4_ctrl.c ${P2FW}/src/s4/s4_iface.c ${P2FW}/src/s2_cl/cl_ctrl.c ${P2FW}/src/s2_2/s22_logic.c
  ${P2S1}/src/meas.c ${P2S1}/src/fault.c ${P2S1}/src/ramp.c ${P2S1}/src/pi.c ${P2S1}/src/converter.c
  ${P2S1}/simulation/buck_model.c)
target_include_directories(h_p2 PUBLIC ${P2FW}/src ${P2FW}/src/s2_2 ${P2FW}/src/s2_cl ${P2FW}/src/s4
                           ${P2S1}/include ${P2S1}/simulation)
target_compile_definitions(h_p2 PUBLIC P2_S4_PROFILE=2 P2_S4_ENABLE_OL=0 P2_S4_ENABLE_CL=1
                           P2_S4_ENABLE_8V=0 P2_S4_ENABLE_BENCH_PWM=0 P2_S4_OL_DUTY_MAX_X1E4=4500)
set_target_properties(h_p2 PROPERTIES C_STANDARD 11)
p2_set_warnings(h_p2)

# Project 3 portable modules (same files as the firmware) + simulated converter rig
add_library(h_p3 STATIC
  ${INTEG}/output_p2.c ${INTEG}/p3_app.c ${INTEG}/p3_diag.c ${INTEG}/p3_evlog.c ${INTEG}/p3_meas.c
  ${CMAKE_CURRENT_SOURCE_DIR}/sil/p3_simconv.c ${CMAKE_CURRENT_SOURCE_DIR}/sil/p3_rig.c)
target_include_directories(h_p3 PUBLIC ${INTEG} ${CMAKE_CURRENT_SOURCE_DIR}/sil)
target_include_directories(h_p3 SYSTEM PUBLIC ${P1C} ${P1R})
target_link_libraries(h_p3 PUBLIC h_p2 h_p1 m)
set_target_properties(h_p3 PROPERTIES C_STANDARD 11)
p2_set_warnings(h_p3)
target_compile_definitions(h_p3 PUBLIC P3_ENABLE_5V=0 P3_ENABLE_8V=0)

enable_testing()
foreach(t test_p3_unit test_p3_session)
  add_executable(${t} p3_host/${t}.c)
  target_link_libraries(${t} PRIVATE h_p3)
  set_target_properties(${t} PROPERTIES C_STANDARD 11)
  target_compile_options(${t} PRIVATE -Wall -Wextra -Werror)
  add_test(NAME ${t} COMMAND ${t})
endforeach()
# F103 B vehicle scenario logic (same file as the F103 B firmware) + compatibility test
add_library(h_f103b STATIC ${ROOT}/firmware/f103b/p3v_scenario.c ${P1C}/app/battery_model.c)
target_include_directories(h_f103b PUBLIC ${ROOT}/firmware/f103b ${INTEG})
target_include_directories(h_f103b SYSTEM PUBLIC ${P1C})
set_target_properties(h_f103b PROPERTIES C_STANDARD 11)
target_compile_options(h_f103b PRIVATE -Wall -Wextra -Wconversion -Werror)
add_executable(test_p3_f103b_compat p3_host/test_p3_f103b_compat.c)
target_link_libraries(test_p3_f103b_compat PRIVATE h_f103b h_p3)
set_target_properties(test_p3_f103b_compat PROPERTIES C_STANDARD 11)
target_compile_options(test_p3_f103b_compat PRIVATE -Wall -Wextra -Werror)
add_test(NAME test_p3_f103b_compat COMMAND test_p3_f103b_compat)

add_executable(p3_sil sil/p3_sil.c)
target_link_libraries(p3_sil PRIVATE h_p3)
set_target_properties(p3_sil PROPERTIES C_STANDARD 11)
target_compile_options(p3_sil PRIVATE -Wall -Wextra -Werror)
