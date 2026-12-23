cmake_minimum_required(VERSION 3.21)

# S5-03C DIAGNOSTIC BUILD - CCM SRAM execution of the control-ISR call tree, corrected memory map.
# Same as diag/s5_ccm (S5-03, kept unchanged as HardFault evidence) except: linker script RAM =
# 96 KB (SRAM1+SRAM2), initial MSP 0x20018000 outside the CCM alias, non-overlap assertions, new
# image id, MSP guard in the loader, and an extra post-link memory-map check.
#
# Separate CMake project; nothing in Stage2_FW/ is modified. It includes the unchanged Stage2_FW
# project as a subdirectory (so the release targets, the frozen Stage 1 library and the generated
# vector file are built exactly as there), and adds ONE extra target:
#
#   p2_s4_integration_ccm_diag_c_fw = p2_s4_integration_fw (same sources, same defines, same flags)
#                                    + diag/s5_ccm_c/s5_ccm_text_c.c (CCM load, constructor)
#                                    + linker script diag/s5_ccm_c/p2_s4_ccm_text_c.ld
#
# The baseline p2_s4_integration_fw is built by the same configure in <build>/fw/ and is used to
# prove that the release image is reproduced byte-for-byte (HEX/BIN) from the unchanged sources.
#
# Configure (from Stage2_FW):
#   cmake -S diag/s5_ccm_c -B build/s5-ccm-c-diag-release -G Ninja \
#     -DCMAKE_TOOLCHAIN_FILE=$PWD/cmake/arm-none-eabi-stm32g474.cmake \
#     -DCMAKE_BUILD_TYPE=RelWithDebInfo \
#     -DP2_S4_ENABLE_OL=ON -DP2_S4_ENABLE_CL=ON -DP2_S4_ENABLE_8V=ON
project(P2S5CcmDiagC LANGUAGES C ASM)

get_filename_component(P2_FW_DIR ${CMAKE_CURRENT_SOURCE_DIR}/../.. REALPATH)
add_subdirectory(${P2_FW_DIR} fw)
find_program(P2_ARM_OBJDUMP arm-none-eabi-objdump REQUIRED)

# Language settings of Stage2_FW/CMakeLists.txt are directory-scoped: repeat them here, so the
# shared sources compile with the identical command line (-std=c11) in the diagnostic target.
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

foreach(opt P2_S4_ENABLE_OL P2_S4_ENABLE_CL P2_S4_ENABLE_8V)
  if(${opt})
    set(${opt}_V 1)
  else()
    set(${opt}_V 0)
  endif()
endforeach()

set(P2_S5_LD ${CMAKE_CURRENT_SOURCE_DIR}/p2_s4_ccm_text_c.ld)
set(P2_S5_NAME p2_s4_integration_ccm_diag_c_fw)

# Same source list as P2_S4_SOURCES in Stage2_FW/CMakeLists.txt, plus the CCM loader.
add_executable(${P2_S5_NAME}
  ${P2_FW_DIR}/src/s4/main_s4.c
  ${P2_FW_DIR}/src/s4/s4_ctrl.c
  ${P2_FW_DIR}/src/s4/s4_iface.c
  ${P2_FW_DIR}/src/s4/s4_system.c
  ${P2_FW_DIR}/src/s2_cl/cl_ctrl.c
  ${P2_FW_DIR}/src/s2_2/s22_analog.c
  ${P2_FW_DIR}/src/s2_2/s22_pwm.c
  ${P2_FW_DIR}/src/s2_2/s22_time.c
  ${P2_FW_DIR}/src/s2_2/s22_logic.c
  ${P2_FW_DIR}/src/clock.c
  ${CMAKE_CURRENT_BINARY_DIR}/fw/s22_vectors.c
  ${CMAKE_CURRENT_SOURCE_DIR}/s5_ccm_text_c.c
)
# Source properties are directory-scoped: repeat the release setting for main_s4.c here.
set_source_files_properties(${P2_FW_DIR}/src/s4/main_s4.c PROPERTIES COMPILE_OPTIONS -fno-toplevel-reorder)
target_include_directories(${P2_S5_NAME} PRIVATE
  ${P2_FW_DIR}/src ${P2_FW_DIR}/src/s2_2 ${P2_FW_DIR}/src/s2_cl ${P2_FW_DIR}/src/s4)
target_compile_definitions(${P2_S5_NAME} PRIVATE
  P2_S4_PROFILE=2 P2_S4_ENABLE_OL=${P2_S4_ENABLE_OL_V} P2_S4_ENABLE_CL=${P2_S4_ENABLE_CL_V}
  P2_S4_ENABLE_8V=${P2_S4_ENABLE_8V_V} P2_S4_ENABLE_BENCH_PWM=0
  P2_S4_OL_DUTY_MAX_X1E4=${P2_S4_OL_DUTY_MAX_X1E4})
target_link_libraries(${P2_S5_NAME} PRIVATE p2_stage1_cl st_device_s4)
p2_set_warnings(${P2_S5_NAME})
set_target_properties(${P2_S5_NAME} PROPERTIES SUFFIX ".elf" LINK_DEPENDS ${P2_S5_LD})
target_link_options(${P2_S5_NAME} PRIVATE
  -T${P2_S5_LD}
  -Wl,-Map=$<TARGET_FILE_DIR:${P2_S5_NAME}>/${P2_S5_NAME}.map
  -Wl,--print-memory-usage
)
add_custom_command(TARGET ${P2_S5_NAME} POST_BUILD
  COMMAND ${P2_ARM_OBJCOPY} -O ihex $<TARGET_FILE:${P2_S5_NAME}> $<TARGET_FILE_DIR:${P2_S5_NAME}>/${P2_S5_NAME}.hex
  COMMAND ${P2_ARM_OBJCOPY} -O binary $<TARGET_FILE:${P2_S5_NAME}> $<TARGET_FILE_DIR:${P2_S5_NAME}>/${P2_S5_NAME}.bin
  COMMAND ${P2_ARM_SIZE} -A $<TARGET_FILE:${P2_S5_NAME}>
  # Unchanged Stage 4 debugger-interface guard (fixed SRAM addresses, SystemInit, build id).
  COMMAND ${CMAKE_COMMAND} -DNM=${P2_ARM_NM} -DELF=$<TARGET_FILE:${P2_S5_NAME}>
          -DOUT=$<TARGET_FILE_DIR:${P2_S5_NAME}>/${P2_S5_NAME}.symbols.txt
          -P ${P2_FW_DIR}/cmake/check_s4_symbols.cmake
  # S5-03 placement guard: per-tick functions in CCM SRAM, start-up/main code in flash.
  COMMAND ${CMAKE_COMMAND} -DNM=${P2_ARM_NM} -DELF=$<TARGET_FILE:${P2_S5_NAME}>
          -P ${CMAKE_CURRENT_SOURCE_DIR}/../s5_ccm/check_s5_ccm.cmake
  # S5-03C memory-map guard: initial MSP, vector table, RAM sections outside the CCM alias.
  COMMAND ${CMAKE_COMMAND} -DOBJDUMP=${P2_ARM_OBJDUMP} -DNM=${P2_ARM_NM} -DELF=$<TARGET_FILE:${P2_S5_NAME}>
          -P ${CMAKE_CURRENT_SOURCE_DIR}/check_s5_ccm_c_mem.cmake
  VERBATIM)
