# S5-03 post-link placement guard for p2_s4_integration_ccm_diag_fw.
#   cmake -DNM=<arm-none-eabi-nm> -DELF=<elf> -P check_s5_ccm.cmake
# Fails the build unless every per-tick function of the control ISR lies in CCM SRAM
# [0x10000000, 0x10008000) and the start-up / main-loop code that must run before the copy (or is
# deliberately left in flash) lies in flash [0x08000000, 0x08080000).
set(in_ccm
  ADC1_2_IRQHandler mon_publish_
  s4_step s4_output_result s4_clear_reaches_converter s4_mon_add s4_mon_reset
  cl_ctrl_step cl_ctrl_output_result
  converter_step fault_evaluate fault_latched_mask fault_present_mask fault_clear_blockers
  fault_clear fault_init fault_primary pi_step pi_reset ramp_step ramp_reset ramp_set_target
  ramp_at_target meas_from_adc
  s22_normalize_counts s22_duty_to_ccr s22_cmd_fresh s22_vin_present s22_test_entry_check
  s22_pwm_output_on s22_pwm_output_off s22_pwm_set_ccr s22_pwm_moe s22_pwm_bif
  s22_pwm_try_clear_bif s22_comp1_high s22_cycles s22_analog_read_injected)
set(in_flash
  Reset_Handler SystemInit p2_vendor_SystemInit main s22_safe_halt HardFault_Handler
  NMI_Handler s22_pwm_emergency_off s22_pwm_init s22_analog_init s22_delay_us s4_status_from_tel)

execute_process(COMMAND ${NM} -n ${ELF} OUTPUT_VARIABLE syms RESULT_VARIABLE rc)
if(NOT rc EQUAL 0)
  message(FATAL_ERROR "nm failed on ${ELF}")
endif()

function(addr_of name out)
  string(REGEX MATCH "([0-9a-f]+) [TtWw] ${name}\n" m "${syms}")
  if(NOT m)
    message(FATAL_ERROR "S5-03: symbol ${name} not found")
  endif()
  set(${out} "${CMAKE_MATCH_1}" PARENT_SCOPE)
endfunction()

set(n_ccm 0)
foreach(s IN LISTS in_ccm)
  addr_of(${s} a)
  if(NOT a MATCHES "^1000[0-7][0-9a-f][0-9a-f][0-9a-f]$")
    message(FATAL_ERROR "S5-03: ${s} at 0x${a}, expected CCM SRAM 0x10000000..0x10007fff")
  endif()
  math(EXPR n_ccm "${n_ccm} + 1")
endforeach()
foreach(s IN LISTS in_flash)
  addr_of(${s} a)
  if(NOT a MATCHES "^080[0-7][0-9a-f][0-9a-f][0-9a-f][0-9a-f]$")
    message(FATAL_ERROR "S5-03: ${s} at 0x${a}, expected flash")
  endif()
endforeach()
message(STATUS "S5-03 placement: ${n_ccm} per-tick functions in CCM SRAM; start-up/main code in flash")
