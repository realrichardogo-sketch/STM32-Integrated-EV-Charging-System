# Post-build guard for the S2 closed-loop debugger interface (p2_s2_cl_fw): fixed SRAM addresses
# for the debugger-visible variables, identical in Debug and Release. Fails the build otherwise.
#   cmake -DNM=<arm-none-eabi-nm> -DELF=<p2_s2_cl_fw.elf> [-DEXTRA=name=addr] -P check_cl_symbols.cmake
set(expected
  "g_cl=20000020"
  "g_cl_cmd=200000a0"
  "g_cl_cmd_result=200000a4"
  "g_cl_adc=200000a8"
  "g_cl_dbg=200000bc")
# Optional extra name=address pairs (diagnostic target p2_s2_cl_diag_fw: g_cl_isr_diag).
if(DEFINED EXTRA)
  list(APPEND expected ${EXTRA})
endif()
execute_process(COMMAND ${NM} ${ELF} OUTPUT_VARIABLE syms RESULT_VARIABLE rc)
if(NOT rc EQUAL 0)
  message(FATAL_ERROR "nm failed on ${ELF}")
endif()
foreach(e IN LISTS expected)
  string(REPLACE "=" ";" kv "${e}")
  list(GET kv 0 name)
  list(GET kv 1 addr)
  string(REGEX MATCH "([0-9a-f]+) [A-Za-z] ${name}\n" m "${syms}")
  if(NOT CMAKE_MATCH_1 STREQUAL addr)
    message(FATAL_ERROR "S2 closed-loop debugger interface: ${name} at 0x${CMAKE_MATCH_1}, documented 0x${addr}")
  endif()
endforeach()
message(STATUS "S2 closed-loop debugger interface addresses: as documented")
