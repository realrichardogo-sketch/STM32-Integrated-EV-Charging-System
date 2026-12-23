# Post-build guard for the S2-2 debugger interface: the bench handoff documents fixed SRAM
# addresses for the debugger-visible variables. Fails the build if any address differs.
#   cmake -DNM=<arm-none-eabi-nm> -DELF=<p2_s2_2_fw.elf> -P check_s22_symbols.cmake
set(expected
  "g_s22=20000020"
  "g_s22_cmd=200000a0"
  "g_s22_cmd_result=200000a4"
  "g_s22_adc=200000a8"
  "g_s22_dbg=200000bc")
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
    message(FATAL_ERROR "S2-2 debugger interface: ${name} at 0x${CMAKE_MATCH_1}, documented 0x${addr}")
  endif()
endforeach()
message(STATUS "S2-2 debugger interface addresses: as documented")
