# Post-build guard for the Stage 4 debugger interface (p2_s4_bench_fw, p2_s4_integration_fw):
# the four debugger objects must sit at the documented SRAM addresses (identical in both images,
# Debug and Release), the project SystemInit (src/s4/s4_system.c) must be the one the startup
# calls, and the image identification string must be present. Writes a symbol reference file.
#   cmake -DNM=<arm-none-eabi-nm> -DELF=<elf> -DOUT=<symbols.txt> -P check_s4_symbols.cmake
set(expected
  "g_s4_status=20000020"
  "g_s4_cmd=200000c8"
  "g_s4_adc=200000f0"
  "g_s4_debug=20000158")
execute_process(COMMAND ${NM} -S -n ${ELF} OUTPUT_VARIABLE syms RESULT_VARIABLE rc)
if(NOT rc EQUAL 0)
  message(FATAL_ERROR "nm failed on ${ELF}")
endif()
foreach(e IN LISTS expected)
  string(REPLACE "=" ";" kv "${e}")
  list(GET kv 0 name)
  list(GET kv 1 addr)
  string(REGEX MATCH "([0-9a-f]+) [0-9a-f]+ [A-Za-z] ${name}\n" m "${syms}")
  if(NOT CMAKE_MATCH_1 STREQUAL addr)
    message(FATAL_ERROR "Stage 4 debugger interface: ${name} at 0x${CMAKE_MATCH_1}, documented 0x${addr}")
  endif()
endforeach()
foreach(sym SystemInit p2_vendor_SystemInit g_s4_build_id ADC1_2_IRQHandler)
  if(NOT syms MATCHES " ${sym}\n")
    message(FATAL_ERROR "Stage 4 image: symbol ${sym} missing")
  endif()
endforeach()
string(REGEX MATCHALL "[0-9a-f]+ [0-9a-f]+ [A-Za-z] (g_s4_[a-z_]+|SystemInit|p2_vendor_SystemInit|ADC1_2_IRQHandler|s22_safe_halt|main)\n" lines "${syms}")
string(REPLACE ";" "" lines "${lines}")
file(WRITE ${OUT} "# address size type symbol (arm-none-eabi-nm -S -n), generated after link\n${lines}")
message(STATUS "Stage 4 debugger interface addresses: as documented")
