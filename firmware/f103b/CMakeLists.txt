cmake_minimum_required(VERSION 3.21)
# Project 3 F103 B vehicle firmware: one image per scenario, p3_vehicle_<tc>.elf/.hex/.bin.
#   cmake -S firmware/f103b -B build/f103b -G Ninja \
#     -DCMAKE_TOOLCHAIN_FILE=$PWD/firmware/f103b/cmake/arm-none-eabi-stm32f103.cmake -DCMAKE_BUILD_TYPE=Release
project(P3F103BVehicle LANGUAGES C ASM)
if(NOT CMAKE_CROSSCOMPILING)
  message(FATAL_ERROR "use cmake/arm-none-eabi-stm32f103.cmake")
endif()
get_filename_component(ROOT ${CMAKE_CURRENT_SOURCE_DIR}/../.. REALPATH)
set(F1   ${ROOT}/firmware/p1/Project1_F103B_Receiver_CubeMX)
set(P1C  ${ROOT}/firmware/p1/Project1_SharedCore)
set(HALD ${F1}/Drivers/STM32F1xx_HAL_Driver)
set(LD   ${F1}/STM32F103ZE_FLASH.ld)
set(INC_SYS ${F1}/Core/Inc ${HALD}/Inc ${HALD}/Inc/Legacy ${F1}/Drivers/CMSIS/Device/ST/STM32F1xx/Include ${F1}/Drivers/CMSIS/Include)
find_program(OBJCOPY arm-none-eabi-objcopy REQUIRED)
find_program(SIZE arm-none-eabi-size REQUIRED)

# Project 1 CubeMX / HAL (unchanged files; the Keil file list of Project1_F103.uvprojx)
add_library(f1_hal STATIC
  ${F1}/Core/Src/can.c ${F1}/Core/Src/gpio.c ${F1}/Core/Src/system_stm32f1xx.c
  ${HALD}/Src/stm32f1xx_hal.c ${HALD}/Src/stm32f1xx_hal_can.c ${HALD}/Src/stm32f1xx_hal_cortex.c
  ${HALD}/Src/stm32f1xx_hal_gpio.c ${HALD}/Src/stm32f1xx_hal_gpio_ex.c ${HALD}/Src/stm32f1xx_hal_rcc.c
  ${HALD}/Src/stm32f1xx_hal_rcc_ex.c ${HALD}/Src/stm32f1xx_hal_dma.c ${HALD}/Src/stm32f1xx_hal_pwr.c
  ${HALD}/Src/stm32f1xx_hal_flash.c ${HALD}/Src/stm32f1xx_hal_flash_ex.c ${HALD}/Src/stm32f1xx_hal_exti.c)
target_compile_definitions(f1_hal PUBLIC STM32F103xE USE_HAL_DRIVER)
target_include_directories(f1_hal SYSTEM PUBLIC ${INC_SYS})
target_compile_options(f1_hal PRIVATE -std=c99 -Wall)

# Project 1 SharedCore (vehicle subset as linked by the Keil project), unchanged
add_library(f1_core STATIC
  ${P1C}/common/gbt_types.c ${P1C}/protocol/gbt_ring.c ${P1C}/protocol/gbt_outbox.c ${P1C}/protocol/gbt_timer.c
  ${P1C}/protocol/gbt_id.c ${P1C}/protocol/gbt_codec.c ${P1C}/protocol/gbt_bits.c ${P1C}/protocol/gbt_codec_ext.c
  ${P1C}/protocol/gbt_tp.c ${P1C}/protocol/gbt_safety.c ${P1C}/protocol/gbt_charger_sm.c
  ${P1C}/protocol/gbt_vehicle_sm.c ${P1C}/protocol/gbt_node.c ${P1C}/app/gbt_integration.c
  ${P1C}/app/sim_plant.c ${P1C}/app/battery_model.c ${P1C}/ports/common/gbt_spsc.c
  ${P1C}/ports/stm32/f103/port_f103.c)
target_include_directories(f1_core PUBLIC ${P1C})
target_link_libraries(f1_core PUBLIC f1_hal)
target_compile_options(f1_core PRIVATE -std=c99 -Wall -Wextra -Wconversion -Werror)

set(SCENARIOS tc01:1 tc02:2 tc03:3 tc04:4 tc05a:51 tc05b:52 tc05c:53 tc06:6)
foreach(pair IN LISTS SCENARIOS)
  string(REPLACE ":" ";" kv ${pair})
  list(GET kv 0 tc)
  list(GET kv 1 id)
  set(t p3_vehicle_${tc})
  add_executable(${t}
    ${CMAKE_CURRENT_SOURCE_DIR}/main_f103b.c ${CMAKE_CURRENT_SOURCE_DIR}/p3v_scenario.c
    # linked as objects: they override WEAK startup / HAL symbols (IRQ handlers, HAL_MspInit)
    ${F1}/Core/Src/stm32f1xx_it.c ${F1}/Core/Src/stm32f1xx_hal_msp.c
    ${F1}/Drivers/CMSIS/Device/ST/STM32F1xx/Source/Templates/gcc/startup_stm32f103xe.s)
  target_include_directories(${t} PRIVATE ${CMAKE_CURRENT_SOURCE_DIR} ${ROOT}/firmware/integration)
  target_compile_definitions(${t} PRIVATE P3V_SCENARIO=${id})
  target_compile_options(${t} PRIVATE $<$<COMPILE_LANGUAGE:C>:-std=c11 -Wall -Wextra -Wconversion -Werror>)
  set_source_files_properties(${F1}/Core/Src/stm32f1xx_it.c ${F1}/Core/Src/stm32f1xx_hal_msp.c
    TARGET_DIRECTORY ${t} PROPERTIES COMPILE_OPTIONS "-Wno-error")
  target_link_libraries(${t} PRIVATE f1_core f1_hal)
  set_target_properties(${t} PROPERTIES SUFFIX ".elf" LINK_DEPENDS ${LD})
  target_link_options(${t} PRIVATE -T${LD} -Wl,-Map=$<TARGET_FILE_DIR:${t}>/${t}.map -Wl,--print-memory-usage)
  add_custom_command(TARGET ${t} POST_BUILD
    COMMAND ${OBJCOPY} -O ihex $<TARGET_FILE:${t}> $<TARGET_FILE_DIR:${t}>/${t}.hex
    COMMAND ${OBJCOPY} -O binary $<TARGET_FILE:${t}> $<TARGET_FILE_DIR:${t}>/${t}.bin
    COMMAND ${SIZE} $<TARGET_FILE:${t}>
    VERBATIM)
endforeach()
