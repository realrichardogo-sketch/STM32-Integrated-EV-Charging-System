# Project 3 test report

Generated 2026-12-23T14:21:33 - run `results/run_20261223_142037`

**Evidence classes are separate. A SIL result is not a hardware result; a successful build is not hardware validation. Hardware rows marked NOT RUN were not executed.**

## Firmware

- identity: `P3-INTEGRATED fw=0.1.0 p1=STEP07-FI04 p2=S5-03C-CCM profile=BENCH 5V=0 8V=0`
- ELF SHA-256 `394e9ca69f613e381898a5aee581595af023a89f97083ea1e2ab0b61e0b02109`
- HEX SHA-256 `868591c4dca1714832576ff06536c10bbdafeaa7808eb4d5b63815830742a19f`
- BIN SHA-256 `561f9a261f2862d988a004c544d1a5baab9f8b9dc3b863b227a8e8af8e3cdf94` (55172 B)
- toolchain: arm-none-eabi-gcc (15:10.3-2021.07-4) 10.3.1 20210621 (release)

## Summary

| Category | PASS | FAIL | SKIPPED | BLOCKED | NOT RUN |
|---|---|---|---|---|---|
| Static firmware inspection / build | 42 | 0 | 0 | 0 | 0 |
| Unit tests | 87 | 0 | 0 | 0 | 0 |
| Host integration tests | 27 | 0 | 0 | 0 | 0 |
| Software-in-the-loop (SIMULATED converter) | 16 | 0 | 1 | 0 | 0 |
| Hardware communication tests | 0 | 0 | 0 | 0 | 2 |
| Physical converter tests | 0 | 0 | 0 | 0 | 8 |

## Static firmware inspection / build

| ID | Name | Status | Observed / reason | Evidence |
|---|---|---|---|---|
| B01 | Integrated firmware build (arm-none-eabi-gcc, -Werror on P1/P2/P3 code) | **PASS** | 0 errors, 0 warnings | build/fw_build.log |
| B02 | Project 2 S5-03C image reproduced byte-identically from the Project 3 copy | **PASS** | HEX/BIN SHA-256 equal to the archived hardware-tested image | build/p2_baseline_build.log |
| B03 | Host builds (P3 tests + SIL, ASan/UBSan, P1 regression, P2 host, Stage 1) | **PASS** | 0 warnings | build/host_build.log |
| B04 | F103 B vehicle firmware, 8 scenario images (arm-none-eabi-gcc, -Werror on P3/P1  | **PASS** | 0 warnings | build/f103b_build.log |
| H-MIRROR | Project 1 regression tests the integrated shared-core files (41 symlinks) | **PASS** | PASS | docs/reference/p1/SYMLINKS.txt |
| S01 | Entry point = Reset_Handler | **PASS** | e_entry 0x08006FCD, Reset_Handler 0x08006FCC | results/run_20261223_142037/inspect.json |
| V01 | Initial MSP = 0x20018000 (end of SRAM2, outside the CCM alias) | **PASS** | 0x20018000 | results/run_20261223_142037/inspect.json |
| V02 | Owned vectors point to their handlers (Reset, faults, SysTick, ADC1_2, FDCAN1_IT | **PASS** | 10 owned vectors resolved | results/run_20261223_142037/inspect.json |
| V03 | Every other vector is the safe-halt alias (p2_unexpected_irq -> s22_safe_halt) | **PASS** | 101 aliased; non-aliased: 1:Reset_Handler, 2:NMI_Handler, 3:HardFault_Handler, 4:MemManage_Handler, 5:BusFault_Handler, 6:UsageFault_Handler, 15:SysTick_Handler, 34:ADC1_2_IRQHandler, 37:FDCAN1_IT0_IRQHandler, 54:USART2_ | results/run_20261223_142037/inspect.json |
| V04.FDCAN1_IT1 | FDCAN1_IT1 (unused) routed to the safe halt | **PASS** | safe-halt alias | results/run_20261223_142037/inspect.json |
| V04.EXTI15_10 | EXTI15_10 (unused) routed to the safe halt | **PASS** | safe-halt alias | results/run_20261223_142037/inspect.json |
| V04.TIM1_BRK_TIM15 | TIM1_BRK_TIM15 (unused) routed to the safe halt | **PASS** | safe-halt alias | results/run_20261223_142037/inspect.json |
| V05 | No vector points to the vendor Default_Handler loop | **PASS** |  | results/run_20261223_142037/inspect.json |
| V06 | ADC1_2 vector targets CCM SRAM (S5-03C arrangement) | **PASS** | ADC1_2_IRQHandler 0x10000058 (S5-03C image: 0x10000058) | results/run_20261223_142037/inspect.json |
| C01 | CCM SRAM holds only the control-ISR call tree (Project 2 objects + the ISR of ma | **PASS** | 54 functions from 13 objects; foreign: [] | results/run_20261223_142037/inspect.json |
| C02 | Protocol, UART, HAL and protection paths stay in flash | **PASS** | in CCM: [] | results/run_20261223_142037/inspect.json |
| C03 | CCM load image: LMA in flash = _siccm_text, VMA = 0x10000000 | **PASS** | size 10024 B, VMA 0x10000000, LMA 0x080001D8 | results/run_20261223_142037/inspect.json |
| C04 | CCM copy runs as a constructor before main (in .init_array, flash) | **PASS** | init_array ['0x8002969', '0x8006f1d'], loader 0x08006F1C | results/run_20261223_142037/inspect.json |
| C05 | CCM loader writes SYSCFG_SWPR (write protection of the code pages) | **PASS** | source s5_ccm_text_c.c unchanged from S5-03C | results/run_20261223_142037/inspect.json |
| M01 | Flash usage | **PASS** | 55172 B of 512 KiB (10.5 %) | results/run_20261223_142037/inspect.json |
| M02 | RAM usage (.data + .bss) and reserve | **PASS** | .data+.bss 9096 B; heap+min stack 4608 B; free between _ebss and MSP 89208 B | results/run_20261223_142037/inspect.json |
| M03 | CCM usage | **PASS** | 10024 B of 32 KiB | results/run_20261223_142037/inspect.json |
| K01 | Static worst-case stack: main + all four ISRs nested (FPU frames), vs reserve | **PASS** | main 948 B (main > p3_app_step > p3_diag_poll > gen_.constprop.0 > gbt_hal_can_get_status > HAL_FDCAN_GetErrorCounters...); ISRs ADC1_2_IRQHandler 484 B, FDCAN1_IT0_IRQHandler 144 B, USART2_IRQHandler 8 B, SysTick_Handle | results/run_20261223_142037/inspect.json |
| Y01 | No symbol has two strong definitions | **PASS** | [] | results/run_20261223_142037/inspect.json |
| Y02 | Weak HAL / startup symbols resolved to the intended strong definitions in the li | **PASS** | HAL_FDCAN_RxFifo0Callback:T:port_g474.c.obj; HAL_FDCAN_ErrorStatusCallback:T:port_g474.c.obj; HAL_FDCAN_ErrorCallback:T:port_g474.c.obj; SystemInit:T:s4_system.c.obj; HAL_MspInit:T:stm32g4xx_hal_msp.c.obj; HAL_FDCAN_MspI | results/run_20261223_142037/inspect.json |
| Y03 | Single main / SystemInit / Error_Handler / exception handlers | **PASS** | main_p3.c / s4_system.c / p3_hal_glue.c | results/run_20261223_142037/inspect.json |
| Z01 | Fatal paths force the converter off (Error_Handler / unexpected IRQ / faults ->  | **PASS** | Error_Handler->s22_safe_halt:yes; p2_unexpected_irq->s22_safe_halt:yes; HardFault_Handler->s22_safe_halt:yes; NMI_Handler->s22_safe_halt:yes; s22_safe_halt->s22_pwm_emergency_off:yes; SystemInit->p2_vendor_SystemInit:yes | results/run_20261223_142037/inspect.json |
| Z02 | Safety functions present in flash | **PASS** | s22_safe_halt=0x08002EB0, s22_pwm_emergency_off=0x08006ECC, conv_stop_now_=0x08003070 | results/run_20261223_142037/inspect.json |
| Z03 | Firmware identity strings in the image | **PASS** | P2-S4 r1 profile=INTEGRATION OL=0 CL=1 8V=0 BENCH_PWM=0 OL_DUTY_MAX_X1E4=4500 / P3-INTEGRATED fw=0.1.0 p1=STEP07-FI04 p2=S5-03C-CCM profile=BENCH 5V=0 8V=0 / P2-S5-03C DIAGNOSTIC CCM_TEXT=1 RAM=96K MSP=0x20018000 - not a | results/run_20261223_142037/inspect.json |
| Z04 | No ISR other than the HAL time base / FDCAN / USART / control ISR can be entered | **PASS** | follows from V02/V03 | results/run_20261223_142037/inspect.json |
| T01 | Application tick for UART commands / p3_app_step read after the telemetry snapsh | **PASS** | tick 'app_ms' read at +1943, snapshot at +1504, UART uses 'app_ms', p3_app_step uses 'app_ms' | results/run_20261223_142037/inspect.json |
| P01 | Project 2 controller / driver object code identical to the hardware-tested S5-03 | **PASS** | identical: 13 (s4_ctrl, s4_iface, cl_ctrl, s22_logic, s22_pwm, s22_analog, s22_time, s4_system, meas, fault, ramp, pi, converter); different: [] | results/run_20261223_142037/inspect.json |
| P02 | Control ISR vs S5-03C: differences confined to the added sample-time store | **PASS** | 365 -> 372 instructions/words; code changes within a window of 13 instructions (uwTick load + s_tel_t_ms store, neighbouring stores rescheduled); 2 literal-pool change(s) | results/run_20261223_142037/inspect.json |
| F-tc01 | F103 B image tc01: vectors, CAN RX0 handler, identity (scenario 1), symbols | **PASS** | MSP 0x20010000; CAN RX0 vector -> USB_LP_CAN1_RX0_IRQHandler ok; strong handlers/MSP/CAN callbacks ok; P3-F103B-VEHICLE fw=0.1.0 scenario=1 profile=BENCH2V p1=STEP07-FI04; text 27380 data 20 bss 4484 | results/run_20261223_142037/inspect_f103b.json |
| F-tc02 | F103 B image tc02: vectors, CAN RX0 handler, identity (scenario 2), symbols | **PASS** | MSP 0x20010000; CAN RX0 vector -> USB_LP_CAN1_RX0_IRQHandler ok; strong handlers/MSP/CAN callbacks ok; P3-F103B-VEHICLE fw=0.1.0 scenario=2 profile=BENCH2V p1=STEP07-FI04; text 27380 data 20 bss 4484 | results/run_20261223_142037/inspect_f103b.json |
| F-tc03 | F103 B image tc03: vectors, CAN RX0 handler, identity (scenario 3), symbols | **PASS** | MSP 0x20010000; CAN RX0 vector -> USB_LP_CAN1_RX0_IRQHandler ok; strong handlers/MSP/CAN callbacks ok; P3-F103B-VEHICLE fw=0.1.0 scenario=3 profile=BENCH2V p1=STEP07-FI04; text 27380 data 20 bss 4484 | results/run_20261223_142037/inspect_f103b.json |
| F-tc04 | F103 B image tc04: vectors, CAN RX0 handler, identity (scenario 4), symbols | **PASS** | MSP 0x20010000; CAN RX0 vector -> USB_LP_CAN1_RX0_IRQHandler ok; strong handlers/MSP/CAN callbacks ok; P3-F103B-VEHICLE fw=0.1.0 scenario=4 profile=BENCH2V p1=STEP07-FI04; text 27380 data 20 bss 4484 | results/run_20261223_142037/inspect_f103b.json |
| F-tc05a | F103 B image tc05a: vectors, CAN RX0 handler, identity (scenario 51), symbols | **PASS** | MSP 0x20010000; CAN RX0 vector -> USB_LP_CAN1_RX0_IRQHandler ok; strong handlers/MSP/CAN callbacks ok; P3-F103B-VEHICLE fw=0.1.0 scenario=51 profile=BENCH2V p1=STEP07-FI04; text 27384 data 20 bss 4484 | results/run_20261223_142037/inspect_f103b.json |
| F-tc05b | F103 B image tc05b: vectors, CAN RX0 handler, identity (scenario 52), symbols | **PASS** | MSP 0x20010000; CAN RX0 vector -> USB_LP_CAN1_RX0_IRQHandler ok; strong handlers/MSP/CAN callbacks ok; P3-F103B-VEHICLE fw=0.1.0 scenario=52 profile=BENCH2V p1=STEP07-FI04; text 27384 data 20 bss 4484 | results/run_20261223_142037/inspect_f103b.json |
| F-tc05c | F103 B image tc05c: vectors, CAN RX0 handler, identity (scenario 53), symbols | **PASS** | MSP 0x20010000; CAN RX0 vector -> USB_LP_CAN1_RX0_IRQHandler ok; strong handlers/MSP/CAN callbacks ok; P3-F103B-VEHICLE fw=0.1.0 scenario=53 profile=BENCH2V p1=STEP07-FI04; text 27384 data 20 bss 4484 | results/run_20261223_142037/inspect_f103b.json |
| F-tc06 | F103 B image tc06: vectors, CAN RX0 handler, identity (scenario 6), symbols | **PASS** | MSP 0x20010000; CAN RX0 vector -> USB_LP_CAN1_RX0_IRQHandler ok; strong handlers/MSP/CAN callbacks ok; P3-F103B-VEHICLE fw=0.1.0 scenario=6 profile=BENCH2V p1=STEP07-FI04; text 27380 data 20 bss 4484 | results/run_20261223_142037/inspect_f103b.json |
| F-CAN | bxCAN configuration unchanged: prescaler 9, BS1 13, BS2 2 (250 kbit/s), remap 2  | **PASS** | firmware/p1/Project1_F103B_Receiver_CubeMX/Core/Src/can.c (imported, hash-recorded) | results/run_20261223_142037/inspect_f103b.json |

## Unit tests

| ID | Name | Status | Observed / reason | Evidence |
|---|---|---|---|---|
| p2:test_s22 | p2 test_s22 | **PASS** | Passed | results/run_20261223_142037/ctest_p2.log |
| p2:test_cl | p2 test_cl | **PASS** | Passed | results/run_20261223_142037/ctest_p2.log |
| p2:test_s4 | p2 test_s4 | **PASS** | Passed | results/run_20261223_142037/ctest_p2.log |
| p2:s4_guard_ok_integration | p2 s4_guard_ok_integration | **PASS** | Passed | results/run_20261223_142037/ctest_p2.log |
| p2:s4_guard_ok_integration_power | p2 s4_guard_ok_integration_power | **PASS** | Passed | results/run_20261223_142037/ctest_p2.log |
| p2:s4_guard_ok_bench | p2 s4_guard_ok_bench | **PASS** | Passed | results/run_20261223_142037/ctest_p2.log |
| p2:s4_guard_fail_no_profile | p2 s4_guard_fail_no_profile | **PASS** | Passed | results/run_20261223_142037/ctest_p2.log |
| p2:s4_guard_fail_bad_profile | p2 s4_guard_fail_bad_profile | **PASS** | Passed | results/run_20261223_142037/ctest_p2.log |
| p2:s4_guard_fail_integration_bench_pwm | p2 s4_guard_fail_integration_bench_pwm | **PASS** | Passed | results/run_20261223_142037/ctest_p2.log |
| p2:s4_guard_fail_duty_without_8v | p2 s4_guard_fail_duty_without_8v | **PASS** | Passed | results/run_20261223_142037/ctest_p2.log |
| p2:s4_guard_fail_duty_above_limit | p2 s4_guard_fail_duty_above_limit | **PASS** | Passed | results/run_20261223_142037/ctest_p2.log |
| p2_stage1:test_framework_smoke | p2_stage1 test_framework_smoke | **PASS** | Passed | results/run_20261223_142037/ctest_p2_stage1.log |
| p2_stage1:test_config | p2_stage1 test_config | **PASS** | Passed | results/run_20261223_142037/ctest_p2_stage1.log |
| p2_stage1:test_pi | p2_stage1 test_pi | **PASS** | Passed | results/run_20261223_142037/ctest_p2_stage1.log |
| p2_stage1:test_ramp | p2_stage1 test_ramp | **PASS** | Passed | results/run_20261223_142037/ctest_p2_stage1.log |
| p2_stage1:test_meas | p2_stage1 test_meas | **PASS** | Passed | results/run_20261223_142037/ctest_p2_stage1.log |
| p2_stage1:test_fault | p2_stage1 test_fault | **PASS** | Passed | results/run_20261223_142037/ctest_p2_stage1.log |
| p2_stage1:test_converter | p2_stage1 test_converter | **PASS** | Passed | results/run_20261223_142037/ctest_p2_stage1.log |
| p2_stage1:test_buck_model | p2_stage1 test_buck_model | **PASS** | Passed | results/run_20261223_142037/ctest_p2_stage1.log |
| p3:test_p3_unit | p3 test_p3_unit | **PASS** | 411 checks, 0 failures | results/run_20261223_142037/ctest_p3.log |
| p3:test_p3_f103b_compat | p3 test_p3_f103b_compat | **PASS** | 94 checks, 0 failures | results/run_20261223_142037/ctest_p3.log |
| p3_asan:test_p3_unit | p3_asan test_p3_unit | **PASS** | 411 checks, 0 failures | results/run_20261223_142037/ctest_p3_asan.log |
| p3_asan:test_p3_f103b_compat | p3_asan test_p3_f103b_compat | **PASS** | 94 checks, 0 failures | results/run_20261223_142037/ctest_p3_asan.log |
| test_events_count_check | pc.tests.test_diag_robustness.TestBoundedRetry.test_events_count_check | **PASS** | assertions hold | results/run_20261223_142037/pyunit.log |
| test_freeze_check | pc.tests.test_diag_robustness.TestBoundedRetry.test_freeze_check | **PASS** | assertions hold | results/run_20261223_142037/pyunit.log |
| test_monitor_truncated_raises_not_zero | pc.tests.test_diag_robustness.TestBoundedRetry.test_monitor_truncated_raises_not | **PASS** | assertions hold | results/run_20261223_142037/pyunit.log |
| test_monitor_valid_samples | pc.tests.test_diag_robustness.TestBoundedRetry.test_monitor_valid_samples | **PASS** | assertions hold | results/run_20261223_142037/pyunit.log |
| test_retries_exhausted | pc.tests.test_diag_robustness.TestBoundedRetry.test_retries_exhausted | **PASS** | assertions hold | results/run_20261223_142037/pyunit.log |
| test_retry_then_valid | pc.tests.test_diag_robustness.TestBoundedRetry.test_retry_then_valid | **PASS** | assertions hold | results/run_20261223_142037/pyunit.log |
| test_cleanup_reaches_disarm_when_stop_fails | pc.tests.test_diag_robustness.TestPoweredWorkflow.test_cleanup_reaches_disarm_wh | **PASS** | assertions hold | results/run_20261223_142037/pyunit.log |
| test_truncated_status_blocks_and_cleans_up | pc.tests.test_diag_robustness.TestPoweredWorkflow.test_truncated_status_blocks_a | **PASS** | assertions hold | results/run_20261223_142037/pyunit.log |
| test_unexpected_exception_recorded_with_cleanup | pc.tests.test_diag_robustness.TestPoweredWorkflow.test_unexpected_exception_reco | **PASS** | assertions hold | results/run_20261223_142037/pyunit.log |
| test_empty_field_detected_as_truncated | pc.tests.test_diag_robustness.TestResponseValidation.test_empty_field_detected_a | **PASS** | assertions hold | results/run_20261223_142037/pyunit.log |
| test_empty_value_never_parsed_as_zero | pc.tests.test_diag_robustness.TestResponseValidation.test_empty_value_never_pars | **PASS** | assertions hold | results/run_20261223_142037/pyunit.log |
| test_fixture_is_the_hardware_line | pc.tests.test_diag_robustness.TestResponseValidation.test_fixture_is_the_hardwar | **PASS** | assertions hold | results/run_20261223_142037/pyunit.log |
| test_malformed_field | pc.tests.test_diag_robustness.TestResponseValidation.test_malformed_field | **PASS** | assertions hold | results/run_20261223_142037/pyunit.log |
| test_missing_field | pc.tests.test_diag_robustness.TestResponseValidation.test_missing_field | **PASS** | assertions hold | results/run_20261223_142037/pyunit.log |
| test_truncated_response | pc.tests.test_diag_robustness.TestResponseValidation.test_truncated_response | **PASS** | assertions hold | results/run_20261223_142037/pyunit.log |
| test_valid_status | pc.tests.test_diag_robustness.TestResponseValidation.test_valid_status | **PASS** | assertions hold | results/run_20261223_142037/pyunit.log |
| test_vehicle_session_through_bridge | pc.tests.test_f103_bridge.TestBridgeEndToEndSil.test_vehicle_session_through_bri | **PASS** | assertions hold | results/run_20261223_142037/pyunit.log |
| test_encode_reference_examples | pc.tests.test_f103_bridge.TestSlcanCodec.test_encode_reference_examples | **PASS** | assertions hold | results/run_20261223_142037/pyunit.log |
| test_extended_ids_and_all_lengths | pc.tests.test_f103_bridge.TestSlcanCodec.test_extended_ids_and_all_lengths | **PASS** | assertions hold | results/run_20261223_142037/pyunit.log |
| test_fragmented_and_multiple | pc.tests.test_f103_bridge.TestSlcanCodec.test_fragmented_and_multiple | **PASS** | assertions hold | results/run_20261223_142037/pyunit.log |
| test_malformed | pc.tests.test_f103_bridge.TestSlcanCodec.test_malformed | **PASS** | assertions hold | results/run_20261223_142037/pyunit.log |
| test_project1_recorded_frames_roundtrip | pc.tests.test_f103_bridge.TestSlcanCodec.test_project1_recorded_frames_roundtrip | **PASS** | assertions hold | results/run_20261223_142037/pyunit.log |
| test_sniff_analysis | pc.tests.test_f103_bridge.TestSlcanCodec.test_sniff_analysis | **PASS** | assertions hold | results/run_20261223_142037/pyunit.log |
| test_unknown_protocol_refused | pc.tests.test_f103_bridge.TestSlcanCodec.test_unknown_protocol_refused | **PASS** | assertions hold | results/run_20261223_142037/pyunit.log |
| test_bounded_buffer | pc.tests.test_f103_bridge.TestTransport.test_bounded_buffer | **PASS** | assertions hold | results/run_20261223_142037/pyunit.log |
| test_connection_failures | pc.tests.test_f103_bridge.TestTransport.test_connection_failures | **PASS** | assertions hold | results/run_20261223_142037/pyunit.log |
| test_malformed_counted | pc.tests.test_f103_bridge.TestTransport.test_malformed_counted | **PASS** | assertions hold | results/run_20261223_142037/pyunit.log |
| test_open_sequence_and_log | pc.tests.test_f103_bridge.TestTransport.test_open_sequence_and_log | **PASS** | assertions hold | results/run_20261223_142037/pyunit.log |
| test_receive_timeout | pc.tests.test_f103_bridge.TestTransport.test_receive_timeout | **PASS** | assertions hold | results/run_20261223_142037/pyunit.log |
| test_send_and_receive | pc.tests.test_f103_bridge.TestTransport.test_send_and_receive | **PASS** | assertions hold | results/run_20261223_142037/pyunit.log |
| test_charger_decoders | pc.tests.test_protocol_vectors.TestVectors.test_charger_decoders | **PASS** | assertions hold | results/run_20261223_142037/pyunit.log |
| test_charger_initiated_stop_vectors | pc.tests.test_protocol_vectors.TestVectors.test_charger_initiated_stop_vectors | **PASS** | assertions hold | results/run_20261223_142037/pyunit.log |
| test_identifiers | pc.tests.test_protocol_vectors.TestVectors.test_identifiers | **PASS** | assertions hold | results/run_20261223_142037/pyunit.log |
| test_scaling | pc.tests.test_protocol_vectors.TestVectors.test_scaling | **PASS** | assertions hold | results/run_20261223_142037/pyunit.log |
| test_tp_payloads_match_trace | pc.tests.test_protocol_vectors.TestVectors.test_tp_payloads_match_trace | **PASS** | assertions hold | results/run_20261223_142037/pyunit.log |
| test_vehicle_encoders_match_trace | pc.tests.test_protocol_vectors.TestVectors.test_vehicle_encoders_match_trace | **PASS** | assertions hold | results/run_20261223_142037/pyunit.log |
| test_dry_run_is_not_run | pc.tests.test_reporting.TestHardwareNeverPassesWithoutHardware.test_dry_run_is_n | **PASS** | assertions hold | results/run_20261223_142037/pyunit.log |
| test_missing_port_is_blocked | pc.tests.test_reporting.TestHardwareNeverPassesWithoutHardware.test_missing_port | **PASS** | assertions hold | results/run_20261223_142037/pyunit.log |
| test_report_adds_not_run_hardware_rows | pc.tests.test_reporting.TestHardwareNeverPassesWithoutHardware.test_report_adds_ | **PASS** | assertions hold | results/run_20261223_142037/pyunit.log |
| test_script_never_arms_by_itself | pc.tests.test_reporting.TestHardwareNeverPassesWithoutHardware.test_script_never | **PASS** | assertions hold | results/run_20261223_142037/pyunit.log |
| test_three_board_dry_run_and_blocked | pc.tests.test_reporting.TestHardwareNeverPassesWithoutHardware.test_three_board_ | **PASS** | assertions hold | results/run_20261223_142037/pyunit.log |
| test_unknown_bridge_protocol_is_blocked | pc.tests.test_reporting.TestHardwareNeverPassesWithoutHardware.test_unknown_brid | **PASS** | assertions hold | results/run_20261223_142037/pyunit.log |
| test_kv | pc.tests.test_reporting.TestParsing.test_kv | **PASS** | assertions hold | results/run_20261223_142037/pyunit.log |
| test_capture_passes_through_hw_workflow | pc.tests.test_tc04_oracle.TestHwF103bTc04Wiring.test_capture_passes_through_hw_w | **PASS** | assertions hold | results/run_20261223_142037/pyunit.log |
| test_no_timeout_path_fails_through_hw_workflow | pc.tests.test_tc04_oracle.TestHwF103bTc04Wiring.test_no_timeout_path_fails_throu | **PASS** | assertions hold | results/run_20261223_142037/pyunit.log |
| test_stale_freeze_fails_through_hw_workflow | pc.tests.test_tc04_oracle.TestHwF103bTc04Wiring.test_stale_freeze_fails_through_ | **PASS** | assertions hold | results/run_20261223_142037/pyunit.log |
| test_adapter_fault_rejected | pc.tests.test_tc04_oracle.TestTc04Oracle.test_adapter_fault_rejected | **PASS** | assertions hold | results/run_20261223_142037/pyunit.log |
| test_cem_must_report_bcl | pc.tests.test_tc04_oracle.TestTc04Oracle.test_cem_must_report_bcl | **PASS** | assertions hold | results/run_20261223_142037/pyunit.log |
| test_converter_fault_rejected | pc.tests.test_tc04_oracle.TestTc04Oracle.test_converter_fault_rejected | **PASS** | assertions hold | results/run_20261223_142037/pyunit.log |
| test_exit_must_follow_handling_time | pc.tests.test_tc04_oracle.TestTc04Oracle.test_exit_must_follow_handling_time | **PASS** | assertions hold | results/run_20261223_142037/pyunit.log |
| test_final_output_off | pc.tests.test_tc04_oracle.TestTc04Oracle.test_final_output_off | **PASS** | assertions hold | results/run_20261223_142037/pyunit.log |
| test_final_phase_7_alone_is_not_enough | pc.tests.test_tc04_oracle.TestTc04Oracle.test_final_phase_7_alone_is_not_enough | **PASS** | assertions hold | results/run_20261223_142037/pyunit.log |
| test_final_phase_must_be_exit | pc.tests.test_tc04_oracle.TestTc04Oracle.test_final_phase_must_be_exit | **PASS** | assertions hold | results/run_20261223_142037/pyunit.log |
| test_hardware_capture_passes | pc.tests.test_tc04_oracle.TestTc04Oracle.test_hardware_capture_passes | **PASS** | assertions hold | results/run_20261223_142037/pyunit.log |
| test_no_restart_after_timeout | pc.tests.test_tc04_oracle.TestTc04Oracle.test_no_restart_after_timeout | **PASS** | assertions hold | results/run_20261223_142037/pyunit.log |
| test_old_oracle_failed_on_the_same_capture | pc.tests.test_tc04_oracle.TestTc04Oracle.test_old_oracle_failed_on_the_same_capt | **PASS** | assertions hold | results/run_20261223_142037/pyunit.log |
| test_saved_hardware_log | pc.tests.test_tc04_oracle.TestTc04Oracle.test_saved_hardware_log | **PASS** | assertions hold | results/run_20261223_142037/pyunit.log |
| test_session_start_required | pc.tests.test_tc04_oracle.TestTc04Oracle.test_session_start_required | **PASS** | assertions hold | results/run_20261223_142037/pyunit.log |
| test_shutdown_at_the_timeout | pc.tests.test_tc04_oracle.TestTc04Oracle.test_shutdown_at_the_timeout | **PASS** | assertions hold | results/run_20261223_142037/pyunit.log |
| test_stale_startup_freeze_rejected | pc.tests.test_tc04_oracle.TestTc04Oracle.test_stale_startup_freeze_rejected | **PASS** | assertions hold | results/run_20261223_142037/pyunit.log |
| test_timeout_must_occur_while_running | pc.tests.test_tc04_oracle.TestTc04Oracle.test_timeout_must_occur_while_running | **PASS** | assertions hold | results/run_20261223_142037/pyunit.log |
| test_brm_49_bytes | pc.tests.test_tp_virtual.TestTp.test_brm_49_bytes | **PASS** | assertions hold | results/run_20261223_142037/pyunit.log |
| test_no_cts_aborts_after_t3 | pc.tests.test_tp_virtual.TestTp.test_no_cts_aborts_after_t3 | **PASS** | assertions hold | results/run_20261223_142037/pyunit.log |
| test_partial_grants_and_hold | pc.tests.test_tp_virtual.TestTp.test_partial_grants_and_hold | **PASS** | assertions hold | results/run_20261223_142037/pyunit.log |

## Host integration tests

| ID | Name | Status | Observed / reason | Evidence |
|---|---|---|---|---|
| p1:bootstrap_smoke | p1 bootstrap_smoke | **PASS** | Passed | results/run_20261223_142037/ctest_p1.log |
| p1:test_ring | p1 test_ring | **PASS** | 33 checks, 0 failures | results/run_20261223_142037/ctest_p1.log |
| p1:test_outbox | p1 test_outbox | **PASS** | 225 checks, 0 failures | results/run_20261223_142037/ctest_p1.log |
| p1:test_timer | p1 test_timer | **PASS** | 26 checks, 0 failures | results/run_20261223_142037/ctest_p1.log |
| p1:test_id | p1 test_id | **PASS** | 203 checks, 0 failures | results/run_20261223_142037/ctest_p1.log |
| p1:test_codec | p1 test_codec | **PASS** | 122 checks, 0 failures | results/run_20261223_142037/ctest_p1.log |
| p1:test_bits | p1 test_bits | **PASS** | 16 checks, 0 failures | results/run_20261223_142037/ctest_p1.log |
| p1:test_codec_ext | p1 test_codec_ext | **PASS** | 71 checks, 0 failures | results/run_20261223_142037/ctest_p1.log |
| p1:test_tp | p1 test_tp | **PASS** | 348 checks, 0 failures | results/run_20261223_142037/ctest_p1.log |
| p1:test_hal_fake | p1 test_hal_fake | **PASS** | 152 checks, 0 failures | results/run_20261223_142037/ctest_p1.log |
| p1:test_port_linux | p1 test_port_linux | **PASS** | 25 checks, 0 failures | results/run_20261223_142037/ctest_p1.log |
| p1:test_spsc | p1 test_spsc | **PASS** | 506 checks, 0 failures | results/run_20261223_142037/ctest_p1.log |
| p1:test_spsc_signal | p1 test_spsc_signal | **PASS** | 9 checks, 0 failures | results/run_20261223_142037/ctest_p1.log |
| p1:test_port_g474 | p1 test_port_g474 | **PASS** | 614 checks, 0 failures | results/run_20261223_142037/ctest_p1.log |
| p1:test_port_g474_session | p1 test_port_g474_session | **PASS** | 297 checks, 0 failures | results/run_20261223_142037/ctest_p1.log |
| p1:test_port_g474_asan | p1 test_port_g474_asan | **PASS** | Passed | results/run_20261223_142037/ctest_p1.log |
| p1:test_port_f103 | p1 test_port_f103 | **PASS** | 571 checks, 0 failures | results/run_20261223_142037/ctest_p1.log |
| p1:test_port_f103_session | p1 test_port_f103_session | **PASS** | 439 checks, 0 failures | results/run_20261223_142037/ctest_p1.log |
| p1:test_port_f103_asan | p1 test_port_f103_asan | **PASS** | Passed | results/run_20261223_142037/ctest_p1.log |
| p1:test_port_f103_session_asan | p1 test_port_f103_session_asan | **PASS** | Passed | results/run_20261223_142037/ctest_p1.log |
| p1:architecture_rules | p1 architecture_rules | **PASS** | Passed | results/run_20261223_142037/ctest_p1.log |
| p1:protocol_no_writable_statics | p1 protocol_no_writable_statics | **PASS** | Passed | results/run_20261223_142037/ctest_p1.log |
| p1:source_manifest | p1 source_manifest | **PASS** | Passed | results/run_20261223_142037/ctest_p1.log |
| p1:cross_c99_cortex_m | p1 cross_c99_cortex_m | **PASS** | Passed | results/run_20261223_142037/ctest_p1.log |
| p1:cross_c99_spsc | p1 cross_c99_spsc | **PASS** | Passed | results/run_20261223_142037/ctest_p1.log |
| p1:cross_c99_g474 | p1 cross_c99_g474 | **PASS** | Passed | results/run_20261223_142037/ctest_p1.log |
| p1:cross_c99_f103 | p1 cross_c99_f103 | **PASS** | Passed | results/run_20261223_142037/ctest_p1.log |

## Software-in-the-loop (SIMULATED converter)

| ID | Name | Status | Observed / reason | Evidence |
|---|---|---|---|---|
| p1:test_sil_infra | p1 test_sil_infra | **PASS** | 40 checks, 0 failures | results/run_20261223_142037/ctest_p1.log |
| p1:test_sil_session | p1 test_sil_session | **PASS** | 1087 checks, 0 failures | results/run_20261223_142037/ctest_p1.log |
| p1:linux_sil_vcan | p1 linux_sil_vcan | **SKIPPED** | needs vcan0 (root) - not available in this environment | results/run_20261223_142037/ctest_p1.log |
| p2_stage1:test_sim_hw | p2_stage1 test_sim_hw | **PASS** | Passed | results/run_20261223_142037/ctest_p2_stage1.log |
| p2_stage1:test_closed_loop | p2_stage1 test_closed_loop | **PASS** | Passed | results/run_20261223_142037/ctest_p2_stage1.log |
| p3:test_p3_session | p3 test_p3_session | **PASS** | 180 checks, 0 failures | results/run_20261223_142037/ctest_p3.log |
| p3_asan:test_p3_session | p3_asan test_p3_session | **PASS** | 180 checks, 0 failures | results/run_20261223_142037/ctest_p3_asan.log |
| TC01 | Normal charging session | **PASS** | ARM 2000: OK ARM result=OK mv=2000; vehicle reached CHARGING at t=100765; converter adapter RUNNING; CCS voltage 2000 mV; CCS current 200 mA (0.1 A steps, nearest); STATUS vout 2002 mV; STATUS iout 201 mA; MOE = 1 while  | results/run_20261223_142037/logs/TC01.log |
| TC02 | Vehicle-initiated stop | **PASS** | ARM 2000: OK ARM result=OK mv=2000; vehicle reached CHARGING at t=100765; converter adapter RUNNING; output off 2 ms after BST request; vehicle END; CST reason [0, 0, 0, 1] (index 3 = vehicle stop); P1 END; no adapter fa | results/run_20261223_142037/logs/TC02.log |
| TC03 | Charger-initiated stop (diagnostic STOP) | **PASS** | ARM 2000: OK ARM result=OK mv=2000; vehicle reached CHARGING at t=100765; converter adapter RUNNING; STOP: OK STOP; MOE = 0 when STOP was answered; vehicle END; CST reason [0, 1, 0, 0] (index 1 = manual stop); P1 phase 5 | results/run_20261223_142037/logs/TC03.log |
| TC04 | BCL timeout | **PASS** | ARM 2000: OK ARM result=OK mv=2000; vehicle reached CHARGING at t=100765; converter adapter RUNNING; CEM received; CEM 1001 ms after the last BCL; CEM BCL field 1 (raw fcf0c4f0); output off; P1 phase 6 (6 = TIMEOUT); fre | results/run_20261223_142037/logs/TC04.log |
| TC05 | Out-of-range demand | **PASS** | 5000 mV/500 mA mode 1: no converter start; 5000 mV/500 mA mode 1: CST received; 5000 mV/500 mA mode 1: refusal CLAMPED; 2100 mV/500 mA mode 1: no converter start; 2100 mV/500 mA mode 1: CST received; 2100 mV/500 mA mode  | results/run_20261223_142037/logs/TC05_arm.log |
| TC06 | Demand change (SIMULATED converter only) | **PASS** | ARM 5000: OK ARM result=OK mv=5000; vehicle reached CHARGING at t=100765; converter adapter RUNNING; CCS 5000 mV after the change; no restart (enables 1); 2.5 V: output 0, refusal VOLTAGE; ARM 2000: OK ARM result=OK mv=2 | results/run_20261223_142037/logs/TC06_default.log |
| TC07 | Hardware overcurrent propagation, CLEAR, no automatic restart | **PASS** | ARM 2000: OK ARM result=OK mv=2000; vehicle reached CHARGING at t=100765; converter adapter RUNNING; output off; converter fault 0x8 (HW_OC); CST reason [0, 0, 1, 0] (index 2 = fault stop); freeze trigger 2; CLEAR: OK CL | results/run_20261223_142037/logs/TC07.log |
| TC08 | Valid session without ARM | **PASS** | no converter start; refusal NOT_ARMED; CST received | results/run_20261223_142037/logs/TC08.log |
| TC09 | CAN bus-off while charging | **PASS** | ARM 2000: OK ARM result=OK mv=2000; vehicle reached CHARGING at t=100765; converter adapter RUNNING; output off; adapter faults 0x40 | results/run_20261223_142037/logs/TC09.log |
| TC10 | Control-ISR stall and invalid measurement while charging | **PASS** | ARM 2000: OK ARM result=OK mv=2000; vehicle reached CHARGING at t=100765; converter adapter RUNNING; stall: output off; stall: adapter faults 0x8; ARM 2000: OK ARM result=OK mv=2000; vehicle reached CHARGING at t=100765; | results/run_20261223_142037/logs/TC10_meas.log |

## Hardware communication tests

| ID | Name | Status | Observed / reason | Evidence |
|---|---|---|---|---|
| HW3-P1 | G474 passive diagnostics (three-board bench) | **NOT RUN** | no hardware run in this session (not authorized / not executed) | - |
| HW3-P2 | Unarmed session with the F103 B tc01 vehicle (no output) | **NOT RUN** | no hardware run in this session (not authorized / not executed) | - |

## Physical converter tests

| ID | Name | Status | Observed / reason | Evidence |
|---|---|---|---|---|
| HW3-TC01 | TC01 with the F103 B vehicle at 2.0 V | **NOT RUN** | no hardware run in this session (not authorized / not executed) | - |
| HW3-TC02 | TC02 with the F103 B vehicle at 2.0 V | **NOT RUN** | no hardware run in this session (not authorized / not executed) | - |
| HW3-TC03 | TC03 with the F103 B vehicle at 2.0 V | **NOT RUN** | no hardware run in this session (not authorized / not executed) | - |
| HW3-TC04 | TC04 with the F103 B vehicle at 2.0 V | **NOT RUN** | no hardware run in this session (not authorized / not executed) | - |
| HW3-TC05A | TC05A with the F103 B vehicle at 2.0 V | **NOT RUN** | no hardware run in this session (not authorized / not executed) | - |
| HW3-TC05B | TC05B with the F103 B vehicle at 2.0 V | **NOT RUN** | no hardware run in this session (not authorized / not executed) | - |
| HW3-TC05C | TC05C with the F103 B vehicle at 2.0 V | **NOT RUN** | no hardware run in this session (not authorized / not executed) | - |
| HW3-TC06 | TC06 with the F103 B vehicle at 2.0 V | **NOT RUN** | no hardware run in this session (not authorized / not executed) | - |

## System test details

### p1:test_sil_infra - p1 test_sil_infra

- category: sil; environment: WSL2 host (native gcc)
- firmware: host build of the same sources
- preconditions: -
- input: -
- expected: test passes
- observed: 40 checks, 0 failures
- status: **PASS**
- timing: wall - ms, simulated - ms
- evidence: results/run_20261223_142037/ctest_p1.log

### p1:test_sil_session - p1 test_sil_session

- category: sil; environment: WSL2 host (native gcc)
- firmware: host build of the same sources
- preconditions: -
- input: -
- expected: test passes
- observed: 1087 checks, 0 failures
- status: **PASS**
- timing: wall - ms, simulated - ms
- evidence: results/run_20261223_142037/ctest_p1.log

### p1:linux_sil_vcan - p1 linux_sil_vcan

- category: sil; environment: WSL2 host (native gcc)
- firmware: host build of the same sources
- preconditions: -
- input: -
- expected: test passes
- observed: Skipped
- status: **SKIPPED** - needs vcan0 (root) - not available in this environment
- timing: wall - ms, simulated - ms
- evidence: results/run_20261223_142037/ctest_p1.log

### p2_stage1:test_sim_hw - p2_stage1 test_sim_hw

- category: sil; environment: WSL2 host (native gcc)
- firmware: host build of the same sources
- preconditions: -
- input: -
- expected: test passes
- observed: Passed
- status: **PASS**
- timing: wall - ms, simulated - ms
- evidence: results/run_20261223_142037/ctest_p2_stage1.log

### p2_stage1:test_closed_loop - p2_stage1 test_closed_loop

- category: sil; environment: WSL2 host (native gcc)
- firmware: host build of the same sources
- preconditions: -
- input: -
- expected: test passes
- observed: Passed
- status: **PASS**
- timing: wall - ms, simulated - ms
- evidence: results/run_20261223_142037/ctest_p2_stage1.log

### p3:test_p3_session - p3 test_p3_session

- category: sil; environment: WSL2 host (native gcc)
- firmware: host build of the same sources
- preconditions: -
- input: -
- expected: test passes
- observed: 180 checks, 0 failures
- status: **PASS**
- timing: wall - ms, simulated - ms
- evidence: results/run_20261223_142037/ctest_p3.log

### p3_asan:test_p3_session - p3_asan test_p3_session

- category: sil; environment: WSL2 host (native gcc)
- firmware: host build of the same sources
- preconditions: -
- input: -
- expected: test passes
- observed: 180 checks, 0 failures
- status: **PASS**
- timing: wall - ms, simulated - ms
- evidence: results/run_20261223_142037/ctest_p3_asan.log

### TC01 - Normal charging session

- category: sil; environment: SIL host: p3_sil (real p3_app + Project 1 + Project 2 supervisor, SIMULATED converter, virtual time)
- firmware: P3-INTEGRATED fw=0.1.0 p1=STEP07-FI04 p2=S5-03C-CCM profile=BENCH 5V=0 8V=0 sha256(elf)=394e9ca69f613e38
- preconditions: fresh SIL; bench profile (2.0 V only)
- input: ARM 2000; vehicle BCL 2.0 V / 0.5 A CV; 1 s charging; vehicle stop
- expected: handshake + parameters complete; converter RUN; CCS 2.0 V / 0.2 A measured; STATUS vout 1.95-2.05 V, iout 160-215 mA; normal end (P1 END, output off, no fault)
- observed: ARM 2000: OK ARM result=OK mv=2000; vehicle reached CHARGING at t=100765; converter adapter RUNNING; CCS voltage 2000 mV; CCS current 200 mA (0.1 A steps, nearest); STATUS vout 2002 mV; STATUS iout 201 mA; MOE = 1 while charging; vehicle END (CSD received); P1 phase 5 (5 = END); adapter OFF; no adapter fault; MOE = 0 after the session; exactly one converter start
- status: **PASS**
- timing: wall 264.2 ms, simulated 1885 ms
- evidence: results/run_20261223_142037/logs/TC01.log

```
  100001 DIAG ARM 2000 -> OK ARM result=OK mv=2000
  101820 DIAG STATUS -> OK STATUS
  101885 DIAG STATUS -> OK STATUS
```

### TC02 - Vehicle-initiated stop

- category: sil; environment: SIL host: p3_sil (real p3_app + Project 1 + Project 2 supervisor, SIMULATED converter, virtual time)
- firmware: P3-INTEGRATED fw=0.1.0 p1=STEP07-FI04 p2=S5-03C-CCM profile=BENCH 5V=0 8V=0 sha256(elf)=394e9ca69f613e38
- preconditions: charging at 2.0 V (SIL)
- input: vehicle BST (SOC reached)
- expected: output off <= 50 ms after BST; CST reason 'vehicle stop'; BSD/CSD; P1 END; no fault
- observed: ARM 2000: OK ARM result=OK mv=2000; vehicle reached CHARGING at t=100765; converter adapter RUNNING; output off 2 ms after BST request; vehicle END; CST reason [0, 0, 0, 1] (index 3 = vehicle stop); P1 END; no adapter fault
- status: **PASS**
- timing: wall 150.8 ms, simulated 1133 ms
- evidence: results/run_20261223_142037/logs/TC02.log

```
  100001 DIAG ARM 2000 -> OK ARM result=OK mv=2000
  101133 DIAG STATUS -> OK STATUS
```

### TC03 - Charger-initiated stop (diagnostic STOP)

- category: sil; environment: SIL host: p3_sil (real p3_app + Project 1 + Project 2 supervisor, SIMULATED converter, virtual time)
- firmware: P3-INTEGRATED fw=0.1.0 p1=STEP07-FI04 p2=S5-03C-CCM profile=BENCH 5V=0 8V=0 sha256(elf)=394e9ca69f613e38
- preconditions: charging at 2.0 V (SIL)
- input: UART STOP
- expected: MOE off immediately; CST reason 'manual stop'; vehicle BST/BSD; P1 END; no fault latched
- observed: ARM 2000: OK ARM result=OK mv=2000; vehicle reached CHARGING at t=100765; converter adapter RUNNING; STOP: OK STOP; MOE = 0 when STOP was answered; vehicle END; CST reason [0, 1, 0, 0] (index 1 = manual stop); P1 phase 5; no adapter fault; adapter -> Project 1 stop request (REQUEST)
- status: **PASS**
- timing: wall 149.9 ms, simulated 1124 ms
- evidence: results/run_20261223_142037/logs/TC03.log

```
  100001 DIAG ARM 2000 -> OK ARM result=OK mv=2000
  101119 DIAG STOP -> OK STOP
  101124 DIAG STATUS -> OK STATUS
```

### TC04 - BCL timeout

- category: sil; environment: SIL host: p3_sil (real p3_app + Project 1 + Project 2 supervisor, SIMULATED converter, virtual time)
- firmware: P3-INTEGRATED fw=0.1.0 p1=STEP07-FI04 p2=S5-03C-CCM profile=BENCH 5V=0 8V=0 sha256(elf)=394e9ca69f613e38
- preconditions: charging at 2.0 V (SIL)
- input: vehicle stops BCL (all else continues)
- expected: CEM with BCL timeout 0.9-1.2 s after the last BCL; output off; P1 TIMEOUT; freeze frame (trigger 3, CRC ok); COMM_TIMEOUT event
- observed: ARM 2000: OK ARM result=OK mv=2000; vehicle reached CHARGING at t=100765; converter adapter RUNNING; CEM received; CEM 1001 ms after the last BCL; CEM BCL field 1 (raw fcf0c4f0); output off; P1 phase 6 (6 = TIMEOUT); freeze trigger 3 crc_ok 1; COMM_TIMEOUT in EVENTS
- status: **PASS**
- timing: wall 292.0 ms, simulated 2128 ms
- evidence: results/run_20261223_142037/logs/TC04.log

```
  100001 DIAG ARM 2000 -> OK ARM result=OK mv=2000
  102118 DIAG STATUS -> OK STATUS
  102119 DIAG FREEZE -> OK FREEZE valid=1
  102128 DIAG EVENTS -> OK EVENTS n=32 total=32
```

### TC05 - Out-of-range demand

- category: sil; environment: SIL host: p3_sil (real p3_app + Project 1 + Project 2 supervisor, SIMULATED converter, virtual time)
- firmware: P3-INTEGRATED fw=0.1.0 p1=STEP07-FI04 p2=S5-03C-CCM profile=BENCH 5V=0 8V=0 sha256(elf)=394e9ca69f613e38
- preconditions: fresh SIL per case; ARM 2000
- input: BCL 5.0 V; 2.1 V; 1.9 V; 2.0 V/0.2 A; 2.0 V CC mode; ARM 5000
- expected: no converter start in any case; session stopped (CST); refusal reason as listed; ARM 5000 refused
- observed: 5000 mV/500 mA mode 1: no converter start; 5000 mV/500 mA mode 1: CST received; 5000 mV/500 mA mode 1: refusal CLAMPED; 2100 mV/500 mA mode 1: no converter start; 2100 mV/500 mA mode 1: CST received; 2100 mV/500 mA mode 1: refusal CLAMPED; 1900 mV/500 mA mode 1: no converter start; 1900 mV/500 mA mode 1: CST received; 1900 mV/500 mA mode 1: rejected by Project 1 (below min voltage) before the adapter; 2000 mV/200 mA mode 1: no converter start; 2000 mV/200 mA mode 1: CST received; 2000 mV/200 mA mode 1: refusal CURRENT; 2000 mV/500 mA mode 2: no converter start; 2000 mV/500 mA mode 2: CST received; 2000 mV/500 mA mode 2: refusal MODE_CC; ARM 5000: ERR ARM result=PARAM mv=0
- status: **PASS**
- timing: wall 1831.8 ms, simulated 1 ms
- evidence: results/run_20261223_142037/logs/TC05_arm.log

```
  100001 DIAG ARM 5000 -> ERR ARM result=PARAM mv=0
```

### TC06 - Demand change (SIMULATED converter only)

- category: sil; environment: SIL host: p3_sil (real p3_app + Project 1 + Project 2 supervisor, SIMULATED converter, virtual time)
- firmware: P3-INTEGRATED fw=0.1.0 p1=STEP07-FI04 p2=S5-03C-CCM profile=BENCH 5V=0 8V=0 sha256(elf)=394e9ca69f613e38
- preconditions: SIL with the host-only 5 V profile (--enable-5v); default profile for the second part
- input: 2.0 V -> 5.0 V -> 2.5 V; default profile: 2.0 V -> 5.0 V
- expected: 5 V profile: tracks 5.0 V without restart (CCS 5.0 V), 2.5 V refused -> stop; default profile: 5.0 V refused -> stop (physical transitions stay disabled)
- observed: ARM 5000: OK ARM result=OK mv=5000; vehicle reached CHARGING at t=100765; converter adapter RUNNING; CCS 5000 mV after the change; no restart (enables 1); 2.5 V: output 0, refusal VOLTAGE; ARM 2000: OK ARM result=OK mv=2000; vehicle reached CHARGING at t=100765; converter adapter RUNNING; default 5 V: output 0, refusal CLAMPED; session stopped (CST)
- status: **PASS**
- timing: wall 459.9 ms, simulated 1118 ms
- evidence: results/run_20261223_142037/logs/TC06_default.log

```
  100001 DIAG ARM 2000 -> OK ARM result=OK mv=2000
```

### TC07 - Hardware overcurrent propagation, CLEAR, no automatic restart

- category: sil; environment: SIL host: p3_sil (real p3_app + Project 1 + Project 2 supervisor, SIMULATED converter, virtual time)
- firmware: P3-INTEGRATED fw=0.1.0 p1=STEP07-FI04 p2=S5-03C-CCM profile=BENCH 5V=0 8V=0 sha256(elf)=394e9ca69f613e38
- preconditions: charging (SIL)
- input: COMP1 forced high (simulated break), then released; CLEAR; new BCL
- expected: output off; CST fault stop; freeze frame trigger 2; CLEAR -> OFF; converter not restarted
- observed: ARM 2000: OK ARM result=OK mv=2000; vehicle reached CHARGING at t=100765; converter adapter RUNNING; output off; converter fault 0x8 (HW_OC); CST reason [0, 0, 1, 0] (index 2 = fault stop); freeze trigger 2; CLEAR: OK CLEAR result=PENDING; after CLEAR: OFF fault 0x0; no automatic restart
- status: **PASS**
- timing: wall 272.7 ms, simulated 2150 ms
- evidence: results/run_20261223_142037/logs/TC07.log

```
  100001 DIAG ARM 2000 -> OK ARM result=OK mv=2000
  101129 DIAG FREEZE -> OK FREEZE valid=1
  101130 DIAG CLEAR -> OK CLEAR result=PENDING
```

### TC08 - Valid session without ARM

- category: sil; environment: SIL host: p3_sil (real p3_app + Project 1 + Project 2 supervisor, SIMULATED converter, virtual time)
- firmware: P3-INTEGRATED fw=0.1.0 p1=STEP07-FI04 p2=S5-03C-CCM profile=BENCH 5V=0 8V=0 sha256(elf)=394e9ca69f613e38
- preconditions: fresh SIL
- input: complete session, no ARM
- expected: converter never started; refusal NOT_ARMED; CST
- observed: no converter start; refusal NOT_ARMED; CST received
- status: **PASS**
- timing: wall 388.7 ms, simulated 3000 ms
- evidence: results/run_20261223_142037/logs/TC08.log

```
  101017 C->V   101018 181DF456 8 00 00 00 00 04 03 02 01
  101267 C->V   101268 181DF456 8 00 00 00 00 04 03 02 01
  101517 C->V   101518 181DF456 8 00 00 00 00 04 03 02 01
  101767 C->V   101768 181DF456 8 00 00 00 00 04 03 02 01
  102017 C->V   102018 181DF456 8 00 00 00 00 04 03 02 01
  102267 C->V   102268 181DF456 8 00 00 00 00 04 03 02 01
  102517 C->V   102518 181DF456 8 00 00 00 00 04 03 02 01
  102767 C->V   102768 181DF456 8 00 00 00 00 04 03 02 01
```

### TC09 - CAN bus-off while charging

- category: sil; environment: SIL host: p3_sil (real p3_app + Project 1 + Project 2 supervisor, SIMULATED converter, virtual time)
- firmware: P3-INTEGRATED fw=0.1.0 p1=STEP07-FI04 p2=S5-03C-CCM profile=BENCH 5V=0 8V=0 sha256(elf)=394e9ca69f613e38
- preconditions: charging (SIL)
- input: fake HAL bus-off
- expected: output off within 5 ms; adapter fault BUS_OFF (0x40)
- observed: ARM 2000: OK ARM result=OK mv=2000; vehicle reached CHARGING at t=100765; converter adapter RUNNING; output off; adapter faults 0x40
- status: **PASS**
- timing: wall 106.6 ms, simulated 823 ms
- evidence: results/run_20261223_142037/logs/TC09.log

```
  100001 DIAG ARM 2000 -> OK ARM result=OK mv=2000
```

### TC10 - Control-ISR stall and invalid measurement while charging

- category: sil; environment: SIL host: p3_sil (real p3_app + Project 1 + Project 2 supervisor, SIMULATED converter, virtual time)
- firmware: P3-INTEGRATED fw=0.1.0 p1=STEP07-FI04 p2=S5-03C-CCM profile=BENCH 5V=0 8V=0 sha256(elf)=394e9ca69f613e38
- preconditions: charging (SIL)
- input: simulated ISR stop; separately measurement status error
- expected: output off; adapter fault ISR_STALL / MEAS_STALE; session stopped
- observed: ARM 2000: OK ARM result=OK mv=2000; vehicle reached CHARGING at t=100765; converter adapter RUNNING; stall: output off; stall: adapter faults 0x8; ARM 2000: OK ARM result=OK mv=2000; vehicle reached CHARGING at t=100765; converter adapter RUNNING; invalid measurement: output off; session stopped (CST)
- status: **PASS**
- timing: wall 252.3 ms, simulated 1128 ms
- evidence: results/run_20261223_142037/logs/TC10_meas.log

```
  100001 DIAG ARM 2000 -> OK ARM result=OK mv=2000
```

### HW3-P1 - G474 passive diagnostics (three-board bench)

- category: hw_comm; environment: NUCLEO-G474RE + Buck Rev B (owner)
- firmware: p3_fw
- preconditions: owner-operated bench
- input: -
- expected: see docs/HARDWARE_HANDOVER.md
- observed: -
- status: **NOT RUN** - no hardware run in this session (not authorized / not executed)
- timing: wall - ms, simulated - ms
- evidence: -

### HW3-P2 - Unarmed session with the F103 B tc01 vehicle (no output)

- category: hw_comm; environment: NUCLEO-G474RE + Buck Rev B (owner)
- firmware: p3_fw
- preconditions: owner-operated bench
- input: -
- expected: see docs/HARDWARE_HANDOVER.md
- observed: -
- status: **NOT RUN** - no hardware run in this session (not authorized / not executed)
- timing: wall - ms, simulated - ms
- evidence: -

### HW3-TC01 - TC01 with the F103 B vehicle at 2.0 V

- category: hw_power; environment: NUCLEO-G474RE + Buck Rev B (owner)
- firmware: p3_fw
- preconditions: owner-operated bench
- input: -
- expected: see docs/HARDWARE_HANDOVER.md
- observed: -
- status: **NOT RUN** - no hardware run in this session (not authorized / not executed)
- timing: wall - ms, simulated - ms
- evidence: -

### HW3-TC02 - TC02 with the F103 B vehicle at 2.0 V

- category: hw_power; environment: NUCLEO-G474RE + Buck Rev B (owner)
- firmware: p3_fw
- preconditions: owner-operated bench
- input: -
- expected: see docs/HARDWARE_HANDOVER.md
- observed: -
- status: **NOT RUN** - no hardware run in this session (not authorized / not executed)
- timing: wall - ms, simulated - ms
- evidence: -

### HW3-TC03 - TC03 with the F103 B vehicle at 2.0 V

- category: hw_power; environment: NUCLEO-G474RE + Buck Rev B (owner)
- firmware: p3_fw
- preconditions: owner-operated bench
- input: -
- expected: see docs/HARDWARE_HANDOVER.md
- observed: -
- status: **NOT RUN** - no hardware run in this session (not authorized / not executed)
- timing: wall - ms, simulated - ms
- evidence: -

### HW3-TC04 - TC04 with the F103 B vehicle at 2.0 V

- category: hw_power; environment: NUCLEO-G474RE + Buck Rev B (owner)
- firmware: p3_fw
- preconditions: owner-operated bench
- input: -
- expected: see docs/HARDWARE_HANDOVER.md
- observed: -
- status: **NOT RUN** - no hardware run in this session (not authorized / not executed)
- timing: wall - ms, simulated - ms
- evidence: -

### HW3-TC05A - TC05A with the F103 B vehicle at 2.0 V

- category: hw_power; environment: NUCLEO-G474RE + Buck Rev B (owner)
- firmware: p3_fw
- preconditions: owner-operated bench
- input: -
- expected: see docs/HARDWARE_HANDOVER.md
- observed: -
- status: **NOT RUN** - no hardware run in this session (not authorized / not executed)
- timing: wall - ms, simulated - ms
- evidence: -

### HW3-TC05B - TC05B with the F103 B vehicle at 2.0 V

- category: hw_power; environment: NUCLEO-G474RE + Buck Rev B (owner)
- firmware: p3_fw
- preconditions: owner-operated bench
- input: -
- expected: see docs/HARDWARE_HANDOVER.md
- observed: -
- status: **NOT RUN** - no hardware run in this session (not authorized / not executed)
- timing: wall - ms, simulated - ms
- evidence: -

### HW3-TC05C - TC05C with the F103 B vehicle at 2.0 V

- category: hw_power; environment: NUCLEO-G474RE + Buck Rev B (owner)
- firmware: p3_fw
- preconditions: owner-operated bench
- input: -
- expected: see docs/HARDWARE_HANDOVER.md
- observed: -
- status: **NOT RUN** - no hardware run in this session (not authorized / not executed)
- timing: wall - ms, simulated - ms
- evidence: -

### HW3-TC06 - TC06 with the F103 B vehicle at 2.0 V

- category: hw_power; environment: NUCLEO-G474RE + Buck Rev B (owner)
- firmware: p3_fw
- preconditions: owner-operated bench
- input: -
- expected: see docs/HARDWARE_HANDOVER.md
- observed: -
- status: **NOT RUN** - no hardware run in this session (not authorized / not executed)
- timing: wall - ms, simulated - ms
- evidence: -

