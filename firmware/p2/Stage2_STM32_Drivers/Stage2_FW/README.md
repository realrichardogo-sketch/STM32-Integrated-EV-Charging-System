# Project 2 — Stage 2 firmware (S2-1 PWM test, S2-2 safety-capable open loop, S2 closed loop)

STM32G474RE on NUCLEO-G474RE. Independent build targets from one CMake project:

| Target | Scope | Status |
|---|---|---|
| `p2_s2_1_pwm` | S2-1: TIM1 centre-aligned 50 kHz PWM on PA8, PB5 marker per 100 µs, explicit test enable, fixed duties, ZERO/STOP output disable. No protection. | Frozen; built. **Bench CONDITIONAL PASS** (owner-reported, bare board; R1 reset pulses OPEN). See `docs/S2_1_BENCH_HANDOFF.md` §6 and `../results/s2_1_bench/S2_1_BENCH_VALIDATION_REPORT.md` |
| `p2_s2_2_fw` | S2-2: ADC1 (VIN, VOUT, current), OPAMP3 ×16, COMP1 + DAC3 → TIM1 break (1.5 A, latched), Stage 1 meas/fault/ramp, open-loop feed-forward duty with 40 V/s soft start to 2/5/8 V, safe STOP/FAULT, MOE-clearing exception handlers; r2: coherent ADC snapshot, BENCH D50 break test mode, stale-command rejection | r3 (r2 + MOE read-back fix): **standalone bench 2026-12-08, key functions demonstrated; formal S2-2 acceptance open** (`docs/S2_2_HANDOFF.md` §7) |
| `p2_s2_cl_fw` | S2 closed loop: frozen Stage 1 `converter_step()` (PI, ramp, fault, meas) in the 10 kHz control ISR on the S2-2 r3 drivers (ADC, OPAMP3, COMP1/DAC3 break, PWM with MOE read-back fix); S2-2 mailbox protocol; no BENCH D50 | built and host-tested; r1 owner bench run: ISR time 0xD51 cycles = 20.053 µs, **fails the < 20 µs limit** (max on the START tick); r2 candidate (telemetry formatting moved to main) built and host-tested, not flashed (`../results/s2_cl_r2_build/`, §9); powered use BLOCKED (`docs/S2_CL_INTEGRATION.md`) |
| `p2_s2_cl_diag_fw` | ISR timing diagnostic build of `p2_s2_cl_fw` (`P2_CL_ISR_DIAG`): same control code; records the tick that sets a new `isr_cycles_max` in `g_cl_isr_diag` (`0x20000188`) | built, archived in `../results/s2_cl_isr_diag_build/`; not flashed (`docs/S2_CL_INTEGRATION.md` §8) |

**The Buck power stage must stay disconnected.** S2-1 has bare-board bench results (CONDITIONAL
PASS); S2-2 r3 has owner-reported bare-board results (key standalone functions demonstrated,
formal acceptance open).

## Build

```bash
cd ~/projects/project2/Stage2_STM32_Drivers/Stage2_FW   # canonical working directory
cmake --preset fw-release && cmake --build --preset fw-release   # -O2 -g
cmake --preset fw-debug   && cmake --build --preset fw-debug     # -Og -g3 (debugger)
```

| Item | Detail |
|---|---|
| Toolchain | arm-none-eabi-gcc 10.3.1, CMake 3.22, Ninja |
| Warnings | Stage 1 warning set (`cmake/P2Warnings.cmake`, `-Werror`) on all project sources |
| Artifacts (local build) | `build/<preset>/p2_s2_1_pwm.*` and `build/<preset>/p2_s2_2_fw.{elf,hex,bin,map}`, created by the commands above |
| Preserved S2-1 artifacts (hashes in `docs/S2_1_BENCH_HANDOFF.md`) | `../results/s2_1_build/<preset>/p2_s2_1_pwm.{elf,hex,bin,map}` |
| Preserved S2-2 artifacts | r3 (bench firmware): `../results/s2_2_r3_build/`; r2: `../results/s2_2_r2_build/<preset>/p2_s2_2_fw.{elf,hex,bin,map}`, `SHA256SUMS.txt`; r1 (superseded): `../results/s2_2_build/` |
| Stage 1 sources (S2-2) | compiled unchanged from `../../Stage1_SW_Simulation/Stage1_SW` (`meas.c`, `fault.c`, `ramp.c`); Stage 1 portability gate runs on the library |
| Host tests (S2-2 pure logic, S2 closed-loop tick) | `cmake -S tests_host -B /tmp/s22host -G Ninja && cmake --build /tmp/s22host && ctest --test-dir /tmp/s22host` (`test_s22`, `test_cl`) |
| Closed-loop target build | `cmake --preset fw-release -B build/s2cl-release && cmake --build build/s2cl-release --target p2_s2_cl_fw` (any preset directory also builds it) |
| ISR timing diagnostic build | `cmake --preset fw-release -B build/s2cl-diag-release && cmake --build build/s2cl-diag-release --target p2_s2_cl_diag_fw` |

## Layout

```text
src/board.h          pins, timer constants, duty -> CCR1 table (compile-time checked)
src/clock.c/.h       HSI16 -> PLL -> 170 MHz (range 1 boost, 4 flash wait states)
src/pwm_test.c/.h    TIM1 CH1 PWM, PB5 marker ISR, STOP / ZERO / D10 / D50 / D80
src/main.c           B1 button and debugger mailbox, LD2 status, fault handlers (clear MOE)
src/s2_2/            S2-2 only:
  s22_config.h       peripheral routing codes with ST document references, OC threshold, VREF+ window
  s22_logic.c/.h     pure helpers: duty -> CCR1, VREF+ / DAC code / count normalization, feed-forward
  ol_ctrl.c/.h       open-loop supervisor = Stage 1 converter state machine with feed-forward duty
  s22_analog.c       ADC1, VREFINT, DAC3, OPAMP3, COMP1
  s22_pwm.c          TIM1 PWM + COMP1 break (S2-1 timer setup plus break chain)
  s22_time.c         DWT cycle-counter time base
  s22_hw.h           hardware-layer interface and context rules
  main_s22.c         start-up, 10 kHz control ISR, mailbox, B1/LD2, ISR-stall supervision, handlers
src/s2_cl/           S2 closed loop only (uses the s2_2 drivers above unchanged):
  cl_ctrl.c/.h       pure control tick: converter_step() once + PWM decision (host-tested)
  main_cl.c          start-up, 10 kHz control ISR with the frozen converter, mailbox, B1/LD2, handlers
tests_host/          host unit tests: s22_logic.c and ol_ctrl.c (test_s22); cl_ctrl.c with the frozen
                     Stage 1 converter/PI (test_cl)
third_party/stm32cubeg4/  unmodified ST CMSIS device header, system file, startup, linker script,
                     and Arm CMSIS core headers, copied from STM32CubeG4 FW.G4.1.6.3
                     (licences included; hashes in VENDOR_SHA256SUMS.txt)
```

## Operation (S2-1; for S2-2 see `docs/S2_2_HANDOFF.md` §5.1)

**B1 (PC13) button**
* Long press (≥ 1 s): enables the test (STOP → 50 % duty), or returns to STOP from any enabled
  state.
* Short press, while enabled: cycles D50 → D10 → D80 → ZERO.

**Debugger mailbox**
* Write `g_p2_cmd`, even while the core runs (OpenOCD `mww`):

  | Value | Command |
  |---|---|
  | 1 | STOP |
  | 2 | ENABLE (→ D50) |
  | 3 | ZERO |
  | 4 | D10 |
  | 5 | D50 |
  | 6 | D80 |

* The result is written to `g_p2_cmd_result` (1 = accepted, 2 = refused).
* The addresses differ per build; read them from the `.map` file.

**LD2 (PA5)**

| LD2 | Meaning |
|---|---|
| On | PWM output enabled |
| 1 Hz blink | Enabled, ZERO duty |
| Off | STOP |
