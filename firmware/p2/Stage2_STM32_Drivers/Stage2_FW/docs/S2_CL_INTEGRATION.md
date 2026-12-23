# S2 closed-loop integration — `p2_s2_cl_fw` (frozen Stage 1 controller on the S2-2 drivers)

Status (2026-12-08): **implemented, built and host-tested. Owner bench run (bare board): ISR
timing FAILED the < 20 µs limit (`isr_cycles_max` 0xD51 = 20.053 µs, owner-reported; §8).** A
diagnostic build `p2_s2_cl_diag_fw` located the maximum on the START tick (owner-reported, §8.5).
r2 candidate (§9): mV/mA telemetry formatting moved from the ISR to main; built and host-tested,
**not flashed, not measured**. **Powered Buck integration remains BLOCKED**: the
power-stage safety and current-limiting issues are unresolved (`S2_2_HANDOFF.md` §8 B3, B7, B9).
The Buck PCB stays unpowered and J3 disconnected.

Evidence classes as in `S2_2_HANDOFF.md`: [SRC] code review, [BUILD] built ELF, [HOST] host
tests with simulated inputs, [BENCH] physical measurement.

## 1. What was added

| Item | Path |
|---|---|
| Closed-loop firmware target `p2_s2_cl_fw` | `CMakeLists.txt` (new section at the end; S2-1 and S2-2 sections unchanged) |
| Frozen controller library `p2_stage1_cl` | Stage 1 `meas.c`, `fault.c`, `ramp.c`, `pi.c`, `converter.c` compiled unchanged from `Stage1_SW_Simulation/Stage1_SW`; Stage 1 portability gate applied |
| Control tick (pure, host-tested) | `src/s2_cl/cl_ctrl.{h,c}` |
| Firmware main, control ISR, mailbox, B1, stall supervision | `src/s2_cl/main_cl.c` |
| Debugger-address check | `cmake/check_cl_symbols.cmake` |
| Host tests | `tests_host/test_cl.c` (target `test_cl` in `tests_host/CMakeLists.txt`) |

**Reused unchanged from S2-2 r3:**
* `s22_analog.c`: ADC1 injected sequence on TIM1 TRGO2, VREF+, DAC3, OPAMP3, COMP1;
* `s22_pwm.c`: TIM1 with COMP1 break, AOE = 0, OSSI = 1, and the r3 MOE read-back fix;
* `s22_time.c`, `s22_logic.c` (count normalization, duty → CCR1, mailbox freshness), S2-1 `clock.c`;
* the generated safe vector table (`s22_vectors.c`, 104 vectors → MOE off and halt).

`src/s2_2/` and the S2-2 target are not modified; the rebuilt `p2_s2_2_fw` is byte-identical to
the r3 archive (§4).

**Not in this target:** BENCH D50 (mailbox code 7 returns 8, unknown). It stays in `p2_s2_2_fw`.

## 2. Control path [SRC]

Start-up: the same order as S2-2. `converter_init()` runs inside `cl_ctrl_init()` in `init_()`,
**before** TIM1 and the ADC interrupt are started. Any init error leaves PWM unconfigured.

Control ISR (ADC1 JEOS, 10 kHz, priority 0; the converter is owned by the ISR):

1. Raw ADC snapshot `g_cl_adc` (S2-2 protocol).
2. Mailbox: at most one request; stale or torn requests are acknowledged with 9 and never
   executed (S2-2 tag and 5 ms age rule).
3. CLEAR that reaches the converter on this tick: the driver clears BIF only while COMP1 is low
   (S2-0 M5), before the sample is judged.
4. `conv_input_t` with **three distinct inputs**: `meas_from_adc()` result **and** status, live
   COMP1 level, TIM1 BIF. An invalid sample is passed unchanged; the frozen fault module latches
   FAULT_MEAS.
5. `cl_ctrl_step()` calls `converter_step()` **exactly once** (two mutually exclusive call sites
   in the Release disassembly: normal and not-initialized).
6. The decision is applied with the S2-2 PWM driver:

| Decision | When | Driver action |
|---|---|---|
| OFF | status ≠ CONV_OK, `pwm_enable` false (OFF, FAULT), not SOFT_START/RUN, or non-finite duty | `s22_pwm_output_off()`: MOE = 0, CCR1 = ARR + 1 |
| ENABLE | first active tick after an accepted START | CCR1 preload, then `s22_pwm_output_on()` (refused while BIF or COMP1 is active; MOE written once, fails closed) |
| UPDATE | later active ticks | CCR1 preload only; MOE is checked |

* **Duty:** Q1 conduction time. CCR1 = `s22_duty_to_ccr(duty)` (PWM mode 2: CCR1 = ARR − round(ARR ×
  duty); duty 0 → ARR + 1, no pulse; limited to 0.80 → CCR1 340). The conversion stays in the
  driver helper.
* **Output loss:** if the enable is refused or MOE is found cleared while active (hardware break,
  B1, stall supervisor), the ISR turns the output off and an internal STOP is passed on the next
  tick in place of a mailbox command. The mailbox request then waits one tick, so it is still one
  command per tick. If BIF is visible on that tick, the converter latches FAULT_HW_OC first and
  rejects the STOP: **FAULT wins**.
* **Restart:** PWM is enabled only by a new accepted START. CLEAR leads to OFF (frozen converter
  rule), never to RUN.
* **Interlocks kept:** COMP1 → TIM1 break (hardware, independent of software); the driver refuses
  MOE while BIF or COMP1 is active; START needs VIN 10.5…13.5 V, a 2…8 V setpoint and no
  latched or present fault; VIN UV/OV, OV, tracking OV, OC, no-output, MEAS, HW_OC from the frozen
  fault module; B1 clears MOE from main; main clears MOE if the ISR stalls > 2 ms; exceptions →
  MOE off and halt.

## 3. Debugger interface (Release and Debug, checked after linking)

Same addresses and word layouts as S2-2 (`S2_2_HANDOFF.md` §5.1), with new names:

| Symbol | Address | Notes |
|---|---|---|
| `g_cl` telemetry (32 words) | `0x20000020` | `g_s22` layout; magic `0x5332434C` "S2CL". From r2: `vin_mv` … `vset_mv` (+0x2C … +0x40) are formatted by main from one coherent ISR tick (§9); all other words are written by the ISR |
| `g_cl_cmd` | `0x200000A0` | 1 STOP, 2 START, 3 CLEAR, 4/5/6 SET 2/5/8 V |
| `g_cl_cmd_result` | `0x200000A4` | results as S2-2 (1 accepted … 9 stale) |
| `g_cl_adc` | `0x200000A8` | coherent raw snapshot (as `g_s22_adc`) |
| `g_cl_dbg` (8 words) | `0x200000BC` | `conv_status`, `conv_errors`, `output_losses`, `internal_stops`, `stale_discards`, `deferred_cmds`, `sw_off_isr`, `sw_off_main` |

## 4. Build and regression record (2026-12-08)

```bash
cd ~/projects/project2/Stage2_STM32_Drivers/Stage2_FW
# closed-loop target, own build directories
cmake --preset fw-release -B build/s2cl-release && cmake --build build/s2cl-release --target p2_s2_cl_fw --clean-first
cmake --preset fw-debug   -B build/s2cl-debug   && cmake --build build/s2cl-debug   --target p2_s2_cl_fw --clean-first
# existing targets, existing preset directories
cmake --preset fw-release && cmake --build --preset fw-release --clean-first --target p2_s2_2_fw p2_s2_1_pwm
cmake --preset fw-debug   && cmake --build --preset fw-debug   --clean-first --target p2_s2_2_fw p2_s2_1_pwm
# host tests (plain and ASan + UBSan)
cmake -S tests_host -B /tmp/clhost -G Ninja [-DP2_ENABLE_SANITIZERS=ON] && cmake --build /tmp/clhost && ctest --test-dir /tmp/clhost
# frozen Stage 1 suite, out of tree
cd ../../Stage1_SW_Simulation/Stage1_SW && cmake --preset <debug|release|asan> -B /tmp/s1_<p> && cmake --build /tmp/s1_<p> && ctest --test-dir /tmp/s1_<p>
```

| Check | Result |
|---|---|
| `p2_s2_cl_fw` Release / Debug | 0 warnings, 0 errors (`-Werror`); flash 10 264 B / 15 068 B (text + data); RAM 1 928 B; debugger addresses as documented; Stage 1 portability gate PASSED for `p2_stage1_cl` |
| `p2_s2_cl_fw` vectors [BUILD] | 104 → `p2_unexpected_irq`; no `Default_Handler`; ADC1_2 vector → the closed-loop ISR |
| `p2_s2_2_fw` Release and Debug | 0 warnings; HEX, BIN and ELF **byte-identical** to `results/s2_2_r3_build/` |
| `p2_s2_1_pwm` | hex/bin identical to `results/s2_1_build/` |
| Archives | `s2_2_r3_build`, `s2_2_r2_build`, `s2_2_build` SHA256SUMS verify |
| Host tests, plain and ASan + UBSan | `test_s22` 13 tests / 2465 checks, `test_cl` 10 tests / 22 777 checks; 0 failures; CTest 2/2 |
| Stage 1 CTest (debug, release, asan) | 10/10 each; Stage 1 tree unchanged |
| `git diff --check` | clean |

Release build-directory hashes (not archived): ELF `56124f1f4fef7201…`, HEX `fa01db6b4276cfcb…`,
BIN `566dc3be2d16a56e…`. Archive a copy before any approved flashing.

**`test_cl` coverage [HOST, simulated inputs only]:** OFF after init; START refusals (no
setpoint, VIN 10.28 V); zero-reference soft start (4 mV first step, then 4 mV/tick, CCR1 =
driver mapping, first tick no pulse); ideal-plant ramp to RUN in 1250 ticks; duty saturation at
CCR1 340 and the 100 ms no-output FAULT with output off; STOP → OFF with no restart for 1000 ticks;
break flag → FAULT and output off on the same tick, START/STOP rejected in FAULT; COMP1 high with
MOE lost before BIF is seen; invalid measurement → FAULT_MEAS; CLEAR refused while BIF is set,
accepted after, then OFF for 2 s with no restart until a fresh START; failed enable → output off,
internal STOP, mailbox command deferred one tick; uninitialized object and NULL arguments → output
off.

## 5. Supported only by code review or host tests

* the whole closed-loop target: ISR timing (`isr_cycles_max`), MOE handling, mailbox behaviour
  and every state transition above are [SRC] and [HOST] only;
* the internal-STOP path after an output loss, and the one-tick command deferral;
* PI behaviour: Stage 1 nominal-model gains only ([HOST] / Stage 1 simulation); no plant on the
  bench;
* that the hardware break path behaves as in r3: the driver code is byte-identical to r3, but this
  image itself has not been measured.

## 6. Bench evidence that exists (r3 baseline only)

The r3 owner-reported dynamic break capture and register readings (`S2_2_HANDOFF.md` §7.2; captures
OWNER-HELD / PENDING IMPORT) support the r3 baseline:
* BENCH D50 on the pin at 50.104 kHz / 50.1 %, then a sustained low after PB0 = 170.6 mV;
* COMP1/BIF/MOE 1/1/0 and BDTR `0x3400`, with `sw_off_isr` = `sw_off_main` = 0 (hardware
  attribution);
* no restart before CLEAR and a fresh enable; STOP → BDTR `0x3400`, PA8 low.

This is evidence for `p2_s2_2_fw` r3, not for `p2_s2_cl_fw`.

## 7. Still open

* **Carried open from S2-2:**
  * formal ADC sampling phase (P1, P2);
  * numeric break shutdown latency (K2);
  * measured trip point (K1);
  * reset-related PA8 pulses (DEFECT-S2-001, R1–R3);
  * K1b, K3, K4, K7, K8, and the rest of K5/K6;
  * F0, S0, A1–A3, M0;
  * debug halt;
  * import of the r3 captures and programming record;
  * the unresolved r2 start-up offset error (`init_err` 0x20).
* **New for `p2_s2_cl_fw`**, all bare-board and only after owner approval:
  * F0-equivalent start-up readout;
  * `isr_cycles_max` < 20 µs: **FAILED** in the owner-reported run (0xD51; §8); diagnosis open;
  * PB5 cadence;
  * STOP/OFF with PA8 low;
  * START refused at PA1 = 0 V (result 4);
  * START with PA1 on a VIN-equivalent divider (10.5…13.5 V equivalent) and PA0 = 0 V: soft start
    from CCR1 off, duty rising to 0.80 (CCR1 340), then the no-output FAULT after the ramp plus
    100 ms with PA8 low;
  * break during soft start → FAULT, PA8 low, no restart;
  * CLEAR → OFF without restart;
  * a fresh START needed;
  * B1 and the stall supervision.
* **Powered Buck integration: BLOCKED** (current-limiting network: PCB input 10.28 V < 10.5 V
  START minimum and the 1.93 V idle drop unexplained; L1 Isat unqualified; S2-2 acceptance open).

## 8. ISR timing overrun investigation (2026-12-08)

### 8.1 Owner-reported observation [BENCH, owner-reported; raw reads not imported]

`p2_s2_cl_fw` Release (ELF SHA-256 `56124f1f…`), NUCLEO-G474RE bare board, PA1 on a simulated valid
VIN, A0 (PA0) grounded, Buck unpowered:

| Point (cumulative since a fresh reset) | `g_cl.isr_cycles_max` (+0x68) | µs at 170 MHz |
|---|---|---|
| OFF | 0x8A8 = 2216 | 13.04 |
| after SET 2 V | 0x967 = 2407 | 14.16 |
| after START (run ended in FAULT_NO_OUTPUT, PWM off) | 0xD51 = 3409 | **20.053** (limit < 20 µs = 3400 cycles) |

The maximum is cumulative, so the existing evidence cannot tell which tick set 0xD51. The
START → FAULT window (≈ 50 ms ramp to 2 V at 40 V/s + 100 ms no-output timer ≈ 1500 ticks)
contains the START tick, ≈ 500 SOFT_START ticks, the SOFT_START → RUN tick, ≈ 1000 RUN ticks (duty
saturated at 0.80, A0 grounded) and the RUN → FAULT tick.

### 8.2 Static review [SRC] [BUILD]

**Timing boundaries** (Release disassembly, `ADC1_2_IRQHandler` at `0x08000344`):
* start: `bl s22_cycles` at `0x0800034a`, after exception entry and the prologue
  (`stmdb` of 9 registers, `sub sp`);
* end: `bl s22_cycles` at `0x080007aa`, after all telemetry stores, before the `isr_cycles_max`
  compare and the PB5-low store;
* not in the interval: exception entry/exit (≥ 12 cycles each), the prologue/epilogue, the compare
  and PB5 low. The real CPU occupancy per tick is therefore somewhat **larger** than
  `isr_cycles_max`.
* 313 static instructions between the two reads in the ISR itself, plus the called functions;
  no soft-float or libm calls (portability gate), 6 `vdiv.f32` per tick (3 normalization, 3 in
  `meas_from_adc`), no loops except the bounded MOE read-back in `s22_pwm_output_on()` and the
  10-entry scan in `fault_primary()`.

**Paths per tick type** (every tick: ADC read, snapshot, mailbox check, normalization ×3,
`meas_from_adc`, COMP1/BIF reads, `cl_ctrl_step` → `converter_step` → `fault_evaluate`, the three
fault getters, telemetry with six `milli_()` conversions, BIF/MOE reads):

| Tick | Additional work |
|---|---|
| OFF, no command | `do_command_` returns at once; action OFF → `isr_output_off_()` (MOE read, BDTR RMW, CCR1 store) |
| SET 2 V | mailbox path, `setpoint_valid_`, store `vset_v`; `post_cmd_` result write |
| START (OFF → SOFT_START) | `do_start_`: setpoint and VIN checks, `fault_latched_mask` + `fault_present_mask`, `pi_reset`, `ramp_reset`, `ramp_set_target`; then `ramp_step`, `pi_step`, duty clamp, `ramp_at_target`; `s22_duty_to_ccr`; action ENABLE: CCR1 store, `s22_pwm_output_on()` (BIF + COMP1 check, one MOE write, then up to 16 polls of SR / COMP1_CSR / BDTR); nonzero `duty_x1e4` conversion |
| SOFT_START / RUN steady | `ramp_step`, `pi_step` (saturation branches in RUN with A0 grounded), clamp, `ramp_at_target`, `s22_duty_to_ccr`, action UPDATE: CCR1 store, MOE read; `duty_x1e4` conversion |
| SOFT_START → RUN | as steady, state change in `converter_step` |
| RUN → FAULT_NO_OUTPUT | `fault_evaluate` latch branch; state FAULT before step 4, so **no** `ramp_step`/`pi_step`; action OFF → `isr_output_off_()` finds MOE set (`sw_off_isr` + 1), MOE clear, CCR1 off |

**Hypotheses (not verified):**
* **H1 (main suspect):** execution is bounded by flash instruction fetch. 4 wait states at 170 MHz;
  the ART instruction cache is 1 KB, but the code executed per tick (ISR 1452 B, `converter_step`
  942 B, `fault_evaluate` 868 B, `pi_step` 408 B, `meas_from_adc` 368 B, `cl_ctrl_step` 256 B,
  plus helpers) is several KB, and main runs between ticks. Most of each tick would then run from a
  cold cache, so the time grows roughly with the amount of code executed. That would explain why an
  OFF tick already takes ≈ 2200 cycles and why the active paths (ramp + PI + CCR mapping + UPDATE /
  ENABLE) add ≈ 1000.
* **H2:** the START tick is the longest: `do_start_` + resets + `s22_pwm_output_on()` with an unknown
  number of MOE read-back polls (r3 only showed that it succeeds, not after how many polls).
* **H3:** steady RUN ticks with PI saturation (A0 grounded) take about as long as the START tick,
  so the limit fails on most active ticks, not just one.
* **H4 (less likely):** the RUN → FAULT tick: the fault latch is added, but ramp/PI are skipped.
* **H5:** OpenOCD memory reads while the core runs compete with the ISR's bus accesses and add
  cycles on single ticks.

### 8.3 Diagnostic build `p2_s2_cl_diag_fw` [BUILD] (not flashed)

Same sources as `p2_s2_cl_fw`; `main_cl.c` is compiled with `P2_CL_ISR_DIAG=1` (CMake target
`p2_s2_cl_diag_fw`). Control and protection code is unchanged. Without the define the source
builds to the original image: HEX and BIN byte-identical, and ELF code, data and symbols identical
(only the embedded build path differs).

**Changes in the diagnostic image:**
* **Before t0:** 4 instructions store the converter state (`s_diag_entry_state`) before the first
  `s22_cycles()` call: 2 literal loads, `ldrb`, `str`. They lengthen interrupt latency, not the
  measured interval.
* **Inside the measured interval:** no instructions added for the diagnostic itself, but 319
  static instructions instead of 313 (`isr_original_…dis` vs `isr_and_diag_record…dis` in the
  archive). The register allocator changed, because one register now holds `&s_cl` and the frame
  grew by 8 bytes. This adds a few register moves and stack stores, and a few 16-bit encodings
  became 32-bit.
* **Flash layout:** the ISR keeps its start address `0x08000344`, but it is 44 bytes longer and
  `diag_record_` (184 B) follows it, so the controller functions moved by +240 bytes
  (`converter_step` `0x08001d58` → `0x08001e48`). Under H1 a different cache-line alignment can change
  the absolute cycle count by some tens of cycles. Compare the diagnostic `isr_cycles_max` with 0xD51
  before using it as absolute evidence.
* **After PB5 low** (outside the interval and the PB5 pulse): `diag_record_()`, 71 instructions
  at most, writes the per-tick values, the record of each new maximum and a ring of state-transition
  ticks.
* **Debugger interface:** documented addresses unchanged (post-build check). New: `g_cl_isr_diag` at
  `0x20000188` (31 words), checked after linking.
* **Size:** text 10 500 B, RAM 2 056 B; 0 warnings.

`g_cl_isr_diag` at `0x20000188` (`mdw 0x20000188 31`):

| Off | Word | Meaning |
|---|---|---|
| 0x00 | magic | `0x434C4447` "CLDG" |
| 0x04 | max_cycles | same value as `g_cl.isr_cycles_max` |
| 0x08 | max_tick | `g_cl.isr_count` of that tick |
| 0x0C / 0x10 | entry_state / exit_state | 0 OFF, 1 SOFT_START, 2 RUN, 3 FAULT |
| 0x14 | cmd_src | 0 none, 1 mailbox, 2 internal STOP |
| 0x18 | cmd_type | command actually passed to `converter_step`: 0 NONE, 1 START, 2 STOP, 3 CLEAR, 4 SET_VREF (converter codes, not mailbox codes) |
| 0x1C | cmd_result | 0 none, 1 accepted, 2 state, 3 param, 4 VIN, 5 fault, 6 unsafe |
| 0x20 | pwm_action | 0 OFF, 1 ENABLE, 2 UPDATE |
| 0x24 | moe_after | TIM1 MOE at the end of that tick |
| 0x28 / 0x2C | fault_primary / fault_latched | `fault_code_t` (9 = NO_OUTPUT) / FAULT_BIT mask (`0x200` = NO_OUTPUT) |
| 0x30 | ccr | CCR1 decided on that tick |
| 0x34 | max_records | number of new-maximum events |
| 0x38 / 0x3C / 0x40 | max_off / max_enable / max_update | maximum per PWM action (`max_enable` = the START tick) |
| 0x44 | last_cycles | most recent tick |
| 0x48 | trans_count | ticks with exit state ≠ entry state |
| 0x4C … 0x78 | trans[4] | ring, slot = (n − 1) & 3 for the n-th transition: {tick, (entry << 8) \| exit, cycles} |

Archived (not committed): `results/s2_cl_isr_diag_build/` with the ELF, HEX, BIN, map, build log,
both ISR disassemblies and `SHA256SUMS.txt`:
* ELF `cbec4eb873c59ae5d848da9b5f681a5efd78a94cc1f4d24f82f2589d082bf97d`
* HEX `86846be40892fe376fc4f6a5404ea21aab3c4bb2d38ec07ede0044b2ecc0a75a`
* BIN `c8e728784d8a1f5d9aa2ebb62cff562932a77bb5b9d8ecaa805568cf360fa1c6`

### 8.4 One bench run (owner, after approval to flash the diagnostic image)

Same setup as §8.1: bare board, Buck unpowered, J3 disconnected, PA1 on the VIN-equivalent divider,
A0 grounded.

```bash
# terminal 1
openocd -f interface/stlink.cfg -f target/stm32g4x.cfg
# terminal 2
telnet localhost 4444
```
```
program /home/jiatu/projects/project2/Stage2_STM32_Drivers/results/s2_cl_isr_diag_build/fw-release/p2_s2_cl_diag_fw.elf verify reset
# wait about 1 s
mdw 0x20000020 32        ;# magic 0x5332434c, init_err 0, state 0
mdw 0x20000188 31        ;# OFF: magic 0x434c4447, max_off, trans_count 0
mww 0x200000a0 4         ;# SET 2 V
mdw 0x200000a0 2         ;# 0, 1
mdw 0x20000188 31        ;# after SET
mww 0x200000a0 2         ;# START
mdw 0x200000a0 2         ;# 0, 1
# Do not read memory for at least 1 s (FAULT_NO_OUTPUT is expected after about 150 ms) (H5)
mdw 0x20000020 32        ;# state 3, fault_primary 9, moe 0, isr_cycles_max (+0x68)
mdw 0x200000bc 8         ;# conv_errors 0, output_losses 0, internal_stops 0, sw_off_isr 1
mdw 0x20000188 31        ;# the max record, per-action maxima, transitions
mdw 0x40012c44           ;# TIM1_BDTR 0x3400 (MOE off)
```

Expected transition ring: 3 entries `0x0001` (START), `0x0102` (SOFT_START → RUN), `0x0203` (RUN →
FAULT), each with its tick and cycles. How to read the max record:

| Record | Tick that set the maximum |
|---|---|
| entry 0, exit 1, cmd_src 1, cmd_type 1, cmd_result 1, action 1 | START tick (H2) |
| entry 1 or 2, same exit, cmd_src 0, action 2 | steady active tick (H1/H3); compare `max_update` with `max_enable` |
| entry 1, exit 2 | SOFT_START → RUN tick |
| entry 2, exit 3, fault_primary 9, action 0 | RUN → FAULT_NO_OUTPUT tick (H4) |

Optional second run, for H5: repeat while polling `mdw 0x20000188 31` continuously during the
first second after START. A higher `max_update` than in the first run points to debugger bus
contention.

This section changes no control or protection behaviour. Any fix is a separate decision, for
example running the control path from SRAM/CCM SRAM or trimming the per-tick telemetry. It must
then be measured again on `p2_s2_cl_fw`.

### 8.5 Diagnostic result [BENCH, owner-reported; raw reads not imported]

`p2_s2_cl_diag_fw` (ELF `cbec4eb8…`), same setup as §8.1:

| Record | Cycles | µs |
|---|---|---|
| maximum (`max_tick` 0x0011AE5C) = OFF → SOFT_START transition record (same tick and cycles) | 0xD67 = 3431 | 20.18 |
| ordinary PWM update maximum (`max_update`) | 0xAFB = 2811 | 16.54 |
| SOFT_START → RUN | 0xAA9 = 2729 | 16.05 |
| RUN → FAULT_NO_OUTPUT | 0x921 = 2337 | 13.75 |

The accepted START tick sets the maximum (H2), about 620 cycles above the longest update tick. The
original production image reproducibly measured 0xD51 (owner-reported). H3, H4: not the
maximum. H1 and H5: not separated.

## 9. r2 candidate: telemetry formatting moved out of the control ISR (2026-12-08)

### 9.1 What START adds over an ordinary update tick [SRC] [BUILD], production Release disassembly

| Added on the accepted START tick | Approx. dynamic instructions | Changeable? |
|---|---|---|
| Frozen `do_start_` (inlined in `converter_step`): setpoint and VIN checks, `fault_latched_mask`, `fault_present_mask`, `pi_reset`, `ramp_reset`, `ramp_set_target` (5 out-of-line calls) | ≈ 120 | no: frozen Stage 1 |
| Mailbox intake: tag, `s22_cmd_fresh`, CLEAR check; later result, `DMB`, acknowledgement | ≈ 25 more than a no-request tick | no: freshness and result semantics required |
| ENABLE via `s22_pwm_output_on()`: BIF + COMP1 pre-check, one MOE write, bounded read-back (SR, COMP1_CSR, BDTR per poll); UPDATE only reads MOE | ≈ 25 more than UPDATE | no: r3 driver, Break priority, fail-closed |

None of the work START adds can be reduced without touching the frozen controller, the r3 driver or
a protection. The ISR spends ≈ 600 cycles above an update tick there, but every tick (START
included) also runs the ISR telemetry block: 194 instructions, 127 of them floating-point. Six of
those are `milli_()` conversions (about 22 instructions each, with three compare/`vmrs` branches)
that format debugger-only mV/mA words.

### 9.2 Change (one)

`src/s2_cl/main_cl.c` only:
* **ISR:** stores the six float values (`vin_v`, `vout_meas_v`, `vout_load_v`, `iout_a`, `vref_v`,
  `vset_v`) in `s_tel_f`, before it increments `g_cl.isr_count`.
* **Main:** each loop iteration, `tel_format_()` reads `isr_count`, copies the six floats, reads
  `isr_count` again, and only if it is unchanged writes the same `milli_()` results to `g_cl`
  +0x2C … +0x40. The six values always come from one tick.

Unchanged: the control path, `cl_ctrl`, frozen Stage 1, the S2-2 drivers, the ADC sequence, the
mailbox, all other telemetry words (state, faults, raw counts, duty, CCR1, COMP1/BIF/MOE, counters),
the debugger addresses and the timing boundaries. The first and last ISR actions are still the two
`s22_cycles()` reads. In the release disassembly, every function except `ADC1_2_IRQHandler` and
`main` is instruction-identical to r1 (new `tel_format_`).

What the debugger sees differently: the mV/mA words lag the ISR by one main-loop pass (µs; while
main waits for a mailbox acknowledgement, up to that wait). Values and format are unchanged.
`s_tel_f` is defined after the diagnostic block, so `p2_s2_cl_diag_fw` keeps `g_cl_isr_diag` at
`0x20000188` (diagnostic variant compile-checked, not archived).

### 9.3 Evidence and expected effect

| | r1 (`56124f1f…`) | r2 candidate |
|---|---|---|
| Static instructions between the two `s22_cycles()` reads (ISR body) | 313 | 175 |
| FP instructions in the ISR | 130 | 10 |
| ISR size | 1452 B | 784 B |
| Flash / RAM | 10 264 B / 1 928 B | 10 352 B / 1 952 B |

Expected [SRC estimate, NOT measured]: ≈ 110 fewer executed instructions on every tick, a few
hundred cycles, so the START tick should drop clearly below 3400 cycles, not just by the 9-cycle
overrun. Only a bench measurement can confirm this.

### 9.4 Build and regression record

```bash
cd ~/projects/project2/Stage2_STM32_Drivers/Stage2_FW
cmake --preset fw-release -B build/s2cl-cand-release && cmake --build build/s2cl-cand-release --target p2_s2_cl_fw --clean-first
```

* **`p2_s2_cl_fw` r2:** Release and Debug 0 warnings; debugger addresses and portability gate pass.
* **Diagnostic variant** (scratch directory): builds, `g_cl_isr_diag` at `0x20000188`.
* **Host tests, plain and ASan + UBSan:** `test_s22` 13 / 2465, `test_cl` 10 / 22 777; 0 failures.
* **Stage 1 CTest** debug / release / asan: 10/10 each.
* **`p2_s2_2_fw`** Release and Debug: HEX, BIN and ELF byte-identical to `results/s2_2_r3_build/`.
* **Preserved:** r1 production `build/s2cl-release` (unchanged, now also archived in
  `results/s2_cl_build/`); diagnostic ELF (`build/s2cl-diag-release`,
  `results/s2_cl_isr_diag_build/`); r3, r2 and r1 S2-2 archives verify.
* **Candidate archive** `results/s2_cl_r2_build/`: ELF, HEX, BIN, map, build log, ISR disassembly,
  `main_cl.c.r1_to_r2.diff` (this diff also contains the `P2_CL_ISR_DIAG` blocks of §8.3, which
  are not compiled into production).
  * ELF `269cf41ef75b311c90031cba626762e004f77e073c973891efc55138fd2b85c6`
  * HEX `7dcf04ae22bade9b3b644bd5dd101169a2af4b1385581f38928558217fd3d657`
  * BIN `2f319664cd5b38b07e01602ddfea13bc3a674a83f059619e28644543dc576bcc`

**Open (bench, owner):**
* repeat the §8.1 run on the r2 candidate: `isr_cycles_max` < 3400 after START → FAULT_NO_OUTPUT;
* check that `vin_mv` … `vset_mv` read plausibly, as in r1;
* PB5 cadence and width;
* all other §7 items.

Powered integration stays BLOCKED.
