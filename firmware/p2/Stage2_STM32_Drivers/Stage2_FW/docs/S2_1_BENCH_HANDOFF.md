# S2-1 bench handoff — bare NUCLEO-G474RE, TIM1 PWM and PB5 marker

Status (2026-12-08): **CONDITIONAL PASS.** The owner flashed fw-release (ST-LINK Utility, verified)
and ran the bare-board bench. Major functionality is demonstrated; open items include the
reset-related PA8 pulses (R1, OPEN). Results, acceptance matrix and evidence index:
`../../results/s2_1_bench/S2_1_BENCH_VALIDATION_REPORT.md`. **Power-stage integration is not
authorized.**
**Keep the Buck power stage disconnected:** J3 open, and nothing on PA8 except the instruments and
the test resistors named below.

## 1. Build record

```bash
cd ~/projects/project2/Stage2_STM32_Drivers/Stage2_FW
cmake --preset fw-release && cmake --build --preset fw-release
cmake --preset fw-debug   && cmake --build --preset fw-debug
```

| Preset | Artifact | Size | SHA-256 (first 16 hex digits) |
|---|---|---|---|
| fw-release | `../results/s2_1_build/fw-release/p2_s2_1_pwm.elf` | text 2448 B, data 4 B, bss 1588 B | `a722d0a2e9b5f956` |
| | `../results/s2_1_build/fw-release/p2_s2_1_pwm.hex` / `.bin` | 6983 B / 2452 B | `631e8e1dde580595` / `6e9bafbb553f4cad` |
| fw-debug | `../results/s2_1_build/fw-debug/p2_s2_1_pwm.elf` | text 3352 B, data 4 B, bss 1588 B | `4e8ce8977844af2c` |
| | `../results/s2_1_build/fw-debug/p2_s2_1_pwm.hex` / `.bin` | 9532 B / 3356 B | `53036c492c8522a1` / `272e1338bdf30b07` |

Debugger mailbox addresses (they differ per build; always confirm in the `.map` file):

| Variable | fw-release | fw-debug |
|---|---|---|
| `g_p2_cmd` | 0x20000024 | 0x20000020 |
| `g_p2_cmd_result` | 0x20000028 | 0x20000024 |
| `g_p2_mode` (0 STOP, 1 ZERO, 2 D10, 3 D50, 4 D80) | 0x2000002C | 0x2000002C |
| `g_p2_clock_ok` | 0x20000020 | 0x20000028 |

Suggested flash command (**not executed**). OpenOCD 0.11 is installed; the NUCLEO uses an
on-board ST-LINK V3E:

```bash
openocd -f interface/stlink.cfg -f target/stm32g4x.cfg \
        -c "program ../results/s2_1_build/fw-release/p2_s2_1_pwm.elf verify reset exit"
```

## 2. Clock source

| Evidence | Finding |
|---|---|
| Rev B documents and the hardware baseline | No HSE frequency or clock source specified |
| Earlier Project1_G474 (CubeMX) | HSE 24 MHz crystal mode, PLL M = 6, N = 85. This is the CubeMX NUCLEO-G474RE board preset. No evidence it ever ran on this board. |
| STM32CubeG4 1.6.3 NUCLEO-G474RE examples | Templates define `HSE_VALUE` = 24 MHz; HRTIM examples use HSE on. 32 of 37 examples run from HSI. |
| Physical board (X3 crystal population, solder bridges) | **Not verifiable without the board and UM2505 / MB1367** (ST site unreachable in S2-0) |

**Selected: HSI16** (internal RC, no board dependency).

| Setting | Value |
|---|---|
| PLL | HSI16 / M 4 → 4 MHz × N 85 → 340 MHz VCO / R 2 → **SYSCLK 170 MHz** (`RCC_PLLCFGR` = 0x01005532) |
| Buses | AHB = APB1 = APB2 = /1, so TIM1 kernel clock = 170 MHz |
| Power and flash | Range 1 boost; flash latency 4 WS, prefetch and caches on |
| Clock failure | Any clock step that times out gives LD2 fast blink (≈ 2–5 Hz, untimed), PA8 never configured (stays analog), `g_p2_clock_ok` = 0 |

**Accuracy.** All timing below scales with the HSI16 frequency. HSI16 is factory-trimmed but not
crystal-accurate; its datasheet tolerance (DS12288) was not re-read in this session, so treat ±1 %
as the working assumption. A measured PA8 period of 20.00 µs within that tolerance is the bench
proof of the clock path.

**To verify on the bench before switching to HSE:**
* X3 is fitted with a 24 MHz crystal;
* the OSC_IN/OSC_OUT solder bridges route it to PF0/PF1;
* HSERDY sets.

The HSE path is not implemented in S2-1.

## 3. Timer settings (TIM1 CH1, PA8 AF6)

| Register / field | Value | Effect |
|---|---|---|
| CR1 CMS, ARPE | 01, 1 | Centre-aligned mode 1, ARR preload |
| PSC / ARR | 0 / 1700 | f_PWM = 170 MHz / (2 × 1700) = **50.000 kHz**, period 20.000 µs |
| RCR | 9, written before the counter starts, then UG | Update event every 5 PWM periods: **10.000 kHz**, 100 µs. S2-0: expected at the counter underflow (unverified). |
| CCMR1 OC1M, OC1PE | 0111 (PWM mode 2), 1 | PA8 high while CNT ≥ CCR1 (around the counter peak); CCR1 preloaded, transferred at update events |
| CCER CC1E, CC1P | 1, 0 | Channel enabled, active high |
| CR2 OIS1 | 0 | Idle level low |
| BDTR | OSSI = 1, MOE = 0 at start, BKE = 0, DTG = 0, LOCK = 0 | With MOE = 0 the timer drives PA8 at the idle level (low). Break chain not enabled (out of scope). |
| DIER UIE | 1 | `TIM1_UP_TIM16` IRQ at each update: PB5 pulse (≈ 0.5–1 µs, estimate) |
| DBGMCU APB2FZ.DBG_TIM1_STOP | 1 | Counter frozen while the core is halted. Effect on PA8: **see section 5**. |

Duty table (CCR1 = 1700 − 1700·D; high time = 2·(1700 − CCR1) / 170 MHz):

| State | CCR1 | MOE | PA8 high time |
|---|---|---|---|
| STOP (after reset) | 1701 | 0 | none |
| ZERO | 1701 | 0 | none |
| D10 | 1530 | 1 | 2.000 µs |
| D50 | 850 | 1 | 10.000 µs |
| D80 | 340 | 1 | 16.000 µs |

* **Resolution:** one CCR1 count changes the high time by 11.76 ns.
* **Disable timing:** STOP and ZERO clear MOE immediately.
* **Enable timing:** on enable, MOE is set only after the next update event has loaded the new
  CCR1. The first pulses therefore start within ≤ 100 µs.

## 4. Behaviour during reset

* **During reset**, and until `pwm_test_init()` runs a few ms later (clock start-up), PA8 is in its
  reset GPIO state (analog, **undriven**).
* **Firmware sequence:**
  1. A weak internal pull-down (≈ 40 kΩ nominal) is enabled.
  2. TIM1 is configured with MOE = 0.
  3. PA8 is switched to AF6.
* **From step 3 on**, the timer drives PA8 low (OSSI = 1, OIS1 = 0).
* **Without an external pull-down, PA8 is not guaranteed low in reset.** On the Rev B PCB, R4 does
  this job.

## 5. Behaviour during debugger halt (NOT assumed)

DBG_TIM1_STOP = 1 freezes the counter. Whether the frozen advanced timer also disables its outputs
(PA8 to idle low) was **not confirmed** from RM0440 in this session and must not be assumed.
* If the outputs are not disabled, a halt during the high phase can **hold PA8 high**. That would
  mean Q1 held on, if a power stage were connected.
* Without freeze, PWM would continue at the last duty while halted.

Bench check H2 (section 6) decides it.

**Bench result (H2, PARTIAL):** PA8 stayed low in all visible halts, with the pull-down and
with the pull-up. Trial counts are not yet confirmed, and the result covers only the observed
halts. **This procedure therefore stays mandatory before every halt or breakpoint:**
1. While the core runs, send STOP:
   OpenOCD telnet `mww <g_p2_cmd> 1`, or a long press on B1 while enabled.
2. Confirm:
   * `mdw <g_p2_cmd_result>` = 1 (with `mdw <g_p2_cmd>` back to 0);
   * `mdw <g_p2_mode>` = 0;
   * LD2 off;
   * PA8 low on the analyzer.
3. Only then halt or hit breakpoints.
4. Never place breakpoints in `TIM1_UP_TIM16_IRQHandler` or in `pwm_test.c` while the output is
   enabled.
5. Optional hard disable on a running target: `mmw 0x40012C44 0 0x8000` clears MOE (TIM1_BDTR
   bit 15) directly.

Keep this procedure mandatory for every later stage unless the owner formally closes H2.

## 6. Bench procedure (owner)

**Equipment** (record the model and settings in the results):
* Logic analyzer and/or oscilloscope on PA8 (CN9-8 / D7), PB5 (CN9-5 / D4) and GND.
* **Instrument pulse-width resolution:**
  * logic analyzer: 1 / sample rate (e.g. 24 MS/s → 41.7 ns; a single-sample event can be missed);
  * oscilloscope: the larger of 1 / sample rate and ≈ 0.35 / bandwidth.
* Test resistors: 10 kΩ PA8–GND (pull-down, stands in for R4) and 10 kΩ PA8–3V3 (pull-up, used in
  R2 only). **Never both at once.**

Tolerances assume HSI16 ±1 %. The Measured column holds the owner-reported results (2026-12-08);
details and missing items are in the validation report §3.

| ID | Set-up / action | Expected | Measured |
|---|---|---|---|
| F0 | Flash fw-release, 10 kΩ pull-down on PA8, power via USB | Boots; LD2 off; `g_p2_clock_ok` = 1 | clock_ok 1, mode 0; LD2 not recorded — **PARTIAL** |
| M1 | STOP (after reset), PB5 | Pulse every **100.0 µs** (10.00 kHz ±1 %), width ≈ 0.5–1 µs, no missing pulses in a 1 s capture | 99.75–99.792 µs, 10.021–10.025 kHz, width ≈ 1.125 µs; 1 s missing-pulse check not done — **PARTIAL** |
| S1 | STOP, PA8 | Continuously low (firmware-driven; pull-down present) | steady-state low; 30 s STOP capture boundary feature unclassified — **PARTIAL** |
| E1 | Enable: long press B1, or `mww <g_p2_cmd> 2` | LD2 on; `g_p2_mode` = 3; PA8 starts within ≤ 100 µs | result 1, mode 3, D50 seen; latency not measured; LD2 not recorded — **PARTIAL** |
| P1 | D50, PA8 | Period **20.00 µs** (50.0 kHz ±1 %), high time **10.00 µs** | 19.958 µs (50.104 kHz); ≈ 10 µs, 49.9–50.1 % — **PASS** |
| P2 | D10 / D80 (short presses, or mailbox 4 / 6) | High time **2.00 µs / 16.00 µs** (±1 % ± instrument resolution) | D10 2.000 µs (10.02 %); D80 79.96–80.13 % — **PASS** |
| P3 | D50, PA8 and PB5 together | Exactly one PB5 pulse per 5 PA8 periods. PB5 near the **middle of a PA8 low interval** plus ISR latency (≈ 0.1–0.3 µs, estimate). This means the update is at the counter underflow. If PB5 falls in the middle of a high interval instead, record it: the S2-0 RCR assumption would be wrong. | 5 : 1 observed; phase position not evidenced — **PARTIAL** |
| Z1 | ZERO (mailbox 3, or short presses) | LD2 1 Hz blink; PA8 low. **Residual-pulse test:** rising-edge trigger on PA8, normal mode, armed ≥ 10 s → **no trigger**. Record "no pulse ≥ X ns" with X = the instrument resolution. A one-count sliver would be ≈ 6 ns, so only a scope with ≥ 200 MHz BW and ≥ 1 GS/s can exclude it. | mode 1, PA8 low (steady state); trigger test not completed — **PARTIAL** |
| T1 | From D50, STOP (long press or mailbox 1) | PA8 low immediately (MOE cleared, no wait for an update); LD2 off; `g_p2_mode` = 0; later duty commands (4–6) refused (`g_p2_cmd_result` = 2) until ENABLE | mode 0; duty command refused (2); latency not quantified — **PARTIAL** |
| R1 | Pull-down fitted; hold NRST (black B2 button), D50 running before | PA8 low during reset. **This is the pull-down, not firmware.** After release, PA8 stays low (STOP state). | generally low; intermittent narrow PA8 pulses at reset release — **OPEN** (DEFECT-S2-001) |
| R2 | Replace the pull-down with the **10 kΩ pull-up**; hold NRST | PA8 **high (≈ 3.3 V) during reset**: proves the pin is undriven in reset | ≈ 3.3 V — **PASS** |
| R3 | Pull-up still fitted; release NRST | Briefly high (≈ 3.3 V, then ≈ 2.6 V from the internal pull-down), then **≈ 0 V** once TIM1 takes the pin. ≈ 0 V against a 10 kΩ pull-up proves firmware/timer-driven low; ≈ 2.6 V would mean undriven (**fail**). Refit the pull-down afterwards. | ≈ 0 V after init; intermediate step not quantified — **PARTIAL** |
| H1 | Pull-down fitted, D50 running; connect OpenOCD; `mdw 0xE0042010` | Bit 11 set (0x00000800 present): DBG_TIM1_STOP active | 0x00000800 — **PASS** |
| H2 | D50 running; **halt** (`halt`) at least 20 times at random moments; capture PA8 at each | **Record**: PA8 low every time (outputs disabled while frozen) **or** PA8 frozen high in some halts (**FLAG**: then the section 5 procedure is mandatory). Repeat once with the pull-up instead of the pull-down: low against the pull-up = driven low; high = released (Hi-Z). | PA8 low in all visible halts (pull-down and pull-up), PB5 stopped; counts unconfirmed — **PARTIAL** |
| H3 | `resume` after H2 | PWM resumes at the same duty; PB5 resumes | PWM and PB5 resumed — **PASS** |
| B1 | Hold B1 during reset, then release | Not supported (idle level is sampled at boot); avoid. Note only. | not tested — **NOT VERIFIED** (note only) |

**Do not proceed to any powered test from this firmware.** S2-1 has no current or voltage
protection.
