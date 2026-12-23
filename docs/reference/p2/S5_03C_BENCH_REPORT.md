# S5-03C — Isolated RC bench regression of the corrected CCM image: results and baseline assessment

**Labels:**
* **[C]** confirmed: owner-reported bench measurement or a static fact from the archived build.
* **[I]** inference.
* **[U]** unknown or not measured.

**Scope:** archive and assessment only. Nothing was flashed or operated for this report, and no file other than this
report was changed.

**Raw evidence:** the bench values below come from the owner's S5-04A brief. Raw artefacts were not provided to this
session: logic-analyser captures, OpenOCD logs, `mdw` dumps and the flash checksum. They should be added under
`Stage2_STM32_Drivers/results/s5_03c_ccm_diag_build/bench/` (§6).

---

## 1. Image under test

| Item | Value |
|---|---|
| Target | `p2_s4_integration_ccm_diag_c_fw` (diagnostic project `Stage2_FW/diag/s5_ccm_c/`) |
| Archive | `Stage2_STM32_Drivers/results/s5_03c_ccm_diag_build/` |
| ELF SHA-256 | `85739c2a6cf0196625bb445b646a685a77b48e440b1e45d3e3bb416316bf1407` |
| HEX SHA-256 | `f32d4d4118cdcb26208d519a040b135b3c7d2bc032bc52b8cdbbe01dabdf8fe6` |
| BIN SHA-256 | `4c447b731dc95bd7a17f557f4d50d4efdd2000e6ef278b5f2d49e5e4ac8366b9` |
| ID string | `P2-S5-03C DIAGNOSTIC CCM_TEXT=1 RAM=96K MSP=0x20018000 - not a release image` |
| Build options | profile 2 (INTEGRATION), OL=1, CL=1, **8V=1**, BENCH_PWM=0, OL duty max 4500 |
| Controller code | 11/11 objects identical to the frozen Release `e496e828…` (S5-03C §5.3) |

**Identity on the board [C]:**
* MSP = `0x20018000` and the ADC vector = `0x10000059` are unique to the S5-03C image. The Release has `0x20020000` /
  `0x080004dd`; the failed S5-03 image has `0x20020000` / `0x10000059`.
* **[U]** The flash checksum or hash against `f32d4d41…` has not been reported. Record it (§6).

## 2. Results [C] (owner-reported)

### 2.1 Start-up

| Check | Result | Expected (S5-03C §7.2) | Verdict |
|---|---|---|---|
| Initial MSP | `0x20018000` | `0x20018000` | PASS |
| ADC1_2 vector | `0x10000059` | `0x10000059` | PASS |
| CFSR / HFSR | 0 / 0 | 0 / 0 | PASS: the S5-03 HardFault is resolved |
| SYSCFG_SWPR | `0x000003FF` | `0x3FF` | PASS: CCM code pages 0–9 write-protected |
| `init_err` | 0 | 0 | PASS |
| `cal_valid` | 1 | 1 | PASS |

### 2.2 ISR execution time (DWT, maxima since reset; budget 3400 cycles = 20 µs at 170 MHz)

| Tick type | S5-03C (CCM) | Release, earlier sessions (not archived) | Change [I] | S5-03 §7.4 limit (≤ 3060) | Margin to 3400 |
|---|---|---|---|---|---|
| OFF (incl. ADC monitor) | 2042 | 3003 | −32 % | PASS | 40 % |
| ENABLE | 2530 | 3935 | −36 % | PASS | 26 % |
| UPDATE | 2296 | 3652 (R3) / 3164 (R1/R2) | −37 % / −27 % | PASS | 32 % |

* **[C]** All maxima are below the S5-03 adoption limit of 3060 cycles and below the 3400-cycle budget.
* **[I]** The Release figures above exceed the budget: ENABLE 3935 and UPDATE 3652 are both over 3400. The CCM image is
  the first Stage 4/5 image observed within budget on every tick type.
* **[I]** The comparison is across sessions, not a same-run A/B test. The reduction (> 15 %) is large enough that
  this does not change the conclusion, but the percentages are indicative only.
* **[C]** This supports S5-02 hypothesis H1: execution time was dominated by flash instruction fetch.

### 2.3 Closed-loop RC tracking (Stage 4A RC network on PA8 → PA0; no power stage)

| Step | Reported VOUT | Error | Duty | Faults |
|---|---|---|---|---|
| 2 V | 1991 mV | −9 mV (−0.45 %) | 14.39 % | none |
| 5 V | 4991 mV | −9 mV (−0.18 %) | 36.92 % | none |
| 2 V | 2001 mV | +1 mV | 14.38 % | none |

* **[C]** Soft start, PI, setpoint ramps in both directions and STOP work with the CCM-resident controller.
* Duty repeats within 0.01 % at 2 V.
* **[I]** The RC duty (≈ 14.4 % at 2 V) is a property of the RC network. It does **not** predict the duty on the Buck
  board; S5-04A §4 gives about 20 % there.

### 2.4 Debugger stress

* **[C]** 30 grouped status reads during closed-loop operation. Maximum ISR 2530 cycles. No `conv_errors`, output
  losses or stalls.
* **[C]** One deviation of +24 mV was observed in one VOUT reading: about 7 LSB at the VOUT scale (3.3 mV/LSB).
* **[I]** The deviation is consistent with residual PWM ripple on the RC filter at the sampling instant or ADC noise.
  It is not consistent with a timing fault, because the ISR maximum did not change.
* **[U]** Continuous `mdw` polling (S5-03 §7.2 run D) was **not** performed. H5 (debugger bus contention) is only
  partly tested.

### 2.5 Open-loop RC regression

* **[C]** 10 % requested; measured 10.02 % at 50.104 kHz; high time 2.000 µs; run 2017 ms; normal commanded stop.
* **[I]** The 50.104 kHz frequency (+0.2 %) is the HSI16-based PLL tolerance and is the same as on the Release image.
* **[I]** The 2017 ms run is the operator-timed STOP; the 2 s value is the script's.

## 3. Assessment against the S5-03 §7.4 acceptance criteria

| Criterion | Status |
|---|---|
| Every ISR type ≤ 3060 cycles | **PASS** (max 2530) |
| Lower than Release on the same run | **PASS [I]**: historical comparison, not same-run |
| Reduction ≥ 15 % (otherwise H1 rejected) | **PASS**: 27–37 % |
| Run D (continuous `mdw`) ≤ 3400 | **PARTIAL**: 30 grouped reads only (max 2530) |
| Functional equivalence (§7.3): commands, stop, faults, PA8, telemetry | **PASS** for the items reported |
| §7.3 B10 (watchdog: halt > 200 ms, no reset) | **[U]** not reported |
| §7.3 B11 (PA8 low while the debugger halts the core) | **[U]** not reported |
| No safe halt, no HardFault | **PASS** |

## 4. Is this image suitable as the next firmware baseline?

**Answer:** yes, as the **commissioning baseline for S5-04, frozen by hash**. It is not yet a formal release.

Reasons for:
1. **[C]** It is the only image measured within the 3400-cycle ISR budget on every tick type. The Release exceeded
   it on ENABLE and UPDATE.
2. **[C]** Controller, protection and telemetry code is the same as the frozen Release: object identity and
   unchanged debugger addresses. The CCM relocation is placement only, and the memory-map defect is fixed with
   linker assertions.
3. **[C]** The RC regression shows correct start-up, closed-loop tracking, open-loop PWM and commanded stops, with no
   faults.

Conditions and limitations:
* **C-1.** Owner approval to use the diagnostic image `85739c2a…` / HEX `f32d4d41…` for S5-04. Reference it only by
  hash.
* **C-2.** Record the flash checksum on the board so that the hash identity is confirmed, not only the vectors.
* **C-3.** B10 and B11 must be shown before the first powered closed-loop run (S5-04A M-6). They can be done on the
  RC bench or on the power board with VIN off.
* **C-4.** The image has `S4_CAP_VSET_8V` built in. The firmware accepts 5 V and 8 V targets, so the restriction to
  2 V is procedural (S5-04A §3).
* **Deferred:** formal release adoption. It needs a release target outside `diag/`, a new hash, the full B0–B11
  isolated re-run including continuous `mdw` (run D), and owner approval. The frozen Release `e496e828…` stays
  unchanged and remains the reference image.

## 5. Open items carried forward

| # | Item | Where handled |
|---|---|---|
| 1 | B10 / B11 not reported | S5-04A M-6 |
| 2 | Continuous `mdw` stress (run D) | S5-04A deferred D-6 (grouped reads only during powered runs) |
| 3 | Flash checksum not reported | S5-04A M-1 |
| 4 | +24 mV single-reading deviation | S5-04A §6 (benign for 2 V) |
| 5 | RC bench current-zero calibration of about 68 mA in one initialization | S5-04A §6 and bench check B-2 |
| 6 | OFF-state VOUT reading of about 80 mV | S5-04A §6 and bench check B-3 |

## 6. Raw evidence to add to the archive (owner)

* `bench/identity.txt`:
  * `mdw 0x08000000 2`, `mdw 0x08000088 1`, `mdw 0x40010020 1`, `mdw 0xE000ED28 2`, `mdw 0x40022020 1`;
  * the OpenOCD `flash verify_image` result or checksum against `p2_s4_integration_ccm_diag_c_fw.hex`.
* `bench/status_*.txt`: `g_s4_status` / `g_s4_debug` / `g_s4_adc` dumps after each run, including `offset_ua`,
  `iamp_zero_x100` and `vrefp_mv`.
* `bench/la_*.sr` (or export): PA8 / PB5 captures for runs A–E.
* `bench/SHA256SUMS.txt`.
