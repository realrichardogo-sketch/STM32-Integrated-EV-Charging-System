# S5-04A — Physical Buck closed-loop readiness review (first 2 V experiment)

**Labels:**
* **[C]** confirmed: code, or owner-reported measurement.
* **[I]** inference or calculation.
* **[H]** hypothesis.
* **[U]** unknown.

**Scope:** read-only firmware review. Nothing was flashed, built or modified. 5 V and 8 V operation are **not**
assessed for approval.

**Image reviewed:** `p2_s4_integration_ccm_diag_c_fw`, ELF `85739c2a…`, HEX `f32d4d41…`. Its controller sources are
identical to the frozen Release `e496e828…` (see `S5_03C_BENCH_REPORT.md`).

---

## 1. Decision

**CONDITIONAL GO** for the first physical closed-loop experiment. The scope is limited to:
* **2 V target only**, VIN 12.0 V, 10.1 Ω load;
* short, operator-attended runs;
* the supply current limit as a firmware-independent energy bound.

**Firmware:** no change is mandatory for this experiment. A dedicated commissioning profile is **not** required for
it (§3). It is recommended before any longer, unattended or 5 V operation.

**Conditions:** the run may start only when:
* all mandatory items M-1 to M-8 (§9.1) are done; and
* all bench checks B-1 to B-6 (§9.2) pass.

Acceptance and stop criteria are in §10. 5 V and 8 V remain **not approved**.

## 2. What the firmware does on a 2 V closed-loop run [C]

| Element | Behaviour | Source |
|---|---|---|
| Targets accepted | **2000, 5000 and 8000 mV**: this image has `S4_CAP_VSET_8V` | `s4_ctrl.c:208–216`, build `8V=1` |
| START gate | CLOSED_LOOP mode, target set, no latched fault, converter OFF; Stage 1 checks VIN 10.5–13.5 V, measurement OK, no fault present | `s4_ctrl.c:557–561`, `converter.c` |
| Soft start | Reference 0 → 2 V at 40 V/s = 50 ms, then RUN | `config.h`, `converter.c:180–188` |
| Control | `duty = PI(vref − vout_load)`, Kp 0.01, Ki 21, clamp 0…0.80 | `converter.c:182–187` |
| Feedback | `vout_load = vout_meas − iout·0.1 Ω` (shunt-corrected) | `meas.c:55–65` |
| OUT_OV | `vout_meas` > 9 V for 2 samples, all states | `fault.c:125` |
| TRACK_OV | `vout_meas` > vref + 1 V for 2 ms in SOFT_START/RUN; **at 2 V: reading > 3.0 V** | `fault.c:127` |
| OUT_OC | `iout` > 1.0 A for 3 samples, all states | `fault.c:130` |
| HW_OC | COMP1 (PB1 vs DAC3 2.40 V = 1.5 A) → TIM1 break: asynchronous, BKF = 0, AOE = 0 (latched safe-off), OSSI → PA8 low; latched as a fault in every state | `s22_pwm.c:7–40`, `fault.c:64–74` |
| VIN_UV / VIN_OV | < 10 V or > 13.5 V for 10 ms (+ 0.77 ms filter), latched in SOFT_START/RUN | `fault.c:133–141` |
| NO_OUTPUT | `vout_load` < 0.5·vref for 100 ms, **RUN only**: at 2 V, reading < 1.0 V | `fault.c:143–146` |
| MEAS | invalid or saturated sample → latch | `fault.c:52`, `meas.c` |
| Run-time limit | **none in CLOSED_LOOP**. `run_ticks` limits only open loop and bench PWM. | `s4_ctrl.c:641–676` |
| Stop paths | mailbox STOP / stop word, B1, ISR stall (> 2 ms → main forces MOE off), IWDG about 50 ms (main loop), debug halt: `DBG_TIM1_STOP` + OSSI | `main_s4.c:640–660`, `s22_pwm.c:52` |
| Recovery | fault latched → mode FAULT; CLEAR only with all causes inactive, COMP1 low and current < 0.1 A; no automatic restart; every boot starts OFF | `s4_ctrl.c`, `main_s4.c:26` |

**Gaps relevant to commissioning [C]:**
* **G1.** No closed-loop run-time limit.
* **G2.** No feedback-plausibility check in closed loop. The open loop has one (TRACK_OV against duty × VIN,
  `ol_ideal_v_`); the closed loop does not.
* **G3.** 5 V and 8 V targets are accepted by the firmware.
* **G4.** No peak-duty telemetry. `duty_x1e4` is the value on the tick when it is read.

## 3. Is a dedicated limited-duty commissioning profile necessary?

**Not for the first attended 2 V runs [I].**

Reasons:
1. **The supply current limit bounds the worst case independently of firmware.**
   * The expected input current at 2 V is about 45–50 mA (§4).
   * With the supply limited to 0.10 A, it cannot deliver the 0.8 A that duty 0.80 would draw. VIN collapses, and
     VIN_UV latches within about 12–15 ms of the overload (§5.1).
   * While VIN holds, input power is ≤ 1.2 W, which bounds VOUT on 10.1 Ω to about 3.2–3.5 V.
   * This covers G1, G2 and the feedback-fault cases, whatever the firmware believes.
2. **The existing protections cover every case where the feedback reads high or the output overshoots.** TRACK_OV
   trips at a reading above 3.0 V, and OUT_OV at 9 V.
3. **A new profile has a cost.** It would be a new, untested image, requiring a new RC regression and new identity
   values. It would also mean changing either the frozen controller (duty ceiling, which interacts with
   anti-windup) or the supervisor (new protections). That adds more risk to a first 2 V experiment than it
   removes, provided the current limit and the operator procedure are in place.

**Recommended before 5 V, before runs longer than 60 s, or before running without the current limit** (optional item
O-1). A commissioning profile built from **additions only**, with PI and thresholds unchanged:
* (a) 2 V-only target set: rebuild with `P2_S4_ENABLE_8V=OFF` plus a 5 V build switch;
* (b) a closed-loop run-time limit using the existing `run_ticks` / `S4_STOP_TIMEOUT` mechanism;
* (c) a closed-loop plausibility fault: `vout_meas` far below duty × VIN for N ms, armed in SOFT_START and RUN. This is
  the closed-loop equivalent of the open-loop TRACK_OV reference and closes the floating-A0 gap (§5).

## 4. Commissioning limits [I] (derived from the circuit and the physical open-loop data)

**Expected operating point at 2 V:**
* IOUT = 2.0 / 10.1 = **0.198 A**; POUT = 0.40 W.
* Inductor ripple: ΔI = (12 − 2)·D / (f·L) ≈ 0.12 A p-p, so the converter is in CCM.
* The physical open-loop data (Release image) fit `VOUT ≈ 11.36·D − 0.21 V`:
  * 5 % → 0.357 V;
  * 7.5 % → 0.644 V;
  * 10 % → 0.925 V.
* The fit extrapolates to **D ≈ 19.5 %** at 2 V. A CCM estimate with a 0.45 V diode drop gives about 20 %.
* The RC-bench value of 14.4 % does **not** apply to the Buck board.
* Input current ≈ 0.40 W / (12 V · 0.7–0.8) ≈ **42–48 mA**, plus the board quiescent current (measure it: B-4).

| Quantity | Limit for S5-04 first runs | Basis |
|---|---|---|
| Target | **SET_VREF 2000 only.** Never send 5000 or 8000. | G3; scope of the approval |
| VIN | 12.0 V set; START only if `vin_mv` reads 11.7–12.3 V and the DMM agrees within 0.3 V | firmware window 10.5–13.5 V |
| Supply current limit | **0.10 A**, provided the OFF quiescent current I_q ≤ 25 mA; otherwise I_q + 0.075 A, never above 0.15 A. The external 1 A fuse stays. | 2× the expected input; collapses VIN on any duty runaway (§5.1) |
| Duty, steady state | `duty_x1e4` **1700–2300** | 19.5 % expected |
| Duty, any time | PA8 high time **≤ 6.0 µs (30 %)** on the logic analyser, start to stop | 1.5× nominal; the analyser captures every period (closes G4) |
| Start-up | RUN reached ≤ 100 ms after START (`run_ms`); no TRACK_OV | 50 ms ramp |
| Run duration | Step-wise: **2 s → 10 s → 60 s**, operator STOP. No run longer than 60 s in S5-04. | G1 |
| Output voltage | DMM at the load: abort if > **2.5 V** at any time; the firmware trips at a reading > 3.0 V | TRACK_OV margin |
| Input current | Supply must **never enter CC**; steady state ≤ 0.07 A | CC entry means overload or misregulation |
| Feedback plausibility | (i) `|DMM − vout_meas| ≤ 0.10 V`; (ii) `|vout_meas − (11.36·D − 0.21)| ≤ 0.30 V` using the telemetry duty; (iii) reported `iout_ma` within −40/+15 mA of DMM VOUT / 10.1 | detects A0 or PB0 faults the firmware cannot see |

## 5. Feedback and sense-connection faults

### 5.1 A0 (PA0, VOUT divider tap) reads near 0: open-and-discharged, or shorted to ground [C]/[I]

**Firmware response [C]:**
* The PI sees error = vref, so duty = 0.4·t + 420·t², reaching **0.30 at about 26 ms and 0.80 at about 43 ms**.
* NO_OUTPUT is armed only in RUN (from 50 ms) and trips after 100 ms more, at **about 150 ms**.
* TRACK_OV and OUT_OV are blind: they use the same reading.
* OUT_OC (1.0 A) is not guaranteed to trip at 12 V. At D 0.80 the output would be about 9.3 V and 0.92 A
  (≈ 1.0 A peak), below the 1.5 A HW_OC level.

**Without a supply current limit [I]:** about 100 ms at about 9.3 V and 0.92 A. That is above the 8 V point, for
which L1 is still unqualified (C1: L1 Isat ≥ 2.0 A unverified). Not acceptable.

**With the 0.10 A limit [I]:**
* The supply enters CC once the input demand exceeds 0.1 A, at about D 0.3 (t ≈ 26 ms).
* VIN then falls at a rate set by C_in [U]. For example, 470 µF at 0.7 A net gives 12 → 10 V in about 1.3 ms.
* VIN_UV latches 10.8 ms later, at **about 40 ms** after START: before NO_OUTPUT, and with VOUT bounded to a few
  volts.

**Divider:** a tap shorted to GND only loads VOUT through R8 (6.8 kΩ). No power-path damage.

**Detection before START [I]:** with the output at 0 V in OFF, a near-0 reading cannot distinguish "connected" from
"open". Hence:
* the power-off resistance check (B-1);
* the open-loop 10 % proof run in the same session (B-5).

### 5.2 A0 floating at a plausible value (intermittent contact, open pin holding charge) [H]

* **[H]** An unconnected ADC input in an injected sequence tends to follow the charge left on the sample capacitor by
  the previous conversion. It can therefore read a stable, plausible value.
* **[C]** If it reads about 2 V, the PI believes the loop is regulated. NO_OUTPUT does not trip and TRACK_OV does not
  trip. Duty then sits wherever the integrator ends up, which could be up to 0.80, **with no run-time limit (G1)**.
* **Bounds:**
  * The 0.10 A supply limit (as in §5.1) causes VIN collapse and a VIN_UV latch.
  * The operator plausibility checks (§4) and the PA8 ≤ 30 % analyser criterion.
  * If the reading jumps high when contact returns, TRACK_OV trips.
* **This is the main residual gap that only a firmware plausibility check (O-1c) closes.** For the first runs it is
  covered by the current limit and by attended operation.

### 5.3 A1 (PA1, VIN sense) disconnected [C]/[I]

* **Reads low (most likely):**
  * START is refused with `S4_RES_REJ_VIN` (needs 10.5–13.5 V).
  * If the connection is lost during a run, VIN_UV latches after 10 ms.
  * Fail-safe.
* **Reads high (> 13.5 V):** VIN_OV latch. Fail-safe.
* **Floats inside 10.5–13.5 V [H]:** VIN protection is blind. Regulation is **not** affected, because the PI does
  not use VIN, and the supply limit still bounds the energy. Detected by B-4 (`vin_mv` against the DMM before
  START).
* **History:** the A1 jumper was previously found disconnected. Hence M-3 (mechanical retention) and B-4.

### 5.4 PB0 (OPAMP3 input from the shunt) disconnected [I] (not in the brief, but relevant)

* The current reading goes to about 0, **and HW_OC goes blind as well**, because COMP1 compares the OPAMP3 output.
* Both current protections are then lost. Only the supply limit and the 1 A fuse remain.
* Detected by the open-loop proof run: reported `iout_ma` ≈ 82 mA at 10 % (B-5) and the iout plausibility check in
  §4.

## 6. ADC offsets: effect on regulation and protection

| Observation | Effect on regulation | Effect on protection | Verdict |
|---|---|---|---|
| **Current under-reading, about −10 mA** on the power board (open-loop data: 27/35, 53/64, 82/92 mA reported/true). Cause: the negative OPAMP3 offset is clamped at 0 (the calibration cannot store a negative offset). | `vout_load` error = 0.1 Ω × 10 mA = **1 mV** | SW OC effectively 1.01 A; HW_OC unaffected (analog, about 10 mA shift on 1.5 A); CLEAR current gate 10 mA more permissive | Not compromising |
| **Calibration absorbing about 68 mA** (RC bench, one initialization). If repeated on the power board, all currents read 68 mA low for that session. | `vout_load` error **6.8 mV** (0.34 % at 2 V) | SW OC effectively 1.07 A; HW_OC unaffected; iout plausibility (§4) would flag it | Not compromising at 2 V, but **an anomaly**: the Stage 5 criterion is offset < 30 mA. Gate it at boot (B-2). |
| **OFF-state VOUT reading about 80 mV.** If it is an additive ADC or front-end offset, the regulated true output is about 1.92 V. | **−80 mV error → fails T2 at 2 V** (±2 % or ±50 mV, whichever is larger) | Conservative for OV and TRACK_OV (trips at a lower true voltage). NO_OUTPUT: negligible (true < 0.92 V instead of 1.0 V). | **Safety: not compromising. Accuracy: may fail T2.** Characterize it at B-3 and B-6. This is not a blocker for the demonstration, but it is a blocker for claiming T2. |
| **+24 mV single deviation** (RC, debugger stress) | PI-integrated, negligible | Far from every threshold (OV margin ≥ 1 V) | Benign |
| VREF+ measured at boot (`vrefp_mv`); VOUT scale 3.3 mV/LSB | — | — | Record `vrefp_mv` each boot |

**Conclusion [I]:** none of the observed offsets compromises protection at 2 V. The 80 mV VOUT offset may compromise
regulation **accuracy** (T2) and must be characterized against the DMM. The 68 mA calibration event is an unexplained
anomaly that is gated at boot, not ignored.

## 7. Protections retained (no change) [C]

* HW_OC: COMP1 → TIM1 break, asynchronous, latched safe-off.
* Software OV / TRACK_OV / OC / VIN_UV / VIN_OV / NO_OUTPUT / MEAS / INPUT.
* IWDG about 50 ms.
* ISR-stall supervision.
* `DBG_TIM1_STOP` with OSSI.
* Fault latching in every state; manual CLEAR with blockers; no automatic restart; boot to OFF.
* No threshold is changed or proposed to change.

**Intermittent HW_OC is not treated as harmless.**
* **[H]** The break path is asynchronous with no digital filter (BKF = 0). That makes it sensitive to short COMP1
  glitches, which could explain events during supply switching and handling. This is a hypothesis, **not** grounds to
  filter or relax the break.
* **Rule for S5-04:**
  * HW_OC while the converter is active → campaign stop (§10).
  * HW_OC in OFF during switching or handling → logged. CLEAR only through the normal manual path.
  * A second unprovoked event (VIN stable, nobody touching the setup) → NO-GO.

## 8. Minimum necessary changes for a reliable 2 V demonstration

**Firmware:** none.

**Setup and procedure:** the mandatory items in §9.1.

The only firmware change worth making soon is O-1, as additions only. It is not needed for the first 2 V runs.

## 9. Classification

### 9.1 Mandatory before powered closed loop

| ID | Item |
|---|---|
| M-1 | **Image identity on the board:** `mdw 0x08000000 2` = `0x20018000 0x08003bdd`; `mdw 0x08000088 1` = `0x10000059`; flash verify against HEX `f32d4d41…`. Owner approval to use this diagnostic image for S5-04. |
| M-2 | **Supply current limit 0.10 A** (§4 rule), set and verified with the output shorted through the DMM *before* connecting the board. Output-enable switch within reach. 1 A fuse fitted. |
| M-3 | **Mechanical retention** of A0, A1, PB0, PB1 and J3 (seated, taped or strain-relieved). No handling of wiring while VIN is on. |
| M-4 | **Procedural target lock:** only `SET_VREF 2000`. Script or command sheet without 5000/8000. |
| M-5 | **Abort means ready:** STOP script (or stop word), B1, and supply output-off, each rehearsed once with VIN off. |
| M-6 | **B10 and B11** (S5-03C bench report C-3): watchdog behaviour on a debug halt > 200 ms; PA8 low while the core is halted. On the RC bench or the power board with VIN off. |
| M-7 | **Instruments:** DMM at the load terminals; logic analyser on PA8 (and PB5) capturing each whole run; supply V/I readout visible. |
| M-8 | **Open-loop 10 % physical regression with this image** before the first closed-loop START (B-5 must pass). This image has never driven the power stage. |

### 9.2 Necessary bench checks (each with a pass criterion)

| ID | Check | Pass |
|---|---|---|
| B-1 | Power off, Nucleo unpowered, load connected: resistance A0 → GND, A1 → GND, PB0 → GND | A0 about 1.66 kΩ (R9 ∥ (R8 + load)) [I]; A1 about 10 kΩ (R11; R10 floats) with VIN terminals open, about 7.7 kΩ with VIN terminals shorted [I]; PB0 low Ω to the shunt node. Open circuit (> 1 MΩ) = fail. Record actual values. |
| B-2 | Boot with VIN off: `init_err`, `cal_valid`, `offset_ua`, `iamp_zero_x100`, `vrefp_mv` | `init_err` 0; `cal_valid` 1; **`offset_ua` ≤ 30 000** (Stage 5 criterion). If > 30 mA, reboot once; if it repeats, NO-GO. |
| B-3 | VIN off then on, firmware OFF: `vout_meas_mv` vs DMM; HW_OC events at switch-on | Record the OFF offset. Any HW_OC: log it, and CLEAR only with COMP1 low. A second HW_OC with VIN stable and no handling = NO-GO. |
| B-4 | VIN on, OFF: `vin_mv` vs DMM; supply quiescent current I_q | `|vin_mv − DMM| ≤ 0.3 V`; I_q recorded; current limit set per §4. |
| B-5 | Open loop 10 % for 2 s (mode OL, SET_DUTY 1000, START, STOP) | DMM VOUT 0.925 V ± 0.05 V; `vout_meas` within 0.10 V of the DMM; `iout_ma` 60–100 mA; PA8 10.0 % at 50.1 kHz; stop_reason CMD; no fault. This proves the A0, A1 and PB0 paths and the image on the power stage. |
| B-6 | During and after each 2 V run: §10 criteria | §10 |

### 9.3 Optional improvements (not needed for the first 2 V runs)

| ID | Item |
|---|---|
| O-1 | Commissioning profile, additions only: (a) 2 V-only target build; (b) closed-loop run-time limit; (c) closed-loop feedback-plausibility fault (duty × VIN against `vout_meas`). Needs approval, a new image and an RC regression. |
| O-2 | Peak-duty / peak-VOUT telemetry words (max since START), to remove reliance on the analyser for G4. |
| O-3 | Same-run A/B ISR timing against the Release image, to replace the cross-session comparison. |
| O-4 | Continuous `mdw` stress (S5-03 run D) on the RC bench. |

### 9.4 Deferred engineering issues

| ID | Item |
|---|---|
| D-1 | Root cause of the intermittent HW_OC (switching and handling; asynchronous unfiltered break, QGND/PB1 coupling) [H]. |
| D-2 | Current-sense negative offset cannot be represented (clamped at 0): about −10 mA under-reading. |
| D-3 | Root cause of the 80 mV OFF-state VOUT reading. Required before claiming T2. |
| D-4 | Root cause of the 68 mA RC-bench calibration event. |
| D-5 | L1 saturation qualification (C1). It blocks 8 V and any duty-runaway tolerance without a current limit. |
| D-6 | Formal release adoption of the CCM image (release target, B0–B11 including run D, new hash). |
| D-7 | 5 V and 8 V approval: needs D-3, D-5, O-1 and a separate review. |

## 10. GO / NO-GO criteria for the first 2 V runs

**Pre-START gate. All must hold, otherwise NO-GO:**
* M-1 to M-8 done.
* B-1 to B-5 pass.
* `fault_latched` 0, `fault_present` 0, `comp1` 0, `bif` 0.
* `isr_stall` 0, `halt_reason` 0.
* CFSR and HFSR 0.

**Run sequence:**
1. MODE CL.
2. SET_VREF 2000.
3. START.
4. Hold for 2 s, then STOP.
5. Repeat with a 10 s hold, then with a 60 s hold.
6. Then three short START/STOP cycles.

Between runs, read the status after STOP; no CLEAR is expected.

**Acceptance (every run):**

| # | Criterion | Pass |
|---|---|---|
| A1 | START result | `ACCEPTED`; RUN within 100 ms (`run_ms`) |
| A2 | Output at the load (DMM, steady state) | **2.00 V ± 0.10 V** for the demonstration. Report against T2 (±50 mV) separately; failing T2 alone is not a stop if it is explained by B-3. |
| A3 | Telemetry | `vout_load_mv` 2000 ± 30; `|DMM − vout_meas| ≤ 0.10 V` |
| A4 | Duty | `duty_x1e4` 1700–2300 in steady state; PA8 high time ≤ 6.0 µs throughout; 50 kHz ± 1 % |
| A5 | Current | `iout_ma` 160–215 and consistent with DMM / 10.1 Ω (−40/+15 mA) |
| A6 | Supply | never in CC; input current ≤ 0.07 A steady; `vin_mv` 11.7–12.3 V |
| A7 | Faults and health | no latched or present fault; `conv_errors`, `output_losses`, `stale_discards`, `invariant_errors` unchanged; `isr_stall` 0; CFSR/HFSR 0 |
| A8 | Timing | `isr_cycles_max` ≤ 3060 (budget 3400) |
| A9 | STOP | PA8 low on the next tick; `moe` 0; `stop_reason` CMD (1); VOUT decays to the OFF reading |
| A10 | Thermal (after the 60 s run, by touch or IR if available) | Q1, D1, L1 and R6 not hot; the load warm only (0.4 W) |

**Stop and NO-GO conditions.** Each one ends the session pending review:
* Any HW_OC or other fault latched while the converter is active.
* PA8 high > 6.0 µs, or duty telemetry > 3000.
* DMM VOUT > 2.5 V.
* The supply enters CC.
* A plausibility check (§4) fails.
* An unexpected reset, safe halt or stall.
* PA8 activity outside a run.
* An identity mismatch.

**After a stop:**
* Do not CLEAR and restart in the same session.
* Record the full status, `g_s4_debug` and `g_s4_adc`, and the analyser capture.

**Results to archive:** the identity dump; B-1 to B-5 records; per run, the status dumps, DMM and supply readings and
the analyser capture. Store them under `Stage2_STM32_Drivers/results/s5_04_physical_2v/` with `SHA256SUMS`.

---

**No 5 V or 8 V operation is approved by this review.**
