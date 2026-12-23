# S5-05 — First physical closed-loop run at 2 V: results and readiness for 10 s

**Labels:**
* **[C]** confirmed: owner-reported measurement, or code.
* **[I]** inference or calculation.
* **[H]** hypothesis.
* **[U]** unknown or not reported.

**Scope:** evaluation only. Nothing was built, flashed, modified or operated for this report. Every protection
listed in S5-04A §7 is unchanged. 5 V and 8 V remain **not approved**.

**Image:** S5-03C CCM diagnostic, `p2_s4_integration_ccm_diag_c_fw`, ELF `85739c2a…`, HEX `f32d4d41…`.
**Hardware:** NUCLEO-G474RE + Digital Buck Rev B, 10.1 Ω / 25 W load, VIN 12.00 V, supply limit 0.100 A (CV
throughout).

**As-built deviations (owner clarification) [C]:**
* L1 is a **65125 330 µH toroidal inductor**, not the BOM Bourns 2100LL-331-V-RC.
* The lab supply is adjustable 0–15 V, 0–2 A.

Their effect on extended qualification is in §9.

---

## 1. Summary

| Question | Answer |
|---|---|
| Does closed-loop regulation at 2 V work on the power stage? | **Yes, for a short (~1.8 s) attended run [C].** Every S5-04A §10 acceptance criterion that was reported passes (§3). |
| Is power-up reliability shown? | **No.** Intermittent HW_OC at 12 V power-up, also before any PWM, is unresolved (§4.2). |
| Is long-duration stability shown? | **No.** Only ~1.8 s of operation; no thermal or drift data (§4.3). |
| Ready for the 10 s 2 V run? | **Yes, conditionally** (§5). |
| Is an MCU-side closed-loop timeout needed before 10 s? | **No.** It is needed before leaving the S5-04A envelope (§6). |

## 2. Evidence (owner-reported) [C]

| Source | Values |
|---|---|
| Supply | 12.00 V, 0.041 A, CV mode, limit 0.100 A |
| DMM | 2.02 V running; 0 V after STOP |
| Observation | no abnormal sound, smell or noticeable heating |
| Telemetry, running | mode CLOSED_LOOP, run STEADY, conv RUN; vref 2000 mV; vin 11816 mV; vout_meas 2014 mV; vout_load 1995 mV; iout 191 mA; duty 1923 ×1e-4; ccr1 1373; MOE 1; COMP1 0; BIF 0; fault latched/present 0x000 |
| ISR maxima (cycles) | OFF 1905, ENABLE 2566, UPDATE 2020 |
| Logic analyser (24 MS/s) | 50.104 kHz; duty 19.42 %; high time 3.875 µs; period 19.958 µs; PWM active ≈ 1.8 s |
| After STOP | mode OFF, run IDLE, conv OFF; stop_reason CMD; MOE 0; BIF 0; VOUT/IOUT telemetry 0; TIM1_SR 0x00000003; no recorded control errors |

## 3. Evaluation against S5-04A

### 3.1 Acceptance criteria (S5-04A §10)

| # | Criterion | Result | Verdict |
|---|---|---|---|
| A1 | START accepted, RUN ≤ 100 ms | STEADY / RUN reached; `run_ms` not reported | **PASS (partial)**; `run_ms` [U] |
| A2 | DMM 2.00 V ± 0.10 V | 2.02 V (+1.0 %). Also within T2 (±50 mV). | **PASS** |
| A3 | vout_load 2000 ± 30; \|DMM − vout_meas\| ≤ 0.10 V | 1995 mV; \|2020 − 2014\| = 6 mV | **PASS** |
| A4 | duty 1700–2300; PA8 ≤ 6.0 µs throughout; 50 kHz ± 1 % | 1923; 3.875 µs; 50.104 kHz (+0.21 %) | **PASS** for the reported values. The **maximum** high time over the whole capture, including soft start, is not reported [U]. |
| A5 | iout 160–215 mA; within −40/+15 mA of DMM/10.1 Ω | 191 mA against 2.02/10.1 = 200 mA (−9 mA) | **PASS** |
| A6 | never CC; ≤ 0.07 A; vin 11.7–12.3 V | CV; 0.041 A; 11816 mV | **PASS** |
| A7 | no faults; counters unchanged; isr_stall 0; CFSR/HFSR 0 | faults 0x000; "no recorded control errors" | **PASS** for faults. Individual counters, `isr_stall` and CFSR/HFSR not itemized [U]. |
| A8 | isr max ≤ 3060 | 2566 (25 % margin to 3400) | **PASS** |
| A9 | STOP: MOE 0, stop_reason CMD, VOUT decays | MOE 0, CMD, DMM 0 V, telemetry 0 | **PASS** |
| A10 | thermal (after 60 s) | not applicable to a 2 s run; nothing noticeable | **n/a** |

### 3.2 Consistency checks [I]

* **Duty vs. prediction.** S5-04A §4 predicted D ≈ 19.5 %, from the open-loop fit `VOUT ≈ 11.36·D − 0.21`. That
  fit gives 19.6 % at 2.02 V; measured 19.23 % (telemetry) and 19.42 % (analyser). The plant behaves as modelled.
* **Telemetry duty vs. timer vs. analyser.**
  * CCR1 = 1700 − 0.1923 × 1700 = 1373.1 → 1373. **Exact.**
  * High time = 2 × (1700 − 1373) / 170 MHz = 3.847 µs (19.24 %).
  * Analyser 3.875 µs is +28 ns, below one 24 MS/s sample (41.7 ns). **Consistent.**
* **Feedback plausibility (S5-04A §4 (ii)).** \|2014 − (11.36 × 0.1923 − 0.21) × 1000\| = \|2014 − 1975\| = 39 mV,
  within 0.30 V. A0 is connected and reading the real output.
* **Current path (S5-04A §4 (iii)).** −9 mA matches the known −10 mA under-reading (D-2). PB0 is connected, so
  HW_OC is not blind.
* **Shunt correction.** vout_meas − vout_load = 19 mV = 191 mA × 0.1 Ω. As designed.
* **Power balance.** Pout = 2.02² / 10.1 = 0.404 W; Pin = 12.00 × 0.041 = 0.492 W.
  * Overall efficiency is about 82 %, including the quiescent current of driver, dividers and bleeder.
  * This matches the 42–48 mA S5-04A estimate. No hidden dissipation is indicated.
* **TIM1_SR 0x03 after STOP** = UIF + CC1IF. These are the normal counter flags; DIER = 0 so no interrupts. BIF
  (bit 7) = 0, so no break occurred during or after the run.
* **ISR timing.** ENABLE 2566 vs 2530 on the RC bench (+1.4 %); UPDATE 2020 vs 2296. All within the S5-03 limit.

### 3.3 Observations (not failures)

1. **VIN reads 184 mV low** (11816 mV vs the 12.00 V setting) [C].
   * The 41 mA across F1 and the wiring cannot explain it [I].
   * It is a ≈ 1.5 % scale error: divider tolerance or VREF+. It is within the B-4 window (0.3 V).
   * Effect: VIN_OV trips at about 13.7 V true and VIN_UV at about 10.15 V true [I]. Not a safety issue at 12 V.
   * Confirm against a DMM at J1 (B-4).
2. **The A2/T2 result depends on where the DMM was connected** [U].
   * At the load (J2.1–J2.2): the true load voltage is 2.02 V and vout_load reads 25 mV low.
   * At VOUT to GND: the load sees about 2.00 V.
   * Either way it is inside A2 and T2. The 80 mV OFF-offset concern (D-3) did **not** show up as a regulation
     error of that size.
3. **Telemetry duty is a single-tick sample (G4).** Only the analyser can show the start-up peak.

### 3.4 Mandatory items and bench checks (S5-04A §9)

| Item | Status in this report |
|---|---|
| M-1 identity / flash verify | not reported [U] |
| M-2 supply limit 0.10 A | **done** [C] |
| M-3 … M-5 retention, target lock, abort means | not reported [U] (only 2000 mV was used [C]) |
| M-6 B10 / B11 | B10 passed (earlier review); **B11 active-PWM variant not reported** [U] |
| M-7 instruments | DMM, analyser and supply readout used [C] |
| M-8 / B-5 open-loop 10 % with this image on the power stage | not reported [U] |
| B-1 … B-4 | not reported [U] |

These are probably done but undocumented. They must be in the archive (§10) before the result is used as Stage 5
evidence.

## 4. Separation of results

### 4.1 Short-duration functional result: DEMONSTRATED

* **[C]** With the CCM image on the power stage:
  * soft start;
  * PI regulation to 2 V;
  * telemetry;
  * commanded STOP.
* **Run conditions:** one attended run of about 1.8 s at 2 V, 0.2 A, 0.4 W.
* **[C]** No fault, no break, no supply current limiting.
* **Scope of the claim:** one run, one operating point, one load.

### 4.2 Start-up reliability: NOT DEMONSTRATED

* **[C]** Intermittent HW_OC (TIM1 BIF) latches during external 12 V power-up, also before any PWM. Root cause
  unconfirmed.
* **[C]** The protection behaves correctly: it latches, PA8 is held low, and recovery is manual CLEAR only.
* **[H]** The leading hypothesis is ground movement between R6.2/QGND and the Nucleo ground, appearing unfiltered at
  PB0 ×16 (H1, S5-04B review).
* **[H] Not yet excluded:** real Q1 conduction while the TC4426 driver supply ramps up (H2). It would be a hardware
  fault that no firmware protection prevents.
* The classifying capture (S5-04B §6) has not been reported.
* **Relation to run length:** this hazard belongs to the power-up, not to the closed-loop run or its length. Running
  for 10 s instead of 2 s does not increase it. It remains open because it decides whether the board is safe to power.

### 4.3 Long-duration stability: NOT DEMONSTRATED

* No data on:
  * thermal behaviour (Q1, D1, L1, R6);
  * drift of vout or duty over time;
  * long-term ISR maxima;
  * repeated START/STOP.
* The 10 s → 60 s → three-cycle sequence of S5-04A §10 is still outstanding.

## 5. Readiness for the 10 s 2 V closed-loop run

**Decision: GO**, within the unchanged S5-04A envelope: 2 V only, VIN 12 V, 10.1 Ω, 0.10 A supply limit,
attended, operator STOP.

Reasons:
1. **[C]** The 2 s step passed every reported acceptance criterion, with margin. The plant matches the model, and
   the A0, A1 and PB0 paths read correctly during the run.
2. **[I]** The energy bound does not depend on duration.
   * Input power is limited to ≤ 1.2 W by the supply.
   * The steady operating point is 0.49 W in, 0.40 W into a 25 W load.
3. **[I]** Ten seconds adds nothing significant thermally. Steady state is reached within milliseconds.

Conditions (same session, no firmware change):
* **R-1.** Pre-START gate exactly as S5-04A §10, including `fault_latched` 0, `comp1` 0, `bif` 0. If HW_OC
  latched at power-up:
  * log it;
  * CLEAR only with COMP1 low;
  * confirm BIF stays 0 with VIN stable before MODE / START.
* **R-2.** Analyser capture of the **whole** run. Report the **maximum** PA8 high time, including soft start; it
  must be ≤ 6.0 µs. This closes the A4 gap left by the 2 s run.
* **R-3.** STOP issued at 10 s by script, with the supply output switch within reach. A6 is checked continuously:
  any CC entry → supply off.
* **R-4.** Record `run_ms`, all `g_s4_debug` counters, `isr_stall`, CFSR/HFSR, and the 0 s and 10 s readings of
  DMM, vout_meas, duty and iout. Drift > 30 mV or > 1 % duty → stop and review.
* **R-5.** All §10 stop conditions apply unchanged. **Any HW_OC while the converter is active ends the campaign.**
* **R-6 (installed L1, §9.3).** In the same analyser capture, check the steady-state PA8 high time for a slow,
  periodic modulation, expected near the LC resonance (~0.3–0.6 kHz).
  * Pass: high-time spread ≤ 0.2 µs peak-to-peak (≈ 1 % duty), with no periodic pattern.
  * A sustained oscillation → STOP and review.
* **R-7 (lab supply, §9.2).** Before each session, read the supply settings back: current limit 0.100 A and voltage
  12.00 V. If the supply has OVP, set it to about 13 V.

The **60 s** step needs the 10 s result, the A10 thermal check with L1 included (§9.4), and R-6 passing. No other new
blocker is identified for it.

## 6. Is an MCU-side closed-loop timeout necessary before extending runtime?

**Not for the attended 10 s and 60 s steps. It is required before any step beyond the S5-04A envelope.**

**What is missing [C].** `s4_ctrl.c:641–676` limits only open loop (`ol_max_run_ticks`, 60 s) and bench PWM. A
CLOSED_LOOP run ends only on:
* STOP or stop word;
* B1;
* a latched fault;
* stall or watchdog safe-off.

**What a timeout would protect against [I].** It does not make the 2 V operating point safer; that point is 0.4 W.
It limits the **duration** of an undetected bad state:
* an A0 that floats at a plausible value (S5-04A §5.2, G2), with duty wherever the integrator ends up;
* a lost host, OpenOCD connection or operator, with no one to send STOP.

**Why it is not needed now [I].**
* Both cases are bounded in energy by the 0.10 A supply limit: VIN collapses → VIN_UV latch (S5-04A §5.1).
* At 2 V the stuck-on case is the intended 0.4 W point.
* The runs are attended, and the supply output switch is a STOP that does not depend on the firmware.

**When it becomes mandatory.** Before any of:
* runs > 60 s;
* unattended runs;
* raising or removing the supply current limit;
* 5 V.

This is S5-04A O-1(b).

**Minimal form when approved (description only; not implemented).**
* Mirror the existing open-loop limit: a `cl_max_run_ticks` build-time field in `S4_BUILD_CONFIG_INIT`, bounded by
  `S4_RUN_TICKS_LIMIT`.
* In step 7, when `run_ticks` exceeds it in CLOSED_LOOP:
  * stop the converter through its normal STOP path;
  * `end_run_(…, S4_STOP_TIMEOUT)`;
  * mode → OFF;
  * count it.
* No change to PI, thresholds or protections; additions only.
* It needs a new image, host tests and an RC regression.
* The feedback-plausibility fault (O-1c) is the more valuable companion. G2 is the main residual gap; a timeout
  only shortens it.

## 7. Essential remaining safety blockers

Only items that gate a defined next step are listed.

| # | Blocker | Gates | Minimal closure |
|---|---|---|---|
| E-1 | **Power-up HW_OC: H2 (real Q1 conduction) not excluded** | Stage 5 sign-off and anything beyond the S5-04A envelope. **Recommended at the next power-up, before the 10 s run.** | One observation at the next power-up, no firmware change. Floating DMM in MAX mode across C5 (TP5–TP6), or scope on TP4 SW + TP1 IAMP + TP5 VOUT, ground clip at TP8 only. VOUT rise ≥ ~1 V or SW high ≥ 40 µs = real current → **NO-GO for all powered work**. |
| E-2 | **Undocumented M/B items** (M-1, M-3…M-5, B-1…B-5, B11 active PWM) | use of S5-05 as Stage 5 evidence; the 60 s step | Archive the records (§10). Run B11 active-PWM on the Nucleo-only bench if it was not done. |
| E-3 | **No closed-loop run limit (G1) and no feedback plausibility (G2)** | runs > 60 s, unattended runs, current limit > 0.10 A, 5 V | O-1(b)+(c), additions only, separate approval |
| E-4 | **5 V / 8 V targets accepted by the firmware (G3)** | unchanged: procedural lock (M-4) | 2 V only; O-1(a) before relying on anything else |
| E-5 | **Installed L1 (65125 toroid) is unqualified:** its saturation current, DCR and L(I) are unknown (§9) | above 2 V, raising the current limit above 0.10 A, and the Stage 5 stability claim beyond 2 V | §9.4: datasheet or power-off DCR measurement; in-circuit ripple check. Replaces S5-04A D-5, which assumed the Bourns part. |

**Not blockers:**
* the 184 mV VIN under-read;
* the −9 mA current under-read (D-2);
* the 80 mV OFF offset (D-3: no regulation error observed);
* ISR timing (25 % margin).

## 9. As-built hardware and its effect on extended qualification

### 9.1 Installed L1: 65125 330 µH toroid

The installed part is not the BOM part.
* **[U]** Its saturation current, RMS current rating, DCR, core material and inductance-versus-current curve are
  unknown. **None of the Bourns data applies:** 330 µH ±15 % at 0 A, 145 µH at 2.5 A, DCR ≤ 0.103 Ω.
* **[C]** The Stage 1 constants in `config.h` (`P2_HW_L_NOMINAL_H`, `P2_HW_L_DCR_MAX_OHM`) and the S1-1 stability
  analysis describe the Bourns part.
  * This is a documentation discrepancy only. The firmware uses neither value at run time: the PI gains are fixed
    and the shunt correction uses R6.
  * No firmware change is needed.

**Required inductor current [I]:**

| Operating point | Average | Ripple p-p (330 µH) | Peak | Peak if L drops to 50 % |
|---|---|---|---|---|
| 2 V, 10.1 Ω (measured D 0.194, VIN 11.8 V) | 0.20 A | (11.8 − 2.04) × 0.194 / (50 kHz × 330 µH) = 0.115 A | **0.26 A** | 0.32 A |
| Fault, 0.10 A supply limit (input ≤ 1.2 W → VOUT ≤ ~3.5 V) | ≤ 0.35 A | ~0.15 A | **~0.43 A** steady | ~0.5 A |
| Fault, transient before VIN_UV (C1 470 µF discharging) | — | — | roughly 0.5–0.7 A [I, rough] | — |
| 5 V (not approved) | 0.50 A | ~0.17 A | ~0.58 A | ~0.67 A |
| Duty 0.80, no supply limit | ~0.92 A | — | ~1.0 A | — |
| HW_OC trip | — | — | **1.5 A** (assumes no saturation below it) | — |

**Evidence from the run [I].**
* The closed-loop duty (19.2–19.4 %) agrees with the CCM estimate (~19.5–20 %).
* CCM at 0.2 A needs an effective L of at least about 95 µH, since ΔI / 2 < I_out.
* So at 0.26 A the installed toroid is not grossly saturated. This says nothing about higher currents.

### 9.2 Lab supply 0–15 V, 0–2 A

* **[C]** The supply can deliver more current than the HW_OC trip (1.5 A) and the F1 rating (T1A).
* **The 0.10 A current limit is the only firmware-independent energy bound.** It is also what keeps L1 below about
  0.5–0.7 A in every fault case of S5-04A §5. With an unqualified inductor it must be read back every session
  (R-7), not assumed.
* **[C]** The firmware refuses START above 13.5 V, and VIN_OV latches after 10 ms while running.
* **[I]** At 15 V, the gate is driven to Vgs ≈ −15 V, at the knee of the Z1 15 V gate-clamp zener. C1 and C5 are
  rated 25 V.
* A mis-set supply is therefore an operator risk, not a design limit. Keep VIN at 12.0 V and set the supply OVP if
  available.

### 9.3 Loop stability with the unknown inductor

* **[C]** S1-1 found the loop's resonant pair lightly damped (ζ ≈ 0.09, about 410 Hz). It was stable only because
  of the series resistance R6 + DCR (|z| 0.977 with 0.203 Ω; 1.002–1.006 and unstable with no losses).
* **[I]** With an unknown DCR and L, both the damping and the resonance (402 Hz at 330 µH / 470 µF) are unverified
  for the installed part.
  * A lower DCR moves the loop toward the unstable lossless case.
  * A different L shifts the resonance.
* **[C]** The 1.8 s run regulated in STEADY, with telemetry consistent with a stable loop. But single telemetry
  reads and a DMM average would not reveal a small sustained oscillation at a few hundred hertz. Hence R-6.

### 9.4 Qualification consequences

| Step | Decision | L1-specific condition |
|---|---|---|
| 10 s at 2 V | **GO** (unchanged) | R-6 (no oscillation) and R-7 (supply read-back). Peak L1 current ≈ 0.26 A; fault cases bounded to about 0.5–0.7 A by the 0.10 A limit. |
| 60 s at 2 V | **GO after 10 s passes** | A10 thermal check: L1 explicitly included (core, by touch or IR). R-6 passes again on the 60 s capture. |
| Above 2 V, or current limit > 0.10 A | **Blocked (E-5)** | Installed-L1 qualification, below |

**Minimal installed-L1 qualification (non-destructive; needed only before leaving the 2 V / 0.10 A envelope):**
* **L-1.** Identify the 65125 part and obtain its datasheet: saturation current, RMS current rating, DCR.
  * Criterion: saturation current ≥ 1.5 A (the HW_OC trip), or the trip remains the only bound and higher-current
    steps stay blocked.
  * If no datasheet exists, record the part as unqualified.
* **L-2.** Power off, board unpowered: measure DCR with a low-ohm or 4-wire meter, and L with an LCR meter if one is
  available.
  * Rerun the existing Stage 1 tolerance sweep with the measured DCR and L. That is a host-only simulation.
  * The rerun is needed if DCR is below 0.103 Ω or L is outside 280–380 µH.
* **L-3.** During a normal 2 V run, scope TP1 (IAMP, 1.6 V/A), ground clip at TP8.
  * Expected off-time slope ≈ (VOUT + V_D) / L ≈ 2.5 V / 330 µH ≈ 7.5 mA/µs, i.e. ≈ 12 mV/µs at TP1.
  * Expected ripple ≈ 0.18 V p-p at TP1.
  * A straight ramp with no steepening toward the peak means no onset of saturation at that current.
  * This only applies to the current actually tested; it is not a saturation test.

Not proposed: any saturation or overcurrent stress test on the power stage.

## 10. Records to archive (owner)

Store under `Stage2_STM32_Drivers/results/s5_04_physical_2v/` with `SHA256SUMS`:
* the identity dump and flash verify (M-1);
* B-1 … B-5 records;
* power-up HW_OC log: count, time, CLEAR result;
* this run's status, `g_s4_debug` and `g_s4_adc` dumps (before START, steady, after STOP);
* the analyser capture of the run;
* DMM and supply readings.

---

**No firmware, protection or threshold change is made or proposed for the 10 s step. 5 V and 8 V remain not
approved.**
