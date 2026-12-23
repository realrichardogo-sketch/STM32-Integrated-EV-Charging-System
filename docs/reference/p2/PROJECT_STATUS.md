# Project 2 — Status (updated 2026-12-08)

Status labels: NOT_STARTED · IN_PROGRESS · COMPLETED · FROZEN · BLOCKED · CONDITIONAL PASS.

Evidence classes, kept separate:
* **IMPLEMENTED** — the code or hardware work exists.
* **VERIFIED** — test evidence shows the expected behaviour (say which kind: document, build,
  host test, or physical measurement).
* **APPROVED** — the engineering review or acceptance gate has passed.

| Stage | Status | Main deliverables | Outstanding work |
|---|---|---|---|
| 0 Design Freeze | **FROZEN** (design baseline). Construction baseline: Rev B PCB (Option A), owner decision 2026-11-25. | Rev B design PDF, schematic, BOM, calculations (unchanged); Rev B PCB layout; G1 qualification; G2 R6 revision | C1 L1 Isat (not qualified); C5 12 V source; C6 genuine parts; C7/C8 datasheets; K1 ERC on the Doc schematic; F1 holder; cost over target. `reports/RELEASE_APPROVAL.txt` does not exist: the manufacturing-release decision for the board that was built is **not recorded** in the repository |
| 1 SW Simulation | **FROZEN** | Portable control library; averaged plant; ADC/PWM emulation; closed-loop simulation; 10 CTest programs; `results/s1_9` | PI gains nominal-model only; 8–15 mV DPWM limit cycle; no hardware verification; latent `memcmp` test fragility |
| 2 STM32 Drivers | **IN_PROGRESS** | S2-0 report; S2-1 PWM test firmware (**bench CONDITIONAL PASS**); **S2-2 safety-capable open-loop firmware** (ADC, OPAMP3, COMP1/DAC3 → TIM1 break, Stage 1 meas/fault/ramp) | S2-1 open items (R1 reset pulses OPEN; glitch-free, latency, missing-pulse and P3 phase checks; evidence import); **S2-2 bare-board bench (owner approval)**; owner decisions M1, M2/M3, M5; UART; TIM1 LOCK before release |
| 3 Hardware Assembly | **STEP 09 CONDITIONAL PASS** (owner-reported evidence, not full acceptance) | Rev B PCB assembled; unpowered connectivity and short screening; semiconductor inspection CONDITIONAL PASS; static current-limited power-up (see below); five-wire J3 interface assembled, kept disconnected | Measurement records in the repository; explanation of the 1.93 V idle drop across the current-limiting network; L1 Isat; full acceptance |
| 4 Open Loop | **BLOCKED** (powered Buck integration) | — (S2-2 firmware ready for its bare-Nucleo bench) | S2-1 open items closed, in particular R1; S2-2 bench pass; owner authorization for powered tests; supply with its own current limit (the temporary network gives 10.28 V < 10.5 V START minimum) |
| 5 Closed Loop | NOT_STARTED | — | Stage 1 `converter_step()` on the MCU in place of `ol_ctrl_step()`; T2, T3, T5 |
| 6 Protection | NOT_STARTED | — | T6 (a)–(d); B1 on the power stage; TIM1 LOCK |
| 7 Release | NOT_STARTED | — | T4; final report; release |

## STEP 09 — Rev B assembly and static power-up: CONDITIONAL PASS

Source: owner report in the STEP 10.2 request (2026-12-07). No measurement files are in the
repository; values are recorded exactly as reported.

| Item | Reported result |
|---|---|
| Buck Rev B PCB | assembled |
| Unpowered connectivity and short-circuit screening | completed |
| Semiconductor inspection | CONDITIONAL PASS |
| Static current-limited power-up: supply voltage | 12.24 V |
| PCB input voltage | 10.28 V |
| Current-limiting network voltage drop | 1.93 V |
| Q1 V_GS (Nucleo not connected) | 0 V (consistent with R4 holding DRV_IN low → TC4426 output high → Q1 off) |
| Output voltage | 4.6 mV |
| Five-wire Nucleo ↔ Buck interface (J3) | assembled; **kept disconnected** during standalone firmware verification |

**Conditional because:**
* the semiconductor inspection is conditional;
* the measurement records are not archived;
* the 1.93 V idle drop is unexplained. The expected idle input current is about 1 mA. If the
  network is the Rev B 22 Ω first-power-up resistor, it implies about 88 mA, which would be
  abnormal;
* switching operation has not been tested.

## Detail by evidence class

| Work item | IMPLEMENTED | VERIFIED | APPROVED |
|---|---|---|---|
| Rev B schematic / design document | yes | scripted connectivity only | no (Rev B REVIEW) |
| Rev B PCB layout (STEP 01-B…E, G2) | yes | automated: ERC 0/0, DRC 0, 17/17 layout checks, Gerber PASS | owner chose the PCB; release record absent |
| Rev B PCB assembly and static power-up (STEP 09) | yes (owner report) | owner-reported measurements only (table above) | **CONDITIONAL PASS** |
| G1 component qualification | yes (report) | partly; **L1 not qualified** | no |
| Stage 1 library and simulation (S1-1 … S1-9) | yes | yes, **PC model only**: 10/10 CTest in debug/release/asan (re-run 2026-12-08: 10/10 in all three, ARM portability gate PASSED) | yes; frozen |
| S2-0 engineering takeover | yes (report) | checksums yes; ST-document cross-check **done in S2-2** (2026-12-08) | **yes** |
| STEP 10.2 firmware integration readiness audit | yes (read-only report) | — | **accepted** as the basis for S2-2 (owner, 2026-12-07) |
| S2-1 TIM1 PWM + PB5 marker | yes (built) | **build**: hex/bin rebuilt byte-identical 2026-12-08. **Bench (owner-reported, bare board)**: 5 PASS, 9 PARTIAL, 1 OPEN (R1), 1 not verified. Programmed image = archived release (checksum `0x00030D8F` = BIN byte sum). Original evidence **pending import**. Report: `Stage2_STM32_Drivers/results/s2_1_bench/S2_1_BENCH_VALIDATION_REPORT.md` | **CONDITIONAL PASS**: major functionality demonstrated; not full acceptance; power-stage integration not authorized |
| S2-2 safety-capable open-loop firmware | **yes** (`Stage2_STM32_Drivers/Stage2_FW/src/s2_2/`) | **documents**: routing against RM0440 Rev 9, DS12288 Rev 6, UM2505 Rev 7, MB1367 C-04; **build**: fw-debug and fw-release, 0 warnings, vector table checked; **host**: 10 tests / 2442 checks (plain and ASan); **not flashed, not measured** | no |
| UART CLI, integration tests on the power stage | no | no | no |
| Stages 4–7 | no | no | no |

## S0/S2-0 decisions M1–M7: current disposition

| ID | Finding (S2-0) | Current disposition |
|---|---|---|
| M1 | Rev B T1 "marker in the middle of the off-time" cannot be met with an ISR marker | **OPEN.** In S2-2 PB5 is high for the duration of the ADC ISR, so it shows the ISR timing, not the sampling instant. The ADC loopback test A2 is not adopted |
| M2 | Current sampled ≈ 0.58 µs after mid-off-time | **Implemented as designed** (rank 1 at the update event); owner acceptance pending |
| M3 | 3rd conversion (VIN) crosses turn-on for D > ≈ 0.77 | **Implemented as designed** (rank 3; 0.77 ms VIN filter); owner acceptance pending |
| M4 | D = 0 must use CCR1 = ARR + 1 | **Implemented** in S2-1 and S2-2 (`s22_duty_to_ccr`: 0 counts → ARR + 1; host-tested). S2-1 bench Z1 **PARTIAL**: PA8 low in steady state; trigger-based residual-pulse test not completed |
| M5 | CLEAR order vs BIF | **Implemented as S2-0 recommended** in S2-2: on CLEAR the driver clears BIF only while COMP1 is low, before the fault module evaluates the sample. Owner confirmation pending |
| M6 | Bare Nucleo has no R4 | Bench procedures use a 10 kΩ pull-down. RM0440 confirms the internal pull-down is active in analog mode, so S2-1 test R3 (≈ 2.6 V) stands |
| M7 | Construction baseline | CLOSED (PCB, Option A) |

New in S2-2:
* **VREF+ on the Nucleo is the TL1431 3.25 V reference (UM2505), not 3.3 V.** The firmware
  measures it and normalizes; Stage 1 is unchanged.
* **The RM0440 Rev 9 text does not state that TIM1 outputs are disabled during debug halt.**
  S2-1 bench H2 (PARTIAL): PA8 stayed low in all visible halts, against the pull-down and the
  pull-up. STOP-before-halt **stays mandatory**.

## S2-1 bench validation (owner-reported, recorded 2026-12-08): CONDITIONAL PASS

* **Representative measurements:**
  * PWM 50.104 kHz (period 19.958 µs, +0.21 %);
  * D10 2.000 µs / 10.02 %;
  * D50 49.9–50.1 %;
  * D80 79.96–80.13 %;
  * PB5 99.75–99.792 µs (10.021–10.025 kHz), width ≈ 1.125 µs;
  * 5 : 1 PWM-to-marker ratio.
* **Status checks:** mailbox F0 / E1 / STOP / ZERO / refusal as specified; H1 `0x00000800`; R2
  ≈ 3.3 V; H3 resumed.
* **Open (none waived):**
  * **R1 / DEFECT-S2-001:** intermittent narrow PA8 pulses at reset release. Root cause
    unresolved; open safety issue.
  * Z1 / S1 formal glitch-free verification.
  * E1 / T1 latencies.
  * M1 missing-pulse check.
  * P3 phase position.
  * H2 counts.
  * Evidence import.
* **Details:** `Stage2_STM32_Drivers/results/s2_1_bench/S2_1_BENCH_VALIDATION_REPORT.md`.

## Integrity (2026-12-08)

| Check | Result |
|---|---|
| Stage 1 canonical tree (`Stage1_SW_Simulation/`, 74 files) | unchanged by S2-2 (SHA-256 before/after) |
| Read-only originals (`Stage1_SW/`, `Stage2_FW/`, `Doc/`, `hardware/`, 270 files) | unchanged by S2-2 |
| S2-1 sources and `results/s2_1_build` | unchanged; rebuilt hex/bin identical |
| Vendor files | unchanged |

## Next authorized action

**Owner:**
1. Import the S2-1 evidence (validation report §6). Decide on the DEFECT-S2-001 discriminating
   experiment.
2. **Next engineering phase, subject to owner approval:** S2-2 isolated bare-board test
   (`S2_2_HANDOFF.md` §6, J3 disconnected, Buck PCB unpowered).
3. Decide M1, M2/M3 and M5.
4. Report the value of the current-limiting network.

**Claude Code:** no further implementation is authorized. **Powered Buck integration: BLOCKED.**
