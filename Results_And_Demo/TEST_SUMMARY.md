# Project 3 — Test and Validation Summary

**Hardware evidence date:** 23 December 2026  
**Scope:** STM32 integrated charger, BENCH 2 V profile; nominal 12 V input, 10.1 ohm resistive load, 250 kbit/s CAN.  
**Disposition:** Portfolio demonstration evidence collected; TC04 overall hardware acceptance remains FAIL. No production or safety certification claim.

## 1. Hardware scenario results

Powered scenario runs used for the demonstrations:

| Run | Scenario | Steady V / I (firmware samples) | Peak monitored V / I | Recorded verdict |
|---|---|---|---|---|
| `hw_20261223_124005` | TC01 SOC stop | 2.005 V / 192 mA | 2.009 V / 194 mA | PASS |
| `hw_20261223_125208` | TC01 repeat | 2.005 V / 191 mA | 2.035 V / 199 mA | PASS |
| `hw_20261223_125337` | TC01 video batch | 2.000 V / 211 mA | 2.024 V / 211 mA | PASS |
| `hw_20261223_134433` | TC02 vehicle stop | 1.993 V / 181 mA | 2.006 V / 200 mA | PASS |
| `hw_20261223_140303` | TC04 BCL dropout | 1.995 V / 193 mA | 2.015 V / 199 mA | FAIL — old final-phase oracle |
| `hw_20261223_141530` | TC04 interrupted retest | Not established | Not established | NOT RUN placeholder; script exception before charging |
| `hw_20261223_142925` | TC04 final live retest | 2.075 V / 188 mA | 2.075 V / 202 mA | FAIL — steady voltage only |

Complete hardware run history (every `results/hw_*` report is kept unchanged; runs not listed selected no test):

| Run | Test | Recorded verdict | Reason / outcome |
|---|---|---|---|
| `hw_20261223_110629` | HW3-P1 G474 passive diagnostics | FAIL | `init_err 0x00000020` (current-sense offset calibration out of range); cleared by the owner (fuse, reset), protections unchanged |
| `hw_20261223_111458`, `113828`, `122254` | HW3-P1 | PASS | |
| `hw_20261223_111711` | HW3-P2 unarmed session | FAIL | RESTART left the charger in IDLE (no CHM): **RESTART defect**, fixed in firmware |
| `hw_20261223_113843`, `122254` | HW3-P2 | PASS | refusal NOT_ARMED, adapter never RUNNING, output never enabled |
| `hw_20261223_121008` | TC01 | FAIL | adapter fault 0x10 MEAS_STALE: **timestamp race**, fixed in firmware |
| `hw_20261223_122525`, `123146` | TC01 | BLOCKED | session confirmation not given / operator did not arm |
| `hw_20261223_122540` | TC01 | FAIL | RUNNING not reached; the retry log shows the handshake timed out (phase 1 -> 6 -> 7) before the operator ARM |
| `hw_20261223_123403` | TC01 | FAIL | RUNNING not reached; ARM refused while an HW_OC latch was present (refusal CONV_FAULT) |
| `hw_20261223_124005`, `125208`, `125337` | TC01 | PASS | see table above |
| `hw_20261223_134433` | TC02 | PASS | |
| `hw_20261223_140303` | TC04 | FAIL | old oracle expected phase 6 at the end |
| `hw_20261223_141530` | TC04 | (crashed) | PC parser exception on a truncated `out_en=` field before charging; report shows a NOT RUN placeholder |
| `hw_20261223_142925` | TC04 | FAIL | steady voltage 2075 mV; all timeout, shutdown and diagnostic checks passed |

The associations of the two TC01 retry logs (`results/tc01_retry_failed_diagnostics.log`, `tc01_retry2_failed_diagnostics.log`) with runs `122540` and `123403` follow their capture order. Other hardware scenarios (TC03, TC05A/B/C, TC06) were not selected for the portfolio demonstration and are not claimed as hardware PASS. Field diagnostics is an evidence analysis of TC04, not an independent powered scenario.

For the final TC04 run, the monitored limits were 2100 mV maximum voltage and 300 mA maximum current; the steady-sample limits were 1950–2050 mV and 160–215 mA. The 2075 mV last RUNNING sample exceeded the steady-voltage upper bound by 25 mV (+3.75% relative to target). This is a last-sample check, not a time-averaged estimate. The limit remains unchanged.

## 2. Final TC04 live oracle results

| Criterion | Outcome |
|---|---|
| Accepted session start, ARM, adapter RUNNING | PASS |
| One charging-to-TIMEOUT transition (3 → 6) | PASS |
| COMM_TIMEOUT and CEM BCL timeout only (`fcf0c4f0`) | PASS |
| Output disable, DISARM, adapter OFF, converter OFF within 20 ms | PASS |
| TIMEOUT → EXIT (6 → 7), hold 1000 ms | PASS |
| No converter fault during session; no restart/fault after timeout | PASS |
| Freeze trigger 3, CRC valid, captured at timeout, phase 6 | PASS |
| Final phase 7; out_en=0, MOE=0, adapter OFF, armed=0 | PASS |
| Final adapter/converter latched faults zero, V/I zero | PASS |
| Cleanup STOP + DISARM acknowledged | PASS |
| Steady voltage range | FAIL |

The complete automated scenario remains FAIL despite passing the timeout/shutdown oracle. The original hardware report is not rewritten as PASS. Offline evaluation of the original log passed all 22 corrected oracle checks; it does not constitute a new hardware run or a full online PASS.

## 3. Fault timing and freeze frames

| Event | Original TC04 (ms) | Final retest (ms) |
|---|---:|---:|
| RESTART | 263477 | 372613 |
| ARM | 266178 | 377415 |
| Output enable | 269057 | 382012 |
| Converter RUNNING | 269107 | 382063 |
| COMM_TIMEOUT / output disable / DISARM / FREEZE / converter OFF | 272056 | 385011 |
| EXIT | 273056 | 386011 |
| RUNNING to timeout | 2949 | 2948 |

The same-millisecond event timestamps establish the logged sequence within firmware time resolution, not physical switch-off latency or the exact last-BCL reception time.

| Freeze field | Original TC04 | Final retest |
|---|---|---|
| Trigger / CRC | 3 / `0x4DF641DD` | 3 / `0x0B46E014` |
| CRC check | OK | OK |
| Protocol phase / adapter | 6 / STOPPING | 6 / STOPPING |
| VIN / VOUT / IOUT | 11761 mV / 2064 mV / 197 mA | 11768 mV / 2029 mV / 187 mA |
| PWM duty | 19.25% | 19.34% |
| Output command / MOE at capture | 0 / 1 | 0 / 1 |
| Measurement timestamp (ms) | 272056 | 385010 |
| Final output enable / MOE | 0 / 0 | 0 / 0 |

The freeze snapshot preserves the fault boundary before the OFF state is fully reflected. Its measurements are separate from the host monitor's sampled maxima. The final retest archived diagnostic log was captured after the 12 V supply was switched off: VIN=0 and present=0x100 are expected in that capture. Use the live report for the powered end-of-test verdict.

## 4. Software verification (final pipeline run)

All counts from the archived run `results/run_20261223_142037/` (`REPORT.md`, `ctest_*.log`, `pyunit_summary.txt`, `inspect*.json`, `sil.json`).

| Test group | Result |
|---|---|
| Full software pipeline (`tools/run_all.sh`) | PASS; hardware rows NOT RUN |
| G474 firmware build / Project 2 image reproduced byte-identically / F103-B 8 images | PASS, 0 warnings |
| Python unit tests | 64/64 PASS |
| TC04 oracle regressions (subset of the 64) | 18/18 PASS |
| Diagnostic robustness regressions (subset of the 64) | 16/16 PASS |
| `test_p3_unit` / `test_p3_session` / `test_p3_f103b_compat` (plain and ASan/UBSan) | 411 / 180 / 94 checks, 0 failures |
| Project 1 regression suite (ctest) | 29 passed, 1 skipped (`linux_sil_vcan` needs root) |
| Project 2 host tests / Stage 1 tests | 11/11, 10/10 PASS |
| Integrated SIL scenarios TC01-TC10 (simulated converter) | 10/10 PASS |
| G474 static inspection / F103-B inspection | 28/28, 9/9 PASS |

Do not add subset counts to the Python total or equate a software pipeline PASS with a hardware PASS.

## 5. Defect investigation and disposition

| Finding | Resolution / limitation |
|---|---|
| RESTART did not reconnect the Project 1 node (HW3-P2 FAIL) | One reconnect call after an accepted RESTART; ARM still required; regression test in `test_p3_session` |
| MEAS_STALE adapter fault during TC01 (sample tick one ms ahead of the loop tick) | Application tick read after the telemetry snapshot; 20 ms freshness rule unchanged; unit test + inspection check T01 |
| TC04 final phase mismatch | PC oracle corrected to require complete 3 → 6 → 7 timeout path, valid freeze and safe final state. Original FAIL preserved. |
| Truncated `out_en=` diagnostic field | Firmware line capped at 240 characters; PC validation/retries and BLOCKED handling added. Firmware limit unresolved. |
| Intermittent HW_OC startup/idle events | Fault records retained; physical root cause unresolved. No further powered experiments planned. |
| Final steady-voltage deviation | Acceptance threshold unchanged; overall TC04 FAIL retained. |

PC-side changes were reported to preserve firmware hashes, protocol logic and protection thresholds. The final live retest exercised the corrected diagnostic and timeout-checking path successfully, but did not demonstrate the BLOCKED path on real hardware; that path was exercised by regression mocks.

## 6. Evidence index

- [TC01 demo and evidence](01_Normal_Charging/README.md): [first PASS report](01_Normal_Charging/TC01_REPORT.md), [video-run report](01_Normal_Charging/TC01_Demo_REPORT.md)
- [TC02 demo and evidence](02_Vehicle_Stop/README.md)
- [Original TC04 hardware report](03_Communication_Timeout/TC04_REPORT.md)
- [Original TC04 diagnostic log](03_Communication_Timeout/TC04_Diagnostic_Log.txt)
- [Offline verdict](03_Communication_Timeout/TC04_Offline_Verdict.txt)
- [Final TC04 live report](03_Communication_Timeout/TC04_Retest_REPORT.md)
- [Final TC04 post-test diagnostic capture, t = 576032 ms](03_Communication_Timeout/TC04_Retest_Diagnostic_Log_t576032.txt)
- [Final TC04 post-test diagnostic capture, t = 500982 ms](04_Field_Diagnostics/TC04_Retest_Diagnostic_Log_t500982.txt)
- [Field diagnostics analysis](04_Field_Diagnostics/README.md)

Every hardware report (`results/hw_*`), the raw diagnostic logs (`results/*.log`) and the evidence archives (`results/evidence_*`) are in the repository's `results/` directory, unchanged.
