# Demo 3 — Communication Timeout (TC04)

## Objective

Demonstrate application-layer BCL (battery charging demand) timeout detection, coordinated power-stage shutdown, and diagnostic capture on a physical three-board charging bench. The F103-B vehicle scenario deliberately stops transmitting BCL during charging; the CAN wiring remains connected.

**Result:** The timeout and shutdown criteria passed on real hardware with the corrected PC test oracle. The overall final hardware test remained **FAIL** because one steady-state voltage sample exceeded the specified tolerance. No acceptance threshold was relaxed.

## Test configuration

- G474: integrated P3 firmware v0.1.0, P1 STEP07-FI04 and P2 S5-03C-CCM, BENCH profile, 2 V only; 5 V and 8 V disabled.
- F103-A: passive CAN transceiver board, MCU held in reset.
- F103-B: `p3_vehicle_tc04`, scenario 4, BENCH2V.
- CAN: 250 kbit/s; PC diagnostics through G474 USART2/ST-LINK VCP.
- Buck stage: nominal 12 V input, 2 V target, 10.1 ohm load.
- G474 ELF SHA-256: `394e9ca69f613e381898a5aee581595af023a89f97083ea1e2ab0b61e0b02109`.

## Recorded hardware results

| Metric | Original run (14:03:03) | Final retest (14:29:25) |
|---|---:|---:|
| Target voltage | 2000 mV | 2000 mV |
| Reported steady voltage | 1995 mV | 2075 mV |
| Reported steady current | 193 mA | 188 mA |
| Maximum monitored voltage (limit 2100 mV) | 2015 mV | 2075 mV |
| Maximum monitored current (limit 300 mA) | 199 mA | 202 mA |
| RUNNING observed | Yes | Yes |
| RUNNING interval (event timestamps) | 2949 ms | 2948 ms |
| Timeout → converter OFF (logged resolution) | Same ms | Same ms |
| TIMEOUT → EXIT | 1000 ms | 1000 ms |
| Freeze trigger / CRC | 3 / OK | 3 / OK |
| Final output voltage/current (test report) | 0 mV / 0 mA | 0 mV / 0 mA |
| Overall automated hardware verdict | FAIL: phase mismatch | FAIL: steady voltage |
| Corrected timeout oracle | Offline PASS | Online criteria passed |

The steady-state acceptance window is 1950–2050 mV and 160–215 mA. The final run's last RUNNING sample was 2075 mV (+3.75% relative to target), 25 mV above the voltage window. This is a genuine failed acceptance criterion; the sample alone does not establish the long-term mean regulation error. The monitored maxima are not oscilloscope peak measurements.

## Observed fault-response sequence

Final retest, relative to the RESTART event at 372613 ms:

```mermaid
sequenceDiagram
    participant V as F103-B Vehicle
    participant P as G474 Protocol
    participant A as Power Adapter
    participant C as Buck Controller
    participant D as Diagnostics
    Note over P: RESTART 0.000 s
    Note over A: ARM 4.802 s
    V->>P: Charging demand (BCL)
    P->>A: Output enable, 9.399 s
    A->>C: Start converter
    Note over A,C: RUNNING 9.450 s
    Note over V,P: BCL dropout injected by scenario
    Note over P: TIMEOUT 12.398 s
    P->>A: Output disable / DISARM
    P->>D: COMM_TIMEOUT / freeze capture
    A->>C: Stop converter
    Note over A,C: OFF recorded at 12.398 s
    Note over P: EXIT 13.398 s
```

| Event | Firmware timestamp (ms) |
|---|---:|
| RESTART | 372613 |
| ARM | 377415 |
| Output enable / phase 2 → 3 | 382012 |
| Converter RUNNING | 382063 |
| Output disable, DISARM, phase 3 → 6, COMM_TIMEOUT | 385011 |
| Freeze capture, adapter OFF, converter OFF | 385011 |
| Phase 6 → 7 | 386011 |
| Operator cleanup STOP | 394557 |

The corrected oracle identified BCL timeout only (CEM raw `fcf0c4f0`) and confirmed each shutdown event within the 20 ms acceptance window. All shutdown events share a millisecond timestamp; this is firmware event timing, not a measured physical shutdown latency. The diagram reconstructs the sequence from logs and scenario behavior, not a raw CAN bus trace.

## Test framework debugging

1. **Incorrect final-phase oracle:** the original PC test expected phase 6 (TIMEOUT), but the protocol enters phase 7 (EXIT) after a 1000 ms handling interval. The updated oracle checks the complete session, timeout identity, shutdown events, freeze frame and final state instead of accepting phase 7 alone. The original log passes all 22 offline checks; the original hardware FAIL remains unchanged.
2. **Diagnostic line truncation:** an intermediate retest crashed before charging when the firmware's 240-character diagnostic limit truncated `D SYS` at `out_en=`. PC validation now rejects incomplete data, retries within a bound, and records BLOCKED if evidence remains invalid. STOP and DISARM are attempted and checked individually. The firmware line-length limit remains unchanged.
3. **Final live retest:** the corrected diagnostic and oracle paths ran on hardware. The timeout, shutdown and diagnostic checks passed; the overall result remained FAIL solely for the voltage criterion above.

According to the implementation verification report, the G474 image remained byte-identical across the PC-side fixes. The software pipeline passed, including 64 Python unit tests (18 oracle and 16 diagnostic robustness tests).

## Evidence

| Artifact | Description |
|---|---|
| [TC04_REPORT.md](TC04_REPORT.md) | Original automated hardware FAIL report |
| [TC04_Diagnostic_Log.txt](TC04_Diagnostic_Log.txt) | Original powered-run diagnostic evidence |
| [TC04_Offline_Verdict.txt](TC04_Offline_Verdict.txt) | Corrected oracle: 22 checks passed on saved evidence, no new hardware run |
| [TC04_Retest_REPORT.md](TC04_Retest_REPORT.md) | Final live retest: shutdown criteria passed, voltage criterion failed |
| [TC04_Retest_Diagnostic_Log_t576032.txt](TC04_Retest_Diagnostic_Log_t576032.txt) | Post-test diagnostic capture (G474 t = 576032 ms) with 12 V supply switched off; an earlier capture of the same session is in [04_Field_Diagnostics](../04_Field_Diagnostics/TC04_Retest_Diagnostic_Log_t500982.txt) |
| [Field Diagnostics](../04_Field_Diagnostics/README.md) | Freeze-frame interpretation and fault reconstruction |

Offline re-evaluation from the repository root (does not energize hardware; `Demo_and_Results/` holds the original copy of the log):

```sh
python3 -m pc.tc04_oracle Demo_and_Results/06_Communication_Timeout/TC04_Diagnostic_Log.txt
```

## Known limitations

- The complete TC04 hardware test has not achieved an overall automated PASS. No reports were rewritten to claim otherwise.
- Intermittent HW_OC events were observed at startup and during recovery; the physical cause remains unresolved. They are distinct from the injected BCL timeout. Further powered testing was stopped at project closeout.
- Firmware diagnostic lines retain a 240-character limit; sufficiently large counters can cause truncation. PC-side validation prevents treating incomplete safety evidence as valid but does not remove the firmware limitation.
- This is a low-voltage engineering demonstrator, not a certified EV charger or a production safety qualification.
