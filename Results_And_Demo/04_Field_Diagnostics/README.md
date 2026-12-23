# Demo 4 — Field Diagnostics

## Objective

Demonstrate how a service engineer can reconstruct a charging interruption using the integrated charger's UART diagnostic interface without requiring a debugger or repeating the fault. This demonstration reuses the real TC04 hardware experiments; it is not a separate powered test.

The diagnostic evidence identifies a BCL communication timeout, preserves the operating context at the fault boundary, and confirms that the power stage subsequently reached OFF.

## Diagnostic interface

| Command | Purpose |
|---|---|
| `STATUS` | Current protocol, adapter, converter, CAN and system states |
| `FAULT` | Fault flags, break/comparator status and freeze availability |
| `EVENTS` | Timestamped state transitions and fault events |
| `FREEZE` | Stored fault-context snapshot and CRC validation |
| `ADC` | Measurement and calibration information |

The PC reads these records through G474 USART2 via the ST-LINK virtual COM port. The analysis below uses archived records, not a new connection to hardware.

## Captured fault context

| Field | Original run | Final retest |
|---|---:|---:|
| Freeze timestamp | 272056 ms | 385011 ms |
| CRC | `0x4DF641DD` | `0x0B46E014` |
| CRC OK / valid | 1 / 1 | 1 / 1 |
| Trigger | 3 (communication timeout) | 3 |
| Freeze count | 1 | 1 |
| Protocol phase / step | 6 / 40 | 6 / 40 |
| Adapter state | STOPPING | STOPPING |
| Output command enabled | 0 | 0 |
| Command voltage/current limit | 2000 mV / 500 mA | 2000 mV / 500 mA |
| VIN | 11.761 V | 11.768 V |
| VOUT | 2.064 V | 2.029 V |
| IOUT | 197 mA | 187 mA |
| PWM duty | 19.25% | 19.34% |
| Converter state | 2 (RUNNING) | 2 (RUNNING) |
| MOE at captured measurement | 1 | 1 |
| CAN TEC / REC | 12 / 0 | 12 / 0 |
| Adapter / converter fault bits | 0 / 0 | 0 / 0 |

Final retest freeze record (verbatim):

```text
D FREEZE crc_ok=1 crc=0x0B46E014 trigger=3 count=1 t=385011 fw=0x00000100 reset=0x04000000 p1_phase=6 p1_step=40 p1_stop=0 ad_state=STOPPING ad_faults=0x00000000 ad_detail=0x00000000
D FREEZE_CMD en=0 mv=2000 ma=500 can_state=1 tec=12 rec=0
D FREEZE_MEAS vin_mv=11768 vout_mv=2029 iout_ma=187 duty_x1e4=1934 conv=2 flt=0x00000000 prim=0 moe=1 t=385010
OK FREEZE valid=1
```

## Fault reconstruction

```mermaid
flowchart TD
    A[Charging session RUNNING] --> B[BCL timeout detected]
    B --> C[Phase 6 TIMEOUT / output command disabled]
    C --> D[Freeze frame captures STOPPING and previous running measurements]
    C --> E[DISARM / adapter OFF / converter OFF]
    E --> F[Phase 7 EXIT after 1000 ms]
    D --> G[UART readout / CRC OK]
    F --> G
```

The freeze frame preserves evidence from the transition boundary: the output command was disabled, but the measurement snapshot still showed the converter running with MOE=1. In the final retest, the measurement timestamp is 385010 ms, one millisecond before the freeze timestamp. The event log records the converter transition from RUNNING to OFF at 385011 ms. This is consistent with a snapshot of the preceding operating state, not evidence that PWM remained enabled after shutdown.

The live test report independently confirmed final MOE=0, output enable=0, adapter OFF, disarmed, and zero output voltage/current. The subsequent saved diagnostic log was read after the 12 V supply was switched off; it confirms the retained freeze frame, OFF state and near-zero output, but should not be used alone to prove powered shutdown.

## Service interpretation

| Question | Evidence-based conclusion |
|---|---|
| Was a charging session active? | RESTART, ARM and RUNNING events preceded the timeout. |
| Why did charging stop? | The timeout oracle decoded CEM as BCL timeout only (`fcf0c4f0`). |
| Did CAN enter bus-off? | No bus-off event was reported; the timeout is application-layer. |
| Did the converter independently latch a fault during the session? | No; converter and adapter fault masks were zero in the captured session. |
| Was power disabled? | Output-disable, DISARM, adapter OFF and converter OFF were recorded at the timeout timestamp. |
| Can the event be reconstructed later? | Yes; the CRC-valid freeze frame persisted after the 12 V supply was turned off while G474 remained powered. |

The event history also includes an earlier boot-time communication timeout and intermittent HW_OC events before the final session. The corrected oracle scopes its checks to the relevant RESTART and validates freeze timing, preventing stale fault records from being mistaken for the injected BCL failure. This is important when diagnosing devices with multiple events in their history.

## Evidence and acceptance boundaries

- [Original diagnostic log](../03_Communication_Timeout/TC04_Diagnostic_Log.txt)
- Final retest post-test captures of the same session: [t = 500982 ms](TC04_Retest_Diagnostic_Log_t500982.txt) (this directory) and [t = 576032 ms](../03_Communication_Timeout/TC04_Retest_Diagnostic_Log_t576032.txt); both read with the 12 V supply off
- [Final live hardware report](../03_Communication_Timeout/TC04_Retest_REPORT.md)
- [Offline oracle verdict](../03_Communication_Timeout/TC04_Offline_Verdict.txt)
- [Demo 3 — Communication Timeout](../03_Communication_Timeout/README.md)

The field-diagnostics functionality is demonstrated by real CRC-valid snapshots and consistent event histories. The overall TC04 hardware verdict remains FAIL (steady voltage criterion in the final retest). The freeze frame is not an oscilloscope trace, and its CRC verifies the stored record's integrity, not the absolute accuracy of the sensors or the completeness of all possible diagnostic data.

Known limitations include unresolved intermittent HW_OC, the firmware's 240-character diagnostic line limit, and the bounded nature of event history. The PC test framework validates required fields and rejects incomplete responses. No further powered tests are required for this documentation demonstration.
