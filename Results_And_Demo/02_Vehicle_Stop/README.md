# Demo 2 — Vehicle-Initiated Stop (TC02)

**Hardware test: PASS** | 23 December 2026 | Run `hw_20261223_134433`

## Objective

Validate a vehicle-initiated charging termination scenario on the integrated low-voltage EV charging firmware bench. The charger must enter normal operation, process the stop scenario, disable converter output, and finish the protocol session without a latched fault.

## Hardware and firmware

- STM32G474: integrated charger firmware v0.1.0, combining STEP07-FI04 protocol logic and S5-03C-CCM converter control.
- STM32F103-A: passive CAN transceiver board, MCU held in reset.
- STM32F103-B: vehicle simulator, `p3_vehicle_tc02.elf`, scenario 2, BENCH2V profile.
- Buck converter: nominal 12 V input, 2 V target, 10.1 ohm resistive load.
- PC diagnostics: G474 USART2 via ST-LINK virtual COM port.
- BENCH profile: 5 V and 8 V output disabled.

G474 ELF SHA-256 prefix: `394e9ca69f613e38`.

F103-B ELF SHA-256: `d167379cc26afca135a4ea781b1c485ab44837a2dddabedaee02fb6507de6894` (matched manifest; flash verification passed).

## Hardware test results

| Metric | Observed | Acceptance / outcome |
| --- | ---: | --- |
| Target voltage | 2000 mV | BENCH2V |
| Maximum recorded output voltage | 2006 mV | <= 2100 mV |
| Maximum recorded output current | 200 mA | <= 300 mA |
| Steady output voltage | 1993 mV | Recorded by firmware |
| Steady output current | 181 mA | Recorded by firmware |
| RUNNING observed | True | Required |
| Final protocol phase | 5 (END) | Required |
| Final converter output | OFF | Required |
| Adapter faults | 0x00000000 | No latched adapter fault |
| Automated test | PASS | 0 failed, 1 passed, 9 not run |

Voltage and current values are firmware telemetry, not independent instrument measurements. The reported wall time was 46,678.4 ms, including operator interaction and test observation; it is not the charging duration.

![TC02 hardware test result](01_TC02_Test_PASS.png)

## Observed session timeline

Time zero is the RESTART event at firmware tick 214709 ms. All times below are taken from the diagnostic event log.

| Relative time | Firmware tick (ms) | Event |
| ---: | ---: | --- |
| 0.000 s | 214709 | RESTART; protocol returns to phase 1 |
| 5.381 s | 220090 | ARM 2000 |
| 8.082 s | 222791 | Protocol enters phase 2 |
| 8.845 s | 223554 | Output enable; phase 3; converter starts |
| 8.895 s | 223604 | Converter and adapter enter RUNNING |
| 10.846 s | 225555 | Output disable; DISARM; phase 4 |
| 10.847 s | 225556 | Adapter and converter enter OFF |
| 10.848 s | 225557 | Protocol enters END (phase 5) |
| 20.724 s | 235433 | Later operator STOP (test cleanup) |

```mermaid
sequenceDiagram
    participant P as Charger Protocol
    participant A as Power Adapter
    participant C as Buck Converter
    Note over P,C: 0.000 s — RESTART
    Note over A: 5.381 s — ARM 2000
    P->>A: 8.845 s — Enable output (2 V, 500 mA limit)
    A->>C: Start converter
    Note over A,C: 8.895 s — RUNNING
    P->>A: 10.846 s — Disable output
    Note over A: DISARM
    A->>C: Stop converter
    Note over A,C: 10.847 s — OFF
    Note over P,C: 10.848 s — Protocol END
```

The logged RUNNING-to-disable interval was 1951 ms. The output-disable-to-converter-OFF interval was 1 ms, and the output-disable-to-protocol-END interval was 2 ms. These are firmware event timestamp differences at millisecond resolution, not independently measured physical shutdown latency. The log does not contain a raw BST CAN frame or a direct BST reception timestamp; vehicle initiation is identified by the flashed scenario and automated test, not independently demonstrated by a CAN trace. The later operator STOP occurred after the session had already ended.

## Final diagnostic state

| Signal | Observed |
| --- | --- |
| Protocol phase / step | 5 / 41 |
| Adapter state / armed | OFF / 0 |
| Converter mode / state | OFF (0) / 0 |
| Output enable / MOE | 0 / 0 |
| Output voltage / current | 0 mV / 0 mA |
| Converter latched / present faults | 0x00000000 / 0x00000000 |
| Break flag / comparator | 0 / 0 |
| Final CAN TEC / REC | 0 / 0 |
| Valid freeze frame | 0 |

### Startup recovery and test scope

Before the successful session, the bench logged a pre-session communication timeout and a hardware overcurrent (HW_OC, 0x08) latch during 12 V power-up. The existing diagnostic CLEAR procedure restored the idle state, and the subsequent 10-second observation showed no fault recurrence. The physical cause of the startup latch has not been established. No protection threshold or firmware was changed for this recovery. The diagnostic event log retains the pre-session events; the final zero-fault state applies to the completed TC02 session, not the entire boot history. CAN error warning/passive transitions also occurred during the reset-held handshake and recovered before RUNNING.

## Reproduction

Use the verified TC02 vehicle image and the existing three-board bench procedure in `docs/HARDWARE_HANDOVER.md`. Confirm a healthy idle state and supervise the power stage before arming. Do not bypass protection or continue if a power-stage fault recurs.

```sh
sh tools/test_hardware.sh --diag-port /dev/ttyACM0 \
    --allow-power --scenarios tc02 --execute
```

Follow the script's operator authorization, F103-B reset and ARM prompts. Only TC02 is executed by this command.

## Evidence

- [Automated hardware test report](TC02_REPORT.md)
- [Raw diagnostic log](TC02_Diagnostic_Log.txt)
- Startup recovery log before the session: `results/tc02_startup_recovery.log` (repository `results/` directory).

This demonstration validates a low-voltage firmware integration scenario, not full-scale EV charging equipment or GB/T certification.
