# Demo 01 — Normal Charging (TC01)

**Hardware validation: PASS** | STM32G474 + STM32F103 | GB/T 27930 | 2 V CV bench profile

## 1. Objective

Demonstrate a complete physical charging session in which a vehicle simulator communicates with an integrated charger controller over CAN, requests a charging output, and terminates the session normally at the simulated state-of-charge (SOC) limit.

The charger combines the Project 1 communication stack with the Project 2 digital Buck converter controller. This is a low-voltage resistive-load bench demonstration, not a full-power EV charging or certification test.

## 2. Hardware Setup

| Component | Function |
|---|---|
| NUCLEO-G474RE | Integrated charger protocol, safety adapter and real-time converter control |
| STM32F103-B | TC01 vehicle simulator |
| STM32F103-A | CAN transceiver interface; MCU held in reset |
| Buck converter PCB | Physical DC/DC power stage |
| DC power supply | Nominal 12 V input |
| 10.1 Ω / 25 W resistor | Physical load |
| Digital multimeter | Independent output-voltage measurement |
| PC | UART diagnostics and automated hardware test execution |

CAN communication operates at 250 kbit/s. The BENCH firmware enables only the 2 V operating point; 5 V and 8 V operation are disabled.

## 3. Hardware Test Results

Three physical TC01 runs passed on December 23, 2026 (`hw_20261223_124005`, `hw_20261223_125208`, `hw_20261223_125337`); two are tabulated below. Earlier TC01 attempts that failed or were blocked are listed in [TEST_SUMMARY.md](../TEST_SUMMARY.md).

| Metric | First successful run | Recorded demonstration |
|---|---:|---:|
| Test run ID | `hw_20261223_124005` | `hw_20261223_125337` |
| Target voltage | 2.000 V | 2.000 V |
| Reported steady voltage | 2.005 V | 2.000 V |
| Maximum observed voltage | 2.009 V | 2.024 V |
| Reported steady current | 192 mA | 211 mA |
| Maximum observed current | 194 mA | 211 mA |
| RUNNING observed | Yes | Yes |
| Final protocol phase | END (5) | END (5) |
| Adapter fault mask | `0x00000000` | `0x00000000` |
| Final output | OFF | OFF |
| Verdict | **PASS** | **PASS** |

The voltage and current values above are firmware telemetry reported by the automated hardware tests. The observed maxima are sampled values, not oscilloscope-measured transient peaks.

### Automated Test Evidence

![TC01 automated hardware test PASS (run hw_20261223_124005)](01_TC01_Test_PASS.png)

- [First successful run — hardware test report](TC01_REPORT.md) (`hw_20261223_124005`)
- [Recorded demonstration — hardware test report](TC01_Demo_REPORT.md) (`hw_20261223_125337`; terminal view: [TC01_Demo_REPORT.png](TC01_Demo_REPORT.png))

## 4. Physical Output Demonstration

A second successful TC01 session was recorded to capture the physical converter and multimeter during operation.

Video of the recorded session: [TC01_Demo.mp4](TC01_Demo.mp4) (compressed publication copy, 18 s, 568x320, without location or camera metadata; the original recording is kept privately).

The independent multimeter reading should be taken from the recorded footage. The 2.000 V value in the results table is firmware telemetry, not a separately verified multimeter reading.

## 5. Charging Session Timeline

The following events are reconstructed from the first successful hardware session's UART diagnostic log ([TC01_Diagnostic_Log.txt](TC01_Diagnostic_Log.txt)). Time is relative to RESTART at 150804 ms.

![TC01 session timeline reconstructed from the event log](02_Charging_Sequence.png)

| Relative time | Event |
|---:|---|
| 0.000 s | RESTART — new charging session |
| 2.255 s | Operator ARM 2000 accepted |
| 4.986 s | Vehicle communication and handshake progress |
| 5.048 s | Parameter configuration phase |
| 5.811 s | BCL output demand accepted; converter startup begins |
| 5.861 s | Converter and adapter enter RUNNING |
| 7.813 s | Normal stop; output command disabled; adapter disarmed; converter OFF |
| 7.814 s | Protocol reaches END (phase 5) |

```mermaid
sequenceDiagram
    participant PC as PC / Operator
    participant EV as F103-B Vehicle
    participant FW as G474 Charger
    participant PWR as Buck Converter
    PC->>FW: RESTART
    PC->>FW: ARM 2000
    EV->>FW: CAN handshake and parameter exchange
    EV->>FW: BCL charging demand
    FW->>PWR: Enable 2 V CV output
    Note over FW,PWR: RUNNING after 50 ms
    Note over PWR: RUNNING state lasts 1.952 s
    EV->>FW: Normal SOC termination sequence
    FW->>PWR: Disable output
    Note over FW,PWR: END / OFF
```

- Output-command-to-RUNNING interval: **50 ms**.
- RUNNING-state duration: **1.952 s**.
- RESTART-to-END interval: **7.814 s**.

These are firmware event timestamps with millisecond resolution, not independently measured electrical rise or fall times. The sequence diagram summarizes the protocol flow; it is not a raw CAN frame capture.

## 6. Final Diagnostic State

The first successful session's post-test UART diagnostics show:

| Field | Result |
|---|---|
| Protocol phase / step | 5 / 41 (END) |
| Adapter state | OFF |
| Adapter faults | `0x00000000` |
| Converter latched faults | `0x00000000` |
| PWM MOE / output enable | 0 / 0 |
| Armed | 0 |
| Output voltage / current | 0 mV / 0 mA |
| CAN TEC / REC | 0 / 0 |
| Freeze frame valid | 0 |

The original diagnostic log also retains earlier startup and recovery events. An intermittent startup HW_OC was recovered using the normal CLEAR procedure before the successful session; its physical root cause has not been fully established. The cumulative UART transmit-drop counter was nonzero, so this demonstration does not claim lossless diagnostic transport.

## 7. Reproduction

Run only on the supervised 2 V bench configuration, with the TC01 vehicle firmware already installed on F103-B, the load connected, and the power-stage preflight completed. Do not proceed with a latched fault or abnormal physical output.

```bash
cd ~/projects/project3
sh tools/test_hardware.sh \
    --diag-port /dev/ttyACM0 \
    --allow-power \
    --scenarios tc01 \
    --execute
```

Follow the script's manual authorization, ARM and vehicle-reset prompts within the protocol handshake window. The test must finish with `HW3-TC01 PASS`.

## 8. Evidence and Traceability

| Evidence | Source / file |
|---|---|
| First successful hardware report | [TC01_REPORT.md](TC01_REPORT.md) (copy of `results/hw_20261223_124005/REPORT.md`) |
| Original diagnostic log | [TC01_Diagnostic_Log.txt](TC01_Diagnostic_Log.txt) (copy of `results/tc01_passed_diagnostics.log`) |
| Recorded demonstration report | [TC01_Demo_REPORT.md](TC01_Demo_REPORT.md) (copy of `results/hw_20261223_125337/REPORT.md`) |
| Firmware identity | `P3-INTEGRATED fw=0.1.0 p1=STEP07-FI04 p2=S5-03C-CCM profile=BENCH 5V=0 8V=0` |
| Firmware ELF SHA-256 | `394e9ca69f613e381898a5aee581595af023a89f97083ea1e2ab0b61e0b02109` |

## Conclusion

TC01 demonstrates physical integration of CAN-based charging communication, operator authorization, real-time digital power control, normal session termination and automated hardware validation on a low-voltage bench. Three successful hardware runs provide repeatability evidence for this scenario.
