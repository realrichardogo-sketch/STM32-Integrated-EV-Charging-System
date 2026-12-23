# Project 3 — Integrated EV Charging Firmware Bench

**STM32G474RE · STM32F103 · GB/T 27930 · CAN · Digital Buck Control · Python Test Automation**

A low-voltage charging-system demonstrator integrating a CAN charging protocol stack (Project 1) and a digitally controlled DC/DC converter (Project 2) into a single charger controller. A separate vehicle emulator drives normal and fault-injection scenarios; a PC test harness verifies system behavior and retrieves diagnostic evidence.

This is a 2 V resistive-load engineering bench, not a full-power EV charger, a battery charging test, or a certification claim.

## 1. Results at a glance

| Demonstration | Result | Evidence |
|---|---|---|
| TC01 — Normal charging / simulated SOC stop | Hardware PASS (3 runs) | [Demo 1](01_Normal_Charging/README.md) |
| TC02 — Vehicle-initiated stop | Hardware PASS | [Demo 2](02_Vehicle_Stop/README.md) |
| TC04 — BCL dropout | Timeout and shutdown criteria passed online; overall FAIL on steady voltage | [Demo 3](03_Communication_Timeout/README.md) |
| Field diagnostics | Valid CRC-checked freeze frames and timestamped events captured | [Demo 4](04_Field_Diagnostics/README.md) |
| PC Python regression suite | 64/64 PASS (final software run `run_20261223_142037`) | [Test summary](TEST_SUMMARY.md) |

## 2. System architecture

Project 1 contributes GB/T 27930 session handling, CAN messaging and timeout detection. Project 2 contributes closed-loop converter control, ADC measurements, PWM and protection mechanisms. Project 3 adds the integration adapter, operator authorization, diagnostic interface and system-level tests.

```mermaid
flowchart LR
    PC[PC test harness / UART] <--> D[Diagnostics and operator commands]
    subgraph G474[STM32G474RE integrated firmware]
        D --> A[Integration adapter]
        P[Project 1 protocol state machine] --> A
        A --> C[Project 2 converter control]
        C --> D
        P --> D
    end
    V[F103-B vehicle emulator] <-->|250 kbit/s CAN| T[F103-A transceiver interface]
    T <--> P
    C -->|PA8 PWM to J3.1| B[Buck PCB]
    B -->|VSENSE / VINSENSE / ISENSE| C
    S[12 V supply] --> B
    B --> L[10.1 ohm resistive load]
```

The converter control executes in the 10 kHz ADC interrupt; the protocol and supervisory work execute in the foreground. The BENCH profile enables the 2 V operating point only; 5 V and 8 V are disabled. The recorded 500 mA request/limit is not the measured load current or proof of constant-current operation.

## 3. Hardware bench

| Component | Role |
|---|---|
| NUCLEO-G474RE | Integrated charger controller |
| STM32F103-A | CAN transceiver interface; MCU held in reset |
| STM32F103-B | Vehicle emulator with TC01, TC02 and TC04 scenario images |
| Buck converter PCB | Physical power stage and feedback signals |
| 12 V DC supply | Nominal input power |
| 10.1 ohm / 25 W resistor | Physical load at the converter output |
| PC / ST-LINK VCP | USART2 diagnostics and test automation |

The CAN bus runs at 250 kbit/s with approximately 60 ohms total termination measured on the unpowered bench.

**Wiring reference:** the verified CAN nets (G474 PA12 TX -> F103-A transceiver TXD, the PB9 net; transceiver RXD, the PB8 net -> G474 PA11), the Buck J3 signal directions (PA8 PWM -> J3.1; J3.2-J3.4 sense lines -> G474), termination and load are tabulated with their sources in [docs/BENCH_TOPOLOGY.md](../docs/BENCH_TOPOLOGY.md). The earlier AI-generated architecture and wiring illustrations were withdrawn because of wrong pin labels and directions.

![Bench photo: NUCLEO-G474RE and the two STM32F103 boards with CAN wiring](03_Bench_Photo.jpg)

The photo shows the NUCLEO-G474RE, the two STM32F103 development boards and their CAN/signal wiring, and the laptop; the Buck PCB, load, supply and DMM are not in frame.

## 4. Demonstration workflow

The PC harness supports operator-supervised powered tests, explicit authorization, scenario selection, diagnostic monitoring and report generation. The selected hardware scenarios demonstrate:

- Normal charging and simulated SOC termination (TC01).
- Vehicle-initiated termination (TC02).
- Application-layer BCL loss while CAN remains connected (TC04).
- Fault reconstruction from STATUS, FAULT, EVENTS, FREEZE and ADC records (reuses TC04).

The fault response was observed in two powered TC04 runs: charging entered RUNNING, a communication timeout caused the protocol to enter TIMEOUT (6), output was disabled, and EXIT (7) followed after 1000 ms. Output-disable and converter-OFF events shared the timeout millisecond timestamp. This is firmware-log resolution, not a measurement of physical shutdown latency.

## 5. Testing and debugging

The final software pipeline was reported PASS with 64/64 Python tests, including 18 TC04 oracle tests and 16 diagnostic robustness tests. The original TC04 report remains FAIL: its old oracle incorrectly expected phase 6 at the end of monitoring. A corrected oracle passed 22 checks offline on the original saved log and passed the timeout/shutdown checks on the final live retest. That retest still failed the unchanged steady-voltage criterion (2075 mV versus 1950–2050 mV).

A separate retest exposed a 240-character firmware diagnostic line limit. PC-side validation, bounded retries and explicit BLOCKED handling prevent incomplete safety data from being treated as valid. The underlying firmware length limit remains.

See [TEST_SUMMARY.md](TEST_SUMMARY.md) for run-by-run results, timing, limitations and evidence links.

## 6. Known limitations

- Intermittent HW_OC protection events during startup/idle remain unexplained. The bench is not released for unattended operation or further powered testing without investigation.
- TC04 has no overall automated hardware PASS; its final live retest exceeded the steady-voltage tolerance by 25 mV. The threshold was not relaxed.
- Firmware diagnostic lines can be truncated as counters grow. The PC mitigation detects invalid data; it does not remove the firmware limit.
- Diagnostic snapshots and event timestamps are not oscilloscope measurements. Full-power charging, certification, endurance and complete protocol conformance are outside this demonstration.

## 7. Project scope and traceability

Integrated firmware: P3-INTEGRATED v0.1.0, P1 STEP07-FI04, P2 S5-03C-CCM, BENCH profile. G474 ELF SHA-256: `394e9ca69f613e381898a5aee581595af023a89f97083ea1e2ab0b61e0b02109`.

The underlying projects are [Project 1 — GB/T 27930 dual-node CAN simulator](https://github.com/realrichardogo-sketch/GBT27930-dual-node-can-simulator) and [Project 2 — STM32 digital Buck converter](https://github.com/realrichardogo-sketch/-STM32-Digital-Buck-Converter). Original hardware FAIL records are preserved. Software-only results, saved-log evaluations and live hardware results are reported separately.
