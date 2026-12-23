# STM32 Integrated EV Charging System

A low-voltage EV charging firmware test bench integrating GB/T 27930 communication, real-time
digital power control, fault management and automated system validation.

![Embedded C](https://img.shields.io/badge/Embedded_C-555555?style=flat-square)
![STM32G474](https://img.shields.io/badge/STM32G474-03234B?style=flat-square)
![CAN 2.0B](https://img.shields.io/badge/CAN_2.0B-555555?style=flat-square)
![GB/T 27930](https://img.shields.io/badge/GB%2FT_27930-555555?style=flat-square)
![Python](https://img.shields.io/badge/Python-3776AB?style=flat-square)
![SIL testing](https://img.shields.io/badge/SIL_testing-555555?style=flat-square)

**[Hardware demo](#hardware-demonstration)** ·
**[Architecture](#system-architecture)** ·
**[Test results](#verification-and-test-results)** ·
**[Fault diagnostics](#fault-injection-and-field-diagnostics)** ·
**[Source code](#source-code-navigation)**

> **Scope.** A 12 V laboratory supply feeds a buck converter that regulates **2.0 V into a
> 10.1 Ω resistor**. This is a low-voltage engineering demonstrator for charging firmware, not a
> production EV charger. There is no battery, no isolation and no high voltage, and no conformance
> or safety certification is claimed.

## Hardware demonstration

<p align="center">
  <img src="Results_And_Demo/03_Bench_Photo.jpg" width="760"
       alt="Bench: NUCLEO-G474RE and two STM32F103 boards with CAN and signal wiring">
  <br>
  <sub>NUCLEO-G474RE (charger firmware) and the two STM32F103 boards with their CAN wiring.
  The buck PCB, load, supply and multimeter are outside this photo.</sub>
</p>

<p align="center">
  <a href="Results_And_Demo/01_Normal_Charging/TC01_Demo.mp4"><b>▶ Watch the 18-second hardware demonstration</b></a>
  <sub>(MP4, 1.9 MB, recorded during TC01 run <code>hw_20261223_125337</code>)</sub>
</p>

The recorded TC01 session follows the order in the firmware event log:

**Operator ARM → CAN handshake → BCL charging request → command validation and converter start →
closed-loop 2.0 V regulation → vehicle stop at the SOC target → output off, session END**

The automated runner reported this run as PASS with a steady 2000 mV / 211 mA (firmware
telemetry). Full report: [TC01_Demo_REPORT.md](Results_And_Demo/01_Normal_Charging/TC01_Demo_REPORT.md).

## Key engineering results

| Item | Value | Type |
|---|---|---|
| Charger MCU / vehicle emulator MCU | STM32G474RET6 / STM32F103ZET6 | configured |
| CPU clock (G474) | 170 MHz | configured |
| CAN | 250 kbit/s, 29-bit identifiers (CAN 2.0B) | configured |
| Control loop | 10 kHz in the ADC interrupt, 100 µs period | configured |
| Control ISR execution, maximum observed | 2574 cycles ≈ 15.1 µs (budget 3060 cycles) | measured (cycle counter); not a proven WCET |
| Power stage | 12 V in, 2.0 V regulated out, 10.1 Ω load (≈ 0.2 A) | configured / calculated |
| TC01 steady output, three hardware runs | 2005 / 2005 / 2000 mV | measured (firmware ADC telemetry) |
| Diagnostics | 64-entry event log, CRC32-protected first-fault freeze frame | implemented |
| Python unit tests | 64 / 64 pass | software test result |

## System architecture

```mermaid
flowchart TB
    PC["PC host<br/>Python test runner + diagnostics"]
    subgraph G474["STM32G474RE · integrated charger firmware"]
        direction TB
        P1["Protocol layer<br/>GB/T 27930 charger · Project 1"]
        AD["Output adapter<br/>validation · ARM gate · freshness · Project 3"]
        CTRL["10 kHz control ISR<br/>PI voltage loop + protections · Project 2"]
        DIAG["Diagnostics<br/>event log · freeze frame · Project 3"]
        P1 -->|"output command"| AD
        AD -->|"start / stop"| CTRL
        CTRL -->|"measurements, faults"| AD
        AD --> DIAG
    end
    PC <-->|"UART 115200"| DIAG
    FA["STM32F103-A<br/>CAN transceiver only<br/>MCU held in reset"]
    FB["STM32F103-B<br/>vehicle emulator"]
    P1 <-->|"FDCAN 250 kbit/s"| FA
    FA <-->|"CAN bus"| FB
    CTRL -->|"PA8 PWM"| BUCK["Buck converter PCB"]
    BUCK -->|"VOUT · VIN · IOUT to ADC"| CTRL
    SUP["12 V lab supply"] --> BUCK
    BUCK --> LOAD["10.1 Ω resistor"]
```

One STM32G474 image contains five layers:

- **Protocol layer** — the Project 1 GB/T 27930 charger node: handshake, parameter exchange,
  charging messages and protocol timeouts.
- **Output adapter** — new in Project 3. It checks every charging command against a 2.0 V-only
  allowlist, requires an operator `ARM 2000`, rejects stale measurements (older than 20 ms) and
  turns any fault into DISARM, converter stop and a protocol stop request.
- **Real-time control** — the Project 2 PI voltage loop. A COMP1 comparator trips the PWM in
  hardware at 1.5 A, independently of the CPU.
- **Protection and fault management** — hardware trip, software over-current, input
  under-voltage, run-time limit and the adapter's supervision.
- **Diagnostics** — UART commands (STATUS, FAULT, EVENTS, FREEZE, ADC, CLEAR), the event ring and
  the freeze frame.

**Why the split.** TIM1 triggers the ADC conversion at 10 kHz, so the control interrupt runs at a
fixed phase with fresh samples. It has the highest priority and executes from CCM RAM to keep its
timing deterministic. Protocol messages, the adapter and diagnostics work on millisecond time
scales, so they run in the foreground loop. Data crosses between the two through a request slot
and a sequence-locked telemetry snapshot. Verified wiring and pin directions are in
[docs/BENCH_TOPOLOGY.md](docs/BENCH_TOPOLOGY.md).

## Charging session

<p align="center">
  <img src="Results_And_Demo/01_Normal_Charging/02_Charging_Sequence.png" width="440"
       alt="TC01 session timeline reconstructed from the firmware event log">
  <br>
  <sub>TC01 timeline reconstructed from the firmware event log of the first passing run (1 ms resolution).</sub>
</p>

The vehicle requests 2.0 V in constant-voltage mode with a 500 mA current limit (BCL message).
The protocol layer decodes the request, and the adapter re-validates it against the allowlist.
The converter starts only because the operator armed it beforehand.

The converter reached RUNNING 50 ms after the start command. The PI loop then regulates the
output voltage from ADC feedback while the adapter supervises current, voltage and measurement
age. When the vehicle reports its SOC target, the protocol stops, the adapter disables the
output, and the session ends in END with no latched fault.

**500 mA vs about 200 mA.** The 500 mA is the current *limit* in the vehicle's request. The
firmware regulates voltage only, so the current is set by the load: 2.0 V / 10.1 Ω ≈ 0.2 A
(measured 181–211 mA). There is no constant-current regulation.

Evidence: [TC01 demo and reports](Results_And_Demo/01_Normal_Charging/README.md).

## Fault injection and field diagnostics

In TC04 the vehicle emulator stops sending BCL during charging while the CAN bus stays healthy.
This is an application-layer fault that the charger must detect on its own.

```mermaid
flowchart LR
    A["BCL dropout"] --> B["Protocol timeout<br/>no BCL for 1 s"]
    B --> C["Output disabled<br/>DISARM"]
    C --> D["Converter OFF"]
    B --> E["Event log +<br/>freeze frame"]
    E --> F["UART read-out<br/>CRC check, analysis"]
```

In the final hardware retest:

- The protocol timeout fired 2948 ms after the converter reached RUNNING. This is consistent with
  approximately 2 s of charging followed by the 1 s BCL timeout.
- The same logged millisecond shows the output command disabled, DISARM, converter OFF, a
  `COMM_TIMEOUT` event (its CEM payload decodes as a BCL timeout only) and a freeze-frame capture.
  This is firmware log resolution, **not a measured physical shutdown time**.
- The protocol held TIMEOUT for 1000 ms and then moved to EXIT.
- The freeze frame preserved the operating point just before shutdown (2029 mV, 187 mA, 19.34 %
  duty, MOE=1). Its CRC verified after read-out, with the 12 V supply off and the G474 still powered.

| TC04 evidence | Result |
|---|---|
| Original hardware run | **FAIL** — the old test oracle expected phase 6 (TIMEOUT) at the end; the correct end state is 7 (EXIT) |
| Corrected oracle, re-evaluated offline on that run's saved log | 22 / 22 checks pass (offline evaluation, not a new hardware run) |
| Final hardware retest | Every timeout, shutdown and diagnostic check passed online |
| **Overall TC04 hardware verdict** | **FAIL** — the last RUNNING sample was 2075 mV, outside the 1950–2050 mV window; the threshold was not relaxed |

Evidence: [communication timeout](Results_And_Demo/03_Communication_Timeout/README.md) ·
[field diagnostics](Results_And_Demo/04_Field_Diagnostics/README.md).

## Engineering challenges

Each issue was identified during hardware testing, investigated, and addressed through a firmware fix or a test-side mitigation, with regression coverage.

| Problem | Root cause | Engineering resolution |
|---|---|---|
| After `RESTART` the charger stayed silent (no CHM) | Restarting the Project 1 session cleared its "connected" state, leaving the node in IDLE | Reconnect after an accepted restart, exactly as at boot; ARM is still required |
| `MEAS_STALE` fault while running normally | The loop read its tick before copying an ISR sample stamped one tick later, so the unsigned age wrapped to 0xFFFFFFFF | Read the tick after the snapshot; the 20 ms limit is unchanged; a static check guards the ordering |
| TC04 failed on "phase 7 (want 6)" | TIMEOUT (6) lasts only 1 s before EXIT (7); the test oracle sampled the end state | The oracle now checks the full 3 → 6 → 7 path, CEM content, shutdown timing, freeze frame and final state |
| Hardware test crashed on `out_en=` | Firmware diagnostic lines are capped at 240 characters; growing counters cut the last field | **PC side:** every field is validated, with bounded retries, BLOCKED reporting and confirmed STOP/DISARM. **Firmware:** the 240-character limit remains |

Details: [implementation report](docs/FINAL_IMPLEMENTATION_REPORT.md), sections 9–12.

## Verification and test results

| Layer | What it covers |
|---|---|
| Unit tests | Adapter rules, encoding boundaries, faults, event log and freeze frame (C); oracle and parser logic (Python, 64 / 64) |
| Host integration | Real Project 3 application with the Project 1 charger and vehicle nodes and the Project 2 supervisor (ASan/UBSan builds) |
| Software-in-the-loop | Scenarios TC01–TC10 against a simulated converter |
| Static firmware inspection | 28 checks on the ELF: vectors, interrupt priorities, CCM placement, unchanged Project 2 object code |
| Hardware bench (HW3) | Operator-supervised runs on the three-board bench, judged by the same scripts |

| Scenario | Purpose | Hardware verdict | Evidence |
|---|---|---|---|
| TC01 normal charging | Full session, 2.0 V, SOC stop | **PASS** (3 runs; after 3 FAIL and 2 BLOCKED attempts) | [01_Normal_Charging](Results_And_Demo/01_Normal_Charging/README.md) |
| TC02 vehicle-initiated stop | Vehicle ends the session | **PASS** (1993 mV / 181 mA) | [02_Vehicle_Stop](Results_And_Demo/02_Vehicle_Stop/README.md) |
| TC04 communication timeout | BCL dropout, shutdown, freeze frame | **FAIL** (see above; one further attempt aborted on the parser defect) | [03_Communication_Timeout](Results_And_Demo/03_Communication_Timeout/README.md) |
| Field diagnostics | Fault reconstruction from TC04 records | Analysis only — not a separate powered run | [04_Field_Diagnostics](Results_And_Demo/04_Field_Diagnostics/README.md) |
| HW3-P1 / HW3-P2 | Passive diagnostics; unarmed session with no output | **PASS** (both passed after an initial failed attempt) | [TEST_SUMMARY.md](Results_And_Demo/TEST_SUMMARY.md) |
| TC03, TC05a–c, TC06 | UART stop; refused demands; demand change | **NOT RUN** on hardware (SIL PASS) | [TEST_SUMMARY.md](Results_And_Demo/TEST_SUMMARY.md) |

The run-by-run history, including every failed and blocked attempt, is in
[Results_And_Demo/TEST_SUMMARY.md](Results_And_Demo/TEST_SUMMARY.md). The original reports are
kept unchanged under [results/](results/).

## Source code navigation

| Component | Responsibility | Source |
|---|---|---|
| **Project 3 integration** | | |
| Start-up and platform | Clocks, NVIC checks, control ISR glue, main loop, watchdog | [main_p3.c](firmware/integration/main_p3.c) |
| Application | Ties protocol, adapter and diagnostics together; restart; event detection | [p3_app.c](firmware/integration/p3_app.c) |
| Output adapter | Command validation, ARM, freshness, fault → DISARM/STOP | [output_p2.c](firmware/integration/output_p2.c) |
| Diagnostics | UART command parser and response generator | [p3_diag.c](firmware/integration/p3_diag.c) |
| UART driver | Interrupt-driven USART2, whole-line transmit | [p3_uart.c](firmware/integration/p3_uart.c) |
| Event log and freeze frame | 64-entry ring, CRC32 seal | [p3_evlog.c](firmware/integration/p3_evlog.c) |
| Vehicle emulator | F103-B scenario images (TC01–TC06) | [firmware/f103b/](firmware/f103b/) |
| Hardware test runner | Operator-supervised HW3 tests, validated diagnostics | [pc/hw_f103b.py](pc/hw_f103b.py) |
| TC04 acceptance oracle | Timeout-path checks, live or offline | [pc/tc04_oracle.py](pc/tc04_oracle.py) |
| Tests | Unit, session, F103-B compatibility, SIL rig | [tests/](tests/) |
| Build and inspection | `run_all.sh`, static ELF checks, flash scripts (dry run by default) | [tools/](tools/) |
| **Imported, unchanged** | | |
| Project 1 protocol | GB/T 27930 charger state machine, transport, FDCAN port | [gbt_charger_sm.c](firmware/p1/Project1_SharedCore/protocol/gbt_charger_sm.c), [port_g474.c](firmware/p1/Project1_SharedCore/ports/stm32/g474/port_g474.c) |
| Project 2 control | Supervisor, PI controller, PWM and analog drivers | [s4_ctrl.c](firmware/p2/Stage2_STM32_Drivers/Stage2_FW/src/s4/s4_ctrl.c), [cl_ctrl.c](firmware/p2/Stage2_STM32_Drivers/Stage2_FW/src/s2_cl/cl_ctrl.c), [s22_pwm.c](firmware/p2/Stage2_STM32_Drivers/Stage2_FW/src/s2_2/s22_pwm.c) |

The imported trees are verified file by file against `docs/SOURCE_SHA256SUMS*.txt`.

## Build and reproduction

Software-only. No hardware is needed.

```sh
sh tools/run_all.sh     # build -> host tests -> SIL -> static inspection -> report
```

Requirements: Linux, `arm-none-eabi-gcc` 10.3, CMake ≥ 3.21, Ninja, gcc and Python 3.10. The
pipeline builds the G474 image and the eight F103-B images and checks that the imported Project 2
image rebuilds byte-identically. It then runs all tests and writes
`results/run_<timestamp>/REPORT.md`. See [docs/BUILD_AND_TEST.md](docs/BUILD_AND_TEST.md).

Powered tests need an operator at the bench and explicit authorization prompts. They are
documented in [docs/HARDWARE_HANDOVER.md](docs/HARDWARE_HANDOVER.md) and are not meant for
unattended operation.

## Known limitations

- **Intermittent HW_OC latch** at power-up or idle. Its physical root cause is unresolved; the
  latch refuses ARM until an operator CLEAR.
- **TC04 has no overall hardware PASS.** The final retest's steady voltage was 2075 mV against a
  1950–2050 mV window.
- **UART diagnostic lines are capped at 240 characters** in firmware. The PC detects truncation
  but the firmware limit remains.
- **2.0 V BENCH operating point only.** 5 V and 8 V are compiled out.
- **Voltage regulation only.** Current is supervised, not regulated.
- **Hardware coverage.** TC01, TC02, TC04 and the HW3-P1/P2 checks only. Event timestamps have
  1 ms resolution and are not oscilloscope measurements.
- **No production, conformance or safety certification.**

Full list: [docs/KNOWN_LIMITATIONS.md](docs/KNOWN_LIMITATIONS.md).

## Related projects

| Project | Focus |
|---|---|
| [1 — GB/T 27930 dual-node CAN simulator](https://github.com/realrichardogo-sketch/GBT27930-dual-node-can-simulator) | Protocol implementation, CAN communication, state machines, fault injection |
| [2 — STM32 digital buck converter](https://github.com/realrichardogo-sketch/-STM32-Digital-Buck-Converter) | Digital power control, hardware bring-up, real-time firmware, closed-loop regulation |
| **3 — Integrated EV charging system** (this repository) | System integration, automated verification, fault management, field diagnostics |

Third-party components (ST HAL, CMSIS) are listed with their licences in
[THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md). No licence has been chosen yet for the
project's own code.
