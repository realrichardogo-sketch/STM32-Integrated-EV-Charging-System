# STM32 Integrated EV Charging System - low-voltage firmware test bench

**STM32G474 · STM32F103 · GB/T 27930 over CAN · digital buck control · Python test automation**

One STM32G474 firmware image combines a GB/T 27930 charger protocol stack (Project 1) with a
digitally controlled buck converter (Project 2). A second MCU acts as the vehicle, and a Python
harness runs the scenarios on real hardware and collects diagnostic evidence.

> **Scope.** This is a **low-voltage charging-firmware test bench**: the converter regulates
> **2.0 V into a 10.1 ohm resistor** from a 12 V lab supply. It is **not** a production or
> certified EV charger. There is no battery, no isolation, no high voltage, and no conformance or
> safety certification. The firmware's BENCH profile enables only the 2.0 V operating point.

## Results at a glance (hardware, 23 Dec 2026)

| Scenario | What it shows | Hardware result | Evidence |
|---|---|---|---|
| TC01 normal charging (SOC stop) | CAN session -> operator ARM -> 2.0 V closed loop -> normal END | **PASS** (3 runs: 2005 / 2005 / 2000 mV steady) | [01_Normal_Charging](Results_And_Demo/01_Normal_Charging/README.md) |
| TC02 vehicle-initiated stop | Vehicle ends the session; output off, END, no fault | **PASS** (1993 mV / 181 mA) | [02_Vehicle_Stop](Results_And_Demo/02_Vehicle_Stop/README.md) |
| TC04 BCL dropout | Vehicle stops sending BCL; timeout, shutdown, freeze frame | **FAIL overall.** Original run: FAIL from a wrong test oracle; corrected oracle 22/22 PASS offline on that log. Final retest: every timeout, shutdown and diagnostic check passed online, but the steady voltage was 2075 mV (limit 1950-2050 mV) | [03_Communication_Timeout](Results_And_Demo/03_Communication_Timeout/README.md) |
| Field diagnostics | Reconstructing a fault from UART records only | Valid hardware event logs and CRC-checked freeze frames | [04_Field_Diagnostics](Results_And_Demo/04_Field_Diagnostics/README.md) |

Software: full pipeline PASS; Python tests **64/64 PASS**. Details, including every failed and
blocked hardware run, are in [TEST_SUMMARY.md](Results_And_Demo/TEST_SUMMARY.md).
Demo video: [TC01_Demo.mp4](Results_And_Demo/01_Normal_Charging/TC01_Demo.mp4).

## What was built

* **Integration of two independent projects on one MCU.**
  [Project 1](https://github.com/realrichardogo-sketch/GBT27930-dual-node-can-simulator) (GB/T 27930
  charger node) and [Project 2](https://github.com/realrichardogo-sketch/-STM32-Digital-Buck-Converter)
  (digital buck converter) are imported unchanged and hash-verified (`docs/SOURCE_SHA256SUMS*.txt`).
  The Project 2 controller and driver object code is identical to its hardware-tested build.
* **Project 3 integration layer** (`firmware/integration/`): an output adapter that validates every
  protocol command against a 2.0 V allowlist, requires operator `ARM 2000`, checks measurement
  freshness (20 ms) and turns any fault into DISARM + converter STOP + a charger stop request.
* **Real-time structure:** 10 kHz control loop in the ADC interrupt running from CCM RAM;
  protocol, adapter and diagnostics in the foreground loop; FDCAN at 250 kbit/s; watchdog.
* **Field diagnostics:** UART commands (STATUS, FAULT, EVENTS, FREEZE, ADC, CLEAR), a 64-entry
  event ring and a CRC-protected freeze frame captured at the first fault.
* **Vehicle emulator** (`firmware/f103b/`): eight scenario images on an STM32F103 built from the
  Project 1 vehicle node.
* **Test automation** (`pc/`, `tools/`): host unit tests, software-in-the-loop with a simulated
  converter, static firmware inspection, and an operator-supervised hardware runner with explicit
  power authorization and automatic STOP/DISARM cleanup.

## Engineering debugging (found on hardware, fixed, regression-tested)

| Issue | Root cause | Fix |
|---|---|---|
| RESTART left the charger silent (HW3-P2 FAIL) | Restarting the Project 1 session reset `connected`, so the charger stayed IDLE and sent no CHM | Reconnect after an accepted RESTART, as at boot; ARM still required ([details](docs/FINAL_IMPLEMENTATION_REPORT.md#9-addendum-2026-12-23-restart-defect-found-on-hardware-hw3-p2)) |
| TC01 tripped MEAS_STALE while running | The main loop read its tick before copying an ISR sample stamped one tick later, so the unsigned age wrapped to 0xFFFFFFFF | Read the application tick after the snapshot; 20 ms limit unchanged ([details](docs/FINAL_IMPLEMENTATION_REPORT.md#10-addendum-2026-12-23-tc01-p3_flt_meas_stale-timestamp-race-found-on-hardware)) |
| TC04 failed on "phase 7 (want 6)" | Test-oracle defect: TIMEOUT (6) lasts only 1 s before EXIT (7) | Oracle now checks the complete 3 -> 6 -> 7 path, CEM content, shutdown, freeze frame and final state ([details](docs/FINAL_IMPLEMENTATION_REPORT.md#11-addendum-2026-12-23-hw3-tc04-acceptance-oracle-defect-pc-side)) |
| TC04 retest crashed on `out_en=` | The firmware caps diagnostic lines at 240 characters; growing counters cut the last field | PC validates every field, retries, and reports BLOCKED instead of guessing; STOP/DISARM confirmed ([details](docs/FINAL_IMPLEMENTATION_REPORT.md#12-addendum-2026-12-23-diagnostic-response-validation-pc-side-tc04-re-test-crash)) |

Historical FAIL reports are kept unchanged in `results/`.

## Architecture and hardware

```mermaid
flowchart LR
    PC["PC: Python runner + operator"] <-->|"USART2 (ST-LINK VCP)"| G
    subgraph G["STM32G474RE - one firmware image"]
        P1["Project 1<br/>GB/T 27930 charger"] -->|"2.0 V request,<br/>500 mA limit"| P3["Project 3<br/>adapter, ARM gate,<br/>diagnostics, event log"]
        P3 -->|"START / STOP"| P2["Project 2<br/>10 kHz buck control<br/>+ protections"]
        P2 -->|"measurements, faults"| P3
    end
    G <-->|"CAN 250 kbit/s via F103-A transceiver<br/>(F103-A MCU held in reset)"| V["F103-B<br/>vehicle emulator"]
    P2 -->|"PA8 PWM -> J3.1"| B["Buck PCB"]
    B -->|"VSENSE, VINSENSE, ISENSE"| P2
    S["12 V lab supply"] --> B
    B --> L["10.1 ohm resistor<br/>(~0.2 A at 2.0 V)"]
```

The 500 mA is the current limit the vehicle requests; the measured output current is about 0.2 A.
Verified wiring tables (CAN nets, J3 pin directions, termination, load) and their sources are in
[docs/BENCH_TOPOLOGY.md](docs/BENCH_TOPOLOGY.md). A photo of the CAN/control wiring is in
[Results_And_Demo/03_Bench_Photo.jpg](Results_And_Demo/03_Bench_Photo.jpg).

## Build and test (software only, no hardware needed)

Requirements: Linux, `arm-none-eabi-gcc` 10.3, CMake >= 3.21, Ninja, gcc, Python 3.10
(`pyserial` only for hardware tests).

```sh
sh tools/run_all.sh     # build -> host tests -> SIL -> static inspection -> report
```

This builds the G474 image and the eight F103-B images, checks that the imported Project 2 image
rebuilds byte-identically, runs all unit, host-integration, SIL and Python tests, and writes
`results/run_<timestamp>/REPORT.md`. Expected: `run_all: PASS`. Details:
[docs/BUILD_AND_TEST.md](docs/BUILD_AND_TEST.md). Hardware scripts (`tools/test_hardware.sh`,
`tools/flash*.sh`) are dry runs unless given `--execute` and need an operator at the bench; see
[docs/HARDWARE_HANDOVER.md](docs/HARDWARE_HANDOVER.md).

Firmware under test: `P3-INTEGRATED fw=0.1.0 p1=STEP07-FI04 p2=S5-03C-CCM profile=BENCH`,
ELF SHA-256 `394e9ca69f613e381898a5aee581595af023a89f97083ea1e2ab0b61e0b02109`
(`results/firmware/`).

## Known limitations

* **Intermittent HW_OC** (hardware over-current latch) at power-up / idle; physical root cause
  unresolved. Protections refuse ARM until an operator CLEAR. Not released for unattended use.
* **TC04 has no overall hardware PASS:** the final retest's steady voltage was 2075 mV against a
  1950-2050 mV window. The threshold was not relaxed.
* **Diagnostic lines are truncated at 240 characters** in firmware; the PC detects it and reports
  BLOCKED, but the firmware limit remains.
* Powered scenarios run on hardware: TC01, TC02, TC04 (plus the unpowered HW3-P1/HW3-P2 checks);
  TC03, TC05 and TC06 were verified in SIL only.
  Event timestamps have 1 ms resolution and are not oscilloscope measurements.
* Full list: [docs/KNOWN_LIMITATIONS.md](docs/KNOWN_LIMITATIONS.md).

## Repository map

| Path | Content |
|---|---|
| `firmware/integration/` | Project 3 G474 code (start-up, adapter, application, diagnostics, event log) |
| `firmware/f103b/` | F103-B vehicle emulator (scenario images) |
| `firmware/p1/`, `firmware/p2/` | Imported Project 1 / Project 2 sources incl. ST HAL/CMSIS (unchanged, hash-recorded) |
| `tests/` | P3 unit tests, C SIL rig, Project 1 regression suite, Project 2 reference image |
| `pc/` | Python vehicle simulator, diagnostics client, SIL scenarios, hardware runner, TC04 oracle |
| `tools/`, `scripts/` | build, test, inspection, report, flash and hardware scripts |
| `docs/` | architecture, topology, build/test, hardware handover, limitations, implementation report |
| `results/` | firmware artifacts, every hardware run (`hw_*`), raw diagnostic logs, evidence archives, final software run |
| `Results_And_Demo/` | presentation: four demos, test summary, video, photo |
| `Demo_and_Results/` | original presentation evidence (unchanged; used by a regression test) |

Third-party code: see [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md). Licence for the project's
own code: not yet chosen (all rights reserved until a LICENSE file is added).
