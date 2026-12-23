# Project 3 test report

Generated 2026-12-23T14:16:05 - run `results/hw_20261223_141530`

**Evidence classes are separate. A SIL result is not a hardware result; a successful build is not hardware validation. Hardware rows marked NOT RUN were not executed.**

## Firmware

- identity: `P3-INTEGRATED fw=0.1.0 p1=STEP07-FI04 p2=S5-03C-CCM profile=BENCH 5V=0 8V=0`
- ELF SHA-256 `394e9ca69f613e381898a5aee581595af023a89f97083ea1e2ab0b61e0b02109`
- HEX SHA-256 `868591c4dca1714832576ff06536c10bbdafeaa7808eb4d5b63815830742a19f`
- BIN SHA-256 `561f9a261f2862d988a004c544d1a5baab9f8b9dc3b863b227a8e8af8e3cdf94` (55172 B)
- toolchain: arm-none-eabi-gcc (15:10.3-2021.07-4) 10.3.1 20210621 (release)

## Summary

| Category | PASS | FAIL | SKIPPED | BLOCKED | NOT RUN |
|---|---|---|---|---|---|
| Static firmware inspection / build | 0 | 0 | 0 | 0 | 0 |
| Unit tests | 0 | 0 | 0 | 0 | 0 |
| Host integration tests | 0 | 0 | 0 | 0 | 0 |
| Software-in-the-loop (SIMULATED converter) | 0 | 0 | 0 | 0 | 0 |
| Hardware communication tests | 0 | 0 | 0 | 0 | 2 |
| Physical converter tests | 0 | 0 | 0 | 0 | 8 |

## Hardware communication tests

| ID | Name | Status | Observed / reason | Evidence |
|---|---|---|---|---|
| HW3-P1 | G474 passive diagnostics (three-board bench) | **NOT RUN** | no hardware run in this session (not authorized / not executed) | - |
| HW3-P2 | Unarmed session with the F103 B tc01 vehicle (no output) | **NOT RUN** | no hardware run in this session (not authorized / not executed) | - |

## Physical converter tests

| ID | Name | Status | Observed / reason | Evidence |
|---|---|---|---|---|
| HW3-TC01 | TC01 with the F103 B vehicle at 2.0 V | **NOT RUN** | no hardware run in this session (not authorized / not executed) | - |
| HW3-TC02 | TC02 with the F103 B vehicle at 2.0 V | **NOT RUN** | no hardware run in this session (not authorized / not executed) | - |
| HW3-TC03 | TC03 with the F103 B vehicle at 2.0 V | **NOT RUN** | no hardware run in this session (not authorized / not executed) | - |
| HW3-TC04 | TC04 with the F103 B vehicle at 2.0 V | **NOT RUN** | no hardware run in this session (not authorized / not executed) | - |
| HW3-TC05A | TC05A with the F103 B vehicle at 2.0 V | **NOT RUN** | no hardware run in this session (not authorized / not executed) | - |
| HW3-TC05B | TC05B with the F103 B vehicle at 2.0 V | **NOT RUN** | no hardware run in this session (not authorized / not executed) | - |
| HW3-TC05C | TC05C with the F103 B vehicle at 2.0 V | **NOT RUN** | no hardware run in this session (not authorized / not executed) | - |
| HW3-TC06 | TC06 with the F103 B vehicle at 2.0 V | **NOT RUN** | no hardware run in this session (not authorized / not executed) | - |

## System test details

### HW3-P1 - G474 passive diagnostics (three-board bench)

- category: hw_comm; environment: NUCLEO-G474RE + Buck Rev B (owner)
- firmware: p3_fw
- preconditions: owner-operated bench
- input: -
- expected: see docs/HARDWARE_HANDOVER.md
- observed: -
- status: **NOT RUN** - no hardware run in this session (not authorized / not executed)
- timing: wall - ms, simulated - ms
- evidence: -

### HW3-P2 - Unarmed session with the F103 B tc01 vehicle (no output)

- category: hw_comm; environment: NUCLEO-G474RE + Buck Rev B (owner)
- firmware: p3_fw
- preconditions: owner-operated bench
- input: -
- expected: see docs/HARDWARE_HANDOVER.md
- observed: -
- status: **NOT RUN** - no hardware run in this session (not authorized / not executed)
- timing: wall - ms, simulated - ms
- evidence: -

### HW3-TC01 - TC01 with the F103 B vehicle at 2.0 V

- category: hw_power; environment: NUCLEO-G474RE + Buck Rev B (owner)
- firmware: p3_fw
- preconditions: owner-operated bench
- input: -
- expected: see docs/HARDWARE_HANDOVER.md
- observed: -
- status: **NOT RUN** - no hardware run in this session (not authorized / not executed)
- timing: wall - ms, simulated - ms
- evidence: -

### HW3-TC02 - TC02 with the F103 B vehicle at 2.0 V

- category: hw_power; environment: NUCLEO-G474RE + Buck Rev B (owner)
- firmware: p3_fw
- preconditions: owner-operated bench
- input: -
- expected: see docs/HARDWARE_HANDOVER.md
- observed: -
- status: **NOT RUN** - no hardware run in this session (not authorized / not executed)
- timing: wall - ms, simulated - ms
- evidence: -

### HW3-TC03 - TC03 with the F103 B vehicle at 2.0 V

- category: hw_power; environment: NUCLEO-G474RE + Buck Rev B (owner)
- firmware: p3_fw
- preconditions: owner-operated bench
- input: -
- expected: see docs/HARDWARE_HANDOVER.md
- observed: -
- status: **NOT RUN** - no hardware run in this session (not authorized / not executed)
- timing: wall - ms, simulated - ms
- evidence: -

### HW3-TC04 - TC04 with the F103 B vehicle at 2.0 V

- category: hw_power; environment: NUCLEO-G474RE + Buck Rev B (owner)
- firmware: p3_fw
- preconditions: owner-operated bench
- input: -
- expected: see docs/HARDWARE_HANDOVER.md
- observed: -
- status: **NOT RUN** - no hardware run in this session (not authorized / not executed)
- timing: wall - ms, simulated - ms
- evidence: -

### HW3-TC05A - TC05A with the F103 B vehicle at 2.0 V

- category: hw_power; environment: NUCLEO-G474RE + Buck Rev B (owner)
- firmware: p3_fw
- preconditions: owner-operated bench
- input: -
- expected: see docs/HARDWARE_HANDOVER.md
- observed: -
- status: **NOT RUN** - no hardware run in this session (not authorized / not executed)
- timing: wall - ms, simulated - ms
- evidence: -

### HW3-TC05B - TC05B with the F103 B vehicle at 2.0 V

- category: hw_power; environment: NUCLEO-G474RE + Buck Rev B (owner)
- firmware: p3_fw
- preconditions: owner-operated bench
- input: -
- expected: see docs/HARDWARE_HANDOVER.md
- observed: -
- status: **NOT RUN** - no hardware run in this session (not authorized / not executed)
- timing: wall - ms, simulated - ms
- evidence: -

### HW3-TC05C - TC05C with the F103 B vehicle at 2.0 V

- category: hw_power; environment: NUCLEO-G474RE + Buck Rev B (owner)
- firmware: p3_fw
- preconditions: owner-operated bench
- input: -
- expected: see docs/HARDWARE_HANDOVER.md
- observed: -
- status: **NOT RUN** - no hardware run in this session (not authorized / not executed)
- timing: wall - ms, simulated - ms
- evidence: -

### HW3-TC06 - TC06 with the F103 B vehicle at 2.0 V

- category: hw_power; environment: NUCLEO-G474RE + Buck Rev B (owner)
- firmware: p3_fw
- preconditions: owner-operated bench
- input: -
- expected: see docs/HARDWARE_HANDOVER.md
- observed: -
- status: **NOT RUN** - no hardware run in this session (not authorized / not executed)
- timing: wall - ms, simulated - ms
- evidence: -

