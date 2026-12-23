# Project 3 test report

Generated 2026-12-23T12:52:45 - run `results/hw_20261223_125208`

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
| Physical converter tests | 1 | 0 | 0 | 0 | 7 |

## Hardware communication tests

| ID | Name | Status | Observed / reason | Evidence |
|---|---|---|---|---|
| HW3-P1 | G474 passive diagnostics (three-board bench) | **NOT RUN** | not selected (--scenarios) |  |
| HW3-P2 | Unarmed session with the F103 B tc01 vehicle (no output) | **NOT RUN** | not selected (--scenarios) |  |

## Physical converter tests

| ID | Name | Status | Observed / reason | Evidence |
|---|---|---|---|---|
| HW3-TC01 | TC01 normal 2 V session (SOC stop) | **PASS** | operator ARM 2000 accepted; vout max 2035 mV <= 2100; iout max 199 mA <= 300; RUNNING seen True (expected True); steady vout 2005 mV, iout 191 mA; P1 phase 5 (want 5); output off at the end; adapter faults 0x00000000 |  |
| HW3-TC02 | TC02 vehicle-initiated stop | **NOT RUN** | not selected (--scenarios) |  |
| HW3-TC03 | TC03 charger-initiated stop (UART STOP) | **NOT RUN** | not selected (--scenarios) |  |
| HW3-TC04 | TC04 BCL dropout | **NOT RUN** | not selected (--scenarios) |  |
| HW3-TC05A | TC05a unsupported 5 V demand | **NOT RUN** | not selected (--scenarios) |  |
| HW3-TC05B | TC05b unsupported 200 mA demand | **NOT RUN** | not selected (--scenarios) |  |
| HW3-TC05C | TC05c unsupported CC mode | **NOT RUN** | not selected (--scenarios) |  |
| HW3-TC06 | TC06 demand change 2 V -> 5 V (default profile: refused) | **NOT RUN** | not selected (--scenarios) |  |

## System test details

### HW3-P1 - G474 passive diagnostics (three-board bench)

- category: hw_comm; environment: G474 p3_fw + F103 A (passive, reset) + F103 B p3_vehicle image; PC on G474 USART2 only
- firmware: P3-INTEGRATED fw=0.1.0 p1=STEP07-FI04 p2=S5-03C-CCM profile=BENCH 5V=0 8V=0 sha256(elf)=394e9ca69f613e38
- preconditions: docs/HARDWARE_HANDOVER.md three-board bench
- input: -
- expected: see docs
- observed: 
- status: **NOT RUN** - not selected (--scenarios)
- timing: wall 0.0 ms, simulated 0 ms
- evidence: 

### HW3-P2 - Unarmed session with the F103 B tc01 vehicle (no output)

- category: hw_comm; environment: G474 p3_fw + F103 A (passive, reset) + F103 B p3_vehicle image; PC on G474 USART2 only
- firmware: P3-INTEGRATED fw=0.1.0 p1=STEP07-FI04 p2=S5-03C-CCM profile=BENCH 5V=0 8V=0 sha256(elf)=394e9ca69f613e38
- preconditions: docs/HARDWARE_HANDOVER.md three-board bench
- input: -
- expected: see docs
- observed: 
- status: **NOT RUN** - not selected (--scenarios)
- timing: wall 0.0 ms, simulated 0 ms
- evidence: 

### HW3-TC01 - TC01 normal 2 V session (SOC stop)

- category: hw_power; environment: G474 p3_fw + F103 A (passive, reset) + F103 B p3_vehicle image; PC on G474 USART2 only
- firmware: P3-INTEGRATED fw=0.1.0 p1=STEP07-FI04 p2=S5-03C-CCM profile=BENCH 5V=0 8V=0 sha256(elf)=394e9ca69f613e38
- preconditions: docs/HARDWARE_HANDOVER.md three-board bench
- input: -
- expected: see docs
- observed: operator ARM 2000 accepted; vout max 2035 mV <= 2100; iout max 199 mA <= 300; RUNNING seen True (expected True); steady vout 2005 mV, iout 191 mA; P1 phase 5 (want 5); output off at the end; adapter faults 0x00000000
- status: **PASS**
- timing: wall 30639.0 ms, simulated 0 ms
- evidence: 

### HW3-TC02 - TC02 vehicle-initiated stop

- category: hw_power; environment: G474 p3_fw + F103 A (passive, reset) + F103 B p3_vehicle image; PC on G474 USART2 only
- firmware: P3-INTEGRATED fw=0.1.0 p1=STEP07-FI04 p2=S5-03C-CCM profile=BENCH 5V=0 8V=0 sha256(elf)=394e9ca69f613e38
- preconditions: docs/HARDWARE_HANDOVER.md three-board bench
- input: -
- expected: see docs
- observed: 
- status: **NOT RUN** - not selected (--scenarios)
- timing: wall 0.0 ms, simulated 0 ms
- evidence: 

### HW3-TC03 - TC03 charger-initiated stop (UART STOP)

- category: hw_power; environment: G474 p3_fw + F103 A (passive, reset) + F103 B p3_vehicle image; PC on G474 USART2 only
- firmware: P3-INTEGRATED fw=0.1.0 p1=STEP07-FI04 p2=S5-03C-CCM profile=BENCH 5V=0 8V=0 sha256(elf)=394e9ca69f613e38
- preconditions: docs/HARDWARE_HANDOVER.md three-board bench
- input: -
- expected: see docs
- observed: 
- status: **NOT RUN** - not selected (--scenarios)
- timing: wall 0.0 ms, simulated 0 ms
- evidence: 

### HW3-TC04 - TC04 BCL dropout

- category: hw_power; environment: G474 p3_fw + F103 A (passive, reset) + F103 B p3_vehicle image; PC on G474 USART2 only
- firmware: P3-INTEGRATED fw=0.1.0 p1=STEP07-FI04 p2=S5-03C-CCM profile=BENCH 5V=0 8V=0 sha256(elf)=394e9ca69f613e38
- preconditions: docs/HARDWARE_HANDOVER.md three-board bench
- input: -
- expected: see docs
- observed: 
- status: **NOT RUN** - not selected (--scenarios)
- timing: wall 0.0 ms, simulated 0 ms
- evidence: 

### HW3-TC05A - TC05a unsupported 5 V demand

- category: hw_power; environment: G474 p3_fw + F103 A (passive, reset) + F103 B p3_vehicle image; PC on G474 USART2 only
- firmware: P3-INTEGRATED fw=0.1.0 p1=STEP07-FI04 p2=S5-03C-CCM profile=BENCH 5V=0 8V=0 sha256(elf)=394e9ca69f613e38
- preconditions: docs/HARDWARE_HANDOVER.md three-board bench
- input: -
- expected: see docs
- observed: 
- status: **NOT RUN** - not selected (--scenarios)
- timing: wall 0.0 ms, simulated 0 ms
- evidence: 

### HW3-TC05B - TC05b unsupported 200 mA demand

- category: hw_power; environment: G474 p3_fw + F103 A (passive, reset) + F103 B p3_vehicle image; PC on G474 USART2 only
- firmware: P3-INTEGRATED fw=0.1.0 p1=STEP07-FI04 p2=S5-03C-CCM profile=BENCH 5V=0 8V=0 sha256(elf)=394e9ca69f613e38
- preconditions: docs/HARDWARE_HANDOVER.md three-board bench
- input: -
- expected: see docs
- observed: 
- status: **NOT RUN** - not selected (--scenarios)
- timing: wall 0.0 ms, simulated 0 ms
- evidence: 

### HW3-TC05C - TC05c unsupported CC mode

- category: hw_power; environment: G474 p3_fw + F103 A (passive, reset) + F103 B p3_vehicle image; PC on G474 USART2 only
- firmware: P3-INTEGRATED fw=0.1.0 p1=STEP07-FI04 p2=S5-03C-CCM profile=BENCH 5V=0 8V=0 sha256(elf)=394e9ca69f613e38
- preconditions: docs/HARDWARE_HANDOVER.md three-board bench
- input: -
- expected: see docs
- observed: 
- status: **NOT RUN** - not selected (--scenarios)
- timing: wall 0.0 ms, simulated 0 ms
- evidence: 

### HW3-TC06 - TC06 demand change 2 V -> 5 V (default profile: refused)

- category: hw_power; environment: G474 p3_fw + F103 A (passive, reset) + F103 B p3_vehicle image; PC on G474 USART2 only
- firmware: P3-INTEGRATED fw=0.1.0 p1=STEP07-FI04 p2=S5-03C-CCM profile=BENCH 5V=0 8V=0 sha256(elf)=394e9ca69f613e38
- preconditions: docs/HARDWARE_HANDOVER.md three-board bench
- input: -
- expected: see docs
- observed: 
- status: **NOT RUN** - not selected (--scenarios)
- timing: wall 0.0 ms, simulated 0 ms
- evidence: 

