# Project 3 test report

Generated 2026-12-23T14:30:11 - run `results/hw_20261223_142925`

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
| Physical converter tests | 0 | 1 | 0 | 0 | 7 |

## Hardware communication tests

| ID | Name | Status | Observed / reason | Evidence |
|---|---|---|---|---|
| HW3-P1 | G474 passive diagnostics (three-board bench) | **NOT RUN** | not selected (--scenarios) |  |
| HW3-P2 | Unarmed session with the F103 B tc01 vehicle (no output) | **NOT RUN** | not selected (--scenarios) |  |

## Physical converter tests

| ID | Name | Status | Observed / reason | Evidence |
|---|---|---|---|---|
| HW3-TC01 | TC01 normal 2 V session (SOC stop) | **NOT RUN** | not selected (--scenarios) |  |
| HW3-TC02 | TC02 vehicle-initiated stop | **NOT RUN** | not selected (--scenarios) |  |
| HW3-TC03 | TC03 charger-initiated stop (UART STOP) | **NOT RUN** | not selected (--scenarios) |  |
| HW3-TC04 | TC04 BCL dropout | **FAIL** | steady vout 2075 mV, iout 188 mA |  |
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
- observed: 
- status: **NOT RUN** - not selected (--scenarios)
- timing: wall 0.0 ms, simulated 0 ms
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
- observed: operator ARM 2000 accepted; vout max 2075 mV <= 2100; iout max 202 mA <= 300; RUNNING seen True (expected True); session start (accepted RESTART) in EVENTS; ARM in the session; adapter RUNNING in the session; P1 phase 3 -> 6 (TIMEOUT) once after RUNNING (1 seen); COMM_TIMEOUT at the transition (t=385011); CEM: BCL timeout only (raw fcf0c4f0); output command disabled within 20 ms of the timeout; DISARM within 20 ms of the timeout; adapter OFF within 20 ms of the timeout; converter OFF within 20 ms of the timeout; P1 phase 6 -> 7 (EXIT) after the timeout; TIMEOUT held 1000 ms (t_handle 1000 ms); no re-start / fault after the timeout ([]); no converter fault in the session; freeze trigger 3 crc_ok 1; freeze captured at the timeout (t=385011, p1_phase 6); freeze adapter faults 0x00000000; final P1 phase 7 (7 = EXIT after TIMEOUT); final out_en 0 moe 0; final adapter OFF armed 0; final adapter faults 0x00000000 converter flt 0x00000000; final vout 0 mV, iout 0 mA; output off at the end; adapter faults 0x00000000; cleanup STOP + DISARM answered OK
- status: **FAIL** - steady vout 2075 mV, iout 188 mA
- timing: wall 28918.3 ms, simulated 0 ms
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

