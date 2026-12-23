# Project 3 test report

Generated 2026-12-23T12:11:02 - run `results/hw_20261223_121008`

**Evidence classes are separate. A SIL result is not a hardware result; a successful build is not hardware validation. Hardware rows marked NOT RUN were not executed.**

## Firmware

- identity: `P3-INTEGRATED fw=0.1.0 p1=STEP07-FI04 p2=S5-03C-CCM profile=BENCH 5V=0 8V=0`
- ELF SHA-256 `beba3cfd4906b812cefd958016906d290c6ca1297959798f006c05730fbeec10`
- HEX SHA-256 `03c4a74c412346c87e321a48a608f2861dc4e4c6962f69cac9641206273917e3`
- BIN SHA-256 `fa818c101400b30331b2d4eff1412fafbfba169a87a0c527fae6a5dc2d7bdd5f` (55140 B)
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
| HW3-TC01 | TC01 normal 2 V session (SOC stop) | **FAIL** | adapter faults 0x00000010 |  |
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
- firmware: P3-INTEGRATED fw=0.1.0 p1=STEP07-FI04 p2=S5-03C-CCM profile=BENCH 5V=0 8V=0 sha256(elf)=beba3cfd4906b812
- preconditions: docs/HARDWARE_HANDOVER.md three-board bench
- input: -
- expected: see docs
- observed: 
- status: **NOT RUN** - not selected (--scenarios)
- timing: wall 0.0 ms, simulated 0 ms
- evidence: 

### HW3-P2 - Unarmed session with the F103 B tc01 vehicle (no output)

- category: hw_comm; environment: G474 p3_fw + F103 A (passive, reset) + F103 B p3_vehicle image; PC on G474 USART2 only
- firmware: P3-INTEGRATED fw=0.1.0 p1=STEP07-FI04 p2=S5-03C-CCM profile=BENCH 5V=0 8V=0 sha256(elf)=beba3cfd4906b812
- preconditions: docs/HARDWARE_HANDOVER.md three-board bench
- input: -
- expected: see docs
- observed: 
- status: **NOT RUN** - not selected (--scenarios)
- timing: wall 0.0 ms, simulated 0 ms
- evidence: 

### HW3-TC01 - TC01 normal 2 V session (SOC stop)

- category: hw_power; environment: G474 p3_fw + F103 A (passive, reset) + F103 B p3_vehicle image; PC on G474 USART2 only
- firmware: P3-INTEGRATED fw=0.1.0 p1=STEP07-FI04 p2=S5-03C-CCM profile=BENCH 5V=0 8V=0 sha256(elf)=beba3cfd4906b812
- preconditions: docs/HARDWARE_HANDOVER.md three-board bench
- input: -
- expected: see docs
- observed: operator ARM 2000 accepted; vout max 2008 mV <= 2100; iout max 197 mA <= 300; RUNNING seen True (expected True); steady vout 2008 mV, iout 192 mA; P1 phase 5 (want 5); output off at the end
- status: **FAIL** - adapter faults 0x00000010
- timing: wall 42649.9 ms, simulated 0 ms
- evidence: 

### HW3-TC02 - TC02 vehicle-initiated stop

- category: hw_power; environment: G474 p3_fw + F103 A (passive, reset) + F103 B p3_vehicle image; PC on G474 USART2 only
- firmware: P3-INTEGRATED fw=0.1.0 p1=STEP07-FI04 p2=S5-03C-CCM profile=BENCH 5V=0 8V=0 sha256(elf)=beba3cfd4906b812
- preconditions: docs/HARDWARE_HANDOVER.md three-board bench
- input: -
- expected: see docs
- observed: 
- status: **NOT RUN** - not selected (--scenarios)
- timing: wall 0.0 ms, simulated 0 ms
- evidence: 

### HW3-TC03 - TC03 charger-initiated stop (UART STOP)

- category: hw_power; environment: G474 p3_fw + F103 A (passive, reset) + F103 B p3_vehicle image; PC on G474 USART2 only
- firmware: P3-INTEGRATED fw=0.1.0 p1=STEP07-FI04 p2=S5-03C-CCM profile=BENCH 5V=0 8V=0 sha256(elf)=beba3cfd4906b812
- preconditions: docs/HARDWARE_HANDOVER.md three-board bench
- input: -
- expected: see docs
- observed: 
- status: **NOT RUN** - not selected (--scenarios)
- timing: wall 0.0 ms, simulated 0 ms
- evidence: 

### HW3-TC04 - TC04 BCL dropout

- category: hw_power; environment: G474 p3_fw + F103 A (passive, reset) + F103 B p3_vehicle image; PC on G474 USART2 only
- firmware: P3-INTEGRATED fw=0.1.0 p1=STEP07-FI04 p2=S5-03C-CCM profile=BENCH 5V=0 8V=0 sha256(elf)=beba3cfd4906b812
- preconditions: docs/HARDWARE_HANDOVER.md three-board bench
- input: -
- expected: see docs
- observed: 
- status: **NOT RUN** - not selected (--scenarios)
- timing: wall 0.0 ms, simulated 0 ms
- evidence: 

### HW3-TC05A - TC05a unsupported 5 V demand

- category: hw_power; environment: G474 p3_fw + F103 A (passive, reset) + F103 B p3_vehicle image; PC on G474 USART2 only
- firmware: P3-INTEGRATED fw=0.1.0 p1=STEP07-FI04 p2=S5-03C-CCM profile=BENCH 5V=0 8V=0 sha256(elf)=beba3cfd4906b812
- preconditions: docs/HARDWARE_HANDOVER.md three-board bench
- input: -
- expected: see docs
- observed: 
- status: **NOT RUN** - not selected (--scenarios)
- timing: wall 0.0 ms, simulated 0 ms
- evidence: 

### HW3-TC05B - TC05b unsupported 200 mA demand

- category: hw_power; environment: G474 p3_fw + F103 A (passive, reset) + F103 B p3_vehicle image; PC on G474 USART2 only
- firmware: P3-INTEGRATED fw=0.1.0 p1=STEP07-FI04 p2=S5-03C-CCM profile=BENCH 5V=0 8V=0 sha256(elf)=beba3cfd4906b812
- preconditions: docs/HARDWARE_HANDOVER.md three-board bench
- input: -
- expected: see docs
- observed: 
- status: **NOT RUN** - not selected (--scenarios)
- timing: wall 0.0 ms, simulated 0 ms
- evidence: 

### HW3-TC05C - TC05c unsupported CC mode

- category: hw_power; environment: G474 p3_fw + F103 A (passive, reset) + F103 B p3_vehicle image; PC on G474 USART2 only
- firmware: P3-INTEGRATED fw=0.1.0 p1=STEP07-FI04 p2=S5-03C-CCM profile=BENCH 5V=0 8V=0 sha256(elf)=beba3cfd4906b812
- preconditions: docs/HARDWARE_HANDOVER.md three-board bench
- input: -
- expected: see docs
- observed: 
- status: **NOT RUN** - not selected (--scenarios)
- timing: wall 0.0 ms, simulated 0 ms
- evidence: 

### HW3-TC06 - TC06 demand change 2 V -> 5 V (default profile: refused)

- category: hw_power; environment: G474 p3_fw + F103 A (passive, reset) + F103 B p3_vehicle image; PC on G474 USART2 only
- firmware: P3-INTEGRATED fw=0.1.0 p1=STEP07-FI04 p2=S5-03C-CCM profile=BENCH 5V=0 8V=0 sha256(elf)=beba3cfd4906b812
- preconditions: docs/HARDWARE_HANDOVER.md three-board bench
- input: -
- expected: see docs
- observed: 
- status: **NOT RUN** - not selected (--scenarios)
- timing: wall 0.0 ms, simulated 0 ms
- evidence: 

