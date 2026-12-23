# Project 3 test report

Generated 2026-12-23T11:38:29 - run `results/hw_20261223_113828`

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
| Hardware communication tests | 1 | 0 | 0 | 0 | 1 |
| Physical converter tests | 0 | 0 | 0 | 0 | 8 |

## Hardware communication tests

| ID | Name | Status | Observed / reason | Evidence |
|---|---|---|---|---|
| HW3-P1 | G474 passive diagnostics (three-board bench) | **PASS** | VERSION {'fw': '0.1.0', 'magic': '0x50334657', 'p1': 'STEP07-FI04', 'p2': 'S5-03C-CCM', 'profile': 'BENCH', 'vmask': '0x00000001', 'build': 'P3-INTEGRATED', '5V': '0', '8V': '0'}; init_err 0x00000000; out_en 0 wdg 1; NVI |  |
| HW3-P2 | Unarmed session with the F103 B tc01 vehicle (no output) | **NOT RUN** | not selected (--scenarios) |  |

## Physical converter tests

| ID | Name | Status | Observed / reason | Evidence |
|---|---|---|---|---|
| HW3-TC01 | TC01 normal 2 V session (SOC stop) | **NOT RUN** | not selected (--scenarios) |  |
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
- observed: VERSION {'fw': '0.1.0', 'magic': '0x50334657', 'p1': 'STEP07-FI04', 'p2': 'S5-03C-CCM', 'profile': 'BENCH', 'vmask': '0x00000001', 'build': 'P3-INTEGRATED', '5V': '0', '8V': '0'}; init_err 0x00000000; out_en 0 wdg 1; NVIC {'adc1_2': '0', 'systick': '4', 'fdcan1_it0': '5', 'usart2': '6', 'ok': '1'}
- status: **PASS**
- timing: wall 100.7 ms, simulated 0 ms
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
- observed: 
- status: **NOT RUN** - not selected (--scenarios)
- timing: wall 0.0 ms, simulated 0 ms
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

