# Project 3 test report

Generated 2026-12-23T11:06:29 - run `results/hw_20261223_110629`

**Evidence classes are separate. A SIL result is not a hardware result; a successful build is not hardware validation. Hardware rows marked NOT RUN were not executed.**

## Firmware

- identity: `P3-INTEGRATED fw=0.1.0 p1=STEP07-FI04 p2=S5-03C-CCM profile=BENCH 5V=0 8V=0`
- ELF SHA-256 `367321b03f994c08e8c2f6c99d97ce2c3aa3ccd9d84b0c7e756e285bf105504a`
- HEX SHA-256 `76b9cb0b6a750331ecf35f5e621ab6218c799e625d8d8d61d203e8d07d8cb007`
- BIN SHA-256 `5d70b75cdb60d687a461d6aa1a919d7ecf4af9094f1e098a87dfd3a439bbec11` (55124 B)
- toolchain: arm-none-eabi-gcc (15:10.3-2021.07-4) 10.3.1 20210621 (release)

## Summary

| Category | PASS | FAIL | SKIPPED | BLOCKED | NOT RUN |
|---|---|---|---|---|---|
| Static firmware inspection / build | 0 | 0 | 0 | 0 | 0 |
| Unit tests | 0 | 0 | 0 | 0 | 0 |
| Host integration tests | 0 | 0 | 0 | 0 | 0 |
| Software-in-the-loop (SIMULATED converter) | 0 | 0 | 0 | 0 | 0 |
| Hardware communication tests | 0 | 1 | 0 | 0 | 1 |
| Physical converter tests | 0 | 0 | 0 | 0 | 8 |

## Hardware communication tests

| ID | Name | Status | Observed / reason | Evidence |
|---|---|---|---|---|
| HW3-P1 | G474 passive diagnostics (three-board bench) | **FAIL** | init_err 0x00000020; out_en 0 wdg 0; NVIC {'adc1_2': '0', 'systick': '4', 'fdcan1_it0': '5', 'usart2': '6', 'ok': '0'} |  |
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
- firmware: P3-INTEGRATED fw=0.1.0 p1=STEP07-FI04 p2=S5-03C-CCM profile=BENCH 5V=0 8V=0 sha256(elf)=367321b03f994c08
- preconditions: docs/HARDWARE_HANDOVER.md three-board bench
- input: -
- expected: see docs
- observed: VERSION {'fw': '0.1.0', 'magic': '0x50334657', 'p1': 'STEP07-FI04', 'p2': 'S5-03C-CCM', 'profile': 'BENCH', 'vmask': '0x00000001', 'build': 'P3-INTEGRATED', '5V': '0', '8V': '0'}
- status: **FAIL** - init_err 0x00000020; out_en 0 wdg 0; NVIC {'adc1_2': '0', 'systick': '4', 'fdcan1_it0': '5', 'usart2': '6', 'ok': '0'}
- timing: wall 101.4 ms, simulated 0 ms
- evidence: 

### HW3-P2 - Unarmed session with the F103 B tc01 vehicle (no output)

- category: hw_comm; environment: G474 p3_fw + F103 A (passive, reset) + F103 B p3_vehicle image; PC on G474 USART2 only
- firmware: P3-INTEGRATED fw=0.1.0 p1=STEP07-FI04 p2=S5-03C-CCM profile=BENCH 5V=0 8V=0 sha256(elf)=367321b03f994c08
- preconditions: docs/HARDWARE_HANDOVER.md three-board bench
- input: -
- expected: see docs
- observed: 
- status: **NOT RUN** - not selected (--scenarios)
- timing: wall 0.0 ms, simulated 0 ms
- evidence: 

### HW3-TC01 - TC01 normal 2 V session (SOC stop)

- category: hw_power; environment: G474 p3_fw + F103 A (passive, reset) + F103 B p3_vehicle image; PC on G474 USART2 only
- firmware: P3-INTEGRATED fw=0.1.0 p1=STEP07-FI04 p2=S5-03C-CCM profile=BENCH 5V=0 8V=0 sha256(elf)=367321b03f994c08
- preconditions: docs/HARDWARE_HANDOVER.md three-board bench
- input: -
- expected: see docs
- observed: 
- status: **NOT RUN** - not selected (--scenarios)
- timing: wall 0.0 ms, simulated 0 ms
- evidence: 

### HW3-TC02 - TC02 vehicle-initiated stop

- category: hw_power; environment: G474 p3_fw + F103 A (passive, reset) + F103 B p3_vehicle image; PC on G474 USART2 only
- firmware: P3-INTEGRATED fw=0.1.0 p1=STEP07-FI04 p2=S5-03C-CCM profile=BENCH 5V=0 8V=0 sha256(elf)=367321b03f994c08
- preconditions: docs/HARDWARE_HANDOVER.md three-board bench
- input: -
- expected: see docs
- observed: 
- status: **NOT RUN** - not selected (--scenarios)
- timing: wall 0.0 ms, simulated 0 ms
- evidence: 

### HW3-TC03 - TC03 charger-initiated stop (UART STOP)

- category: hw_power; environment: G474 p3_fw + F103 A (passive, reset) + F103 B p3_vehicle image; PC on G474 USART2 only
- firmware: P3-INTEGRATED fw=0.1.0 p1=STEP07-FI04 p2=S5-03C-CCM profile=BENCH 5V=0 8V=0 sha256(elf)=367321b03f994c08
- preconditions: docs/HARDWARE_HANDOVER.md three-board bench
- input: -
- expected: see docs
- observed: 
- status: **NOT RUN** - not selected (--scenarios)
- timing: wall 0.0 ms, simulated 0 ms
- evidence: 

### HW3-TC04 - TC04 BCL dropout

- category: hw_power; environment: G474 p3_fw + F103 A (passive, reset) + F103 B p3_vehicle image; PC on G474 USART2 only
- firmware: P3-INTEGRATED fw=0.1.0 p1=STEP07-FI04 p2=S5-03C-CCM profile=BENCH 5V=0 8V=0 sha256(elf)=367321b03f994c08
- preconditions: docs/HARDWARE_HANDOVER.md three-board bench
- input: -
- expected: see docs
- observed: 
- status: **NOT RUN** - not selected (--scenarios)
- timing: wall 0.0 ms, simulated 0 ms
- evidence: 

### HW3-TC05A - TC05a unsupported 5 V demand

- category: hw_power; environment: G474 p3_fw + F103 A (passive, reset) + F103 B p3_vehicle image; PC on G474 USART2 only
- firmware: P3-INTEGRATED fw=0.1.0 p1=STEP07-FI04 p2=S5-03C-CCM profile=BENCH 5V=0 8V=0 sha256(elf)=367321b03f994c08
- preconditions: docs/HARDWARE_HANDOVER.md three-board bench
- input: -
- expected: see docs
- observed: 
- status: **NOT RUN** - not selected (--scenarios)
- timing: wall 0.0 ms, simulated 0 ms
- evidence: 

### HW3-TC05B - TC05b unsupported 200 mA demand

- category: hw_power; environment: G474 p3_fw + F103 A (passive, reset) + F103 B p3_vehicle image; PC on G474 USART2 only
- firmware: P3-INTEGRATED fw=0.1.0 p1=STEP07-FI04 p2=S5-03C-CCM profile=BENCH 5V=0 8V=0 sha256(elf)=367321b03f994c08
- preconditions: docs/HARDWARE_HANDOVER.md three-board bench
- input: -
- expected: see docs
- observed: 
- status: **NOT RUN** - not selected (--scenarios)
- timing: wall 0.0 ms, simulated 0 ms
- evidence: 

### HW3-TC05C - TC05c unsupported CC mode

- category: hw_power; environment: G474 p3_fw + F103 A (passive, reset) + F103 B p3_vehicle image; PC on G474 USART2 only
- firmware: P3-INTEGRATED fw=0.1.0 p1=STEP07-FI04 p2=S5-03C-CCM profile=BENCH 5V=0 8V=0 sha256(elf)=367321b03f994c08
- preconditions: docs/HARDWARE_HANDOVER.md three-board bench
- input: -
- expected: see docs
- observed: 
- status: **NOT RUN** - not selected (--scenarios)
- timing: wall 0.0 ms, simulated 0 ms
- evidence: 

### HW3-TC06 - TC06 demand change 2 V -> 5 V (default profile: refused)

- category: hw_power; environment: G474 p3_fw + F103 A (passive, reset) + F103 B p3_vehicle image; PC on G474 USART2 only
- firmware: P3-INTEGRATED fw=0.1.0 p1=STEP07-FI04 p2=S5-03C-CCM profile=BENCH 5V=0 8V=0 sha256(elf)=367321b03f994c08
- preconditions: docs/HARDWARE_HANDOVER.md three-board bench
- input: -
- expected: see docs
- observed: 
- status: **NOT RUN** - not selected (--scenarios)
- timing: wall 0.0 ms, simulated 0 ms
- evidence: 

