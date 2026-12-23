# Project 3 F103 B vehicle firmware

## 1 Source baseline

| Item | Value |
|---|---|
| Original | STEP 07 FI-04 release `source/Project1_F103B_Receiver_CubeMX` (`~/projects/step07_fi04_working/STEP07_C2.4_DUAL_NODE_TP_TEST_20261118_172749`, manifest verified) - the image tested on the bench in STEP 07 (owner-reported session to END, FI-04 10/10; Keil ARMCC V5.06u7 -O3; tested AXF `3E8CC512...` only on Windows) |
| Imported | `firmware/p1/Project1_F103B_Receiver_CubeMX` by `tools/import_f103b.sh` (Core, STM32F1 HAL, CMSIS, the ST GCC startup of the same package, the P1 regression GCC linker script `STM32F103ZE_FLASH.ld`); hashes `docs/SOURCE_SHA256SUMS_F103B.txt` (185 files, unchanged after the work) |
| Original application | Project 1 vehicle node + battery model, params 420 V / 200 A / 350 V, BCL 400 V / 100 A **CC**, stop at SOC 52 % (BST "SOC target"); fault injection only in the host SIL (gbt_sil drop filters), none on the board |
| CAN | bxCAN1, PB9 TX / PB8 RX (AFIO remap 2), 36 MHz / 9 / 16 = 250 kbit/s, SP 87.5 %, NART, filter (0xF4 << 8) \| 0x56 - **unchanged** (`can.c`, `port_f103.c`) |
| PC UART | **none**: the `.ioc` configures only HSE, SWD, CAN; no USART code exists in any F103 project; no board schematic is available locally. A PC-controlled UART is therefore not used |

## 2 Project 3 firmware (`firmware/f103b`)

`main_f103b.c` (CubeMX init + clock verbatim from P1, P1 vehicle node / port / integration loop,
debugger block `g_p3v`), `p3v_config.h` (bench vehicle + compile-time compatibility asserts against
`firmware/integration/p3_config.h`), `p3v_scenario.[ch]` (scenario logic, also used by the host test).
Bench vehicle = the Python bench vehicle: BHM 2.5 V; BRM 1 Ah / 2.0 V; BCP 2.50 V cell, 0.5 A,
0.1 kWh, 2.5 V, 50 degC, SOC 50 %; BCL 2.0 V / 0.5 A **CV**.

| Charger acceptance (P3 source) | Vehicle value | Check |
|---|---|---|
| CML voltage window 2000..2000 mV (`P3_CHG_MIN/MAX_VOLTAGE_MV`) | BCL 2000 mV | static assert + host test |
| exact allowlist {2000} (`P3_VMASK_BUILD`) | 2000 | static assert |
| current >= 300 mA envelope, <= 800 mA CML | 500 mA | static assert |
| no P1 SAF-2 clamp (BCP max V / I >= BCL) | 2500 mV / 500 mA | static assert |
| CV only (`P3_REF_MODE_CC`) | CV | host test |
| 0.1 A / 0.1 V encoding | multiples of 100 | static assert; BCL raw 20 / 3995 on the wire |
| BHM (decoded only by P1) | 25 x 0.1 V | host test |
| CCS decoding / timeouts | unchanged P1 vehicle SM (TO timers, CCS handling) | host test: CCS 20 / 2 |

## 3 Scenarios (one image each; selection = which image is flashed)

| Image | Scenario | Vehicle behaviour | Expected charger result (host-verified) |
|---|---|---|---|
| p3_vehicle_tc01 | TC01 normal 2 V | charge, stop at SOC 52 % (about 2 s), BST "SOC" | RUNNING, CCS 2.0 V / 0.2 A, END on both nodes |
| p3_vehicle_tc02 | TC02 vehicle stop | BST "request" 2 s after charging starts | output off, CST "vehicle stop", END |
| p3_vehicle_tc03 | TC03 charger stop | never stops by itself | operator `STOP` on the G474: CST manual stop, vehicle BST, END |
| p3_vehicle_tc04 | TC04 BCL dropout | stops transmitting BCL 2 s after charging (P1 `tx_filter` hook) | CEM BCL, output off about 1.0 s after the last BCL, freeze trigger 3 |
| p3_vehicle_tc05a / b / c | TC05 unsupported | 5.0 V / 200 mA / CC mode | refused CLAMPED / CURRENT / MODE_CC, CST, converter never starts |
| p3_vehicle_tc06 | TC06 demand change | 2.0 V, then 5.0 V after 2 s | default 2 V profile: refused CLAMPED, output off, never above 2 V |

Debugger read-out (optional, SWD): `g_p3v` (magic 0x50335642, scenario, phase, step, demand, SOC,
stop/dropout flags, frame counters, CEM/BEM fields, CAN state/TEC/REC).

## 4 Build, flash

`tools/build.sh` builds the 8 images (`results/f103b/p3_vehicle_<tc>.{elf,hex,bin,map}`,
`SHA256SUMS.txt`; GCC 10.3, Cortex-M3, -O2 (`Release`), 0 warnings; about 27.4 KB flash, 4.5 KB RAM).
`tools/flash_f103b.sh --stlink <F103B serial> --scenario tc01` (dry run; `--execute` requires the
`F103B` line in `tools/boards.local`, a serial different from the G474, `P3_FLASH_AUTHORIZED=yes`,
the typed confirmation; OpenOCD aborts unless DEV_ID 0x414 and 512 KiB). F103 A is never flashed.

## 5 Defect found and fixed (also in the G474 build)

Interrupt handlers and `HAL_MspInit` placed in a static library were not linked (the startup's
WEAK definitions already satisfied the references): F103 B SysTick and CAN RX0 vectors pointed
to `Default_Handler`; in `p3_fw` `HAL_MspInit` was the empty HAL default (PWR clock not enabled
before the range-1 boost setting; UCPD dead-battery pull-downs not disabled). Fixed by linking those
files as objects; inspection now checks the LINKED ELF (Y02, F-tcNN "strong handlers").

## 6 Limits

GCC -O2 build of code validated with ARMCC -O3: the STEP 07 hardware evidence does not transfer;
no F103 B image has run. Scenario selection requires reflashing (no UART). TC06 with an approved
5 V profile exists only in the host SIL (5 V not hardware-approved).
