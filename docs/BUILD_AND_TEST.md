# Build and test

All commands from `~/projects/project3`. `scripts/<name>.sh` are wrappers of `tools/<name>.sh`
(the implementation sandbox reserves the directory name `scripts/`).

## Software-only workflow (never touches hardware)

```sh
sh tools/run_all.sh          # = build -> test_host -> test_sil -> inspect_firmware -> report
```

| Step | Command | Output |
|---|---|---|
| Build | `sh tools/build.sh` | `build/fw/p3_fw.elf`; `results/firmware/` (ELF, HEX, BIN, MAP, `p3_fw.dis`, `p3_fw.symbols.txt`, `p3_fw.size.txt`, `p3_fw.sections.txt`, `SHA256SUMS.txt`, `build.log`); `results/latest_firmware.json`; P2 baseline reproduction; host builds |
| Host tests | `sh tools/test_host.sh` | ctest of `build/host`, `build/host_asan`, `build/p1_regression`, `build/p2_host`, `build/p2_stage1`; Python unit tests; shared-core mirror check |
| SIL | `sh tools/test_sil.sh` | TC01..TC10 against `build/host/p3_sil` (Python vehicle simulator, virtual time) |
| Inspection | `sh tools/inspect_firmware.sh` | 27 static checks on the ELF (`tools/inspect_fw.py`) |
| Report | `sh tools/report.sh` | `results/<run>/REPORT.md`, `report.json` |

Each `run_all.sh` creates `results/run_<timestamp>/` and points `results/latest` at it. Exit code
0 only if every stage passed. Needs: arm-none-eabi-gcc 10.3, CMake >= 3.21, Ninja, gcc, Python 3.
No package installation is needed (Python standard library only for SIL; pyserial for hardware).

## Firmware build (manual)

```sh
cmake -S firmware -B build/fw -G Ninja \
  -DCMAKE_TOOLCHAIN_FILE=$PWD/firmware/p2/Stage2_STM32_Drivers/Stage2_FW/cmake/arm-none-eabi-stm32g474.cmake \
  -DCMAKE_BUILD_TYPE=RelWithDebInfo
cmake --build build/fw
```

Options: `-DP3_ENABLE_5V=ON` adds the 5 V point (NOT hardware-approved; changes the identity string
and hash). `-DP3_ENABLE_8V=ON` is rejected at configure time. Post-link guards run in every build:
Project 2 S5-03 CCM placement (38 per-tick functions in CCM) and S5-03C memory map (MSP, vectors,
nothing in the CCM alias). Warnings: `-Werror` for P1 SharedCore (P1 flag set), P2 and P3 code
(P2 strict set); the vendor HAL is compiled with `-Wall` (warnings logged, 0 at present).

## Test inventory

> **Superseded counts.** The table below is from 2026-12-22. Final run `results/run_20261223_142037`:
> `test_p3_unit` 411, `test_p3_session` 180, `test_p3_f103b_compat` 94 checks (0 failures, plain
> and ASan/UBSan); Python unit tests 64/64; SIL TC01-TC10 10/10; G474 inspection 28/28; F103-B
> inspection 9/9; P1 29 passed + 1 skipped; P2 11/11; Stage 1 10/10. Hardware results:
> `Results_And_Demo/TEST_SUMMARY.md`.


| Suite | Category | Result |
|---|---|---|
| `test_p3_unit` (adapter, encoding boundaries, allowlist, refusals, STOP precedence, faults, CLEAR, supervision, run-time limit, feedback, snapshot, event ring, freeze frame, persistence record) | unit | 382 checks, 0 failures (plain and ASan/UBSan) |
| `test_p3_f103b_compat` (P3 charger build + F103 B scenario code on the P1 vehicle node: TC01-TC06, TC05 x3, unarmed) | sil | 94 checks, 0 failures |
| `test_p3_session` (real p3_app + P1 charger + **P1 vehicle node** + P2 supervisor + Stage 1 plant: normal session, unarmed, BCL timeout, HW OC + CLEAR, load short, UART STOP, RX overflow, bus-off, ISR stall, invalid measurement, out-of-range, 2->5 V tracking, diagnostics parser) | sil | 137 checks, 0 failures (plain and ASan/UBSan) |
| Project 1 regression (unchanged, on the integrated shared-core files) | host_integration / sil | 29 passed, 1 not run (`linux_sil_vcan`: needs vcan0 = root) |
| Project 2 host tests | unit | 11/11 |
| Project 2 Stage 1 tests | unit / sil | 10/10 |
| Python unit tests (encoders vs recorded P1 frames, TP sender, F103 A bridge transport + SLCAN codec with mocked serial incl. end-to-end SIL session, parser, hardware-safety checks) | unit | 29/29 |
| SIL scenarios TC01..TC10 (Python vehicle) | sil | 10/10 PASS |
| Static inspection | static | 27/27 PASS |
| Hardware HW-B01, HW-P01/P02, HW-W01..W04 | hw_comm / hw_power | NOT RUN |

## SIL details

`build/host/p3_sil` is a lockstep process: stdin `STEP <ms>`, `RX <id> <dlc> <bytes>`,
`U <diag line>`, `INJ <name> <value>`, `GET`; stdout `TX ...`, `U ...`, `S ...`, `OK ...`.
`python3 -m pc.run_tests --target sil --out <dir>` drives it; `--enable-5v` selects the host-only
5 V profile used by TC06. What is real in the SIL: the complete Project 3 application, the Project 1
protocol and integration loop, the Project 2 supervisor / Stage 1 controller and protections.
What is simulated: the Stage 1 averaged plant (ideal measurements), the ISR glue of `main_p3.c`
(request slot / stop channel / MOE semantics), the fake CAN HAL, the UART.

## Hardware scripts (owner actions, dry run by default)

```sh
sh tools/flash.sh --stlink <SERIAL>                   # dry run: hash + identity checks, prints the OpenOCD command
sh tools/test_hardware.sh --steps 1,2,3,4 --allow-power   # dry run: lists HW-B01, HW-P01/P02, HW-W01..W04 as NOT RUN
```
See `docs/HARDWARE_HANDOVER.md` for the authorized execution.
