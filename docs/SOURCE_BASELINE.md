# Project 3 source baseline

Imported on 2026-12-22 by `tools/import_baseline.sh` (read-only access to the originals; it
verifies the original manifests first and `diff -r`s every copy afterwards). The originals were
not modified: after the implementation the Project 1 manifest still verifies and Project 2 shows
the same 44 `git status` entries at HEAD `4cc59eb`.

Labels: **[V]** verified in this session (hash, diff, build, test). **[R]** owner-reported in the
source project's documents (no raw data seen here). **[U]** unknown.

## Project 1 - GB/T 27930 charger (STEP 07 FI-04 release)

| Item | Value |
|---|---|
| Original path | `~/projects/step07_fi04_working/STEP07_C2.4_DUAL_NODE_TP_TEST_20261118_172749/` |
| Git | none (not a repository) [V] |
| Manifest | `FI04_POST_CHANGE_SHA256SUMS.txt`, sha256 `2ba663a3...af8c`, 2805 entries, all OK [V] |
| Copied | `source/Project1_SharedCore` -> `firmware/p1/Project1_SharedCore` (unchanged); `source/Project1_G474/Core`, `Drivers/STM32G4xx_HAL_Driver` (HAL 1.2.4), `Drivers/CMSIS/Device/ST/STM32G4xx`, `.ioc`, `.uvprojx` -> `firmware/p1/Project1_G474`; `regression/gbt27930-sim-lean` -> `tests/p1_regression` (its 41 shared-core files replaced by symlinks to `firmware/p1/Project1_SharedCore`, after a byte comparison); trace and test logs -> `tests/reference/p1`; bench documents -> `docs/reference/p1` |
| Not used | `~/projects/gbt27930-sim-lean` (stale, 11-16), `~/projects/Project1` (11-17 sibling fork, never on hardware), the WSL Keil AXF `Project1_G474.axf` sha256 `1f40352a...` (pre-FI-04, 11-18) |
| Tested image | Keil ARMCC V5.06u7, -O0, AXF sha256 `5A097A1F...63A4` - exists only on Windows `D:\Download\...FI04_IMPL_EXPORT_20261123_193906`; `/mnt/d` is not readable from the sandbox [U] |
| Hardware evidence | [R] full session to END, FI-04 timeout shutdown 10/10 PASS (`max_valid_ms = 1`, software command acceptance, not current decay). No per-trial archive, no flash read-back, no identifier capture (limitations L1-L10 of `STEP07_FINAL_HANDOVER.md`) |
| Host evidence | [V] the copied regression suite: ctest 29 passed, 1 not run (`linux_sil_vcan`, needs vcan0/root) - same as the archived `post_ctest.log`; `test_sil_session` 1087 checks, 0 failures |

## Project 2 - Digital Buck (S5-03C CCM diagnostic image)

| Item | Value |
|---|---|
| Original path | `~/projects/project2` |
| Git | HEAD `4cc59eb`; the S2-2, S2-CL, S4 and S5 sources and results are **untracked** (`??`), 10 tracked files modified; the baseline is taken from the working tree, not from HEAD [V] |
| Baseline target | `p2_s4_integration_ccm_diag_c_fw` (`Stage2_FW/diag/s5_ccm_c`, profile INTEGRATION, OL=1 CL=1 8V=1) |
| Archived image | `Stage2_STM32_Drivers/results/s5_03c_ccm_diag_build/`: ELF `85739c2a...`, HEX `f32d4d41...`, BIN `4c447b73...`; `SHA256SUMS.txt` OK [V] |
| Copied | `Stage2_STM32_Drivers/Stage2_FW` (src, cmake, diag, tests_host, vendored STM32CubeG4 1.6.3 CMSIS/startup/linker, untracked files included) and `Stage1_SW_Simulation/Stage1_SW` (frozen library, simulation, tests) -> `firmware/p2/...` with the original relative layout; the archive -> `tests/reference/p2_s5_03c` |
| Reproduction | [V] building `diag/s5_ccm_c` from the Project 3 copy gives **byte-identical HEX and BIN** (checked by every `tools/build.sh`) |
| Hardware evidence | [R] S5-03C RC bench: MSP/vector identity, CFSR/HFSR 0, ISR maxima 2042/2530/2296 cycles; S5-05: one attended 2.0 V closed-loop run of about 1.8 s into 10.1 ohm (DMM 2.02 V, iout 191 mA, ISR max 2566 cycles), STOP correct. Raw captures not archived. Intermittent HW_OC at 12 V power-up unresolved. 5 V / 8 V not approved |
| Host evidence | [V] P2 host tests 11/11, Stage 1 tests 10/10 from the copy |

## Integrity record

`docs/SOURCE_SHA256SUMS.txt` lists all 436 imported files (`firmware/p1`, `firmware/p2`,
`tests/reference`). `sha256sum -c docs/SOURCE_SHA256SUMS.txt` passes after the implementation:
no imported file was edited. Integration changes live only in new files (`firmware/integration`,
`firmware/CMakeLists.txt`, `tests/`, `pc/`, `tools/`).

## Toolchain (development host, WSL2 Ubuntu 22.04)

arm-none-eabi-gcc 10.3.1 (15:10.3-2021.07-4, the Project 2 toolchain), gcc 11.4.0, CMake 3.22.1,
Ninja 1.10.1, Python 3.10.12 (pyserial 3.5 system package; python-can not installed and not
needed), OpenOCD 0.11.0, can-utils. Keil/ARMCC is not used by Project 3.

## Known baseline limitations carried over

Project 1: protocol parameters PROVISIONAL, both nodes share one reading of the standard, no
interoperability evidence, hardware results owner-reported. Project 2: PI gains validated on the
nominal model only, L1 Isat unqualified, power-up HW_OC open, DEFECT-S2-001 (reset pulses on PA8)
open, only ~1.8 s of 2 V operation demonstrated.

## Project 1 F103 B (added 2026-12-22)

`source/Project1_F103B_Receiver_CubeMX` of the same FI-04 release (manifest verified) copied by
`tools/import_f103b.sh` to `firmware/p1/Project1_F103B_Receiver_CubeMX` with the ST GCC startup of
the same package and the P1 regression linker script; 185 files in `docs/SOURCE_SHA256SUMS_F103B.txt`.
Tested STEP 07 F103 AXF `3E8CC512...` exists only on Windows (Keil, F103 `.uvprojx` of the Windows
export differs, R1 of the STEP 07 handover).
