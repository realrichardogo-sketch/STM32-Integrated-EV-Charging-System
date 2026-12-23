# S2-1 bench procedure — step by step (owner)

Companion to `S2_1_BENCH_HANDOFF.md`, which stays the reference for expected values and the
result table (§6). This sheet adds copyable commands and the order of work.

**Execution record (owner-reported, recorded 2026-12-08):** steps 1–16 were run on the bare board
with fw-release. Overall result: **CONDITIONAL PASS**. See
`../../results/s2_1_bench/S2_1_BENCH_VALIDATION_REPORT.md`.

Deviations from this sheet:
* §2 (Flash): flashed with STM32 ST-LINK Utility, not OpenOCD. Verification succeeded; reported
  checksum `0x00030D8F`, equal to the byte sum of the archived release BIN.
* PB5 moved from analyzer CH1 to CH7 in later captures; NRST added on CH2 for the reset
  investigation.

Steps not completed as written:
* §3 step 2: the 1 s missing-pulse check;
* step 7: the PB5 phase position;
* step 8: the trigger test;
* steps 4 and 9: latency measurement;
* step 14: exact halt counts.

Repeat these steps, without changes, to close the open items.

**Safety:** bare NUCLEO-G474RE only. The J3 cable must be **unplugged at the Nucleo end**, and
the Buck PCB stays unpowered. S2-1 has no current or voltage protection.

## 0. Equipment and wiring

* Scope or logic analyzer on:
  * PA8 = D7 = CN9-8;
  * PB5 = D4 = CN9-5;
  * GND = CN6-6.
* Record:
  * the model;
  * the sample rate and bandwidth;
  * the pulse-width resolution: logic analyzer 1 / sample rate; scope the larger of
    1 / sample rate and 0.35 / bandwidth.
* 10 kΩ from PA8 to GND (stands in for R4).
* Have a second 10 kΩ ready for PA8 to 3V3 (CN6-4), for R2/R3 only. **Never fit both at once.**
* WSL2 only, from Windows PowerShell (administrator), **[assumption]**:
  `usbipd list`, then `usbipd attach --wsl --busid <BUSID>`.

## 1. Verify the artifact (no rebuild needed)

```bash
cd ~/projects/project2/Stage2_STM32_Drivers
sha256sum results/s2_1_build/fw-release/p2_s2_1_pwm.elf results/s2_1_build/fw-release/p2_s2_1_pwm.hex
# expect a722d0a2e9b5f956...  and  631e8e1dde580595...
```

Optional rebuild (writes `Stage2_FW/build/`; hex/bin are byte-identical to the archive):

```bash
cd ~/projects/project2/Stage2_STM32_Drivers/Stage2_FW
cmake --preset fw-release && cmake --build --preset fw-release --clean-first
sha256sum build/fw-release/p2_s2_1_pwm.hex          # 631e8e1dde580595...
```

## 2. Flash (only with owner approval)

```bash
cd ~/projects/project2/Stage2_STM32_Drivers
openocd -f interface/stlink.cfg -f target/stm32g4x.cfg \
        -c "program results/s2_1_build/fw-release/p2_s2_1_pwm.elf verify reset exit"
```

Expect `** Verified OK **`. Then start a debug server for the mailbox (it leaves the target
running):

```bash
openocd -f interface/stlink.cfg -f target/stm32g4x.cfg     # terminal 1, keep open
telnet localhost 4444                                       # terminal 2
```

fw-release addresses (confirm in `results/s2_1_build/fw-release/p2_s2_1_pwm.map`):

| Variable | Address |
|---|---|
| `g_p2_clock_ok` | `0x20000020` |
| `g_p2_cmd` | `0x20000024` |
| `g_p2_cmd_result` | `0x20000028` |
| `g_p2_mode` | `0x2000002C` |

Mailbox commands:

| Code | Command |
|---|---|
| 1 | STOP |
| 2 | ENABLE (to D50) |
| 3 | ZERO |
| 4 | D10 |
| 5 | D50 |
| 6 | D80 |

## 3. Steps (fill the "Measured" column of `S2_1_BENCH_HANDOFF.md` §6)

| Step | Telnet / action | Check (handoff ID) |
|---|---|---|
| 1 | `mdw 0x20000020 4` | `g_p2_clock_ok` = 1, `g_p2_mode` = 0; LD2 off (F0) |
| 2 | Capture PB5 for 1 s | one pulse every 100.0 µs ±1 %, none missing (M1) |
| 3 | Capture PA8 for 1 s | continuously low (S1) |
| 4 | `mww 0x20000024 2` then `mdw 0x20000024 3` | result 1; mode 3; LD2 on; PA8 starts within ≤ 100 µs (E1) |
| 5 | Measure PA8 | period 20.00 µs; high 10.00 µs (P1) |
| 6 | `mww 0x20000024 4`, measure; `mww 0x20000024 6`, measure | high 2.00 µs / 16.00 µs (P2) |
| 7 | `mww 0x20000024 5`; PA8 + PB5 together | one PB5 per 5 PA8 periods, PB5 near the middle of a PA8 **low** interval (P3) |
| 8 | `mww 0x20000024 3`; arm rising-edge trigger on PA8, ≥ 10 s | no trigger; record "no pulse ≥ X ns" (Z1) |
| 9 | `mww 0x20000024 5`, then `mww 0x20000024 1`; then `mww 0x20000024 4`; `mdw 0x20000028` | PA8 low immediately; mode 0; the duty command is refused with result 2 (T1) |
| 10 | `mww 0x20000024 2`; hold B2 (black, NRST) | PA8 low during reset (pull-down, not firmware) (R1) |
| 11 | Swap to the 10 kΩ **pull-up**; hold NRST | PA8 ≈ 3.3 V: undriven in reset (R2) |
| 12 | Release NRST | ≈ 3.3 V → ≈ 2.6 V (internal pull-down; **confirmed active in analog mode by RM0440 Rev 9 GPIO table "Analog, PD"**) → ≈ 0 V once TIM1 drives the pin (R3). ≈ 2.6 V that stays = FAIL. Refit the pull-down |
| 13 | `mdw 0xe0042010` | bit 11 set (`0x00000800`) (H1) |
| 14 | `mww 0x20000024 2`; then `halt` / `resume` 20 times at random moments, capturing PA8 at each halt; repeat once with the pull-up | **Record** the PA8 level in every halt (H2). RM0440 Rev 9 does not document the output state while halted. If PA8 is ever held high, STOP-before-halt stays mandatory in every later stage |
| 15 | `resume` | PWM and PB5 resume (H3) |
| 16 | `mww 0x20000024 1` | leave the board in STOP |

Before any `halt` outside step 14: send STOP (`mww 0x20000024 1`) and confirm PA8 low.
Emergency hard-off on a running target: `mmw 0x40012C44 0 0x8000` (clears TIM1_BDTR.MOE).
