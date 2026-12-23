# Project 3 - final implementation report (software phase, 2026-12-22)

> **Sections 1-7 describe the software phase and are historical**: the hashes in section 1 and the
> "Hardware tested: no" column are superseded. The firmware that ran the hardware tests is
> `p3_fw.elf` SHA-256 `394e9ca69f613e381898a5aee581595af023a89f97083ea1e2ab0b61e0b02109`
> (section 10); hardware results are summarized in section 13.

## 1 Result

One integrated firmware `p3_fw.elf` (Project 2 S5-03C CCM architecture + Project 1 STEP 07 FI-04
GB/T 27930 charger + Project 3 converter backend, diagnostics, event log, freeze frame), one PC
framework (`pc/`: transports, independent vehicle simulator, diagnostics client, scenarios, runner,
report) and a software-only pipeline `tools/run_all.sh`: **all stages PASS**. No hardware was
touched; every hardware test is NOT RUN.

| Artifact (results/firmware/) | SHA-256 |
|---|---|
| p3_fw.elf | f935f8b33b0d000a1996b88bd396b9fbf758748ace4d5ee618eaaa05987aa701 |
| p3_fw.hex | d28fd54b961fe7d6549878f028faa346b9884acaa542b4c1089ece85c34d4d1c |
| p3_fw.bin (55 060 B) | 45c23eebb048fc65fd538738dd5d4e4e31d08e36f0f92a6c9dfb896b4ecf8d02 |
| p3_fw.map | 1607d62d61ffc560acf1ae3184f6cbb5ed8092d21ab1d2465b2ab6f95e474848 |

Identity string: `P3-INTEGRATED fw=0.1.0 p1=STEP07-FI04 p2=S5-03C-CCM profile=BENCH 5V=0 8V=0`.
Build reproducible (clean rebuild gives the same HEX). Flash 55 060 B (10.5 %), RAM 13 704 B incl.
reserves (.data+.bss 9 096 B), CCM 10 024 B (30.6 %).

## 2 Summary table

| Component | Implemented | Built | Host tested | SIL tested | Hardware tested | Remaining work |
|---|---|---|---|---|---|---|
| P1 protocol stack, integration loop, FDCAN port (unchanged) | reused | yes (GCC) | yes: P1 suite 29/30 (+1 needs root) | yes (P1 SIL + P3 SIL) | no (P1 ARMCC evidence only) | HW-P02 on silicon |
| P2 supervisor, controller, drivers, CCM layout (unchanged code) | reused | yes, objects identical to S5-03C | yes: P2 11/11, Stage 1 10/10 | yes (real code on averaged plant) | no (S5-03C image: owner-reported) | re-measure isr_max; HW-W01 |
| Unified start-up / clock / vectors / NVIC (`main_p3.c`, `p3_hal_glue.c`, `p3_ccm.ld`) | yes | yes | n/a | n/a | no | HW-P01 |
| Converter backend `output_p2` | yes | yes | yes (382 checks incl. ASan) | yes | no | HW-W01..W04 |
| Real ADC feedback / CCS encoding | yes | yes | yes (boundary table) | yes (CCS 2.0 V / 0.2 A) | no | DMM comparison |
| Fault propagation P1<->P2, CLEAR, no restart, run limit | yes | yes | yes | yes (TC04, TC07, TC09, TC10) | no | power-stage fault tests (Stage 6 scope) |
| USART2 diagnostics | yes | yes | yes (parser via SIL) | yes | no | HW-P01 |
| Event ring 64 + freeze frame (RAM) + persistence format | yes | yes | yes | yes | no | flash persistence PENDING |
| Python vehicle simulator + TP + transports | yes | n/a | yes (13 unit, vs recorded frames) | yes (TC01..TC10) | no (SocketCAN never used) | USB-CAN adapter |
| Build / test / inspect / report automation | yes | n/a | runs | runs | n/a | - |
| Flash and hardware scripts | yes (dry-run checked) | n/a | dry run only | n/a | no | owner execution |

## 3 What was reused, modified, created

Reused unchanged (copied, hash-recorded in `docs/SOURCE_SHA256SUMS.txt`): all Project 1 SharedCore,
P1 CubeMX `fdcan.c` / `stm32g4xx_hal_msp.c`, HAL 1.2.4, P2 `src/s4`, `src/s2_cl`, `src/s2_2`,
Stage 1 library and plant, S5-03C CCM loader and post-link checks, vendored CMSIS/startup, the P1
regression suite and the P2 host tests.

Copied with documented changes (new files): `integration/main_p3.c` (from `main_s4.c`),
`integration/p3_ccm.ld` (from `p2_s4_ccm_text_c.ld`), `integration/cube/stm32g4xx_hal_conf.h`
(from P1), `integration/p3_hal_glue.c` (P1 clock/IRQ bodies), `integration/cube/fdcan.h`
(verbatim), `integration/cube/main.h` (BSP-free), vector generator in `firmware/CMakeLists.txt`.

Created: `integration/output_p2.[ch]`, `p3_app.[ch]`, `p3_diag.c`, `p3_evlog.[ch]`, `p3_meas.[ch]`,
`p3_uart.[ch]`, `p3_config.h`, `p3_types.h`; `firmware/CMakeLists.txt`; `tests/CMakeLists.txt`,
`tests/p3_host/*`, `tests/sil/*`; `pc/**`; `tools/*` (+ `tools/openocd/p3_flash.tcl`);
`scripts/*` wrappers; `docs/*`.

## 4 Defects found and fixed during verification

| Found by | Defect | Fix |
|---|---|---|
| SIL TC06 | P1 clamps a BCL above CML max to an unchanged command: the converter would have continued at 2 V while the vehicle asked 5 V (silent rounding) | adapter re-validates the decoded BCL every pass; unit regression test |
| SIL TC04/TC07 | diagnostic response state cleared one pass late -> next command answered ERR BUSY | final-line peek in `p3_diag_poll` |
| review | NVIC check ran before ADC1_2 was configured -> init error, converter could never start | two-stage check (pre-PWM, after `s22_analog_start_injected`) |
| review | freeze frame recorded the stop command instead of the last valid command | `last_en_cmd` |
| review | no MCU-side run limit (P2 S5-05 section 6) | 60 s per START, normal charger stop |

## 5 Interrupts and vectors (inspection V01-V06, runtime check in `main_p3.c`)

ADC1_2 0 (CCM, vector 0x10000059 as S5-03C), SysTick 4, FDCAN1_IT0 5, USART2 6; group 4. 10 owned
vectors resolved; 101 vectors are the safe-halt alias (FDCAN1_IT1, EXTI15_10, TIM1 break line ...);
no Default_Handler; Error_Handler / faults / unexpected IRQs -> `s22_safe_halt` -> MOE off.

## 6 Blockers and risks

USB-CAN adapter unknown (blocks HW-P02 and all power tests on CAN); power-up HW_OC unresolved;
GCC build of P1 not yet on silicon; clock-source change for P2 untested with the power stage;
details in `docs/KNOWN_LIMITATIONS.md`.

## 7 Shortest path to completion

1. Owner: confirm/obtain a SocketCAN USB-CAN adapter; set up usbipd.
2. Flash (`docs/HARDWARE_HANDOVER.md` section 3), HW-P01 passive checks (bare Nucleo).
3. HW-P02 unarmed CAN session; return logs.
4. Inside the S5-04A envelope: HW-W01..W04 at 2.0 V; record DMM, supply, `isr_max`.
5. Then (separate decisions): 10 s / 60 s runs, power-up HW_OC classification, flash persistence,
   5 V approval.

## 8 Addendum 2026-12-22: three-board bench with the F103 B vehicle

* F103 B vehicle firmware `firmware/f103b` (8 scenario images, `results/f103b/`), bench parameters
  compile-time-checked against the P3 charger profile; host compatibility test
  `test_p3_f103b_compat` 94 checks / 0 failures against the default charger build.
* Weak-symbol linking defect fixed in both firmwares; new `p3_fw.elf` SHA-256
  367321b03f994c08e8c2f6c99d97ce2c3aa3ccd9d84b0c7e756e285bf105504a (HEX 76b9cb0b..., BIN 5d70b75c...).
* Hardware workflow `tools/test_hardware.sh --diag-port ...` (three-board default), F103 B flashing
  `tools/flash_f103b.sh`, handover `docs/HARDWARE_HANDOVER.md`.
* Power-up HW_OC: operator-reported faulty supply; protections unchanged.

## 9 Addendum 2026-12-23: RESTART defect (found on hardware, HW3-P2)

`p3_app_restart()` re-initialized the Project 1 node (`gbt_node_restart_session()` clears
`connected`) without reconnecting it: after an accepted RESTART the charger stayed in IDLE and sent
no CHM. Fix: one call `gbt_node_set_connected(&app->node, 1u, app->now_ms)` after a successful
restart, as in `p3_app_init()`; eligibility (END/EXIT only), event logging, DISARMED state and the
disabled output command are unchanged. Regression test in `test_p3_session` (`test_normal_session`:
END -> RESTART -> HANDSHAKE + CHM -> unarmed session NOT_ARMED, never RUNNING, MOE 0, EXIT ->
RESTART + ARM -> 2.0 V -> END; `test_restart_rejected`). Note: a refused (unarmed) session never
enters CHARGING (refusal in C09 on the first BCL -> CST) and ends in EXIT (unchanged Project 1).
New `p3_fw.elf` SHA-256 beba3cfd4906b812cefd958016906d290c6ca1297959798f006c05730fbeec10
(HEX 03c4a74c..., BIN fa818c10..., 55 140 B). F103 B images unchanged.

## 10 Addendum 2026-12-23: TC01 P3_FLT_MEAS_STALE timestamp race (found on hardware)

The main loop read its tick (`now_ms`) at the top of the pass and later copied an ISR sample
stamped with the HAL tick of its publication; a sample published after a SysTick increment inside
that window carried `now_ms + 1`, so the unsigned age wrapped to 0xFFFFFFFF and the RUNNING adapter
latched P3_FLT_MEAS_STALE (TC01 run `results/hw_20261223_121008`, evidence archived in
`results/evidence_tc01_meas_stale_20261223/`). Fix (`main_p3.c`, target code): the tick passed to
`p3_app_uart_rx` (ARM) and `p3_app_step` (output-command validation, supervision) is read after
the telemetry snapshot, so sample tick <= application tick. Freshness rule (20 ms, valid, seq != 0)
unchanged. Host test `test_meas_timestamp_order` (reproduces the failure, detail 0xFFFFFFFF; checks
the contract and the 20/21 ms and wrap boundaries); source-order inspection T01 guards the target
ordering. New `p3_fw.elf` SHA-256 394e9ca69f613e381898a5aee581595af023a89f97083ea1e2ab0b61e0b02109.

## 11 Addendum 2026-12-23: HW3-TC04 acceptance-oracle defect (PC side)

The hardware TC04 run `results/hw_20261223_140303` FAILED only on `P1 phase 7 (want 6)`. Project 1
(unchanged) holds C-TO (phase 6, CEM) for `t_handle_ms` = 1000 ms after TO-14 and then enters EXIT
(phase 7); `pc/hw_f103b.py` compared the end state of a 12 s monitor with phase 6, taken from the
SIL TC04 check that samples immediately after the CEM. Fix (PC only): `pc/tc04_oracle.py` checks,
from EVENTS / FREEZE / final STATUS, the session RUNNING -> one 3 -> 6 transition with COMM_TIMEOUT
(CEM BCL field only) -> output disabled, DISARM, adapter and converter OFF within 20 ms -> 6 -> 7
after 1000..1050 ms -> no restart or fault; freeze trigger 3, CRC ok, captured at the transition
(p1_phase 6, rejects the boot-time freeze); final phase 7, out_en 0, MOE 0, OFF, unarmed, no adapter /
converter fault, output ~0. Regression `pc/tests/test_tc04_oracle.py` (18 tests). Offline evaluation
of the saved capture: PASS (`results/evidence_tc04_oracle_20261223/`); this is not a hardware run.
Firmware unchanged (394e9ca6...).

## 12 Addendum 2026-12-23: diagnostic response validation (PC side, TC04 re-test crash)

The TC04 re-test (`results/hw_20261223_141530`) crashed with `ValueError: invalid literal for int()
with base 10: ''` on `SYS.out_en`. Cause: the G474 line builder (`p3_diag.c`, `P3_DIAG_OUT_MAX` =
240) silently cuts longer lines; after ~1000 s uptime `t_ms` and `isr_n` each gain a digit and the
`D SYS` line needs 241 characters, so it ends in `out_en=` (captured verbatim in
`results/tc04_retest_exception_diagnostics.log`). `uart_txdrop` counts TX-ring refusals of whole
lines that are retried (no data loss); it grows ~1000 per EVENTS dump and lengthens the line further.
Firmware unchanged. PC fix: `serial_client.response_problems()` / `query()` (required fields
present, non-empty, parseable; final line OK; bounded retries, then `DiagCommError`);
`hw_f103b.py` validates every STATUS sample, EVENTS (line count = n) and FREEZE, records a
communication failure or any exception as BLOCKED (never PASS), confirms the STOP + DISARM cleanup
command by command and aborts the remaining tests. Regression `pc/tests/test_diag_robustness.py`
(16 tests). Operational limit until a firmware change: the complete `D SYS` line fits (<= 240) while the G474
uptime is < 1000 s (uart_txdrop < 10000, events < 1000), or < 10000 s with uart_txdrop < 1000 and events < 100;
otherwise every STATUS is cut and powered tests end BLOCKED (reset the G474 shortly before a run).

## 13 Addendum 2026-12-23: hardware phase closeout

Image `394e9ca6...` (G474) with the F103-B scenario images on the three-board bench, 2.0 V into
10.1 ohm, operator-supervised. Recorded verdicts (reports unchanged in `results/hw_20261223_*`):
HW3-P1 PASS (after one FAIL, `init_err 0x20`); HW3-P2 PASS (after the RESTART defect, section 9);
TC01 PASS in three runs (after the MEAS_STALE race, section 10, and two failed / two blocked
attempts); TC02 PASS; TC04 FAIL - original run on the old oracle (section 11; corrected oracle
22/22 PASS offline on the saved log), final retest FAIL on steady voltage 2075 mV with all
timeout, shutdown and diagnostic checks passing online. One retest crashed in the PC parser on a
truncated diagnostic line (section 12). Field diagnostics: CRC-valid freeze frames and event logs
read back after the faults. Open: HW_OC root cause, the 240-character diagnostic line limit, the
TC04 steady-voltage result. Run-by-run table: `Results_And_Demo/TEST_SUMMARY.md`.
