# Project 3 architecture

```
 PC (Python)                                  NUCLEO-G474RE  p3_fw.elf                       Buck Rev B
 pc/vehicle  --CAN 250k (SocketCAN, future)--> FDCAN1 IT0 (prio 5) -> SPSC RX queue           10.1 ohm
 pc/diagnostics --USART2 VCP 115200-------->   USART2 (prio 6) -> RX ring                       load
                                               |
                         foreground loop (non-blocking, IWDG ~50 ms, flash):
                           Project 2 main tasks (stop word, B1, ISR-stall supervision, telemetry seqlock)
                           p3_app_step(): gbt_integ_step()  [Project 1, unchanged]
                                           -> APPLY -> output_p2 sink  --request slot / stop channel-->
                                          output_p2 poll (transaction, supervision, BCL re-check)
                                          P2 -> P1 stop requests, events, freeze frame, diagnostics
                         ADC1_2 ISR (prio 0, 10 kHz, CCM SRAM) [Project 2, unchanged logic]:
                           s4_step (supervisor) -> cl_ctrl -> Stage 1 converter/PI/fault -> TIM1 CCR1/MOE
                         COMP1 -> TIM1 break (hardware, CPU independent)              PA8 -> TC4426 -> Q1
```

## 1 Execution model

Bare metal, no RTOS. One foreground loop and four interrupts (SysTick 1 kHz HAL time base, FDCAN1
IT0, USART2, ADC1_2). The converter control algorithm stays in the Project 2 control ISR (CCM
SRAM). No protocol processing, UART formatting, logging or flash access happens in any ISR; the
FDCAN and USART ISRs only move bytes/frames into bounded single-producer queues.

## 2 Reused components (unchanged sources)

| Component | Origin | Project 3 use |
|---|---|---|
| GB/T codecs, TP, charger SM, timers, safety, node, outbox | P1 SharedCore `protocol/` | as is |
| Integration loop `gbt_integ_step()`, FI-04 record, P1 event log | P1 `app/gbt_integration.c` | as is (P1 evlog enabled) |
| G474 FDCAN port + SPSC queue | P1 `ports/stm32/g474`, `ports/common` | as is |
| CubeMX `fdcan.c`, `stm32g4xx_hal_msp.c`, HAL 1.2.4 subset | P1 `Project1_G474` | as is (with a BSP-free `main.h`) |
| `SystemClock_Config()` body, SysTick/FDCAN IRQ bodies | P1 `main.c`, `stm32g4xx_it.c` | copied verbatim into `p3_hal_glue.c` |
| Supervisor, closed-loop tick, drivers, `s4_system.c` (PA8 low at reset) | P2 `src/s4`, `src/s2_cl`, `src/s2_2` | as is; object code identical to S5-03C (inspection P01) |
| Frozen Stage 1 library | P2 `Stage1_SW` | as is |
| CCM loader, linker script, vector generator, placement/memory checks | P2 `diag/s5_ccm_c`, `diag/s5_ccm`, `CMakeLists.txt` | loader + checks as is; linker script and generator copied with the changes in section 7 |
| Simulated backend `sim_plant.c` | P1 | kept for the P1 regression suite only |

## 3 Converter backend `output_p2` (implements `app/output_if.h`)

The Project 1 ND-1 output sink is the only path from the protocol to the power stage. Its
backend talks to the Project 2 ISR only through the existing request slot (S4_CMD_* with the
5 ms age rule) and the stop channel (precedence over any request) - non-blocking in Project 3
(`conv_post_` / `conv_poll_` / `conv_stop_now_` in `main_p3.c`; the 10 ms busy-waits of
`main_s4.c` are gone). Duty, CCR1 and MOE are never written by the protocol side.

| apply() | Behaviour | Return |
|---|---|---|
| enabled = 0 | MOE cleared at once (`s22_pwm_emergency_off`), stop channel raised, queued requests dropped, disarm | OK (output is off) |
| enabled = 1, refused | not armed, latched fault, Project 2 fault, voltage not exactly allowlisted, P1 clamped the BCL, CC mode, current below envelope, telemetry stale/invalid, busy | E_PARAM / E_STATE -> P1 output failure -> CST |
| enabled = 1, accepted | state REQUESTED; poll() issues MODE CLOSED_LOOP -> SET_VREF -> START | OK = "validated and queued", not "running" |
| same target again / current-only change | limit updated, no request, soft start not restarted | OK |

States: OFF -> REQUESTED -> STARTING (START accepted) -> RUNNING (conv RUN and ramp STEADY) ->
STOPPING (stop issued, waiting for conv OFF) -> OFF; any supervision failure -> FAULT (latched).

Supervision every foreground pass while REQUESTED/STARTING/RUNNING: telemetry fresh (<= 20 ms) and
valid; Project 2 fault latched; CAN bus-off; no valid BCL for 1.5 s (backup of the P1 1 s TO-14);
MOE lost / run ended unexpectedly; start or stop not completed in time (500 / 100 ms); measured
current above the requested limit for 20 ms (software stop, NOT regulation); and the decoded BCL
re-checked (Project 1 clamps a BCL above CML max to an unchanged command, so no new apply()
arrives - found by SIL TC06, regression test `test_bcl_change_without_new_command`).

### Fault and stop mapping

| Project 1 -> Project 2 | Path |
|---|---|
| BCL / BCS / BSM / BST / BSD timeout (TO-14..19) | P1 `gbt_node_enter_timeout` -> disabled command -> apply(0) |
| Vehicle stop (BST), charger stop, RX overflow (T-5), decode range error, voltage below min | P1 `gbt_csm_stop` -> apply(0) |
| CAN bus-off | adapter supervision -> P3_FLT_BUS_OFF (stop + P1 stop request) |
| Communication loss without TO-14 | adapter backup 1.5 s -> P3_FLT_COMM_LOSS |
| Invalid / unsupported request | apply refusal or BCL re-check -> stop + P1 stop request (FAULT) |
| Stale / invalid measurement | P3_FLT_MEAS_STALE; feedback invalid -> CCS 0 V / 0 A (P1 SAF-5) |

| Project 2 -> Project 1 | Path |
|---|---|
| HW_OC (COMP1 break), OUT_OC 1.0 A, OUT_OV 9 V, tracking OV, VIN UV/OV, MEAS, NO_OUTPUT | Stage 1 fault latched -> P3_FLT_CONV_FAULT (detail = mask << 8 / primary) -> `gbt_node_request_stop(FAULT)` -> CST fault stop |
| Command rejected (REJ_VIN, REJ_FAULT, STALE, NOT_EXECUTED ...) | P3_FLT_CONV_REJECT (detail = cmd << 8 / result) |
| Unexpected shutdown (MOE lost, run ended) | P3_FLT_UNEXPECTED_STOP (detail = S4 stop reason) |
| Control-ISR stall (main detects 2 ms) | P3_FLT_ISR_STALL |
| Operator stop (UART STOP, B1, stop word) | not a fault: `gbt_node_request_stop(REQUEST)` -> CST manual stop |

Latched faults are cleared only by `CLEAR` (diagnostics): Project 2 CLEAR first if its fault is
latched (refused while blockers persist), then the adapter latch. CLEAR never arms and never
starts; a new BCL, a repeated START or a reconnection does not clear anything. After a reset the
firmware is OFF and disarmed.

## 4 Measurement feedback and CCS

`p3_meas_from_status()` builds the snapshot from one coherent Project 2 status block (seqlock
hand-off): seq = ISR tick, `t_ms` = HAL tick stored by the ISR for that sample (never re-stamped),
VIN, VOUT (shunt-corrected `vout_load`), VOUT vs GND, IOUT (signed), duty, converter/mode/run
states, fault masks, stop reason, meas status, MOE/BIF/COMP1, init error, ISR stall; invalid when
no sample, init error, ISR stall, `meas_status != MEAS_OK` or a non-finite value (INT32_MIN).
`feedback()` gives Project 1 the value with its sample time; invalid when older than 50 ms.
Negative readings are clamped to 0 (no unsigned wrap). The unchanged P1 encoder truncates
(mA / 100); the backend pre-rounds to the nearest 100 mA / 100 mV, so the wire value is the nearest
0.1 A / 0.1 V step: quantisation error -50..+49 mA (P1 alone: -99..0 mA). Boundary table
(test_ccs_current_encoding): 0, 49 -> 0.0 A; 50, 99, 100 -> 0.1 A; 150, 191, 200 -> 0.2 A;
250 -> 0.3 A. Full resolution (mV / mA) stays available on USART2 (`STATUS`, `ADC`).

## 5 Bench profile (default and only firmware profile)

| Item | Bench profile | Standard-oriented (P1 original, reference only) |
|---|---|---|
| CML max / min voltage | 2.0 V / 2.0 V (highest / lowest enabled point) | 750 V / 200 V |
| CML max / min current | 0.8 A (Rev B rating) / 0.1 A (one SPN3073 step) | 250 A / 1 A |
| Operating points | exact allowlist {2000 mV}; 5000 mV (`-DP3_ENABLE_5V=ON`) and 8000 mV disabled; 8 V cannot be built (envelope 0.9 A > rating) | - |
| Current semantics | constraint, CV mode only: request >= 300 mA at 2 V (load can draw at most 229 mA), else refused; CC requests refused | P1 commands demand clamped to CML |
| Arming | `ARM <mV>` over USART2 per session (expires after 60 s without start, cleared by any stop/fault) | none |
| Bench vehicle (pc) | BHM 2.5 V, BRM 1 Ah / 2.0 V, BCP 2.50 V cell, 0.5 A, 0.1 kWh, 2.5 V, 50 degC, SOC 50 %, BCL 2.0 V / 0.5 A CV | P1 SIL: 420 V, 100 A CC |

Deviations: voltages and currents far below any GB/T 27930 charging range; timing and message
behaviour are the Project 1 subset with its PROVISIONAL parameters. **No GB/T 27930 compliance or
certification is claimed.** Envelope derivation: `firmware/integration/p3_config.h` (the 5 %
load tolerance is an assumption: the load resistor tolerance is not recorded).

## 6 Diagnostics, event log, freeze frame

USART2 line protocol (`p3_diag.c`): commands PING VERSION STATUS ADC FAULT EVENTS FREEZE STOP
CLEAR `ARM <mV>` DISARM RESTART NVIC; responses `D <TAG> k=v ...` lines + one `OK`/`ERR` line.
Bounded 64-character command lines, non-printable or overlong lines rejected (ERR TOOLONG),
unknown commands ERR UNKNOWN, arguments checked (ERR PARAM), one response at a time (ERR BUSY),
STOP executed immediately even while another response is being sent. TX: whole lines into a
2 KiB ring or retried (never partial, never blocking); RX: 256-byte ring with overflow counter.

Event ring: latest 64 system events (BOOT, P1 step/phase, output commands, adapter state/refusal/
fault, converter state/fault, stop requests, communication timeout, CAN state, ARM/DISARM, CLEAR,
RESTART, operator stop, RX overflow, freeze, converter request results). The Project 1 TP/step log
(128 entries) stays enabled. Freeze frame: first fault trigger since boot/CLEAR (adapter fault,
converter fault, P1 timeout), with P1 phase/step/stop, adapter state/faults, last valid command,
measurement snapshot, CAN state/TEC/REC, reset flags, firmware version and CRC-32. RAM only;
the persistence record format (`p3_persist_encode/decode`) is host-tested, no flash backend is
linked (pending, see KNOWN_LIMITATIONS).

## 7 Changes relative to the source projects (all in new files)

* `main_p3.c` = `main_s4.c` + HAL init, P1 clock, FDCAN/USART, P3 application; ISR unchanged
  except one store of the sample time (`s_tel_t_ms = uwTick`, inspection P02); busy-waits
  removed; debugger mailbox limited to STOP; `Error_Handler` -> `s22_safe_halt`.
* `p3_ccm.ld` = S5-03C script with `main_p3.c.obj` as the ISR object and a 4 KiB minimum stack.
* Vector generator: SysTick, FDCAN1_IT0 and USART2 owned in addition to the P2 set; the other
  101 vectors stay safe-halt aliases.
* `cube/stm32g4xx_hal_conf.h` = P1 file with TICK_INT_PRIORITY 4 (was 0), PREFETCH_ENABLE 1 (as the
  P2 clock init), UART/DMA/EXTI HAL modules off.
* P2 converter capabilities built in: CLOSED_LOOP only (open loop and 8 V not built).

## 8 Unverified protocol behaviour of the Python vehicle

The vehicle simulator was checked against frames recorded from the Project 1 SIL and against the
Project 1 charger. Not verified against an independent reference: BEM generation (not
implemented), vehicle-side CCS/CRO timeouts (not implemented), CTS time-sync message (not part of
the P1 subset), BSM status-bit meanings beyond the recorded pattern, CEM field positions (taken
from the P1 subset).
