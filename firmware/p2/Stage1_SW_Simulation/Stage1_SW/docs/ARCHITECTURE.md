# Stage 1 software architecture — Project 2 Digital Buck (Rev B)

Status: **S1-1 (skeleton), S1-2 (configuration + PI), S1-3 (ramp), S1-4 (measurement), S1-5 (fault), S1-6 (converter), S1-7 (plant model), S1-8 (hardware emulation) and S1-9 (closed-loop simulation) implemented.** Later modules are planned only.
No physical hardware exists. Nothing in this software has been verified on hardware.

## 1. Layering

```text
include/, src/   p2_control  — hardware-independent control library
                 pure C11, float32 only, no heap, no global/static mutable state, no libc/libm calls,
                 no STM32 HAL / CMSIS / device headers. Built unchanged for the PC and the Cortex-M4F.
simulation/      averaged buck plant (S1-7) + emulated ADC/PWM/comparator (S1-8); double precision, host only
tests/           host unit/integration tests (CTest), never built for the MCU
cmake/           warnings, Cortex-M4F toolchain, portability gate
```

Dependency rule: `pi`, `ramp`, `meas` depend only on `config.h`; `fault` also uses the `meas.h` types. `converter` depends on them.
The simulation calls only the public converter API and never reads or writes controller internals.

| Module | State | Responsibility |
|---|---|---|
| `config.h` | **implemented** | Hardware parameters (`P2_HW_*`) separated from software configuration (`P2_CFG_*`); compile-time consistency checks |
| `pi.h/.c` | **implemented** | Positional PI, integrator in duty units, D8 directional anti-windup, validation |
| `ramp.h/.c` | **implemented (S1-3)** | Reference slew limiter, 40 V/s, start at 0 V (D5, D6); drift-free origin + k·step arithmetic |
| `fault.h/.c` | **implemented (S1-5)** | Persistence counters, latched fault mask, priority, D7 clear blockers; COMP1 level and break latch as separate inputs (D1, D3, D7, correction 2) |
| `meas.h/.c` | **implemented (S1-4)** | ADC scaling, current zero offset, load-voltage compensation (uncorrected value kept for D3) |
| `converter.h/.c` | **implemented (S1-6)** | OFF / SOFT_START / RUN / FAULT state machine, command handling (D4, D6, D7); commands passed per tick as an argument |
| `simulation/buck_model.*` | **implemented (S1-7)** | Averaged plant incl. R6, DCR, ESR, bleeder, divider, diode drop; RK4; host-only library `p2_sim` |
| `simulation/sim_hw.*` | **implemented (S1-8)** | Sensing filters, 12-bit ADC (via `meas_from_adc`), duty quantization + one-tick CCR preload, immediate disable, comparator/break emulation; host-only |
| `simulation/sim_loop.*`, `sim_main.c` | **implemented (S1-9)** | Closed-loop runner (S1-8 schedule) and scenario executable; host-only |

## 2. Approved decisions (baseline, do not change silently)

| ID | Decision | Where it applies |
|---|---|---|
| D1 | Average overcurrent = 3 **consecutive** samples above 1.0 A | `P2_CFG_OC_AVG_*`, fault module |
| D2 | At low input voltage 8 V may saturate at D = 0.80; report the limitation, no new fault | simulation reporting |
| D3 | Tracking OV uses the **uncorrected** output reading; armed in SOFT_START and RUN | fault module |
| D4 | STOP is accepted in SOFT_START | state machine |
| D5 | Setpoint changes in RUN are slew-limited (ramp always active) | ramp / state machine |
| D6 | Every start begins with a 0 V reference (and PI integrator 0) | state machine, `pi_reset(…, 0)` |
| D7 | CLEAR requires all fault causes inactive, COMP1 low and current < 0.1 A | `fault_clear_blockers()` (fault), used by CLEAR (converter) |
| D8 | PI anti-windup = directional conditional integration | `pi.c` (implemented) |

## 3. Architecture corrections for later stages (recorded, not yet implemented)

1. **Command mailbox concurrency.** Commands (start/stop/clear/set) are produced in thread context
   (UART, button) and consumed by the 10 kHz ISR. `volatile` alone is **not** sufficient: it
   guarantees neither atomicity of the command + value pair nor ordering. The command interface
   must use a verified mechanism: either a single-producer/single-consumer queue built on C11
   `<stdatomic.h>` (lock-free 32-bit atomics are available on Cortex-M4) with release/acquire
   ordering, or a short critical section (PRIMASK) around posting. The host tests must exercise the
   same API. Stage 1 (S1-6) passes the command as an argument of `converter_step()`; the
   mailbox is the Stage 2 boundary between main context and ISR. Each PI/ramp/fault instance is owned by exactly one context (the ISR) and is not
   re-entrant.
2. **COMP1 state vs TIM1 Break latch.** These are different signals and must be separate inputs:
   `comp1_output_high` (live comparator level, needed for CLEAR per D7) and
   `tim1_break_latched` (BIF flag / MOE cleared, the event that stopped the PWM). A break can be
   latched while COMP1 has already returned low, and COMP1 can be high while the break is still
   being processed. The fault module reports `FAULT_HW_OC` from the latch; CLEAR checks the live
   comparator.
3. **Duty semantics.** Every software duty value is the **conduction duty of the P-MOSFET Q1**
   (fraction of the PWM period Q1 is on), never the MCU pin high-time. The future PWM driver is the
   only place that maps conduction duty to TIM1 CCR1, taking into account centre-aligned PWM
   mode 2 (`CCR1 = ARR · (1 − D)` per Rev B), the inverting TC4426 driver and the P-channel
   polarity. That mapping must be unit-tested in Stage 2 (Rev B open issue C4).
4. **Input RC filter in protection timing.** The VIN sense divider has τ = 7.67 kΩ × 100 nF ≈
   0.77 ms. The input under/over-voltage response time is (filter delay to cross the threshold) +
   100 samples (10 ms persistence). The simulation must model this filter when evaluating input
   protection, and Stage 2 must measure it. The VOUT divider filter (τ ≈ 16.6 µs) likewise adds
   phase to the control loop and must be in the simulation.

## 4. Numerical conventions

* `float` (IEEE-754 binary32) throughout the control library; every literal carries `f`.
  `-Wdouble-promotion -Werror` on all targets; the Cortex-M4F archive is checked by
  `cmake/check_no_double.cmake` (no `__aeabi_d*`, no libc/libm symbol).
* Thresholds use strict comparisons ("above", "below").
* Persistence is counted in control samples (100 µs); integer sample counts are compile-time
  checked against the Rev B times.
* The plant simulation (later) uses `double`; only the controller interface is float.

## 5. Known stability caveat (from the takeover report)

With the ideal lossless plant (no R6, no DCR, no ESR) the Rev B gains are marginally **unstable**
in discrete time (max |z| ≈ 1.006, 1-sample CCR latch + ZOH). With R6 + DCR included the loop is
stable (max |z| ≈ 0.977). S1-9 confirmed stable closed-loop regulation with the non-ideal nominal
plant; a bounded DPWM quantization limit cycle (8-15 mV p-p) remains (report 17.5). The plant model must include these resistances, and the gains (N3) must be
validated over a tolerance sweep in Stage 1.4+. The PI module itself is gain-agnostic.

## 6. Integration correction S1-6 (input-voltage faults in OFF)

VIN UV/OV latch only in SOFT_START and RUN. In OFF and FAULT they are reported in the present mask
(blocking CLEAR) but never latch, so an idle converter without supply stays in OFF. START requires
10.5 V ≤ VIN ≤ 13.5 V.
