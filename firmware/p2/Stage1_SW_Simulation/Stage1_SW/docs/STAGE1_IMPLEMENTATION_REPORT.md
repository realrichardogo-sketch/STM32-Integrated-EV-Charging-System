# Stage 1 implementation report — S1-1 (skeleton), S1-2 (configuration + PI), S1-3 (ramp), S1-4 (measurement), S1-5 (fault), S1-6 (converter), S1-7 (plant model), S1-8 (hardware emulation), S1-9 (closed loop), Stage 1 finalization

Project 2 Digital Buck, Rev B · 2026-11-24 · Scope as authorized per stage (S1-1 + S1-2, then S1-3 … S1-9).
No hardware was connected or operated. No hardware function is claimed as verified.
`Doc/` and `hardware/Project2_Digital_Buck_RevB/` were not modified (manifests re-verified before
and after). No Git repository was initialized.

## 1. Files created (all under `~/projects/project2/Stage1_SW/`)

| File | Purpose |
|---|---|
| `CMakeLists.txt` | C11 project, `p2_control` static library, CTest, sanitizer option, Cortex-M4F post-build gate |
| `CMakePresets.json` | presets `debug`, `release`, `asan` (ASan+UBSan), `arm-cm4f` |
| `cmake/P2Warnings.cmake` | strict warning set shared by host and ARM targets |
| `cmake/arm-none-eabi-cortex-m4f.cmake` | STM32G474RE toolchain file (Cortex-M4F, FPv4-SP, hard-float ABI) |
| `cmake/check_no_double.cmake` | portability gate: no soft-double helper, no libc/libm symbol in the archive |
| `include/config.h` | `P2_HW_*` hardware parameters vs `P2_CFG_*` software configuration; `_Static_assert` checks |
| `include/pi.h`, `src/pi.c` | positional PI controller |
| `tests/test_util.h` | dependency-free test macros |
| `tests/test_framework_smoke.c` | proves the test infrastructure detects failures |
| `tests/test_config.c` | run-time checks of the configuration against Rev B and D1–D8 |
| `tests/test_pi.c` | 22 PI unit tests |
| `tests/CMakeLists.txt` | test registration |
| `README.md`, `docs/ARCHITECTURE.md`, `docs/STAGE1_IMPLEMENTATION_REPORT.md` | documentation |

`build/` holds generated output only. An empty `.claude/.cc-writes/` folder was created by the
Claude Code harness when the shell entered the directory; it is not a project file and may be deleted.

## 2. Architecture implemented

* `p2_control`: hardware-independent C11 library (currently `pi.c`). It uses float32 only and has
  no heap, no global/static mutable state, no library calls and no HAL/CMSIS/device headers. The
  same archive builds for the host and for the Cortex-M4F.
* `config.h`: hardware facts (`P2_HW_*`: L, DCR, C, R6 shunt, divider ratios, TIM1 set-up,
  1.5 A hardware OC) are kept separate from software configuration (`P2_CFG_*`: 10 kHz / 100 µs,
  duty 0–0.80, Kp/Ki, 40 V/s ramp, 2–8 V setpoints, all Rev B fault thresholds and persistence
  counts, D1/D3/D7 annotated). Integer timing relations are checked at compile time; float
  relations are checked in `test_config`.
* Decisions D1–D8 and the four architecture corrections (mailbox atomicity, COMP1 vs break latch,
  conduction-duty semantics, VIN RC filter in protection timing) are recorded in
  `docs/ARCHITECTURE.md` for the later stages. None of those future modules was implemented.

## 3. PI mathematical implementation

Positional form, executed once per Ts (default 100 µs). e_k = reference − measurement (volts).
The integrator I is stored in **duty units**.

```text
e_k      = clamp(error, ±1e4 V)                  (non-finite error: see §4)
p_k      = Kp · e_k
u_test   = p_k + I_{k-1}
inhibit  = (u_test > D_max ∧ e_k > 0) ∨ (u_test < D_min ∧ e_k < 0)
I_k      = inhibit ? I_{k-1} : clamp(I_{k-1} + (Ki·Ts) · e_k, D_min, D_max)
u_k      = clamp(p_k + I_k, D_min, D_max)        → returned duty (Q1 conduction duty)
```

* Ki·Ts is precomputed at init. With the defaults it is 21 × 100e-6 = 0.0021 duty per volt per
  sample. A 1 V error from rest gives u = 0.0121, which is tested.
* Initialization: `pi_init` validates the parameters and sets integrator = output = D_min (0). On
  NULL or invalid parameters, a non-NULL object is left NOT initialized.
* Reset: `pi_reset(pi, I0)` sets the integrator to I0 clamped to [D_min, D_max]. A non-finite I0
  is rejected (integrator = D_min, returns `PI_ERR_PARAM`). It clears the saturation flags. Every
  start uses I0 = 0 (D6).
* Not-initialized or NULL object: `pi_step` returns 0.0 (Q1 off) and changes nothing.
* Validation: Kp ∈ [0, 1000], Ki ∈ [0, 1e6], Ts ∈ [1e-7, 1] s, all finite,
  0 ≤ D_min < D_max ≤ 1. Under these bounds every product is finite (≤ 1e10).
* No derivative term, no feed-forward, nothing beyond the authorized PI.

## 4. Anti-windup implementation (D8)

Directional conditional integration, with saturation judged on **present P term + previous
integrator**:

* Saturated high and the error pushes higher → no integration.
* Saturated low and the error pushes lower → no integration.
* The error drives back toward the range → integrate immediately. Recovery starts on the first
  sample; `test_recovery_from_upper/lower` check this.
* The integrator is also clamped to [D_min, D_max].
* Comparisons are strict. An output exactly at a limit still integrates, and the clamp holds it.
* Consequence: with Kp > 0 the integrator holds just enough for P + I to reach the limit (e.g.
  ≈ 0.78 for e = +2 V). It does not wind up to the limit.
* Non-finite error: integrator held, output forced to D_min, `nonfinite_errors` incremented.
  Normal operation resumes with the next finite sample.

**Design review finding (corrected before testing):** my first draft judged saturation on the
*candidate* integrator (I_{k-1} + Ki·Ts·e). That variant skips a large but legitimate integral
step entirely and can leave the output stuck below the limit while the error stays positive. It
was replaced by the rule above. The regression test `test_large_integral_step_reaches_limit`
guards it.

## 5. Tool versions (actual)

```text
gcc (Ubuntu 11.4.0-1ubuntu1~22.04.3) 11.4.0
arm-none-eabi-gcc (15:10.3-2021.07-4) 10.3.1 20210621 (release)
cmake version 3.22.1 · ninja 1.10.1 · ctest version 3.22.1
```

## 6. Build results (actual)

All presets were configured from a clean `build/` directory. Every compile ran with `-Werror` and
the full warning set (`-Wall -Wextra -Wpedantic -Wconversion -Wsign-conversion -Wdouble-promotion
-Wfloat-equal -Wfloat-conversion -Wshadow -Wcast-qual -Wcast-align -Wstrict-prototypes
-Wmissing-prototypes -Wold-style-definition -Wundef -Wformat=2 -Wswitch-enum -Wvla
-Wredundant-decls -Wnull-dereference -fno-common`). There were **0 warnings and 0 errors** in
`debug` (-O0 -g), `release` (-O2 -DNDEBUG), `asan` (-fsanitize=address,undefined
-fno-sanitize-recover=all) and `arm-cm4f`.

## 7. Unit-test results (actual CTest output)

```text
--- debug    100% tests passed, 0 tests failed out of 3
--- release  100% tests passed, 0 tests failed out of 3
--- asan     100% tests passed, 0 tests failed out of 3   (ASan + UBSan, leak detection on)

test_pi:              22 tests, 12250 checks, 0 failures
test_config:           5 tests,    32 checks, 0 failures
test_framework_smoke:  2 tests,     6 checks, 0 failures
```

Sanitizer evidence:
* The `asan` test_pi binary contains 27 ASan/UBSan runtime references, and its compile command
  carries `-fsanitize=address,undefined`.
* A throwaway signed-overflow program, built with the same flags in `$TMPDIR` (outside the
  project), was stopped by UBSan with exit status 1.

PI requirement coverage (authorization §4):

| # | Requirement | Tests |
|---|---|---|
| 1 | Init valid | `test_init_valid_defaults`, `test_init_reports_rev_b_first_step` |
| 2 | Reset | `test_reset_behaviour` (clamping, NaN/Inf rejected, reproduces fresh trajectory) |
| 3 | P-only | `test_proportional_only` |
| 4 | Integral accumulation | `test_integral_accumulation` (exact first step, 100 steps, 21 × 0.01 V × 0.1 s = 0.021) |
| 5 | Ts scaling | `test_control_period_scaling` (bit-exact 2·Ts; equal integral for equal elapsed time) |
| 6 / 7 | Lower / upper saturation | `test_lower_saturation`, `test_upper_saturation` |
| 8 | Integrator clamping | `test_integrator_clamping`, `test_integrator_invariant_random` (200 000 random steps, 0 violations) |
| 9 / 10 | Anti-windup high / low | `test_antiwindup_upper`, `test_antiwindup_lower` (integrator bit-identical after 1000 saturated steps) |
| 11 / 12 | Recovery high / low | `test_recovery_from_upper`, `test_recovery_from_lower` (first reversed sample leaves saturation) |
| 13 | Zero error | `test_zero_error` (10 000 steps incl. −0.0, integrator bit-identical) |
| 14 | Invalid configuration | `test_invalid_parameters` (18 invalid sets + valid boundary sets + re-init disables), `test_uninitialized_and_null`, `test_nonfinite_error`, `test_huge_finite_error` (±FLT_MAX, ±1e30, ±FLT_MIN) |
| 15 | No hidden global state | `test_independent_instances` (interleaved instances reproduce solo runs bit-exactly; caller params not modified) |
| — | Boundaries / regression | `test_exact_limit_boundary`, `test_large_integral_step_reaches_limit` |

One test expectation was corrected during the work. `test_recovery_from_upper` had first assumed
that the integrator reaches 0.80 under a +2 V error. Under D8 it correctly stops near 0.78 (P term
0.02). The test now asserts the exact bound 0.78 < I ≤ 0.78 + one integral step, and checks
recovery relative to the actual held value. The controller was not changed for this.

## 8. ARM portability results (actual)

```text
-- Check for working C compiler: /usr/bin/arm-none-eabi-gcc - skipped
-- P2: build type=MinSizeRel cross=TRUE sanitizers=OFF tests=OFF
[1/2] Building C object CMakeFiles/p2_control.dir/src/pi.c.obj
[2/2] Linking C static library libp2_control.a
-- Portability check PASSED: .../build/arm-cm4f/libp2_control.a has no undefined external symbols (no soft-double, no libc/libm).
   text    data     bss     dec     hex filename
    944       0       0     944     3b0 pi.c.obj
Tag_CPU_name: "7E-M"   Tag_FP_arch: VFPv4-D16   Tag_ABI_VFP_args: VFP registers
```

* Flags: `-mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard -ffunction-sections
  -fdata-sections`, MinSizeRel, the same warning set with `-Werror`. No HAL, no CMSIS, no linking.
* Disassembly: 54 single-precision `.f32` VFP instructions and **0** `.f64` / `__aeabi_d*`
  references.
* The gate is not vacuous: a throwaway archive containing a double operation (built in `$TMPDIR`)
  was rejected with `Portability check FAILED … __aeabi_d2f (double-precision helper)`.

## 9. Remaining limitations

* Only the PI controller exists. Ramp, fault monitor, measurement layer, state machine, buck plant
  and simulation runner are not implemented. Closed-loop behaviour is therefore **not** tested yet.
* The PI gains are Rev B starting values (N3). They are not validated. The takeover analysis shows
  the ideal lossless plant is marginally unstable with them; the plant model must include
  R6 + DCR + ESR (see ARCHITECTURE §5).
* A PI instance is not re-entrant. The concurrency design for commands is specified (correction 1)
  but not implemented.
* No coverage measurement (gcovr/lcov are not installed; no installation was authorized).
* No static analyser (cppcheck/clang-tidy not installed). The strict warning set and sanitizers are
  the substitute.
* Host float behaviour was checked on x86-64 SSE. MCU execution has not been run (no target or
  simulator in this stage); only compilation and ABI were checked.
* No version control yet (Git setup is to be handled separately per the authorization).

## 10. Recommended next task (as written after S1-2; superseded by section 11.9)

**Stage 1.3 — Ramp and Fault modules**, after owner authorization:

* `ramp.h/.c`: 40 V/s slew limiter, exact 2000-sample 0→8 V, snap-to-target, retarget in RUN (D5),
  reset to 0 V on every start (D6).
* `fault.h/.c`: consecutive-sample persistence counters per fault (OV_ABS 2, OV_TRACK 20 on the
  uncorrected reading armed in SOFT_START/RUN (D3), OC_AVG 3 (D1), VIN_UV/VIN_OV 100,
  NO_OUTPUT 1000 in RUN only). Separate COMP1-level and break-latch inputs (correction 2). A
  `fault_active_causes()` helper for D7 CLEAR.
* Each module gets unit tests at the same standard (N−1/N boundaries, counter reset, strict
  thresholds), with the same four build configurations and the ARM gate.


---

## 11. S1-3 — Ramp module (soft start and reference slew limiter)

2026-11-24 · Scope as authorized: ramp only. No measurement, fault, state-machine, plant or
simulation code was written. The S1-2 baseline (`config.h`, `pi.h`, `pi.c`, `test_pi.c`,
`test_config.c`) is byte-identical to before (SHA-256 verified). `Doc/` and the hardware working
copy were not touched.

### 11.1 Files

| File | Change |
|---|---|
| `include/ramp.h`, `src/ramp.c` | new |
| `tests/test_ramp.c` | new (17 tests) |
| `CMakeLists.txt` | `src/ramp.c` added to `p2_control` |
| `tests/CMakeLists.txt` | `test_ramp` registered |
| `README.md`, `docs/ARCHITECTURE.md` (module status row), this report | updated |

### 11.2 API (and the deviations from the earlier sketch)

```c
typedef enum { RAMP_OK, RAMP_ERR_NULL, RAMP_ERR_PARAM, RAMP_ERR_NOT_INIT } ramp_status_t;
typedef struct {
    float step_v, value_v, target_v;   /* as sketched */
    float origin_v;                    /* added: reference at the last reset/retarget */
    uint32_t n_steps;                  /* added: steps since origin_v */
    uint32_t init_marker;              /* added: initialized marker (PI convention) */
} ramp_t;
ramp_status_t ramp_init(ramp_t *r, float rate_vps, float ts_s);
ramp_status_t ramp_reset(ramp_t *r, float value_v);
ramp_status_t ramp_set_target(ramp_t *r, float target_v);
float         ramp_step(ramp_t *r);
bool          ramp_at_target(const ramp_t *r);
```

Reasons for the minimal deviations:

1. **Return status instead of `void`** for init/reset/set_target. The required input validation
   (NULL, invalid rate/period, NaN/Inf, invalid targets) must be reportable, and the existing PI
   module already uses this convention (`*_ERR_NULL / _PARAM / _NOT_INIT`).
2. **`origin_v` and `n_steps`.** Measured during design: plain `value += 0.004f` accumulation
   drifts by about 1.5e-4 V over 2000 steps (7.99615 V instead of 7.996 V after 1999 steps).
   0 → 2 V then takes **501** steps instead of the required 500. Recomputing `origin ± k·step`
   removes the drift. A mutation test confirms the accumulation variant fails the suite (11.4).
3. **`init_marker`** distinguishes an initialized object from garbage or a failed init, as in `pi_t`.

Contract:
* `ramp_init` validates rate ∈ (0, 1e6] V/s and Ts ∈ [1e-7, 1] s (finite), and requires
  step ≥ 1e-5 V, so every step makes progress and k stays exactly representable. It starts at
  value = target = 0 V.
* `ramp_reset(v)` sets value = target = v. v must be in [0, 8] V; 0 V is the start-up reference
  (D6) and is not a setpoint. An invalid v gives value = target = 0 V and `RAMP_ERR_PARAM`.
* `ramp_set_target(t)` requires t ∈ [2, 8] V. It changes only the target, never the present
  value (D5). An invalid t is rejected and the old target is kept. Re-sending the same target
  does not restart the timing.
* `ramp_step` on a NULL or not-initialized object returns 0 V. `ramp_at_target` returns false then.

### 11.3 Mathematics

```text
step_v = rate · Ts = 40 V/s × 100 µs = 0.004 V   (float32: 0.0039999997)
each call:  d = |target − value|
            if d ≤ step_v · (1 + 1e-3):  value = target                     (snap, exact, no overshoot)
            else:                         k = k + 1
                                          value = origin + k·step_v  (rising)  or  origin − k·step_v (falling)
reset / retarget:  origin = value, k = 0
```

* The snap tolerance (1e-3 of a step = 4 µV) absorbs the single rounding of `origin ± k·step`.
  The final step therefore lands exactly on the target with no extra 1-ULP step.
* A move happens only when d exceeds one step plus the tolerance, so the value can never pass
  the target.
* k ≤ 8 V / 1e-5 V = 8e5 < 2²⁴, so `(float)k` is exact.

Resulting step counts (tested): 0→2 V **500** (50 ms), 0→5 V **1250** (125 ms), 0→8 V **2000**
(200 ms), 8→2 V **1500** (150 ms).

### 11.4 Tests (`tests/test_ramp.c`, actual output)

```text
[PASS] test_init                       [PASS] test_hold_after_completion
[PASS] test_reset                      [PASS] test_retarget_during_upward
[PASS] test_ramp_0_to_2                [PASS] test_retarget_during_downward
[PASS] test_ramp_0_to_5                [PASS] test_already_at_target
[PASS] test_ramp_0_to_8                [PASS] test_invalid_rate
[PASS] test_exact_2000_steps_0_to_8    [PASS] test_invalid_period
[PASS] test_ramp_8_to_2                [PASS] test_nonfinite_and_out_of_range
[PASS] test_no_overshoot_non_multiple  [PASS] test_null_pointers
                                       [PASS] test_independent_instances
17 tests, 207468 checks, 0 failures
```

| # | Requirement | How it is checked |
|---|---|---|
| 1 | Init | step = 40·1e-4 bit-exact; value = target = 0 V; no motion without a target |
| 2 | Reset to 0 | mid-ramp reset → 0 V; the next start takes the full 500 steps again |
| 3–5 | 0→2/5/8 V | intermediate values at k = 1, 2, 10, 100, N/2, N−1 equal k·4 mV (±2 µV); final step bit-exact; step count and duration |
| 6 | Exactly 2000 steps | after 1999 steps not at target and 7.996 V (±2 µV); step 2000 = 8.0 V bit-exact; step 2001 unchanged |
| 7 | 8→2 V | 7.996 after 1 step, 5.0 V at 750, 2.004 V at 1499, 2.0 V exactly at 1500 |
| 8 | No overshoot | every step of every ramp checked for ≤ 1 step of motion, monotonicity, never past the target; 0→2.0021 V final 2.1 mV snap; 300 random start/target pairs |
| 9 | Held after completion | 10 000 extra steps bit-identical |
| 10 | Retarget while rising | value unchanged at the retarget instant; continues from 4.0 V; reversal 6 V→2 V without a jump; same target re-sent does not restart timing (1900 remaining steps) |
| 11 | Retarget while falling | 6 V → new 3 V target; reversal at 2.5 V toward 7 V (2.504 V next step, 1125 steps total) |
| 12 | Already at target | 1000 steps bit-identical; target inside the snap tolerance reached in one step |
| 13 | Invalid rate | 0, −0, negative, too large, step < 1e-5 V; rejected object returns 0 V and refuses other calls; re-init with a bad rate disables a working ramp |
| 14 | Invalid Ts | 0, negative, below/above bounds |
| 15 | NaN/Inf/out of range | rate/Ts NaN/±Inf; targets NaN, ±Inf, 0, 1.999, 8.001, −2, FLT_MAX rejected (target and value unchanged); reset NaN/±Inf/−0.001/8.001 → safe 0 V |
| 16 | NULL | every function; zero-initialized never-initialized object |

**Mutation check of the tests** (throwaway copies built only in `$TMPDIR`, project unchanged):
* The naive accumulation variant fails 8+ tests (durations, exact endpoints, retargeting).
* A snap rule without tolerance (`d < step`) also fails 8+ tests.
The suite therefore detects exactly the defects the design had to avoid.

### 11.5 Build results (clean `build/`, actual)

| Configuration | Warnings / errors (`-Werror`, full warning set) | CTest |
|---|---|---|
| `debug` (-O0 -g) | 0 / 0 | 4/4 passed |
| `release` (-O2) | 0 / 0 | 4/4 passed |
| `asan` (ASan + UBSan, leak detection) | 0 / 0 | 4/4 passed |
| `arm-cm4f` (Cortex-M4F, FPv4-SP, hard-float, MinSizeRel) | 0 / 0 | not run (cross build); portability gate executed |

ARM evidence (actual):

```text
-- Portability check PASSED: .../build/arm-cm4f/libp2_control.a has no undefined external symbols (no soft-double, no libc/libm).
   text    data     bss     dec     hex filename
    944       0       0     944     3b0 pi.c.obj
    556       0       0     556     22c ramp.c.obj
   1500       0       0    1500     5dc (TOTALS)
pi: f32=54 f64/aeabi_d=0     ramp: f32=35 f64/aeabi_d=0
```

### 11.6 PI and configuration regression

`test_pi` (22 tests, 12 250 checks), `test_config` (5 tests, 32 checks) and `test_framework_smoke`
(2 tests, 6 checks) still pass with 0 failures in all three host configurations. `pi.c` is
unchanged, and its ARM object is the same 944 bytes.

### 11.7 Remaining limitations

* The ramp is verified in isolation only. Its interaction with the PI loop and the plant (tracking
  lag ≈ 0.16 V predicted during the 40 V/s ramp, overshoot at ramp end) is untested until the
  closed-loop simulation exists.
* Target range 2–8 V and reset range 0–8 V are taken from `config.h`, not per instance. That is
  sufficient for this converter, but not a general-purpose ramp.
* The final step is shorter than 4 mV when the distance is not a multiple of the step. This is
  intended (exact snap, no overshoot).
* Not re-entrant: one owner context per instance (see ARCHITECTURE correction 1).
* As before: no coverage tool or static analyser available (not installed, not authorized).

### 11.8 Unrelated observations (documented, not acted on)

* None affecting the code. The empty harness-created `.claude/` folder in `Stage1_SW/` remains
  (not a project file).

### 11.9 Recommended next step (as written after S1-3; done in section 12)

**S1-4 — Measurement module** (ADC counts → volts/amps using the `P2_HW_*` ratios, zero-current
offset calibration, and load-voltage compensation v_load = v_meas − i·R6, with the uncorrected
reading kept for protection per D3). Begin only after explicit authorization.

## 12. S1-4 — Measurement module (ADC scaling, current offset, shunt-drop compensation)

Authorization: S1-4 only. No ADC driver, fault logic, state machine or plant model was written.
PI and ramp sources are byte-identical to S1-3 (SHA-256 re-checked). `Doc/` and `hardware/` unchanged.

### 12.1 Files

| File | Change |
|---|---|
| `include/meas.h`, `src/meas.c` | new |
| `tests/test_meas.c` | new (15 tests) |
| `CMakeLists.txt` | `src/meas.c` added to `p2_control` |
| `tests/CMakeLists.txt` | `test_meas` registered |
| `README.md`, `docs/ARCHITECTURE.md`, this report | status updated |

### 12.2 Interfaces

The proposed `adc_raw_t {vout, vin, iout}`, `meas_t {vout_meas_v, vout_load_v, vin_v, iout_a}` and
`meas_cal_t {current_offset_a}` are used unchanged. Functions (all return `meas_status_t`:
`MEAS_OK / MEAS_ERR_NULL / MEAS_ERR_PARAM / MEAS_ERR_RANGE`, same pattern as `pi` and `ramp`):

```c
meas_status_t meas_cal_init(meas_cal_t *cal);                                   /* offset 0 A */
meas_status_t meas_cal_set_offset_a(meas_cal_t *cal, float offset_a);          /* 0..0.1 A */
meas_status_t meas_cal_set_offset_from_adc(meas_cal_t *cal, uint16_t iout_counts);
meas_status_t meas_from_adc(const meas_cal_t *cal, const adc_raw_t *raw, meas_t *out);
meas_status_t meas_from_physical(const meas_cal_t *cal, float vout_meas_v, float vin_v,
                                 float isense_a, meas_t *out);
```

The module is stateless: `meas_cal_t` is plain data owned by the caller, with no init marker.
The offset is checked on every conversion, so a zero-initialized `meas_cal_t` is valid (0 A).

### 12.3 Conversion formulas and units

All constants come from `config.h` (`P2_HW_ADC_VREF_V`, `P2_HW_ADC_FULL_SCALE_COUNTS`,
`P2_HW_VOUT_DIVIDER_RATIO`, `P2_HW_VIN_DIVIDER_RATIO`, `P2_HW_ISENSE_GAIN_V_PER_A`,
`P2_HW_R_SHUNT_OHM`); no value is duplicated.

| Quantity | Formula | Full scale (4095) | 1 count |
|---|---|---|---|
| `vout_meas_v` [V] | n · 3.3/4095 / (2.2/9.0) | 13.5 V | 3.30 mV |
| `vin_v` [V] | n · 3.3/4095 / (10/43) | 14.19 V | 3.47 mV |
| sensed current [A] | n · 3.3/4095 / 1.6 | 2.0625 A | 0.504 mA |
| `iout_a` [A] | max(sensed − offset, 0) | | |
| `vout_load_v` [V] | vout_meas_v − iout_a · 0.1 Ω | | |

The physical path takes the *sensed* quantities: the divider-referred output vs GND, the input,
and the current as the amplifier reports it, offset included. It then applies the same offset,
clamping and compensation, so the simulation exercises the identical back end.

### 12.4 Zero-offset treatment

* The offset is stored in amps, valid range 0 … 0.1 A (198 counts). It can be set directly or from
  a zero-current ADC reading (`meas_cal_set_offset_from_adc`, intended for the PWM-off measurement
  in Stage 2). An invalid value is rejected and the previous offset kept.
* It is subtracted identically in both paths.
* A result below 0 A (offset or noise) is clamped to 0 A. An asynchronous buck cannot source
  negative output current, and the clamp keeps `vout_load_v ≤ vout_meas_v`.
* A corrupted stored offset (non-finite or out of range) gives `MEAS_ERR_PARAM`, and 0 A is used.
  This reads high, which is conservative for overcurrent.
* Currents below about **30 mA** are not reliable until the offset is calibrated on hardware
  (OPAMP3 input offset × 16). The OPAMP output cannot go below 0 V, so a negative amplifier
  offset is not observable at all. **No current-measurement accuracy has been verified.**

### 12.5 Voltage compensation

`vout_load_v = vout_meas_v − iout_a · R6` gives 20 / 50 / 80 mV at 0.2 / 0.5 / 0.8 A (tested).
Both values are returned:
* `vout_load_v` is the future PI feedback.
* `vout_meas_v` is untouched and is for software OV protection (D3).

The compensation is in the measurement module, not in the PI module.

Out-of-range inputs saturate to the sensor range: count > 4095, a physical value < 0 or above
full scale, or a non-finite value (which goes to *full scale*). The result is `MEAS_ERR_RANGE`.
Full scale exceeds the output-OV, input-OV and overcurrent thresholds, so a corrupt reading errs
toward tripping protection. NULL inputs with a valid `out` likewise yield full-scale readings.

### 12.6 Tests (`tests/test_meas.c`, actual output)

```text
== test_meas ==
[PASS] test_zero_adc               [PASS] test_compensation_0a5
[PASS] test_vout_conversion        [PASS] test_compensation_0a8
[PASS] test_vin_conversion         [PASS] test_uncorrected_preserved
[PASS] test_current_conversion     [PASS] test_invalid_offset
[PASS] test_full_scale             [PASS] test_invalid_inputs
[PASS] test_offset_correction      [PASS] test_null_pointers
[PASS] test_negative_current_clamped [PASS] test_independence
[PASS] test_compensation_0a2
15 tests, 182 checks, 0 failures
```

The 13 required cases map to the tests one-to-one; case 12 is split into offset, input and NULL
tests. Expected values are decimal literals computed offline, for example 1517 counts → 5.0010989 V,
3463 → 11.999993 V, 993 → 0.50013736 A. Tolerances:
* 2 µV/µA for float rounding.
* ½ LSB where a nominal value (5 V, 12 V, 0.5 A, 20/50/80 mV) is compared with its quantized reading.

Both the ADC path and the physical path are tested, and they are cross-checked against each other.

**Mutation check** (throwaway copies in `$TMPDIR`, project unchanged). Each defect is detected:

| Mutation | Failures |
|---|---|
| negative-current clamp removed | 4 |
| compensation sign flipped | 17 |
| offset not subtracted | 10 |
| non-finite input mapped to 0 instead of full scale | 6 |
| VIN scaled with the VOUT ratio | 5 |
| counts > 4095 not saturated | 9 |

### 12.7 Build and ARM portability results (clean `build/`, actual)

| Configuration | Warnings / errors | CTest |
|---|---|---|
| `debug` | 0 / 0 | 5/5 passed |
| `release` | 0 / 0 | 5/5 passed |
| `asan` (ASan + UBSan) | 0 / 0 | 5/5 passed |
| `arm-cm4f` | 0 / 0 | not run (cross build); portability gate executed |

```text
-- Portability check PASSED: .../build/arm-cm4f/libp2_control.a has no undefined external symbols (no soft-double, no libc/libm).
   text    data     bss     dec     hex filename
    944       0       0     944     3b0 pi.c.obj
    556       0       0     556     22c ramp.c.obj
    762       0       0     762     2fa meas.c.obj
   2262       0       0    2262     8d6 (TOTALS)
pi: f32=54 f64/aeabi_d=0   ramp: f32=35 f64/aeabi_d=0   meas: f32=43 f64/aeabi_d=0
```

Regression: the other suites still pass with 0 failures in all three host configurations.

| Suite | Tests | Checks |
|---|---|---|
| `test_ramp` | 17 | 207 468 |
| `test_pi` | 22 | 12 250 |
| `test_config` | 5 | 32 |
| `test_framework_smoke` | 2 | 6 |

The PI and ramp ARM objects are the same size as before.

### 12.8 Known limitations

* Ideal scaling only: nominal resistor ratios and a 3.3 V reference. There is no gain calibration
  and no correction for divider tolerance, VREF error, ADC INL/DNL or OPAMP gain error. None of
  these has been measured.
* The R6 compensation assumes the nominal 0.1 Ω and that all load current returns through R6
  (Rev B topology).
* No filtering or averaging. The reading is one sample taken mid off-time (Rev B timing). The
  sensed current approximates the average inductor current only if that sample timing holds.
* `vout_load_v` can be slightly negative at very low voltage with non-zero current. It is left
  unclamped because it is a feedback value, not a protection value.
* `MEAS_ERR_*` is reported but not yet acted on. The state machine and fault module (later stages)
  must treat any status other than `MEAS_OK` as a fault.
* Current offset limit 0.1 A is a plausibility bound chosen in S1-4, not a hardware specification.

### 12.9 Recommended next task (as written after S1-4; done in section 13)

**S1-5 — Fault module.** It covers persistence counters and the fault bits for OV absolute and
tracking (uncorrected reading, D3), average OC (D1), VIN UV/OV, no-output, and HW-OC reporting
from the TIM1 break latch (correction 2). Begin only after explicit authorization.

## 13. S1-5 — Fault detection and latching module

Authorization: S1-5 only. No converter state machine, PWM, drivers or plant model was written.

### 13.1 Initial audit of the pre-existing fault files

`include/fault.h` and `src/fault.c` were present in the S1-4 export. They were **not** part of S1-4.
They are partial S1-5 drafts written by the implementer in an S1-5 session that the owner
interrupted after the S1-4 report was complete. That is why they were missing from the S1-4 report
and from CMake.

Initial state (SHA-256 `e65c0432e47a…` / `2373c0d22207…`, 118 + 131 lines):

* They compiled warning-free on the host with the strict flag set. They had never been tested.
* Covered: measurement error (immediate), absolute OV (2), OC (3, D1), VIN OV and UV (100). Also
  consecutive-sample counters, the latched mask, priority by code number, and a clear that refused
  on present conditions or current ≥ 0.1 A.
* Missing: tracking OV, no-output, arming, the hardware break and comparator inputs, and the D7
  comparator and break-recovery conditions. There was no clear-blocker reporting.
* Interface: `fault_evaluate(f, mstat, meas)` could not carry the reference, the arming state or
  the hardware inputs.

Disposition: the counter, latching, priority and fail-safe-getter logic was reused. The interface
was replaced by a single `fault_input_t`, and the missing faults and clear conditions were added.
The S1-4 baseline was hash-verified intact before work began.

### 13.2 Files

| File | Change |
|---|---|
| `include/fault.h`, `src/fault.c` | completed (see 13.1); final SHA-256 `ca53b4b7cb50…` / `377a7de65bf4…` |
| `tests/test_fault.c` | new (15 tests) |
| `CMakeLists.txt` | `src/fault.c` added to `p2_control` (one line) |
| `tests/CMakeLists.txt` | `test_fault` registered (one line) |
| `README.md`, `docs/ARCHITECTURE.md`, this report | status and module description |

The other 17 protected files (config, PI, ramp, measurement, their tests, the test framework,
presets and cmake scripts) are byte-identical to their pre-S1-5 hashes.

### 13.3 Interface

```c
typedef enum { FAULT_ARM_OFF, FAULT_ARM_SOFT_START, FAULT_ARM_RUN } fault_arm_t;
typedef struct {
    meas_status_t meas_status; meas_t meas;   /* one measurement sample and its status        */
    float vref_v;                             /* ramp reference, 0..8 V                       */
    fault_arm_t arm;                          /* converter state, for arming only             */
    bool hw_comp_active;                      /* live COMP1 level (simulated on the PC)       */
    bool hw_break_latched;                    /* TIM1 break flag (simulated on the PC)        */
} fault_input_t;

fault_status_t fault_init(fault_t *f);
fault_status_t fault_evaluate(fault_t *f, const fault_input_t *in);
uint32_t       fault_clear_blockers(const fault_t *f);   /* FAULT_CLR_* bits, 0 = may clear */
fault_status_t fault_clear(fault_t *f);                  /* FAULT_ERR_ACTIVE if blocked     */
uint32_t       fault_latched_mask(const fault_t *f);
uint32_t       fault_present_mask(const fault_t *f);
fault_code_t   fault_primary(const fault_t *f);
```

The module now depends on `meas.h` (types only) as well as `config.h`.

### 13.4 Supported fault conditions

All thresholds come from `config.h`; no threshold was added. Comparisons are strict, per Rev B.

| Code (priority) | Condition | Armed | Persistence |
|---|---|---|---|
| `FAULT_INPUT` (1) | input NULL, `vref_v` non-finite or outside 0–8 V, `arm` invalid | always | immediate |
| `FAULT_MEAS` (2) | `meas_status != MEAS_OK` or a non-finite `meas` field | always | immediate |
| `FAULT_HW_OC` (3) | `hw_break_latched` | always | immediate |
| `FAULT_OUT_OV` (4) | `vout_meas_v` > 9.0 V (uncorrected, D3) | always | 2 |
| `FAULT_TRACK_OV` (5) | `vout_meas_v` > `vref_v` + 1.0 V (uncorrected, D3) | SOFT_START, RUN | 20 |
| `FAULT_OUT_OC` (6) | `iout_a` > 1.0 A | always | 3 consecutive (D1) |
| `FAULT_VIN_OV` (7) | `vin_v` > 13.5 V | always | 100 |
| `FAULT_VIN_UV` (8) | `vin_v` < 10.0 V | always | 100 |
| `FAULT_NO_OUTPUT` (9) | `vout_load_v` < 0.5 × `vref_v` | RUN | 1000 |

`FAULT_INPUT` is the only code not in the authorization table. It is not a new protection
threshold: it reports a malformed call from the future converter, such as a NaN reference. The
getters also report it for a NULL or uninitialized fault object, so such an object reads as faulted.

**Priority.** `fault_primary()` returns the lowest-numbered latched code, regardless of which fault
latched first. `fault_latched_mask()` returns every latched fault.

### 13.5 Persistence-counter behaviour

* There is one counter per persistent fault. It counts consecutive samples with the condition and
  latches the fault when it reaches its count (N−1 samples: no trip, N: trip). It saturates at N.
* A valid sample without the condition resets the counter to 0. Disarming does the same: tracking
  OV in OFF, and no-output outside RUN.
* A sample with `FAULT_INPUT` or `FAULT_MEAS` carries no trustworthy values. The measurement-based
  counters and present bits are left unchanged; a bad sample can neither advance nor reset a
  counter. The hardware inputs are still evaluated on that sample.

### 13.6 Latching and recovery semantics

* **Present vs latched.** The present mask holds the conditions on the last sample, without
  persistence. `FAULT_HW_OC` is present while the comparator is active or the break is latched.
  The latched mask is sticky until a successful `fault_clear()`.
* **Hardware break, three separate signals.**
  * `hw_comp_active` is the live comparator level. It never latches on its own, but it is present
    and blocks clearing.
  * `hw_break_latched` is the TIM1 event. It latches `FAULT_HW_OC` immediately.
  * `FAULT_HW_OC` is the software record.
* **Clear (D7).** `fault_clear_blockers()` is judged on the last evaluated sample:

  | Blocker | Meaning |
  |---|---|
  | `CONDITION` | any condition present |
  | `MEAS` | last sample invalid, or no sample since init |
  | `CURRENT` | last valid `iout_a` not below 0.1 A; an invalid sample also sets it, so a measurement error is never treated as zero current |
  | `COMP` | comparator active |
  | `BREAK` | break flag still set |

  `fault_clear()` clears only the latched mask, and only when there are no blockers. Otherwise it
  returns `FAULT_ERR_ACTIVE` and changes nothing.
* **Responsibility.**
  * The hardware layer (Stage 2 driver, or the simulation) clears the TIM1 break flag only when
    COMP1 is low, keeps MOE off, and reports the new state on the next sample.
  * The fault module checks the blockers and clears the software latch.
  * The converter (S1-6) issues CLEAR in FAULT, goes to OFF, and needs a separate START.
* **No automatic restart.** The module has no output path to PWM. The tests prove that a
  successful clear changes only the latched mask.
* **Reset.** `fault_init()` is the power-on reset. A fresh object cannot be cleared until one valid
  sample is evaluated; with nothing latched, that is harmless.

### 13.7 Test outcomes (`tests/test_fault.c`, actual)

```text
[PASS] test_init_and_reset            [PASS] test_hw_break
[PASS] test_thresholds_table          [PASS] test_simultaneous_and_priority
[PASS] test_ov_uses_uncorrected       [PASS] test_stays_latched
[PASS] test_arming_tracking_ov        [PASS] test_clear_rejected
[PASS] test_arming_no_output          [PASS] test_clear_after_recovery
[PASS] test_measurement_error         [PASS] test_clear_changes_only_latch
[PASS] test_invalid_input             [PASS] test_null_and_uninit
                                      [PASS] test_repeatable
15 tests, 43167 checks, 0 failures
```

* **Threshold table** (six persistent faults, one row each):
  * A value exactly at the threshold never trips, even over 3N samples.
  * The adjacent float (`nextafterf`) is present but not latched after N−1 samples, and latched
    after N.
  * The sequence N−1 bad, 1 good, N−1 bad does not trip; one more bad sample trips.
* **Clear-rejection table** (seven unsafe cases, each with its exact blocker mask): condition
  present, measurement error, current = 0.1 A, current 0.5 A, comparator active, break latched,
  VIN UV present.
* **Hardware recovery sequence:**
  1. comparator active and break latched;
  2. comparator low, break still latched (clear refused);
  3. break cleared by the hardware layer (clear OK).

**Mutation check** (throwaway copies in `$TMPDIR`). 10 of 11 mutants were detected:

| Mutation | Failures |
|---|---|
| `≥` instead of `>` (OV) | 1 |
| `≤` instead of `<` (UV) | 1 |
| OV judged on `vout_load_v` | 11 |
| counter not reset | 9 |
| tracking OV armed only in RUN | 4 |
| no-output armed in SOFT_START | 3 |
| invalid sample resets counters | 3 |
| comparator alone latches | 1 |
| comparator not a blocker | 2 |
| invalid measurement treated as zero current | 1 |
| clear also zeroes counters / present (survived) | 0 |

The survivor is equivalent: clear succeeds only with an empty present mask, which already
implies all counters are 0.

### 13.8 Build and portability results (clean `build/`, actual)

| Configuration | Warnings / errors | CTest |
|---|---|---|
| `debug` | 0 / 0 | 6/6 passed |
| `release` | 0 / 0 | 6/6 passed |
| `asan` (ASan + UBSan) | 0 / 0 | 6/6 passed |
| `arm-cm4f` | 0 / 0 | not run (cross build); portability gate executed |

```text
-- Portability check PASSED: .../libp2_control.a has no undefined external symbols (no soft-double, no libc/libm).
    944 pi.c.obj   556 ramp.c.obj   762 meas.c.obj   874 fault.c.obj   3136 (TOTALS)
pi: f32=54 f64=0   ramp: f32=35 f64=0   meas: f32=43 f64=0   fault: f32=27 f64=0
```

Regression: the existing suites still pass with 0 failures, and the PI, ramp and meas ARM
objects are the same size as before.

| Suite | Tests | Checks |
|---|---|---|
| `test_meas` | 15 | 182 |
| `test_ramp` | 17 | 207 468 |
| `test_pi` | 22 | 12 250 |
| `test_config` | 5 | 32 |
| `test_framework_smoke` | 2 | 6 |

### 13.9 Remaining limitations

* **Host-tested only.** The comparator and break inputs are booleans supplied by the test. No
  COMP1 latency, TIM1 break shutdown, BIF clearing or MOE behaviour is validated, and no hardware
  exists.
* **Caller's responsibilities.** The module trusts the caller for the arming state and the
  reference; wrong `arm` values are not detectable here (S1-6 must pass the true state). VIN UV was
  evaluated in every state, so with no input supply it latched after 10 ms (corrected in S1-6, see 14.6). When to evaluate is
  the converter's decision.
* **Persistence vs response time.** Persistence is counted in control samples. The VIN RC filter
  (τ 0.77 ms, correction 4) adds to the input-protection response time; that is for the simulation
  to evaluate.
* **No filtering.** Single samples, by scope.
* **Invalid samples.** A long run of invalid samples holds the counters and present bits; recovery
  requires a valid sample.
* **D7 timing.** Clear eligibility is judged on one sample. Whether D7 needs the safe condition to
  persist for several samples is not specified in Rev B; not added.

### 13.10 Recommended next task (as written after S1-5; done in section 14)

**S1-6 — Converter state machine integration.** This covers the OFF / SOFT_START / RUN / FAULT
states, the command mailbox (correction 1) and the D4/D6 rules. Each sample the converter will
call `meas` → `fault_evaluate` → `ramp` / `pi`, enter FAULT on any latched bit, and implement CLEAR
via `fault_clear()`. Begin only after explicit authorization.

## 14. S1-6 — Converter state machine integration

Authorization: S1-6 only. No plant model, peripherals, HAL, UART or extra control algorithms were
written. All results are host-tested with **simulated measurement inputs**; no closed-loop voltage
regulation has been demonstrated, and no hardware exists.

### 14.1 Files

| File | Change |
|---|---|
| `include/converter.h`, `src/converter.c` | new |
| `tests/test_converter.c` | new (14 tests) |
| `src/fault.c`, `include/fault.h` | VIN arming correction (14.6), required by the authorization |
| `tests/test_fault.c` | one new test (`test_vin_arming_s16`); one test that had become vacuous now latches in RUN |
| `cmake/check_no_double.cmake` | portability gate ignores symbols defined inside the archive (14.8) |
| `CMakeLists.txt`, `tests/CMakeLists.txt` | `src/converter.c` and `test_converter` registered |
| `README.md`, `docs/ARCHITECTURE.md`, this report | updated |

The other 16 files hashed before S1-6 are byte-identical: `config.h`, `pi`, `ramp` and `meas`
sources and headers, their tests, the test framework, the presets, the toolchain file and
`P2Warnings.cmake`. `Doc/` and `hardware/` were not modified.

### 14.2 Module integration and control step

`converter_step(c, in, cmd, out)` is called once per 10 kHz tick. The caller has already converted
the ADC sample with `meas`.

1. `fault_evaluate()` runs on this sample. Arming follows the state at entry; `vref` is the
   present ramp value in SOFT_START and RUN, and 0 otherwise.
2. Any latched fault puts the converter in **FAULT immediately**, from any state. PI and ramp are
   not executed.
3. The command is processed. START and CLEAR are therefore judged on the newest sample, and a
   fault on the same sample always wins over a command.
4. In SOFT_START or RUN: `vref = ramp_step()`, then `duty = pi_step(vref − vout_load_v)`, using
   the corrected load voltage. In SOFT_START, reaching the target moves the converter to RUN.
5. Outputs: `duty` (Q1 conduction duty, 0–0.80, never pin high-time), `pwm_enable`, `state`,
   `vref_v`, `cmd_result`, the fault mask and primary code, and the clear blockers. In OFF and FAULT
   `duty` is 0.0 and `pwm_enable` is false, always.

The order differs from the list in the authorization (command before faults). This is deliberate:
deciding commands on the fresh fault state removes a one-tick window in which START could be
accepted on a sample that has just latched a fault. The test `cmd_before_fault` mutant confirms the
tests detect the other order.

### 14.3 State transitions

| From | Event | To |
|---|---|---|
| OFF | START accepted | SOFT_START (PI integrator 0, ramp 0 V, D6; first step on the same tick) |
| any | fault latched | FAULT |
| SOFT_START | ramp at target | RUN |
| SOFT_START / RUN | STOP | OFF (duty 0 on the same tick) |
| FAULT | CLEAR accepted | OFF (never RUN; separate START required) |

The 0→8 V start takes exactly 2000 ticks including the START tick: 7.996 V at tick 1999, 8.000 V
and RUN at tick 2000.

### 14.4 Command behaviour

Commands are passed as an argument (`const conv_cmd_t *`, NULL = none). Each one returns an
explicit `cmd_result`.

| Command | OFF | SOFT_START / RUN | FAULT |
|---|---|---|---|
| START | accepted if setpoint set, VIN 10.5–13.5 V (inclusive), no latched or present fault; else `REJ_PARAM` / `REJ_VIN` / `REJ_FAULT` | `REJ_STATE` | `REJ_STATE` |
| STOP | accepted (no effect) | accepted → OFF | `REJ_STATE` (STOP never clears a fault) |
| CLEAR | `REJ_STATE` | `REJ_STATE` | accepted → OFF if `fault_clear_blockers() == 0`, else `REJ_UNSAFE` |
| SET_VREF 2–8 V | stored for the next START | stored and slew-limited through the ramp (D5) | stored |
| SET_VREF invalid | `REJ_PARAM`, setpoint and ramp target unchanged | same | same |
| unknown type | `REJ_PARAM` | `REJ_PARAM` | `REJ_PARAM` |

After `converter_init()` the setpoint is unset, so START needs a prior SET_VREF.

**Concurrency boundary (Stage 2).** The converter object belongs to the control ISR. UART and
button commands must reach it through a single-slot mailbox with atomic hand-over (C11 atomics, or
a PRIMASK critical section around the `{type, value}` copy). The ISR takes at most one command per
tick and passes it in, and the result is returned the same way (correction 1). Stage 1 has no
shared state.

### 14.5 Fault shutdown and recovery

* **Shutdown.** Every fault class shuts the converter down on the tick it latches; the tick before,
  the converter is still running. This is tested for each class:

  | Fault | Latches on tick |
  |---|---|
  | HW break, invalid measurement | 1 |
  | abs OV | 2 |
  | OC | 3 |
  | tracking OV | 20 |
  | VIN UV/OV | 100 |
  | no-output | 1000 |

  A latched fault in OFF (for example a NaN reading) also gives FAULT, because START requires a
  fault-free state and CLEAR exists only in FAULT.
* **Recovery.** CLEAR applies the D7 blockers from the fault module: no present condition, a valid
  sample, I < 0.1 A, COMP1 low, and the break flag cleared by the hardware layer.
  * A successful CLEAR goes to OFF with PWM off. 5000 further ticks stay OFF; only an explicit
    START restarts.
  * Repeating START resets the ramp to 0 V and the PI integrator to 0. The first duty is
    bit-identical to the very first start, even after a wound-up run.
* **Fail-safe calls.**
  * NULL input or NULL output → `FAULT_INPUT` latched → FAULT.
  * Not-initialized object → `CONV_ERR_NOT_INIT`, with a safe output.

### 14.6 OFF-state input-voltage correction (S1-5 integration defect)

**Defect** (reproduced): with `FAULT_ARM_OFF`, VIN = 0 V and valid measurements, S1-5 latched
`FAULT_VIN_UV` after 100 samples. An idle converter with the supply disconnected would therefore
end up in FAULT.

**Correction** (`fault.c`, about ten lines): the VIN UV/OV counters run and latch only when armed
(SOFT_START or RUN), the same arming as tracking OV. In OFF and FAULT:
* the counters are held at 0 and nothing latches;
* the condition is still set in the **present mask**, so it keeps blocking CLEAR (D7: all causes
  inactive);
* START is rejected with `REJ_VIN` outside 10.5–13.5 V; the VIN check runs before the fault check,
  so the reason is reported precisely.

Unchanged: measurement validity, hardware break, absolute OV and OC still latch in every state.
`test_vin_arming_s16` covers OFF without supply and OFF at 20 V (present, not latched), latching
in SOFT_START and RUN at sample 100, the disarm reset, and OV still latching in OFF.

**Proof.** Against the S1-5 VIN behaviour, `test_fault` fails 7 checks and `test_converter` fails
39 803 checks.

### 14.7 Test results (actual)

```text
== test_converter ==   14 tests, 174651 checks, 0 failures
  test_off_outputs_zero, test_start_rejections, test_vin0_idle_no_latch,
  test_start_enters_soft_start, test_ramp_8v_2000_ticks, test_stop, test_set_vref,
  test_fault_shutdown, test_invalid_measurement, test_clear_rejected,
  test_clear_success_no_restart, test_restart_is_fresh, test_vin_fault_while_running,
  test_null_and_uninit                                                    all [PASS]
== test_fault ==       16 tests, 63990 checks, 0 failures
```

* The first PI step is checked against a hand calculation: (0.01 + 0.0021) × 0.004 = 4.84e-5.
  It is done at 0.5 A, so feeding the uncorrected voltage would give 0.
* With a dead output the duty saturates at exactly 0.80, never above.

**Mutation check** (throwaway copies in `$TMPDIR`). Every mutant was detected except one
equivalent mutant:

| Mutation | Failures |
|---|---|
| VIN check removed | 12 |
| no PI reset | 1 |
| no ramp reset | 3 |
| CLEAR → SOFT_START | 9497 |
| STOP allowed in FAULT | 12 |
| no FAULT transition | 15 605 |
| SET_VREF not passed to the ramp | 8 |
| PI fed `vout_meas_v` | 1 (after the test was strengthened; 0 before) |
| no SOFT_START → RUN | 645 |
| RUN armed as SOFT_START | 96 |
| command processed before fault transition | 3 |
| converter duty clamp removed | 0 (equivalent: the PI already clamps to 0.80; the converter clamp is defensive only) |

### 14.8 Build and portability results (clean `build/`, actual)

| Configuration | Warnings / errors | CTest |
|---|---|---|
| `debug` | 0 / 0 | 7/7 passed |
| `release` | 0 / 0 | 7/7 passed |
| `asan` (ASan + UBSan) | 0 / 0 | 7/7 passed |
| `arm-cm4f` | 0 / 0 | not run (cross build); portability gate executed |

```text
-- Portability check PASSED: .../libp2_control.a has no external symbols outside the archive (no soft-double, no libc/libm).
    944 pi   556 ramp   762 meas   926 fault   884 converter   4072 (TOTALS)
fault: f32=29 f64=0   converter: f32=25 f64=0   (pi/ramp/meas objects unchanged)
```

**Gate fix.** The first ARM build **failed** the portability gate. The gate treated every undefined
symbol as external, and `converter.c` is the first module that calls other library modules
(`pi_step`, `fault_evaluate`, …).
* The gate now ignores symbols defined inside the archive itself. Nothing else changed.
* Negative control: an archive with a `double` division and `memset`/`strcpy` still fails the gate
  with `__aeabi_ddiv (double-precision helper)`, `memset` and `strcpy` reported.

Regression (0 failures in all three host configurations):

| Suite | Tests | Checks |
|---|---|---|
| `test_meas` | 15 | 182 |
| `test_ramp` | 17 | 207 468 |
| `test_pi` | 22 | 12 250 |
| `test_config` | 5 | 32 |
| `test_framework_smoke` | 2 | 6 |

### 14.9 Remaining limitations

* **No plant.** The measurements are written by the tests, so loop stability, overshoot, tracking
  lag and the provisional gains (N3) remain unverified until S1-7.
* **No timing model.** The ADC sample, the one-tick CCR latch delay and ISR timing are not modelled.
* **Duty to CCR1 mapping** (PWM mode 2, inverting driver, P-MOSFET; correction 3) is Stage 2.
* **Mailbox** for Stage 2 is specified, not implemented.
* **OFF to FAULT.** A latched fault in OFF goes to FAULT, so an isolated invalid ADC sample at idle
  needs a CLEAR. This is accepted as conservative.
* **Missing supply blocks CLEAR.** VIN out of range blocks CLEAR in FAULT (present condition), so
  with the supply removed a fault cannot be cleared until it returns. This follows D7 literally.
* **Arming lags one tick.** Arming uses the state at the start of the tick, so the START tick
  itself is evaluated with OFF arming.
* **Host-tested only.** No hardware behaviour is verified.

### 14.10 Recommended next task (as written after S1-6; plant done in section 15)

**S1-7 — Buck averaged plant model** (double precision, under `simulation/`). It should include
R6, the inductor DCR, capacitor ESR, the bleeder, the VOUT/VIN RC filters and the one-tick CCR
latch delay. It is driven through `meas_from_physical()` and `converter_step()` and is used to
validate the loop and the N3 gains over a tolerance sweep. Begin only after explicit authorization.

## 15. S1-7 — Buck averaged plant model (PC only)

Authorization: S1-7 only. The plant is **not** connected to the converter. There is no ADC/filter
emulation, no CCR delay, no closed loop and no tuning. The float32 control library is unchanged:
no file under `include/` or `src/` was modified, and the ARM archive is the same 4072 bytes.

### 15.1 Files

| File | Change |
|---|---|
| `simulation/buck_model.h`, `simulation/buck_model.c` | new; double precision, host only |
| `tests/test_buck_model.c` | new (10 tests) |
| `CMakeLists.txt` | new host-only library `p2_sim`, never part of `p2_control` and never cross-compiled |
| `tests/CMakeLists.txt` | `test_buck_model` registered |
| `README.md`, `docs/ARCHITECTURE.md`, this report | updated |

### 15.2 Physical equations

**Topology** (Rev B netlist check): Q1 connects VIN to the switch node; D1 goes from GND (anode)
to the switch node; L1 + DCR go from the switch node to VOUT. Between VOUT and RTN sit C5 (+ESR),
the load and the bleeder R5. R6 connects RTN to GND. The divider R8 + R9 (9 kΩ) connects VOUT to
GND and bypasses R6.

The states are iL ≥ 0 and vC (the C5 internal voltage). With G = 1/Rload + 1/Rbleed, gd = 1/Rdiv
and k = gd·R6:

```text
Vload = (iL·Resr + vC·(1+k)) / ((G·Resr + 1)(1+k) + gd·Resr)      VOUT − RTN (load voltage)
iRTN  = (iL − gd·Vload) / (1+k)                                    current in R6
Vout  = Vload + R6·iRTN                                            VOUT vs GND (uncorrected, ADC side)
iC    = iRTN − G·Vload
L·diL/dt = D·Vin − (1−D)·Vf − iL·DCR − Vout
C·dvC/dt = iC
```

With DCR = R6 = ESR = Vf = 0 and no bleeder or divider, these reduce to the ideal
`L diL/dt = D·Vin − Vout`, `C dVout/dt = iL − Vout/R`. The algebraic part also holds for
ESR = 0 and R6 = 0, so there is no division by zero.

### 15.3 Parameters and their status

| Parameter | Default | Source / status |
|---|---|---|
| L | 330 µH | `config.h`, nominal (±15 %) |
| DCR | 0.103 Ω | `config.h`, datasheet **maximum** (worst-case loss, not typical) |
| C | 470 µF | `config.h`, nominal (±20 %) |
| Rload | 10 Ω | `config.h`, nominal |
| R6 | 0.1 Ω | `config.h` (float `0.1f` → 0.1000000015 Ω as double; negligible) |
| ESR | 0.1 Ω | **assumed** (design calculations ripple estimate), not a datasheet value |
| Vf (D1 1N5822G) | 0.5 V | **assumed** constant (design calculations), not current-dependent |
| R5 bleeder | 1 kΩ | BOM |
| R8 + R9 divider | 9 kΩ | BOM |

All parameters are configurable through `buck_params_t`. `+INFINITY` means not fitted (load,
bleeder, divider). `buck_params_ideal()` gives the ideal reference. None of the values is measured.

### 15.4 Assumptions and approximations

* **Averaging.** The model averages over the 20 µs PWM period: no ripple, no switching edges, no
  switching loss.
* **Diode.** D1 is a constant drop Vf while it conducts, during the (1−D) part of the period.
* **Reverse blocking.**
  * If iL ≤ 0 and the averaged inductor voltage is ≤ 0, diL/dt = 0.
  * After each step iL is limited to ≥ 0.
  * This is **not** a true DCM averaged model: in real DCM the output exceeds D·Vin.
  * It is valid in CCM, which covers 2–8 V into 10 Ω (0.2–0.8 A against ≤ 0.21 A pk-pk ripple).
    Light load, no load and the iL ≈ 0 phases of start-up are approximate.
* **PWM disabled.** D = 0: the diode freewheels until iL = 0, then C5 discharges through the load,
  bleeder and divider.
* **Not modelled:**
  * Q1 R_DS(on)
  * input source impedance and C1
  * inductor saturation
  * temperature effects
  * VIN/VOUT sensing filters and ADC (S1-8)
* **Duty input.** The plant accepts duty 0–1. The 0.80 limit is enforced by the controller, not by
  the plant.

### 15.5 Numerical integration

* **Method.** Fixed-step classical RK4, default h = 1 µs; the API accepts 0 < h ≤ 10 µs.
* **Stability margin.** The smallest physical time constant is ESR·C ≈ 47 µs; ESR → 0 makes the
  output algebraic, not stiff.
* **Determinism.** Repeated runs are bit-identical.
* **Inputs.** Invalid inputs (Vin outside 0–100 V, duty outside 0–1, NaN, h out of range) are
  rejected and leave the state unchanged.

**Convergence (actual output):**

```text
CCM (smooth):     |dV| 4/2 us 2.24e-11, 2/1 us 1.4e-12, 1/0.5 us 9.06e-14 V; |dI| 2.33e-15 A
start-up (clamp): |dV| 4/2 us 2.72e-06, 2/1 us 3.1e-07, 1/0.5 us 1.55e-07 V; |dI| 1.48e-07 A
```

* **In CCM** the error falls by about 16 per halving, the expected fourth order.
* **When the diode clamp acts** (start-up from rest, large duty step) the order drops to about 1,
  because the non-smooth event is not located within the step.
* At h = 1 µs that error is 1.5e-7 V / 1.5e-7 A, more than 10 000 times below one ADC LSB
  (3.3 mV / 0.5 mA). No event location was added.

### 15.6 Test results (actual)

```text
== test_buck_model ==
[PASS] test_zero_initial            [PASS] test_pwm_disabled_discharge
[PASS] test_zero_duty_no_energy     [PASS] test_nonnegative_current
[PASS] test_step_response_analytic  [PASS] test_convergence
[PASS] test_ideal_steady_state      [PASS] test_invalid
[PASS] test_nonideal_steady_state   [PASS] test_deterministic_and_stable
10 tests, 224 checks, 0 failures
```

* **Analytic step response** (ideal, D = 0.5, 12 V). The closed-form second-order response
  v(t) = Vs[1 − e^(−αt)(cos ωd t + α/ωd sin ωd t)] and iL = v/R + C dv/dt agree within 1e-7 V/A at
  50–1100 µs, the first half-period where iL > 0.
* **Ideal steady state.** Vload = D·12 V within 1 mV for D = 0.17, 0.42, 0.5, 0.67, 0.8.
* **Non-ideal steady state.** Checked against a separately derived KCL/KVL steady state within
  10 µV and 1 µA, for D = 0.2, 0.5, 0.7, and at D = 0.8 with Vin = 10 V and 13.5 V. The D = 0.5
  hand value is (6 − 0.25)/1.0205 = **5.634 V** (ideal 6 V). Also checked:
  `Vout − Vload = R6·iRTN`, `iload = Vload/R`, `vC = Vload`.
* **Discharge** (PWM off, from 6 V / 0.6 A). The freewheel slope is −19.9 A/ms; iL reaches 0 within
  100 µs and stays 0. Afterwards vC decays with τ = C/G = 4.6535 ms, within 1e-4.
* **iL ≥ 0** on every step: light load with D = 0.1, a burst pattern (2 ms at D = 0.8, 3 ms off,
  ×20), and a state with output above D·Vin.
* **Bit-identical repeat** of a five-segment duty profile, and 1 s at D = 0.8 with Vin = 10 V and
  13.5 V finite and at the reference.

**Mutation check** (throwaway copies in `$TMPDIR`). All 9 mutants were detected:

| Mutation | Failures |
|---|---|
| no iL clamp after the step | 18 |
| no blocking in the derivative | 1 |
| Vf applied during the on-time too | 9 |
| DCR removed | 9 |
| inductor sees Vload instead of Vout | 10 |
| bleeder removed | 10 |
| Euler instead of RK4 | 15 |
| ESR sign flipped | 3 |
| PWM enable ignored | 5 |

### 15.7 Build verification (clean `build/`, actual)

| Configuration | Warnings / errors | CTest |
|---|---|---|
| `debug` | 0 / 0 | 8/8 passed |
| `release` | 0 / 0 | 8/8 passed |
| `asan` (ASan + UBSan) | 0 / 0 | 8/8 passed |
| `arm-cm4f` (control library only) | 0 / 0 | portability gate PASSED, archive 4072 bytes (unchanged) |

The plant is not cross-compiled. Regression (0 failures in all three host configurations):

| Suite | Tests | Checks |
|---|---|---|
| `test_converter` | 14 | 174 651 |
| `test_fault` | 16 | 63 990 |
| `test_meas` | 15 | 182 |
| `test_ramp` | 17 | 207 468 |
| `test_pi` | 22 | 12 250 |
| `test_config` | 5 | 32 |
| `test_framework_smoke` | 2 | 6 |

### 15.8 Remaining limitations

* **Averaged model.** It cannot show ripple, the mid-off-time sampling point or ESR ripple
  (estimated 18 mV).
* **Approximate DCM.** Results with iL near 0 (no load, early start-up) are approximate, and the
  first-order convergence there is accepted.
* **Assumed and maximum values.** ESR and Vf are assumed; DCR is a maximum. A tolerance sweep
  (L ±15 %, C ±20 %, DCR, ESR) belongs to the closed-loop validation stage, not here.
* **Load.** Fixed in the parameters (`buck_init` to change it); no load-step interface yet.
* **Ideal input.** VIN is an ideal input; no source impedance or input filter.
* **Not validated against hardware.** No hardware exists.

### 15.9 Recommended next stage (as written after S1-7; done in section 16)

**S1-8 — Hardware emulation.** This covers ADC quantization with the VOUT and VIN RC filters
(τ ≈ 16.6 µs and 0.77 ms, correction 4), the mid-off-time sample, the one-tick CCR latch delay,
and simulated COMP1/TIM1 break inputs. It connects `buck_model` to `meas_from_adc()` and
`converter_step()`. Begin only after explicit authorization.

## 16. S1-8 — ADC and PWM hardware emulation (PC only)

Authorization: S1-8 only. No closed-loop runner, scenarios, tuning or sweeps. The converter is
**not** connected; the only plant + emulation run is an open-loop chain in the unit test. The
control library and the plant are unchanged: 26 of the 28 files hashed before S1-8 are
byte-identical, and the other 2 are the CMake registrations. The ARM archive is unchanged at
4072 bytes.

### 16.1 Files

| File | Change |
|---|---|
| `simulation/sim_hw.h`, `simulation/sim_hw.c` | new; double precision, host only (in `p2_sim`) |
| `tests/test_sim_hw.c` | new (11 tests) |
| `CMakeLists.txt` | `sim_hw.c` added to `p2_sim`; `p2_sim` now links `p2_control` (for `meas_from_adc()`) |
| `tests/CMakeLists.txt` | `test_sim_hw` registered |
| `README.md`, `docs/ARCHITECTURE.md`, this report | updated |

### 16.2 Interface and scheduling

`sim_hw_t` holds the filter states, the last shunt current, the last ADC sample and clip flags, the
pending/applied duty, the PWM enable, the comparator mode and state, and the break latch.

```text
every control tick (100 us):  sim_hw_pwm_update_event()  applied <- pending (TIM1 update)
                              sim_hw_sample(hw, &cal, &in)  ADC -> meas_from_adc() -> conv_input_t
                              converter_step(...)           (S1-9)
                              sim_hw_pwm_command(duty, en)  pending <- quantized; disable acts now
every plant step (1 us, x100): sim_hw_pwm_output() -> buck_step() -> buck_outputs()
                              sim_hw_analog_step(&o, vin, h)  filters, comparator, break latch
```

* A duty computed at tick k reaches the plant at tick k+1, the one-tick "CCR latch" of Rev B.
* A disable or a break removes the drive from the next plant step.
* The layer uses only public types and functions: `buck_outputs_t`, `meas_from_adc()`,
  `meas_cal_t` and `conv_input_t`. It contains no plant equations or conversion formulas.

### 16.3 Measurement mapping and ADC

| Channel | Source (Rev B wiring) | Filter | Pin scaling (`config.h`) |
|---|---|---|---|
| VOUT | `vout_gnd_v` (VOUT vs GND, uncorrected) | RC τ = 16.6 µs, (6.8k ∥ 2.2k) × C8 10 nF | × 2.2/9 |
| VIN | applied input voltage | RC τ = 0.767 ms, (33k ∥ 10k) × C9 100 nF | × 10/43 |
| Current | `ishunt_a` (R6 current, **not** `il_a`) | none: R7 4.7k × C7 220 pF = 1.03 µs ≪ 100 µs | × 1.6 V/A |

* **Filters.** Exact first-order discretization `y += (x − y)(1 − e^(−h/τ))`. The states start at
  0 V, or at a preset via `sim_hw_set_filters()`.
* **Quantization.** `counts = round(v_pin / 3.3 V × 4095)`. The counts then go through the
  existing `meas_from_adc()`, which provides the offset, scaling and R6 compensation.
* **Out-of-range readings are always reported**, as `MEAS_ERR_RANGE` (`SIM_HW_ERR_RANGE`), never
  silently clamped. This covers a pin above full scale + ½ LSB, a non-finite value, or a negative
  VOUT/VIN pin. The counts are saturated.
* **Negative shunt current.** A negative shunt current gives 0 counts, flagged in `adc_clip_low`
  but not an error. This is physical: with iL = 0 the divider current (≤ 1.5 mA) flows backwards
  through R6, and the single-supply amplifier/ADC clips at 0 V just like the real circuit.

### 16.4 PWM emulation

* **Quantization.** Duty is quantized to n/1700 (ARR, round to nearest) and limited to 0–0.80.
  Requests outside that range or non-finite are limited, reported as `SIM_HW_ERR_PARAM` and
  counted in `duty_errors`.
* **Pending vs applied.** The two are separate; `applied ← pending` happens only at the update
  event.
* **Disable.** `pwm_enable = false` sets applied = pending = 0 and disables the output immediately.
  After a re-enable, the output stays at 0 until the next update event loads a new duty.
* **Logical duty only.** This is the logical Q1 conduction duty. It does **not** model or prove TIM1
  PWM mode 2, the inverting TC4426 or the P-MOSFET polarity (correction 3, Stage 2).

### 16.5 Comparator and break emulation (approximation)

* **Comparator.** `comp_active = ishunt_a > 1.5 A` (`P2_HW_OC_HW_TRIP_A`, strict), evaluated every
  plant step. Tests can force it high or low (`sim_hw_set_comp_mode`).
* **Peak vs average.** The averaged current is compared; the real COMP1 trips on the *peak*, about
  0.1 A earlier. No offset, no DAC error, no propagation delay below one plant step.
* **Break latch.** An active comparator latches the break, and the effective duty is 0 while it is
  latched. `sim_hw_inject_break()` latches it without the comparator.
* **Clearing.** `sim_hw_break_clear()` is refused while the comparator is active. This is the
  hardware-layer role documented in `fault.h`.
* **Reporting.** Comparator level and break latch are reported separately in `conv_input_t`; the
  software FAULT latch stays in the fault module.
* **Not verified.** Nothing here verifies the real COMP1 → TIM1 break path.

### 16.6 Test results (actual)

```text
== test_sim_hw ==
[PASS] test_adc_mapping            [PASS] test_pwm_latency
[PASS] test_adc_boundaries         [PASS] test_pwm_disable_immediate
[PASS] test_filters                [PASS] test_comp_and_break
[PASS] test_corrected_uncorrected  [PASS] test_open_loop_chain
[PASS] test_duty_quantization      [PASS] test_open_loop_step_trips
                                   [PASS] test_null_and_invalid
11 tests, 229 checks, 0 failures
```

* **ADC mapping.** 5.0 V / 12 V / 0.5 A give the hand-computed counts 1517 / 3463 / 993. iL is
  0.6 A in that case; using it would give 1191. The offset calibration is applied.
* **Boundaries.**
  * Zero and exact full scale.
  * Rounding at ±0.1 LSB around a half count.
  * Full scale + 0.4 LSB is OK; + 0.6 LSB is reported.
  * Each channel beyond range or NaN is reported, as is VIN 20 V.
  * A negative shunt current is clipped without error.
* **Filters.** Match the closed form within 1e-12 at 50 µs and 1 ms; identical results with
  h = 0.5 µs. The ADC sees the lagging filtered value after a 5→8 V step.
* **Corrected vs uncorrected.** `vout_meas_v` ≈ 8.08 V (GND side), `vout_load_v` ≈ 8.00 V, and the
  difference equals 0.1 Ω × `iout_a`.
* **Duty.** 0.5 → 850/1700, 0.123456 → 210/1700, 0.85 → 0.80 (reported). Every value of a 0–0.8
  sweep lies on the grid, with an error ≤ ½ step.
* **Latency.** The duty commanded at tick k appears only after the update event of tick k+1.
* **Disable.** Immediate; a disable followed by a re-enable in the same tick does not resurrect
  the old duty.
* **Comparator and break.** Exactly 1.5 A does not trip; 1.6 A trips and removes the drive at once.
  The latch survives the current dropping, is reported separately from the comparator, cannot be
  cleared while the comparator is active, and blocks the output while latched. Forced modes and
  the injected break work.
* **Open-loop chain** (plant + emulation, no controller; 100 ms duty ramp to 0.5, 300 ms hold).
  The samples match the plant within 1 LSB on every channel, and the plant settles at 5.634 V.
  Two runs are bit-identical field by field. No break trips.
* **Hard open-loop step from rest.** D = 0.5 at once drives an inrush above 1.5 A; the emulated
  break latches within 1 ms and removes the drive. This motivates the soft start.

**Mutation check** (throwaway copies in `$TMPDIR`). All 12 mutants were detected:

| Mutation | Failures |
|---|---|
| iL instead of the shunt current | 13 |
| `vload` instead of `vout_gnd` | 13 |
| no VOUT filter | 2 |
| no latency | 9 |
| disable not clearing the applied duty | 1 (detected only after the re-enable case was added; 0 before) |
| no duty quantization | 8014 |
| negative current reported as error | 3 |
| range error not reported | 5 |
| `≥` comparator | 1 |
| break clear ignoring the comparator | 3 |
| break not blocking | 5 |
| comparator not latching | 11 |

### 16.7 Build verification (clean `build/`, actual)

| Configuration | Warnings / errors | CTest |
|---|---|---|
| `debug` | 0 / 0 | 9/9 passed |
| `release` | 0 / 0 | 9/9 passed |
| `asan` (ASan + UBSan) | 0 / 0 | 9/9 passed |
| `arm-cm4f` (control library only) | 0 / 0 | portability gate PASSED, 4072 bytes (unchanged) |

Regression (0 failures):

| Suite | Tests | Checks |
|---|---|---|
| `test_buck_model` | 10 | 224 |
| `test_converter` | 14 | 174 651 |
| `test_fault` | 16 | 63 990 |
| `test_meas` | 15 | 182 |
| `test_ramp` | 17 | 207 468 |
| `test_pi` | 22 | 12 250 |
| `test_config` | 5 | 32 |
| `test_framework_smoke` | 2 | 6 |

**Observation (not changed).** The first determinism check here compared whole structs with
`memcmp` and failed. The cause was indeterminate padding bytes, not a model difference; the check
now compares fields. `test_buck_model` (S1-7) contains the same pattern: `memcmp` of two separately
built `buck_model_t`, which has 4 trailing padding bytes. It passes today, but could fail
spuriously with another compiler or stack layout. A one-line fix is recommended; it was not
applied because the file is approved and outside S1-8 scope.

### 16.8 Known limitations

* **No sampling instant.** The averaged plant has no ripple, so the mid-off-time ADC sample and the
  ripple seen by COMP1 are not represented.
* **Ideal ADC.** No ADC noise, offset, gain error, INL/DNL or Vref tolerance; no amplifier offset.
  The ~30 mA calibration issue is therefore invisible.
* **Comparator.** Compares the averaged current with no delay; the real trip time and overshoot
  (design 3 µs, 1.71 A) are not reproduced.
* **PWM.** One-tick latency and 1/1700 resolution only; no dead time, no edge timing, no polarity
  chain.
* **Break recovery.** Clearing the break is an explicit call. The S1-9 runner decides when, for
  example on CLEAR while the comparator is low.
* **Not validated against hardware.** No hardware exists.

### 16.9 Recommended next task (as written after S1-8; done in section 17)

**S1-9 — Closed-loop Buck simulation.** Connect `buck_model` + `sim_hw` + `converter_step()` using
the 16.2 schedule. Run the 2/5/8 V start-up, setpoint and load scenarios, and check the PI
gains (N3), protection and recovery against the Rev B requirements. Begin only after explicit
authorization.

## 17. S1-9 — First complete closed-loop Buck simulation

Authorization: S1-9 only. All results are from the PC model; **no hardware exists**. The approved
control modules (`include/`, `src/`) and the plant (`buck_model`) are unchanged: 26 of the 31 files
hashed before S1-9 are byte-identical, and the ARM archive is still 4072 bytes. **The Rev B PI
gains (Kp = 0.01, Ki = 21) were used unchanged; no tuning was done.**

### 17.1 Files

| File | Change |
|---|---|
| `simulation/sim_loop.h/.c` | new; shared closed-loop runner, so the executable and the tests run the identical loop |
| `simulation/sim_main.c` | new; scenarios A–E, CSV traces, summary (`p2_sim_main [dir]`) |
| `tests/test_closed_loop.c` | new; 5 integration tests |
| `simulation/sim_hw.c/.h` | S1-8 correction (17.2) |
| `tests/test_sim_hw.c` | one regression test (`test_negative_current_bound_s19`) |
| `CMakeLists.txt` | `sim_loop.c` added to `p2_sim`; host-only executable `p2_sim_main` |
| `tests/CMakeLists.txt` | `test_closed_loop` registered (timeout 120 s) |
| `results/s1_9/` | CSV traces A–E and `summary.txt` (generated) |
| `README.md`, `docs/ARCHITECTURE.md`, this report | updated |

### 17.2 S1-8 correction (negative / non-finite shunt current)

**Defect.** `sim_hw_sample()` clipped *any* negative shunt current to a valid 0 A, including −Inf
and large negative values.

**Correction** (smallest possible):
* A non-finite current (NaN, ±Inf) is now `MEAS_ERR_RANGE`.
* A negative current clips to 0 counts without error only down to −1.5 mA. That is the largest
  physically possible reverse current through R6: with iL = 0, only the VOUT divider current flows
  backwards, at most VOUT_full_scale / R_div = 13.5 V / 9 kΩ = 1.5 mA.
* Anything more negative is `MEAS_ERR_RANGE`.
* The valid divider case (about −0.6 mA after STOP at 5 V) still clips silently, and the closed-loop
  recovery in scenario E relies on it.

**Regression test.** −0.67 mA and −1.4 mA: OK; −1.6 mA, −0.5 A and ±Inf/NaN: range error. Against
the S1-8 code the test fails 3 checks.

### 17.3 Loop and scheduling

`sim_loop_tick()` = one 100 µs control tick, following the S1-8 schedule:
1. PWM update event (applied ← pending);
2. ADC sample of the filtered signals → `meas_from_adc()`;
3. `converter_step()` with the optional command;
4. `sim_hw_pwm_command()`;
5. 100 × { `sim_hw_pwm_output()` → `buck_step(1 µs)` → `buck_outputs()` → `sim_hw_analog_step()` }.

* A break latched in any plant step removes the drive from the next plant step.
* `test_closed_loop` checks on every tick that the duty applied at the start of the tick is the
  quantized duty of the previous tick: no early application.
* **Initial conditions.** Plant at rest. The 12 V supply is present before START: the VIN sense
  filter is preset through `sim_hw_set_filters()`, and the converter's START window check is
  untouched.
* **No automatic actions.** The runner never issues commands or clears a break by itself.

**Settling time** (one definition throughout): the time from the command (START or SET_VREF) until
the plant load voltage enters ±2 % of the target and stays there to the end of the window.
* Steady state: the mean plant load voltage over the last 100 ms of the window.
* Overshoot: the maximum excursion past the target in the direction of the step.
* Tighter-band times (±20 mV, ±10 mV), computed from the CSV, are given for information.

### 17.4 Results (actual, `results/s1_9/summary.txt`)

**Start-up** (0.8 s window, Vin = 12 V, 10 Ω):

| Scenario | Target | v_ss | Error | Limit | v_max (overshoot) | Ref. ramp | Lag at ramp end | Settle ±2 % / ±20 mV / ±10 mV | Final duty | State | Faults | Result |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| A | 2 V | 1.9999 V | −0.11 mV | ±50 mV | 2.0076 V (7.6 mV) | 50.0 ms | 151 mV | 55.4 / 58.4 / 62.3 ms | 0.2033 | RUN | none | **PASS** |
| B | 5 V | 5.0003 V | +0.31 mV | ±100 mV | 5.0035 V (3.5 mV) | 125.0 ms | 151 mV | 126.7 / 133.1 / 136.4 ms | 0.4479 | RUN | none | **PASS** |
| C | 8 V | 8.0000 V | −0.01 mV | ±160 mV | 8.0065 V (6.5 mV) | 200.0 ms | 151 mV | 199.8 / 208.6 / 213.0 ms | 0.6932 | RUN | none | **PASS** |

* **Ramp vs output.** The reference ramp completes at exactly 50 / 125 / 200 ms (SOFT_START → RUN
  at 500 / 1250 / 2000 ticks). The output follows 151 mV behind at ramp end, matching the
  ~0.16 V predicted in S1-3 (40 V/s ÷ Ki·Vin).
* **8 V settling.** At 8 V the ±2 % band (160 mV) is wider than that lag, so the ±2 % settling time
  falls 0.2 ms *before* ramp completion. The ±10 mV figure (13 ms after ramp end) is the more
  telling one.
* **Lag and overshoot.** The maximum lag during the ramp is 380 mV, early in the ramp. The output
  never ran ahead of the reference by more than the 50 mV test limit; the observed maximum lead
  was −4 mV, i.e. it stayed below the reference throughout. Overshoot at ramp end is 3.5–7.6 mV.
* **No saturation.** Duty never reached 0.80. The maximum shunt current was 0.82 A at 8 V; no
  comparator activity.

**Reference steps, D** (from steady 5 V; slew-limited by the ramp, 25 ms for 1 V):

| Step | v_ss | Overshoot | Settle ±2 % | Settle ±20 mV | T5 (≤ 80 ms, ≤ 0.2 V) |
|---|---|---|---|---|---|
| 5 → 6 V | 5.9999 V | 6.3 mV | 25.9 ms | 33.2 ms | **PASS** |
| 6 → 5 V | 5.0004 V | 3.1 mV (undershoot) | 26.7 ms | 33.1 ms | **PASS** |

**Fault and recovery, E** (hardware break during RUN at 5 V; COMP1 forced high at plant step 50 of
a tick). **PASS**, step by step:
1. **Break tick.** Applied duty 0.4482 in the first plant step, 0.0000 in the last. The drive is
   removed inside the tick by the emulated break, while the converter is still in RUN.
2. **Next tick.** FAULT, primary `FAULT_HW_OC`, PWM request off.
3. **Comparator high.** CLEAR is rejected (`REJ_UNSAFE`) and the break clear is refused.
4. **Comparator low, break still latched.** Still FAULT; CLEAR rejected; fault latched.
5. **Break cleared by the "hardware layer" call.** After one fresh valid sample, CLEAR is accepted
   → OFF, with PWM off and applied duty 0.
6. **100 ms without a command.** Stays OFF, maximum applied duty 0.
7. **Explicit START.** A fresh soft start from 0.004 V, regulating at 5.0003 V.

### 17.5 Steady-state behaviour: DPWM limit cycle (finding, not a failure)

In steady state the applied duty toggles between two adjacent PWM counts (2 V: 345/346, 5 V:
761/762, 8 V: 1178/1179). This sustains a constant-amplitude oscillation of the plant load voltage:

| Output | Peak-to-peak | Frequency |
|---|---|---|
| 2 V | 14.9 mV | ≈ 475 Hz |
| 5 V | 7.8 mV | ≈ 50–100 Hz |
| 8 V | 12.7 mV | ≈ 475 Hz |

The oscillation is bounded: its amplitude is identical over 0.3–0.8 s, and the tests check that it
does not grow.

**Cause:** the classic digital-PWM quantization limit cycle.
* One PWM count changes the output by ≈ 12 V / 1700 ≈ 7 mV.
* One ADC count is 3.3 mV, so the ADC resolves finer than the PWM can act.
* With integral action there is no duty value with zero error, so the integrator dithers between
  two counts and excites the lightly damped L-C resonance (404 Hz).

**Assessment.** The oscillation is within all regulation tolerances (±7.5 mV amplitude against
±50 mV at 2 V), and below the ~18 mV ESR switching ripple estimated for the real board. It is
**not** a software defect, and no change is made.

**Options if it must be removed later:** a small integrator deadband, duty dithering, or finer PWM
resolution (for example HRTIM on the G474). Each would be a design change requiring approval.

### 17.6 PI gain assessment

The approved provisional Rev B gains were **adequate** in this model:
* all regulation targets met with large margin (errors < 0.4 mV);
* overshoot ≤ 7.6 mV;
* T5 met (26–27 ms against 80 ms);
* no saturation and no unexpected faults.

**No gain change is recommended on this evidence.** Open issue N3 (validation of the gains) is
therefore satisfied **only for the nominal model**. It has not been checked:
* against tolerances (L ±15 %, C ±20 %, ESR and Vf assumed, DCR at maximum);
* with load steps or input variation;
* with the switching ripple at the sampling instant;
* with the ideal lossless plant, which S1-2 found marginally unstable (|z| ≈ 1.006). The
  non-ideal R6/DCR/ESR damping is what makes the loop comfortably stable here.

### 17.7 Tests and build (clean `build/`, actual)

```text
== test_closed_loop ==
    2 V: v_ss 1.9999 V (err -0.11 mV), overshoot 7.6 mV, RUN after 500 ticks, settle 55.3 ms, steady p-p 14.9 mV
    5 V: v_ss 5.0003 V (err +0.31 mV), overshoot 3.5 mV, RUN after 1250 ticks, settle 126.6 ms, steady p-p 7.8 mV
    8 V: v_ss 8.0000 V (err -0.01 mV), overshoot 6.5 mV, RUN after 2000 ticks, settle 199.7 ms, steady p-p 12.7 mV
    8 V ramp: reference 8.000 V at 200.0 ms, output 7.8488 V, max tracking lag 380 mV
    5->6 V: overshoot 6.3 mV, settle 25.8 ms; 6->5 V: undershoot 3.1 mV, settle 26.6 ms
[PASS] test_startup_2v  [PASS] test_startup_5v  [PASS] test_startup_8v
[PASS] test_reference_steps  [PASS] test_fault_recovery
5 tests, 5291 checks, 0 failures
```

The test's settling figures differ from `summary.txt` by 0.1 ms because the test counts from the
command tick rather than the command time.

**Acceptance limits enforced by the tests** (not relaxed):
* the steady-state limits;
* overshoot ≤ 0.2 V;
* T5 ≤ 80 ms;
* exact RUN-transition tick;
* no fault;
* duty within 0–0.80;
* one-tick latency on every tick;
* the oscillation not growing and staying inside the band;
* every step of the recovery sequence.

**Mutation check.** Applying the duty one tick early fails 5 tests. A break that does not override
PWM fails the fault-recovery test.

**Test-side bug found during development.** The latency check first re-quantized the duty with
float `lroundf`, which differs from the emulator's double rounding near half counts; it was
corrected. The loop itself was correct.

| Configuration | Warnings / errors | CTest |
|---|---|---|
| `debug` | 0 / 0 | 10/10 passed |
| `release` | 0 / 0 | 10/10 passed |
| `asan` (ASan + UBSan) | 0 / 0 | 10/10 passed |
| `arm-cm4f` (control library only) | 0 / 0 | portability gate PASSED, 4072 bytes (unchanged) |

All suites pass with 0 failures:

| Suite | Tests | Checks |
|---|---|---|
| `test_closed_loop` | 5 | 5 291 |
| `test_sim_hw` | 12 | 264 |
| `test_buck_model` | 10 | 224 |
| `test_converter` | 14 | 174 651 |
| `test_fault` | 16 | 63 990 |
| `test_meas` | 15 | 182 |
| `test_ramp` | 17 | 207 468 |
| `test_pi` | 22 | 12 250 |
| `test_config` | 5 | 32 |
| `test_framework_smoke` | 2 | 6 |

### 17.8 Remaining limitations

* **Nominal parameters only.** Assumed ESR and Vf, DCR at maximum, no tolerance sweep, fixed 10 Ω
  load, Vin 12 V constant.
* **Averaged plant.** No ripple, no mid-off-time sampling effect, approximate DCM, ideal ADC without
  noise or offset (the 30 mA offset is invisible), and a comparator on the averaged current without
  delay.
* **PWM.** The duty → CCR1 / PWM mode 2 / TC4426 / P-MOSFET chain is not modelled (Stage 2).
* **Load and input steps** were not part of S1-9.
* **Latent test fragility** (16.7, unchanged): `memcmp` of padded structs in `test_buck_model`.
* **Not validated against hardware.** Nothing is hardware-verified.

### 17.9 Verdict and next step

**All required S1-9 scenarios pass with the unmodified Rev B design and gains.** Closed-loop
regulation at 2 V, 5 V and 8 V is demonstrated in the PC model, together with soft start, reference
steps (T5) and manual fault recovery.

The baseline is **ready for Stage 1 final acceptance**, with these items to carry forward:
* the DPWM limit-cycle finding (17.5);
* the nominal-only gain validation (17.6);
* the latent `memcmp` test fragility.

## 18. Stage 1 finalization — minimal fix and baseline freeze

Authorization: finalization only. No control algorithm, physical equation, timing, threshold or
warning flag was changed. Stage 2 has not been started.

### 18.1 Correction (`simulation/sim_loop.c`, `simulation/sim_loop.h`)

* **Finding** (independent review): GCC 14.2 Release reported
  `'duty' may be used uninitialized [-Werror=maybe-uninitialized]` in `sim_loop_tick()`. The
  `ok = ok && call()` pattern skipped later calls after an error, such as `sim_hw_pwm_output()`
  that writes `duty`, but execution continued and used the variables.
* **Fix.** The status accumulation was replaced by explicit fail-fast checks: the tick returns
  `false` at the first failing operation.
  * `duty` and `en` are initialized (`0.0` / `false`).
  * `rec` (if given) is zeroed on entry, so its contents are defined when a tick fails.
  * `SIM_HW_ERR_RANGE` from `sim_hw_sample()` is still **not** a failure; it reaches the converter
    as `MEAS_ERR_RANGE` in `meas_status`, unchanged.
  * The header comment documents the fail-fast contract.
  * No other file changed: the other 33 of the 35 files hashed before finalization are
    byte-identical.
* **Compiler.** Only GCC 11.4 is installed here, and installing packages is not authorized, so
  the GCC 14.2 diagnostic could not be reproduced locally. The cause, a possibly-unwritten local,
  is removed structurally. GCC 11 compiles `sim_loop.c` cleanly at -O2, -O3 and -Os with
  `-Wmaybe-uninitialized -Werror`. The owner reports the same correction tested in an isolated
  copy.

### 18.2 Final verification (actual)

The builds used `cmake --build --preset <p> --clean-first` (no files deleted). The warning
configuration (`cmake/P2Warnings.cmake`, `-Werror`) is unchanged.

| Configuration | Warnings / errors | CTest |
|---|---|---|
| `debug` | 0 / 0 | 10/10 passed |
| `release` | 0 / 0 | 10/10 passed |
| `asan` (ASan + UBSan) | 0 / 0 | 10/10 passed |
| `arm-cm4f` | 0 / 0 | portability gate PASSED, control library 4072 bytes (unchanged) |

All suites pass with 0 failures:

| Suite | Tests | Checks |
|---|---|---|
| `test_closed_loop` | 5 | 5 291 |
| `test_sim_hw` | 12 | 264 |
| `test_buck_model` | 10 | 224 |
| `test_converter` | 14 | 174 651 |
| `test_fault` | 16 | 63 990 |
| `test_meas` | 15 | 182 |
| `test_ramp` | 17 | 207 468 |
| `test_pi` | 22 | 12 250 |
| `test_config` | 5 | 32 |
| `test_framework_smoke` | 2 | 6 |

**Scenario re-run.** `p2_sim_main` was run from each host build (release, debug, asan) into a
fresh `mktemp -d` directory. In every case all 6 outputs (5 CSV traces and `summary.txt`) are
**byte-identical** to the frozen evidence in `results/s1_9/`, and all scenarios A–E pass. The
numerical results in section 17 are therefore unchanged.

### 18.3 Evidence and protected directories

* **`results/s1_9/`:** the SHA-256 of all 6 files is unchanged; the evidence is preserved.

  | File | SHA-256 (first 16 hex digits) |
  |---|---|
  | `scenario_A_2V.csv` | `f05878d2bead188e` |
  | `scenario_B_5V.csv` | `4489586505ce9af9` |
  | `scenario_C_8V.csv` | `627ea35d73416f13` |
  | `scenario_D_5_6_5V.csv` | `9a6025c280a1a518` |
  | `scenario_E_fault_recovery.csv` | `16e89adc8e130059` |
  | `summary.txt` | `df5e74e810b53203` |

* **`Doc/`:** all 16 files match
  `hardware/Project2_Digital_Buck_RevB/evidence/baseline_manifest_sha256.txt`.
* **`hardware/Project2_Digital_Buck_RevB/`:** all 145 entries of `SHA256SUMS.csv` match in size
  and SHA-256.
* No Git repository was initialized and no orders were placed.

### 18.4 Remaining limitations (carried into Stage 2)

1. **PI gains validated on the nominal model only.** Kp = 0.01, Ki = 21 are adequate for the
   nominal non-ideal averaged plant. They are not validated over component tolerances (L ±15 %,
   C ±20 %), the assumed ESR and Vf, load or input steps, or with switching ripple. The ideal
   lossless plant was marginal (S1-2).
2. **Small steady-state oscillation.** A bounded DPWM quantization limit cycle of 8–15 mV p-p
   (one PWM count toggling; ≈ 475 Hz at 2 V and 8 V) remains. It is inside all tolerances; no
   change has been made (17.5).
3. **Physical hardware testing pending.** No board exists, and nothing is hardware-verified. This
   includes measurement accuracy (offset < 30 mA), the COMP1 → TIM1 break path, the
   duty → CCR1 / PWM mode 2 / TC4426 / P-MOSFET polarity chain, the mailbox concurrency and real
   ISR timing. The open hardware items from the PCB phase remain open: L1 Isat, F1 holder, Q1/U1
   sourcing, 12 V supply.
4. **Latent test fragility.** `memcmp` of padded structs in `test_buck_model` (16.7) is not
   changed.

### 18.5 Status

**Stage 1 software is frozen and ready for STM32 integration (Stage 2).** The portable control
library (`include/`, `src/`; pi, ramp, meas, fault, converter) builds warning-free for the
Cortex-M4F with no double-precision or libc dependencies. The PC simulation (`simulation/`)
demonstrates closed-loop regulation at 2 / 5 / 8 V, T5 reference steps, and manual fault recovery
in the nominal model. Stage 2 has not been started.
