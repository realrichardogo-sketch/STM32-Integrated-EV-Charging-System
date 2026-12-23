/*
 * p3_config.h - Project 3 integrated firmware: identity, build options and the bench profile.
 *
 * Pure C (no HAL, no CMSIS): shared by the firmware, the host tests and the SIL.
 *
 * Units: voltage mV, current mA, time ms (HAL tick) unless stated otherwise.
 *
 * BENCH PROFILE (default, the only profile built into the firmware):
 *   A low-voltage laboratory profile for the Digital Buck Rev B into a 10.1 ohm resistive load.
 *   It is NOT a GB/T 27930 operating range and makes no compliance claim (docs/ARCHITECTURE.md
 *   section 5 lists every deviation). Only the 2.0 V operating point is enabled: it is the only
 *   one demonstrated on the power stage (Project 2 S5-05, owner-reported, ~1.8 s).
 *
 * STANDARD-ORIENTED PROFILE (reference only, Project 1 main.c values, used by the unchanged
 *   Project 1 regression suite): 750 V / 200 V / 250 A / 1 A. Never built into this firmware.
 */
#ifndef P3_CONFIG_H
#define P3_CONFIG_H

#include <stdint.h>

#define P3_FW_VERSION_STR   "0.1.0"
#define P3_FW_VERSION       (0x00000100u)          /* 0.1.0 */
#define P3_FW_MAGIC         (0x50334657u)          /* "P3FW" */

/* ---- Optional operating points (compile-time, default OFF: no hardware approval) ---------- */
#ifndef P3_ENABLE_5V
#define P3_ENABLE_5V 0
#endif
#ifndef P3_ENABLE_8V
#define P3_ENABLE_8V 0
#endif
#if (P3_ENABLE_5V != 0 && P3_ENABLE_5V != 1) || (P3_ENABLE_8V != 0 && P3_ENABLE_8V != 1)
#error "P3_ENABLE_5V / P3_ENABLE_8V must be 0 or 1"
#endif

/* ---- Exact voltage allowlist (no rounding to the nearest point, ever) ---------------------- */
#define P3_VSET_2V_MV       (2000u)
#define P3_VSET_5V_MV       (5000u)
#define P3_VSET_8V_MV       (8000u)
#define P3_VMASK_2V         (1u << 0)
#define P3_VMASK_5V         (1u << 1)
#define P3_VMASK_8V         (1u << 2)
#define P3_VMASK_BUILD      (P3_VMASK_2V | (P3_ENABLE_5V ? P3_VMASK_5V : 0u) | \
                             (P3_ENABLE_8V ? P3_VMASK_8V : 0u))

/* ---- Current-limit envelope per operating point -------------------------------------------
 * The converter regulates VOLTAGE only (Stage 1 PI); it cannot limit current. A requested current
 * (BCL SPN3073) is therefore a CONSTRAINT: it is accepted only if the resistive load can never draw
 * more than the request at that voltage. Minimum acceptable request = next 0.1 A step above
 *   I_max = (V + 50 mV) / (10.1 ohm x 0.95) + 15 mA
 *   (+50 mV: T2 regulation tolerance, Rev B PDF p.24; 0.95: ASSUMED 5 % load tolerance - the load
 *   resistor tolerance is not recorded; +15 mA: S5-04A A5 telemetry window upper bound).
 *   2.0 V: 214 + 15 = 229 mA -> 300 mA.  5.0 V: 526 + 15 = 541 mA -> 600 mA.
 *   8.0 V: 839 + 15 = 854 mA -> 900 mA (> the 0.8 A rating, so 8 V can never be accepted).
 * Requests below the envelope are REJECTED. While running, a measured current above the request
 * for P3_ILIM_PERSIST_MS stops the output (software stop, NOT current regulation). */
#define P3_ILIM_MIN_2V_MA   (300u)
#define P3_ILIM_MIN_5V_MA   (600u)
#define P3_ILIM_MIN_8V_MA   (900u)
#define P3_ILIM_PERSIST_MS  (20u)

/* ---- Charger parameters of the bench profile (CML, Project 1 gbt_charger_params_t) ---------
 * max/min voltage = highest/lowest ENABLED allowlist point: a BCL demand outside the window is
 * handled by the unchanged Project 1 logic (below min -> CST PROT-7; above max -> clamped by P1,
 * which the adapter detects and rejects, so no request is silently changed).
 * max current = Rev B rating 0.8 A. min current = 100 mA = one SPN3073 step, so the Project 1
 * "below minimum -> minimum" rule can never raise a request (every non-zero request is >= 100). */
#define P3_CHG_MAX_VOLTAGE_MV  (P3_ENABLE_8V ? 8000u : (P3_ENABLE_5V ? 5000u : 2000u))
#define P3_CHG_MIN_VOLTAGE_MV  (2000u)
#define P3_CHG_MAX_CURRENT_MA  (800u)
#define P3_CHG_MIN_CURRENT_MA  (100u)
#define P3_CHG_NUMBER          (0x01020304u)       /* as Project 1 */

/* Standard-oriented reference profile (Project 1 main.c:388-391), documentation/tests only. */
#define P3_STD_MAX_VOLTAGE_MV  (750000u)
#define P3_STD_MIN_VOLTAGE_MV  (200000u)
#define P3_STD_MAX_CURRENT_MA  (250000u)
#define P3_STD_MIN_CURRENT_MA  (1000u)

/* ---- Adapter timing -------------------------------------------------------------------------- */
#define P3_ARM_TIMEOUT_MS        (60000u)  /* ARM expires if no START follows                     */
#define P3_START_TIMEOUT_MS      (500u)    /* START accepted -> RUN/STEADY (2 V soft start 50 ms)  */
#define P3_STOP_TIMEOUT_MS       (100u)    /* stop requested -> converter OFF observed             */
#define P3_REQ_TIMEOUT_MS        (20u)     /* one ISR request -> result (ISR answers in 100 us)    */
#define P3_MEAS_STALE_MS         (20u)     /* telemetry older than this while active -> stop       */
#define P3_FB_MAX_AGE_MS         (50u)     /* feedback to Project 1 invalid when older             */
#define P3_COMM_LOSS_MS          (1500u)   /* backup to TO-14 (1 s): no valid BCL while active     */
#define P3_START_GRACE_MS        (3u)      /* telemetry after the START ack must show MOE = 1      */
/* Longest output run per START. Project 2 has no MCU-side closed-loop run limit (S5-05 section 6);
 * the S5-04A bench sequence plans 10 s -> 60 s steps, so one run is capped at 60 s, then a normal
 * charger stop (CST, not a fault). */
#define P3_MAX_RUN_MS            (60000u)

#endif /* P3_CONFIG_H */
