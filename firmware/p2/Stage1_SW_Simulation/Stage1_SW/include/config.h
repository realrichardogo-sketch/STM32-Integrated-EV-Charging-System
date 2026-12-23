/*
 * config.h - centralized parameters for the Project 2 digital buck converter (Revision B baseline).
 *
 * Two strictly separated groups:
 *
 *   P2_HW_*   HARDWARE PARAMETERS. Facts of the Rev B power board and MCU peripheral set-up
 *             (component values, sensing ratios, timer set-up, hardware protection levels).
 *             They are owned by the hardware design and are NOT software tuning knobs.
 *             Physical verification status: none of these has been measured on hardware
 *             (no board has been built). Sources: Doc/PROJECT2_DESIGN_REV_B.pdf,
 *             Doc/Project2_Digital_Buck/docs/DESIGN_CALCULATIONS.md.
 *
 *   P2_CFG_*  SOFTWARE CONFIGURATION. Control timing, controller gains, limits, reference ramp and
 *             software fault thresholds/persistence. Approved decisions D1-D8 are referenced where
 *             they apply (see docs/ARCHITECTURE.md).
 *
 * Units are SI unless the name says otherwise. All floating constants are float32 literals ('f'
 * suffix): the STM32G474 FPU is single precision, so no value here may force double arithmetic.
 * Integer quantities that define timing are kept as integers so that their consistency can be
 * checked at compile time (C11 _Static_assert).
 *
 * This header is pure C11: no STM32 HAL, CMSIS or device headers.
 */
#ifndef P2_CONFIG_H
#define P2_CONFIG_H

/* ================================================================================================
 * HARDWARE PARAMETERS (Rev B) - not tunable in software
 * ============================================================================================== */

/* Power stage */
#define P2_HW_VIN_NOMINAL_V          (12.0f)     /* nominal input voltage */
#define P2_HW_L_NOMINAL_H            (330.0e-6f) /* L1 Bourns 2100LL-331-V-RC, +-15 % at 0 A      */
#define P2_HW_L_DCR_MAX_OHM          (0.103f)    /* L1 DC resistance, datasheet maximum          */
#define P2_HW_COUT_NOMINAL_F         (470.0e-6f) /* C5 Panasonic EEU-FR1E471B, +-20 %            */
#define P2_HW_RLOAD_NOMINAL_OHM      (10.0f)     /* external load; never below 10 ohm (Rev B)    */
#define P2_HW_R_SHUNT_OHM            (0.1f)      /* R6, in series with ALL inductor current      */

/* Output and input sensing (divider ratios and current-sense gain) */
#define P2_HW_VOUT_DIVIDER_RATIO     (2200.0f / (6800.0f + 2200.0f))    /* R9/(R8+R9) = 0.2444 */
#define P2_HW_VIN_DIVIDER_RATIO      (10000.0f / (33000.0f + 10000.0f)) /* R11/(R10+R11) = 0.2326 */
#define P2_HW_ISENSE_GAIN_V_PER_A    (1.6f)      /* 0.1 ohm x OPAMP3 PGA x16                    */
#define P2_HW_ADC_VREF_V             (3.3f)
#define P2_HW_ADC_FULL_SCALE_COUNTS  (4095u)     /* 12-bit ADC                                   */

/* PWM timer (TIM1, centre-aligned): f_pwm = f_tim / (2 * ARR) */
#define P2_HW_TIM1_CLOCK_HZ          (170000000u)
#define P2_HW_TIM1_ARR               (1700u)
#define P2_HW_PWM_FREQ_HZ            (50000u)

/* Hardware protection (COMP1 -> TIM1 break, CPU independent). Software only reports this event. */
#define P2_HW_OC_HW_TRIP_A           (1.5f)

/* Duty semantics (architecture correction 3): every duty value in the software is the fraction of
 * the PWM period during which the P-MOSFET Q1 CONDUCTS. The mapping to timer compare values,
 * PWM mode 2 and the inverting TC4426 gate driver belongs to the future PWM driver, not here. */

/* ================================================================================================
 * SOFTWARE CONFIGURATION (Rev B baseline + approved decisions D1-D8)
 * ============================================================================================== */

/* Control timing */
#define P2_CFG_CONTROL_FREQ_HZ       (10000u)            /* control (ISR) rate                    */
#define P2_CFG_CONTROL_PERIOD_US     (100u)              /* Ts in microseconds (integer form)      */
#define P2_CFG_CONTROL_PERIOD_S      (100.0e-6f)         /* Ts = 1 / P2_CFG_CONTROL_FREQ_HZ        */
#define P2_CFG_PWM_PERIODS_PER_CTRL  (P2_HW_PWM_FREQ_HZ / P2_CFG_CONTROL_FREQ_HZ)   /* = 5 (RCR 9) */

/* Duty limits (conduction duty of Q1, see duty semantics above) */
#define P2_CFG_DUTY_MIN              (0.0f)
#define P2_CFG_DUTY_MAX              (0.80f)  /* keeps a 4 us off-time for the mid-off-time ADC sample */

/* PI controller - PROVISIONAL starting gains (Rev B open issue N3); must be validated in simulation */
#define P2_CFG_PI_KP                 (0.01f)  /* duty per volt                                    */
#define P2_CFG_PI_KI                 (21.0f)  /* duty per volt-second (2*pi*40 Hz / 12 V)         */

/* Reference ramp (soft start and, per D5, every setpoint change in RUN) */
#define P2_CFG_RAMP_RATE_V_PER_S     (40.0f)  /* 0 -> 8 V in 200 ms; every start begins at 0 V (D6) */
#define P2_CFG_VSET_MIN_V            (2.0f)
#define P2_CFG_VSET_MAX_V            (8.0f)

/* Software fault thresholds and persistence (consecutive control samples at 10 kHz).
 * Comparisons are strict ('above' / 'below'). Protection uses the UNCORRECTED output reading. */
#define P2_CFG_OV_ABS_V              (9.0f)   /* output overvoltage, absolute                    */
#define P2_CFG_OV_ABS_SAMPLES        (2u)     /* 200 us                                          */
#define P2_CFG_OV_TRACK_MARGIN_V     (1.0f)   /* output above reference + 1.0 V (D3: uncorrected  */
#define P2_CFG_OV_TRACK_SAMPLES      (20u)    /*  reading; armed in SOFT_START and RUN) 2 ms      */
#define P2_CFG_OC_AVG_A              (1.0f)   /* average overcurrent                             */
#define P2_CFG_OC_AVG_SAMPLES        (3u)     /* D1: 3 CONSECUTIVE samples above 1.0 A (300 us)  */
#define P2_CFG_VIN_UV_V              (10.0f)  /* input undervoltage fault: below 10.0 V          */
#define P2_CFG_VIN_OV_V              (13.5f)  /* input overvoltage fault: above 13.5 V           */
#define P2_CFG_VIN_FAULT_SAMPLES     (100u)   /* 10 ms (see input RC filter note below)          */
#define P2_CFG_VIN_START_MIN_V       (10.5f)  /* START accepted only for 10.5 V <= Vin <= 13.5 V */
#define P2_CFG_VIN_START_MAX_V       (13.5f)
#define P2_CFG_NO_OUTPUT_RATIO       (0.5f)   /* output below 0.5 x reference ...                */
#define P2_CFG_NO_OUTPUT_SAMPLES     (1000u)  /* ... for 100 ms, in RUN only                     */
#define P2_CFG_CLEAR_I_MAX_A         (0.1f)   /* D7: CLEAR needs all causes inactive, COMP1 low, */
                                              /*     and measured current below 0.1 A            */
/* Note (architecture correction 4): the VIN divider has an RC filter (7.67 kohm x 100 nF,
 * tau = 0.77 ms). Input-protection response time = filter delay + 10 ms persistence; it must be
 * accounted for when the input protection is evaluated (Stage 1.3 simulation, Stage 2 hardware). */

/* ================================================================================================
 * Compile-time consistency checks (integer relations only; float relations are checked at run
 * time in tests/test_config.c)
 * ============================================================================================== */
_Static_assert(P2_HW_TIM1_CLOCK_HZ / (2u * P2_HW_TIM1_ARR) == P2_HW_PWM_FREQ_HZ,
               "TIM1 centre-aligned set-up must give the 50 kHz PWM frequency");
_Static_assert(P2_HW_PWM_FREQ_HZ % P2_CFG_CONTROL_FREQ_HZ == 0u,
               "control rate must be an integer sub-multiple of the PWM rate");
_Static_assert(P2_CFG_PWM_PERIODS_PER_CTRL == 5u, "Rev B: one control update every 5 PWM periods");
_Static_assert(P2_CFG_OV_TRACK_SAMPLES * P2_CFG_CONTROL_PERIOD_US == 2000u, "tracking OV persistence must be 2 ms");
_Static_assert(P2_CFG_VIN_FAULT_SAMPLES * P2_CFG_CONTROL_PERIOD_US == 10000u, "input fault persistence must be 10 ms");
_Static_assert(P2_CFG_NO_OUTPUT_SAMPLES * P2_CFG_CONTROL_PERIOD_US == 100000u, "no-output persistence must be 100 ms");
_Static_assert(P2_CFG_CONTROL_FREQ_HZ == 10000u, "Rev B control rate is 10 kHz");
_Static_assert(P2_CFG_CONTROL_PERIOD_US * P2_CFG_CONTROL_FREQ_HZ == 1000000u,
               "integer control period must match the control rate");

#endif /* P2_CONFIG_H */
