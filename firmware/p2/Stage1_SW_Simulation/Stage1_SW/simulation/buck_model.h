/*
 * buck_model.h - averaged plant model of the Rev B asynchronous buck converter (PC only).
 *
 * Double precision, C11, no heap, no global state. Does NOT call any control module (pi, ramp,
 * fault, converter); it only reuses the hardware constants of config.h for its defaults.
 *
 * ------------------------------------------------------------------------------------------------
 * Circuit (Rev B netlist): Q1 (P-MOSFET) from VIN to the switch node SW, D1 (1N5822G) from GND
 * (anode) to SW, L1 + DCR from SW to VOUT. Between VOUT and RTN: C5 (+ ESR), load, bleeder R5.
 * R6 (shunt) from RTN to GND. VOUT divider R8 + R9 from VOUT to GND (its current bypasses R6).
 *
 * States: iL (inductor current, A, >= 0) and vC (C5 internal capacitor voltage, V).
 *
 * Algebraic network (given iL, vC). G = 1/Rload + 1/Rbleed, gd = 1/Rdiv, k = gd*R6:
 *     Vload  = (iL*Resr + vC*(1+k)) / ((G*Resr + 1)*(1+k) + gd*Resr)    VOUT - RTN
 *     iRTN   = (iL - gd*Vload) / (1+k)                                  current through R6
 *     Vrtn   = R6 * iRTN                                                RTN vs GND
 *     Vout   = Vload + Vrtn                                             VOUT vs GND (uncorrected)
 *     iC     = iRTN - G*Vload                                           into C5
 *   (derived from KCL at RTN: iRTN = G*Vload + (Vload - vC)/Resr, and at VOUT:
 *    iL = iRTN + gd*Vout; valid for Resr = 0 and R6 = 0 as well.)
 *
 * Averaged dynamics (duty D = conduction duty of Q1, 0 when PWM is disabled):
 *     L  * diL/dt = D*Vin - (1-D)*Vf - iL*DCR - Vout
 *     C  * dvC/dt = iC
 *   Ideal case (DCR = R6 = Resr = Vf = 0, no bleeder/divider): L diL/dt = D Vin - Vout,
 *   C dVout/dt = iL - Vout/Rload.
 *
 * Diode / discontinuous-conduction approximation:
 *   - D1 is modelled as a constant forward drop Vf while it conducts (fraction 1-D of the period).
 *   - The diode blocks reverse current: if iL <= 0 and the averaged inductor voltage is <= 0, the
 *     current is held at 0 (diL/dt = 0); after every integration step iL is limited to >= 0.
 *   - This is NOT a true DCM averaged model: in real discontinuous conduction the output rises
 *     above D*Vin (and the switching ripple is not represented at all). The model is accurate in
 *     continuous conduction, which covers the specified 2-8 V operation into 10 ohm (load current
 *     0.2-0.8 A against a ripple of at most 0.21 A pk-pk, design calculations). Light-load, no-load
 *     and start-up intervals with iL near 0 are only approximate.
 *   - PWM disabled: D = 0, the diode freewheels while iL > 0, then iL stays 0 and C5 discharges
 *     through load, bleeder and divider.
 *
 * Other limitations: averaged over the 20 us PWM period (no ripple, no switching edges); ideal
 * input source (C1 and source impedance not modelled); Q1 on-resistance and switching losses not
 * modelled; all elements linear and temperature-independent; no inductor saturation.
 *
 * Integration: fixed-step classical RK4, step h (default 1 us), deterministic.
 * ------------------------------------------------------------------------------------------------
 */
#ifndef P2_BUCK_MODEL_H
#define P2_BUCK_MODEL_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Defaults that are not in config.h. Status of each value is stated; none is measured. */
#define BUCK_ESR_ASSUMED_OHM    (0.1)     /* C5 ESR: ASSUMED (design calculations, ripple estimate) */
#define BUCK_VF_ASSUMED_V       (0.5)     /* D1 1N5822G forward drop: ASSUMED (design calculations) */
#define BUCK_R_BLEED_OHM        (1000.0)  /* R5 1 k, VOUT-RTN (BOM)                                 */
#define BUCK_R_DIV_OHM          (9000.0)  /* R8 6.8 k + R9 2.2 k, VOUT-GND (BOM)                    */

#define BUCK_H_DEFAULT_S        (1.0e-6)
#define BUCK_H_MAX_S            (1.0e-5)  /* well below the smallest time constant (~47 us, ESR*C)  */
#define BUCK_VIN_MAX_V          (100.0)
#define BUCK_VF_MAX_V           (2.0)

typedef struct {
    double l_h;          /* inductance                                   > 0 */
    double dcr_ohm;      /* inductor DC resistance                       >= 0 */
    double c_f;          /* output capacitance                           > 0 */
    double esr_ohm;      /* output capacitor ESR                         >= 0 */
    double r_load_ohm;   /* load, VOUT-RTN               > 0, +INFINITY = open */
    double r_shunt_ohm;  /* R6, RTN-GND                                  >= 0 */
    double r_bleed_ohm;  /* bleeder R5, VOUT-RTN         > 0, +INFINITY = not fitted */
    double r_div_ohm;    /* VOUT divider, VOUT-GND       > 0, +INFINITY = not fitted */
    double v_diode_v;    /* freewheel diode forward drop      0 .. BUCK_VF_MAX_V */
} buck_params_t;

typedef enum {
    BUCK_OK = 0,
    BUCK_ERR_NULL = 1,
    BUCK_ERR_PARAM = 2,
    BUCK_ERR_NOT_INIT = 3
} buck_status_t;

typedef struct {
    buck_params_t p;
    double   il_a;       /* state: inductor current */
    double   vc_v;       /* state: capacitor (internal) voltage */
    double   t_s;        /* simulated time */
    uint32_t init_marker;
} buck_model_t;

#define BUCK_INIT_MARKER (0x42434B31u)   /* "BCK1" */

typedef struct {
    double il_a;         /* inductor current                                    */
    double vc_v;         /* capacitor internal voltage                          */
    double vload_v;      /* VOUT - RTN: voltage at the load                     */
    double vout_gnd_v;   /* VOUT vs GND: what the ADC divider sees (uncorrected) */
    double v_rtn_v;      /* RTN vs GND: shunt drop                              */
    double ishunt_a;     /* current through R6                                  */
    double iload_a;      /* current through the load                            */
    double icap_a;       /* current into C5                                     */
} buck_outputs_t;

/* Rev B defaults: L, DCR (datasheet MAXIMUM), C, Rload, R6 from config.h; ESR and Vf ASSUMED;
 * bleeder and divider from the BOM. */
buck_status_t buck_params_default(buck_params_t *p);

/* Ideal reference: DCR = R6 = ESR = Vf = 0, bleeder and divider not fitted; L, C, Rload nominal. */
buck_status_t buck_params_ideal(buck_params_t *p);

buck_status_t buck_params_validate(const buck_params_t *p);

/* Validate and store parameters; zero state (iL = 0, vC = 0, t = 0). Invalid: not initialized. */
buck_status_t buck_init(buck_model_t *m, const buck_params_t *p);

/* Set the state (iL >= 0, finite vC). */
buck_status_t buck_set_state(buck_model_t *m, double il_a, double vc_v);

/* Advance by one RK4 step h_s (0 < h_s <= BUCK_H_MAX_S) with input vin_v (0..BUCK_VIN_MAX_V),
 * duty (0..1, Q1 conduction duty) and pwm_enable (false -> duty treated as 0). Invalid input:
 * BUCK_ERR_PARAM and the state is unchanged. */
buck_status_t buck_step(buck_model_t *m, double vin_v, double duty, bool pwm_enable, double h_s);

/* Network quantities for the present state. */
buck_status_t buck_outputs(const buck_model_t *m, buck_outputs_t *out);

#ifdef __cplusplus
}
#endif

#endif /* P2_BUCK_MODEL_H */
