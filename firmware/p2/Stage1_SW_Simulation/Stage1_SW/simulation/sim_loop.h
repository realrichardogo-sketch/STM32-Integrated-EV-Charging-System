/*
 * sim_loop.h - closed-loop runner (PC only): buck plant -> ADC emulation -> meas -> converter/PI
 *              -> PWM emulation -> buck plant. Shared by simulation/sim_main.c and
 *              tests/test_closed_loop.c so that both run exactly the same loop.
 *
 * One call of sim_loop_tick() = one 100 us control tick, scheduled as documented in sim_hw.h:
 *   1. sim_hw_pwm_update_event()            applied duty <- pending (duty of the previous tick)
 *   2. sim_hw_sample()                      ADC of the filtered signals -> meas_from_adc()
 *   3. converter_step(in, cmd)              command processed inside (START/STOP/CLEAR/SET_VREF)
 *   4. sim_hw_pwm_command(duty, enable)     pending <- new duty; a disable acts immediately
 *   5. 100 x { sim_hw_pwm_output(); buck_step(1 us); buck_outputs(); sim_hw_analog_step() }
 *      a break latched in a plant step removes the drive from the next plant step.
 *
 * Initial conditions: plant at rest (iL = 0, vC = 0); the 12 V supply is present before START, so
 * the VIN sense filter is preset to vin through sim_hw_set_filters() (the converter's own
 * 10.5-13.5 V START check is untouched); VOUT filter 0 V; current offset calibration 0 A.
 *
 * The runner never clears a hardware break or issues a command by itself.
 */
#ifndef P2_SIM_LOOP_H
#define P2_SIM_LOOP_H

#include <stdbool.h>
#include <stdint.h>

#include "buck_model.h"
#include "converter.h"
#include "meas.h"
#include "sim_hw.h"

#ifdef __cplusplus
extern "C" {
#endif

#define SIM_LOOP_H_S            (1.0e-6)                 /* plant step                  */
#define SIM_LOOP_STEPS_PER_TICK (100)                    /* 100 us / 1 us                */

typedef struct {
    buck_model_t  plant;
    sim_hw_t      hw;
    converter_t   conv;
    meas_cal_t    cal;
    double        vin_v;
    long          tick;               /* ticks executed                                  */
    int           force_comp_at_step; /* >= 0: force COMP1 high at this plant step of the
                                         NEXT tick (fault injection), then reset to -1     */
} sim_loop_t;

/* One record per tick (values at the end of the tick unless noted). */
typedef struct {
    double       t_s;                 /* time at the end of the tick                     */
    conv_state_t state;               /* converter state after converter_step()          */
    float        vset_v;              /* stored setpoint                                 */
    float        vref_v;              /* ramp reference used by the PI this tick         */
    double       vload_v;             /* plant: load voltage (VOUT - RTN), true value     */
    double       vout_gnd_v;          /* plant: uncorrected VOUT vs GND                  */
    double       iload_a;             /* plant: load current                             */
    double       ishunt_a;            /* plant: R6 current                               */
    float        meas_vload_v;        /* controller's corrected reading this tick        */
    float        duty_cmd;            /* converter output duty this tick                 */
    double       duty_applied_first;  /* applied duty in the first plant step            */
    double       duty_applied_last;   /* applied duty in the last plant step             */
    bool         pwm_enable;          /* converter request                               */
    conv_cmd_result_t cmd_result;
    uint32_t     fault_latched;
    fault_code_t fault_primary;
    meas_status_t meas_status;
    bool         comp_active;         /* simulated COMP1 at the end of the tick          */
    bool         break_latched;       /* simulated TIM1 break latch at the end           */
} sim_rec_t;

/* Nominal Rev B set-up (buck_params_default, sim_hw_params_default, converter_init). */
bool sim_loop_init(sim_loop_t *s, double vin_v);

/* One control tick; cmd may be NULL. rec may be NULL (else zeroed first, filled on success).
 * Fail-fast: returns false immediately at the first failing simulation operation (the tick is
 * then incomplete). An ADC range error is not a failure: it reaches the converter as
 * MEAS_ERR_RANGE in meas_status. */
bool sim_loop_tick(sim_loop_t *s, const conv_cmd_t *cmd, sim_rec_t *rec);

#ifdef __cplusplus
}
#endif

#endif /* P2_SIM_LOOP_H */
