/*
 * p3v_scenario.h - Project 3 F103 B vehicle scenarios on the unchanged Project 1 vehicle node.
 * Pure C (no HAL): shared by the F103 B firmware and the host compatibility tests.
 * Main context only; call p3v_step() before every gbt_integ_step().
 */
#ifndef P3V_SCENARIO_H
#define P3V_SCENARIO_H

#include <stdint.h>

#include "app/battery_model.h"
#include "app/gbt_integration.h"
#include "protocol/gbt_node.h"

typedef struct {
    uint32_t             scenario;      /* P3V_* */
    battery_model_t      batt;
    gbt_vehicle_demand_t demand;
    uint8_t              charging_seen;
    uint32_t             t_charge0;     /* first pass in the charging phase */
    uint8_t              stop_sent;
    uint8_t              bcl_drop;      /* TC04: BCL frames are discarded before sending */
    uint8_t              changed;       /* TC06: demand changed */
    uint32_t             bcl_dropped;
    uint8_t              last_phase;
} p3v_t;

/* Bench vehicle parameters (BHM / BRM / BCP). */
void p3v_vehicle_params(gbt_vehicle_params_t *vp);
/* false for an unknown scenario id (the firmware then stays in TC01 and reports it). */
bool p3v_init(p3v_t *v, uint32_t scenario, uint32_t now_ms);
/* Updates the demand, requests the vehicle stop, starts the BCL dropout. */
void p3v_step(p3v_t *v, gbt_node_t *node, uint32_t now_ms);
/* gbt_integ_t tx_filter: returns 0 to drop a frame (TC04 BCL). ctx = p3v_t. */
uint8_t p3v_tx_filter(void *ctx, const gbt_can_frame_t *f);
const char *p3v_scenario_name(uint32_t scenario);

#endif /* P3V_SCENARIO_H */
