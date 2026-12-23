/* p3v_scenario.c - see p3v_scenario.h */
#include "p3v_scenario.h"

#include <string.h>

#include "p3v_config.h"
#include "protocol/gbt_id.h"

void p3v_vehicle_params(gbt_vehicle_params_t *vp)
{
    memset(vp, 0, sizeof *vp);
    vp->battery_type = (uint8_t)P3V_BATTERY_TYPE;
    vp->rated_capacity_mah = P3V_RATED_CAPACITY_MAH;
    vp->rated_voltage_mv = P3V_RATED_VOLTAGE_MV;
    vp->max_cell_voltage_mv = P3V_MAX_CELL_MV;
    vp->max_charge_current_ma = P3V_MAX_CHARGE_MA;
    vp->nominal_energy_wh = P3V_NOMINAL_ENERGY_WH;
    vp->max_charge_voltage_mv = P3V_MAX_CHARGE_MV;
    vp->max_cell_temp_c = (int16_t)P3V_MAX_CELL_TEMP_C;
    vp->initial_soc_permille = (uint16_t)P3V_SOC_START_PERMILLE;
}

const char *p3v_scenario_name(uint32_t s)
{
    switch (s) {
    case P3V_TC01_NORMAL:       return "TC01 normal 2 V";
    case P3V_TC02_VEHICLE_STOP: return "TC02 vehicle stop";
    case P3V_TC03_CHARGER_STOP: return "TC03 charger stop";
    case P3V_TC04_BCL_DROPOUT:  return "TC04 BCL dropout";
    case P3V_TC05_DEMAND_5V:    return "TC05a 5 V demand";
    case P3V_TC05_DEMAND_LOW_I: return "TC05b 200 mA demand";
    case P3V_TC05_DEMAND_CC:    return "TC05c CC mode";
    case P3V_TC06_DEMAND_CHANGE:return "TC06 2 V -> 5 V";
    default:                    return "unknown";
    }
}

bool p3v_init(p3v_t *v, uint32_t scenario, uint32_t now_ms)
{
    memset(v, 0, sizeof *v);
    const bool known = (strcmp(p3v_scenario_name(scenario), "unknown") != 0);
    v->scenario = known ? scenario : P3V_TC01_NORMAL;
    uint32_t mv = P3V_DEMAND_MV;
    uint32_t ma = P3V_DEMAND_MA;
    uint8_t mode = (uint8_t)P3V_MODE_CV;
    uint16_t target = 1000u;                          /* unreachable: no SOC stop */
    uint16_t rate = 0u;
    switch (v->scenario) {
    case P3V_TC01_NORMAL:
        target = (uint16_t)P3V_SOC_TARGET_PERMILLE;
        rate = (uint16_t)P3V_SOC_RATE_PERMILLE_S;
        break;
    case P3V_TC05_DEMAND_5V:    mv = P3V_TC05_V_MV; break;
    case P3V_TC05_DEMAND_LOW_I: ma = P3V_TC05_I_MA; break;
    case P3V_TC05_DEMAND_CC:    mode = (uint8_t)P3V_MODE_CC; break;
    default: break;
    }
    battery_model_init(&v->batt, (uint16_t)P3V_SOC_START_PERMILLE, target, rate, mv, ma, mode);
    (void)battery_model_step(&v->batt, now_ms, 0u, &v->demand);
    return known;
}

void p3v_step(p3v_t *v, gbt_node_t *node, uint32_t now_ms)
{
    gbt_node_status_t ns;
    gbt_node_get_status(node, &ns);
    const uint8_t charging = (uint8_t)((ns.phase == GBT_NODE_PHASE_CHARGING) ? 1u : 0u);
    if ((charging != 0u) && (v->charging_seen == 0u)) {
        v->charging_seen = 1u;
        v->t_charge0 = now_ms;
    }
    v->last_phase = ns.phase;
    const uint8_t soc_reached = battery_model_step(&v->batt, now_ms, charging, &v->demand);
    const uint8_t due = (uint8_t)((v->charging_seen != 0u) &&
                                  ((uint32_t)(now_ms - v->t_charge0) >= P3V_ACTION_MS));
    switch (v->scenario) {
    case P3V_TC01_NORMAL:
        if ((soc_reached != 0u) && (charging != 0u) && (v->stop_sent == 0u)) {
            v->stop_sent = 1u;
            gbt_node_request_stop(node, GBT_STOP_REASON_SOC_TARGET, now_ms);
        }
        break;
    case P3V_TC02_VEHICLE_STOP:
        if ((due != 0u) && (charging != 0u) && (v->stop_sent == 0u)) {
            v->stop_sent = 1u;
            gbt_node_request_stop(node, GBT_STOP_REASON_REQUEST, now_ms);
        }
        break;
    case P3V_TC04_BCL_DROPOUT:
        if (due != 0u) {
            v->bcl_drop = 1u;
        }
        break;
    case P3V_TC06_DEMAND_CHANGE:
        if (due != 0u) {
            v->changed = 1u;
        }
        if (v->changed != 0u) {
            v->demand.voltage_mv = P3V_TC06_TO_MV;
        }
        break;
    default:
        break;                                        /* TC03, TC05x: demand only */
    }
    gbt_node_set_vehicle_demand(node, &v->demand);
}

uint8_t p3v_tx_filter(void *ctx, const gbt_can_frame_t *f)
{
    p3v_t *v = (p3v_t *)ctx;
    gbt_msg_t m;
    if ((v->bcl_drop != 0u) && (gbt_id_classify(f->id, &m) == GBT_ID_OK) && (m == GBT_MSG_BCL)) {
        v->bcl_dropped++;
        return 0u;
    }
    return 1u;
}
