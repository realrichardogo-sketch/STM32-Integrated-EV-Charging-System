/*
 * p3v_config.h - Project 3 F103 B vehicle: bench parameters and scenario identifiers.
 *
 * The bench vehicle matches the Project 3 charger bench profile (firmware/integration/p3_config.h).
 * Compatibility with the charger's ACTUAL acceptance conditions is checked at compile time below:
 *   - BCL voltage = exactly one enabled allowlist point (2000 mV) and inside the CML window
 *     (P3_CHG_MIN/MAX_VOLTAGE_MV): Project 1 neither stops (below min) nor clamps (above max);
 *   - BCL current >= the 2 V current envelope (P3_ILIM_MIN_2V_MA) and <= CML max current;
 *   - BCP max current >= BCL current and BCP max voltage >= BCL voltage: the Project 1 SAF-2 local
 *     clamps (gbt_safety_apply_bcl) leave the request unchanged, so output_p2 sees no "CLAMPED";
 *   - mode CV (output_p2 refuses CC);
 *   - every current is a multiple of 100 mA (SPN3073 resolution; no truncation on encoding).
 * BHM: the Project 1 charger only decodes it (gbt_charger_sm.c TC04); 2.5 V is sent.
 * Values are the same as the Python bench vehicle (pc/vehicle/protocol.py VehicleParams/Demand).
 */
#ifndef P3V_CONFIG_H
#define P3V_CONFIG_H

#include "p3_config.h"   /* Project 3 charger bench profile (single source of truth) */

#define P3V_FW_VERSION_STR       "0.1.0"

/* Bench vehicle (BHM / BRM / BCP) */
#define P3V_BATTERY_TYPE         (0x03u)
#define P3V_RATED_CAPACITY_MAH   (1000u)
#define P3V_RATED_VOLTAGE_MV     (2000u)
#define P3V_MAX_CELL_MV          (2500u)
#define P3V_MAX_CHARGE_MA        (500u)     /* BCP SPN2817 */
#define P3V_NOMINAL_ENERGY_WH    (100u)
#define P3V_MAX_CHARGE_MV        (2500u)    /* BHM SPN2601 and BCP SPN2819 */
#define P3V_MAX_CELL_TEMP_C      (50)
#define P3V_SOC_START_PERMILLE   (500u)

/* BCL demand */
#define P3V_DEMAND_MV            (P3_VSET_2V_MV)
#define P3V_DEMAND_MA            (500u)
#define P3V_MODE_CV              (0x01u)
#define P3V_MODE_CC              (0x02u)

/* Scenario timing (ms after the vehicle entered the charging phase) */
#define P3V_ACTION_MS            (2000u)    /* TC02 stop, TC04 BCL dropout, TC06 demand change */
#define P3V_SOC_TARGET_PERMILLE  (520u)     /* TC01: SOC 50.0 % -> 52.0 % at 1 %/s = about 2 s */
#define P3V_SOC_RATE_PERMILLE_S  (10u)

/* Scenarios */
#define P3V_TC01_NORMAL          (1u)       /* 2 V session, stop at SOC target (BST reason SOC)  */
#define P3V_TC02_VEHICLE_STOP    (2u)       /* vehicle stop request after P3V_ACTION_MS          */
#define P3V_TC03_CHARGER_STOP    (3u)       /* vehicle never stops; operator STOP on the G474     */
#define P3V_TC04_BCL_DROPOUT     (4u)       /* BCL no longer transmitted after P3V_ACTION_MS      */
#define P3V_TC05_DEMAND_5V       (51u)      /* unsupported: 5000 mV                               */
#define P3V_TC05_DEMAND_LOW_I    (52u)      /* unsupported: 200 mA (< 300 mA envelope)            */
#define P3V_TC05_DEMAND_CC       (53u)      /* unsupported: constant-current mode                 */
#define P3V_TC06_DEMAND_CHANGE   (6u)       /* 2000 mV -> 5000 mV after P3V_ACTION_MS             */
#define P3V_TC05_V_MV            (5000u)
#define P3V_TC05_I_MA            (200u)
#define P3V_TC06_TO_MV           (P3_VSET_5V_MV)

#ifndef P3V_SCENARIO
#define P3V_SCENARIO P3V_TC01_NORMAL
#endif

_Static_assert(P3V_DEMAND_MV >= P3_CHG_MIN_VOLTAGE_MV && P3V_DEMAND_MV <= P3_CHG_MAX_VOLTAGE_MV,
               "BCL voltage outside the charger CML window");
_Static_assert((P3_VMASK_BUILD & P3_VMASK_2V) != 0u, "2 V point must be enabled in the charger build");
_Static_assert(P3V_DEMAND_MA >= P3_ILIM_MIN_2V_MA, "BCL current below the 2 V current envelope");
_Static_assert(P3V_DEMAND_MA <= P3_CHG_MAX_CURRENT_MA, "BCL current above CML max current");
_Static_assert(P3V_MAX_CHARGE_MA >= P3V_DEMAND_MA, "BCP max current would clamp the BCL current");
_Static_assert(P3V_MAX_CHARGE_MV >= P3V_DEMAND_MV, "BCP max voltage would clamp the BCL voltage");
_Static_assert(P3V_DEMAND_MA % 100u == 0u && P3V_MAX_CHARGE_MA % 100u == 0u, "0.1 A resolution");
_Static_assert(P3V_TC05_I_MA < P3_ILIM_MIN_2V_MA, "TC05 current case must be below the envelope");
_Static_assert(P3V_TC05_V_MV > P3_CHG_MAX_VOLTAGE_MV, "TC05 voltage case must exceed CML max");

#endif /* P3V_CONFIG_H */
