# G474 adapter — integration instructions for the official `Project1_G474` (NOT APPLIED)

STEP 07-C1.2-B1. These are instructions for a later, separately authorised step (B2).
The official Windows project, its `main.c`, `.ioc` and `.uvprojx` have **not** been modified.
The same wiring is exercised on the host by `tests/sil/test_port_g474_session.c`.

## 1. Keil source groups and include path (Owner, in µVision)

Add from the verified Windows mirror of this repository (paths relative to the mirror root):

| Group | Files |
|---|---|
| `GBT/Common` | `common/gbt_types.c` |
| `GBT/Protocol` | `protocol/gbt_ring.c`, `gbt_outbox.c`, `gbt_timer.c`, `gbt_id.c`, `gbt_codec.c`, `gbt_bits.c`, `gbt_codec_ext.c`, `gbt_tp.c`, `gbt_safety.c`, `gbt_charger_sm.c`, `gbt_vehicle_sm.c`, `gbt_node.c` |
| `GBT/App` | `app/gbt_integration.c`, `app/sim_plant.c` |
| `GBT/Port` | `ports/common/gbt_spsc.c`, `ports/stm32/g474/port_g474.c` |

Include path: add the mirror root (sources include `"protocol/…"`, `"hal/hal.h"`, …).
No new defines. Do not add `app/linux_*`, `ports/linux/*`, `tests/*`.
`port_g474.c` defines `HAL_FDCAN_RxFifo0Callback`, `HAL_FDCAN_ErrorStatusCallback` and
`HAL_FDCAN_ErrorCallback`; no other file in the image may define them.

## 2. `Core/Src/main.c` — USER CODE blocks only

```c
/* USER CODE BEGIN Includes */
#include "app/gbt_integration.h"
#include "app/sim_plant.h"
#include "ports/stm32/g474/port_g474.h"
/* USER CODE END Includes */

/* USER CODE BEGIN PV */
static gbt_hal_t            s_hal;        /* zero-initialised (static) */
static gbt_node_t           s_node;
static gbt_integ_t          s_ig;
static output_if_backend_t  s_plant;      /* Project 1: software command only */
static gbt_charger_params_t s_cp;
static gbt_node_config_t    s_cfg;
static uint32_t             s_now;        /* non-volatile mirror of HAL_GetTick() for sim_plant */
/* USER CODE END PV */
```

In `USER CODE BEGIN 2`, **replace** the demo TX header set-up and the `HAL_FDCAN_Start()` call
(the port starts FDCAN after configuring filters; a pre-started FDCAN makes
`gbt_port_g474_init()` return `GBT_HAL_E_IO`):

```c
  {
    gbt_port_g474_cfg_t pc;
    gbt_output_sink_t sink;
    pc.hfdcan = &hfdcan1;
    pc.own_sa = 0x56U;                       /* charger */
    pc.peer_sa = 0xF4U;                      /* vehicle */
    if (gbt_port_g474_init(&s_hal, &pc) != GBT_HAL_OK) { Error_Handler(); }   /* init time only */
    s_cp.max_voltage_mv = 750000U;           /* project simulation values (as Linux SIL) */
    s_cp.min_voltage_mv = 200000U;
    s_cp.max_current_ma = 250000U;
    s_cp.min_current_ma = 1000U;
    s_cp.charger_number = 0x01020304U;
    s_cfg.role = GBT_NODE_ROLE_CHARGER;
    s_cfg.charger = &s_cp;
    s_cfg.t_handle_ms = 1000U;                              /* K-6A PROVISIONAL */
    s_cfg.selfcheck_delay_ms = 0U;                          /* S-8 PROVISIONAL */
    s_cfg.apply_fail_tx_policy = GBT_NODE_FAILTX_OPTION_A;  /* ND-6 OPEN: Owner decision */
    s_now = HAL_GetTick();
    sim_plant_init(&s_plant, &s_now);
    (void)output_if_make_sink(&s_plant, &sink);
    if (gbt_integ_attach(&s_ig, &s_node, &s_hal, &s_cfg, &sink) != GBT_HAL_OK) { Error_Handler(); }
    gbt_node_set_connected(&s_node, 1U, HAL_GetTick());
  }
```

In `USER CODE BEGIN 3`, **replace** the demo transmission, `Error_Handler()` on TX failure and
`HAL_Delay(100U)` with one non-blocking step per pass:

```c
    s_now = HAL_GetTick();
    gbt_integ_step(&s_ig);   /* overflow -> RX (<=16) -> tick -> APPLY -> SEND; never blocks */
```

The loop then runs far faster than the 1 ms budget; no delay is needed (or allowed) in it.

## 3. Behaviour after integration (and what it does not do)

- RX: FDCAN1_IT0 (priority 5) → `HAL_FDCAN_RxFifo0Callback` (port) → SPSC → `gbt_integ_step`.
- TX: `gbt_hal_can_send` → `E_FULL` retried by the integration layer next pass.
- Output: the inhibit is the disabled `gbt_output_cmd_t` delivered through
  `gbt_hal_output_apply()` to `sim_plant` (no physical output in Project 1; no marker GPIO yet).
- **Bus-off: observable** (`gbt_hal_can_get_status().state == GBT_CAN_STATE_BUS_OFF`,
  `gbt_hal_can_send() == GBT_HAL_E_BUS_OFF`) **but not acted on**: `app/gbt_integration`
  does not pass the controller state to the protocol, so no output inhibit follows a bus-off
  (RQ-01 / AC-9a OPEN). No bus-off recovery is implemented (RM0440 behaviour: the controller
  sets `CCCR.INIT` on bus-off and software must restart it — not verified on hardware here).
