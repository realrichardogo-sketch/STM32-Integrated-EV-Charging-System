/*
 * main_f103b.c - Project 3 F103 B vehicle firmware (STM32F103ZET6, bxCAN1 PB8/PB9 remap 2).
 *
 * Derived from the STEP 07 FI-04 Project 1 F103 B application (Core/Src/main.c): same CubeMX
 * initialisation (HAL_Init, SystemClock_Config HSE 8 MHz x9 = 72 MHz, MX_GPIO_Init, MX_CAN_Init
 * 250 kbit/s - unchanged files can.c / gpio.c / stm32f1xx_it.c / stm32f1xx_hal_msp.c), the same
 * Project 1 vehicle node, port and integration loop. Differences: bench vehicle parameters
 * (p3v_config.h, checked against the Project 3 charger profile at compile time), the scenario
 * logic (p3v_scenario.c, one scenario per image: P3V_SCENARIO), the TC04 TX filter, and a compact
 * debugger-readable status block g_p3v instead of the STEP 07 Keil Watch mirrors.
 *
 * Test selection (the board has no PC-controlled UART in the Project 1 configuration): flash the
 * image of the wanted scenario (tools/flash_f103b.sh --scenario tcNN). No pin other than SWD and
 * PB8/PB9 is configured.
 */
#include "main.h"
#include "can.h"
#include "gpio.h"

#include "app/battery_model.h"
#include "app/gbt_integration.h"
#include "app/sim_plant.h"
#include "ports/stm32/f103/port_f103.h"
#include "p3v_config.h"
#include "p3v_scenario.h"

#define P3V_XSTR_(x) #x
#define P3V_STR_(x)  P3V_XSTR_(x)
__attribute__((used)) const char g_p3v_build_id[] =
    "P3-F103B-VEHICLE fw=" P3V_FW_VERSION_STR " scenario=" P3V_STR_(P3V_SCENARIO)
    " profile=BENCH2V p1=STEP07-FI04";

/* Debugger-readable status (refreshed every 100 ms in the main loop). */
typedef struct {
    uint32_t magic;            /* 0x50335642 "P3VB" */
    uint32_t scenario;
    uint32_t scenario_known;
    uint32_t init_ok;
    uint32_t now_ms;
    uint32_t phase;            /* GBT_NODE_PHASE_* */
    uint32_t step;
    uint32_t stop_reason;
    uint32_t demand_mv;
    uint32_t demand_ma;
    uint32_t demand_mode;
    uint32_t soc_permille;
    uint32_t stop_sent;
    uint32_t bcl_drop;
    uint32_t bcl_dropped;
    uint32_t rx_frames;
    uint32_t tx_frames;
    uint32_t timeouts;
    uint32_t err_fields;       /* last BEM/CEM bytes 0..3 */
    uint32_t can_state;
    uint32_t can_tec;
    uint32_t can_rec;
} p3v_status_t;
volatile p3v_status_t g_p3v;

static gbt_hal_t s_hal;
static gbt_node_t s_node;
static gbt_integ_t s_integ;
static output_if_backend_t s_plant;          /* vehicle: ND-1 sink without power stage (P1) */
static gbt_vehicle_params_t s_vp;
static gbt_node_config_t s_cfg;
static p3v_t s_sc;
static uint32_t s_now;
static uint32_t s_diag_ms;

void SystemClock_Config(void);

static void app_init_(void)
{
    gbt_port_f103_cfg_t pc;
    gbt_output_sink_t sink;
    pc.hcan = &hcan;
    pc.own_sa = 0xF4U;
    pc.peer_sa = 0x56U;
    if (gbt_port_f103_init(&s_hal, &pc) != GBT_HAL_OK) {
        Error_Handler();
    }
    p3v_vehicle_params(&s_vp);
    s_cfg.role = GBT_NODE_ROLE_VEHICLE;
    s_cfg.charger = NULL;
    s_cfg.vehicle = &s_vp;
    s_cfg.t_handle_ms = 1000U;                          /* K-6A PROVISIONAL (as Project 1) */
    s_cfg.selfcheck_delay_ms = 0U;
    s_cfg.apply_fail_tx_policy = GBT_NODE_FAILTX_OPTION_A;
    s_now = HAL_GetTick();
    sim_plant_init(&s_plant, &s_now);
    if (output_if_make_sink(&s_plant, &sink) != GBT_HAL_OK ||
        gbt_integ_attach(&s_integ, &s_node, &s_hal, &s_cfg, &sink) != GBT_HAL_OK) {
        Error_Handler();
    }
    g_p3v.scenario_known = p3v_init(&s_sc, P3V_SCENARIO, s_now) ? 1U : 0U;
    s_integ.tx_filter = p3v_tx_filter;                  /* TC04 BCL dropout (P1 injection hook) */
    s_integ.tx_filter_ctx = &s_sc;
    gbt_node_set_vehicle_demand(&s_node, &s_sc.demand);
    gbt_node_set_connected(&s_node, 1U, s_now);
    g_p3v.magic = 0x50335642U;
    g_p3v.scenario = s_sc.scenario;
    g_p3v.init_ok = 1U;
    s_diag_ms = s_now;
}

static void diag_(void)
{
    gbt_node_status_t ns;
    gbt_can_status_t cs;
    if ((uint32_t)(s_now - s_diag_ms) < 100U) {
        return;
    }
    s_diag_ms = s_now;
    gbt_node_get_status(&s_node, &ns);
    g_p3v.now_ms = s_now;
    g_p3v.phase = ns.phase;
    g_p3v.step = ns.step;
    g_p3v.stop_reason = ns.stop_reason;
    g_p3v.demand_mv = s_sc.demand.voltage_mv;
    g_p3v.demand_ma = s_sc.demand.current_ma;
    g_p3v.demand_mode = s_sc.demand.mode;
    g_p3v.soc_permille = s_sc.demand.soc_permille;
    g_p3v.stop_sent = s_sc.stop_sent;
    g_p3v.bcl_drop = s_sc.bcl_drop;
    g_p3v.bcl_dropped = s_sc.bcl_dropped;
    g_p3v.rx_frames = ns.diag.rx_frames;
    g_p3v.tx_frames = ns.diag.tx_frames;
    g_p3v.timeouts = ns.diag.timeouts;
    g_p3v.err_fields = (uint32_t)ns.err_fields[0] | ((uint32_t)ns.err_fields[1] << 8) |
                       ((uint32_t)ns.err_fields[2] << 16) | ((uint32_t)ns.err_fields[3] << 24);
    if (gbt_hal_can_get_status(&s_hal, &cs) == GBT_HAL_OK) {
        g_p3v.can_state = cs.state;
        g_p3v.can_tec = cs.tec;
        g_p3v.can_rec = cs.rec;
    }
}

int main(void)
{
    (void)*(const volatile char *)&g_p3v_build_id[0];
    HAL_Init();
    SystemClock_Config();
    MX_GPIO_Init();
    MX_CAN_Init();
    app_init_();
    while (1) {
        s_now = HAL_GetTick();
        p3v_step(&s_sc, &s_node, s_now);
        gbt_integ_step(&s_integ);
        diag_();
    }
}

/* Verbatim from the Project 1 F103 B Core/Src/main.c (CubeMX): HSE 8 MHz, PLL x9 = 72 MHz,
 * APB1 /2 = 36 MHz (bxCAN kernel clock), flash latency 2. */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;
  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
}

/* As Project 1 (vehicle: no power stage to switch off). */
void Error_Handler(void)
{
  __disable_irq();
  while (1)
  {
  }
}
