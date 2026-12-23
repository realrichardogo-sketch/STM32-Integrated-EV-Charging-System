/*
 * test_config.c - run-time consistency checks of config.h (float relations that C11
 * _Static_assert cannot express) against the Rev B baseline and decisions D1-D8.
 */
#include "config.h"
#include "pi.h"
#include "test_util.h"

static void test_control_timing(void)
{
    TEST_ASSERT_FLOAT_NEAR(1.0f / (float)P2_CFG_CONTROL_FREQ_HZ, P2_CFG_CONTROL_PERIOD_S, 1.0e-12f);
    TEST_ASSERT_FLOAT_NEAR((float)P2_CFG_CONTROL_PERIOD_US * 1.0e-6f, P2_CFG_CONTROL_PERIOD_S, 1.0e-12f);
    TEST_ASSERT_INT_EQ(5, P2_CFG_PWM_PERIODS_PER_CTRL);
    TEST_ASSERT_INT_EQ(50000, P2_HW_TIM1_CLOCK_HZ / (2u * P2_HW_TIM1_ARR));
}

static void test_duty_and_gains(void)
{
    TEST_ASSERT_FLOAT_BITEQ(0.0f, P2_CFG_DUTY_MIN);
    TEST_ASSERT_FLOAT_BITEQ(0.80f, P2_CFG_DUTY_MAX);
    TEST_ASSERT_FLOAT_BITEQ(0.01f, P2_CFG_PI_KP);
    TEST_ASSERT_FLOAT_BITEQ(21.0f, P2_CFG_PI_KI);
    /* Ki = 2*pi*40 Hz / 12 V (Rev B design basis), rounded to 21 */
    TEST_ASSERT_FLOAT_NEAR(2.0f * 3.14159265f * 40.0f / P2_HW_VIN_NOMINAL_V, P2_CFG_PI_KI, 0.1f);
    /* Ki * Ts = 0.0021 duty per volt per sample */
    TEST_ASSERT_FLOAT_NEAR(0.0021f, P2_CFG_PI_KI * P2_CFG_CONTROL_PERIOD_S, 1.0e-9f);
    pi_params_t p;
    TEST_ASSERT_INT_EQ(PI_OK, pi_params_default(&p));
    TEST_ASSERT_INT_EQ(PI_OK, pi_params_validate(&p));
}

static void test_ramp_and_setpoints(void)
{
    /* 0 -> 8 V at 40 V/s takes 200 ms = 2000 control samples, 4 mV per sample */
    TEST_ASSERT_FLOAT_NEAR(0.200f, P2_CFG_VSET_MAX_V / P2_CFG_RAMP_RATE_V_PER_S, 1.0e-7f);
    TEST_ASSERT_FLOAT_NEAR(0.004f, P2_CFG_RAMP_RATE_V_PER_S * P2_CFG_CONTROL_PERIOD_S, 1.0e-9f);
    TEST_ASSERT_FLOAT_BITEQ(2.0f, P2_CFG_VSET_MIN_V);
    TEST_ASSERT_FLOAT_BITEQ(8.0f, P2_CFG_VSET_MAX_V);
}

static void test_fault_thresholds(void)
{
    TEST_ASSERT_FLOAT_BITEQ(9.0f, P2_CFG_OV_ABS_V);
    TEST_ASSERT_INT_EQ(2, P2_CFG_OV_ABS_SAMPLES);
    TEST_ASSERT_FLOAT_BITEQ(1.0f, P2_CFG_OC_AVG_A);
    TEST_ASSERT_INT_EQ(3, P2_CFG_OC_AVG_SAMPLES);                 /* D1 */
    TEST_ASSERT_FLOAT_BITEQ(1.5f, P2_HW_OC_HW_TRIP_A);
    TEST_ASSERT(P2_CFG_OC_AVG_A < P2_HW_OC_HW_TRIP_A);            /* software trips first */
    TEST_ASSERT(P2_CFG_OV_ABS_V > P2_CFG_VSET_MAX_V + P2_CFG_OV_TRACK_MARGIN_V - 0.001f);
    TEST_ASSERT(P2_CFG_VIN_UV_V < P2_CFG_VIN_START_MIN_V);        /* 0.5 V start hysteresis */
    TEST_ASSERT(!(P2_CFG_VIN_START_MAX_V > P2_CFG_VIN_OV_V));     /* start window inside fault window */
    TEST_ASSERT_FLOAT_BITEQ(0.1f, P2_CFG_CLEAR_I_MAX_A);         /* D7 */
}

static void test_hardware_parameters(void)
{
    TEST_ASSERT_FLOAT_BITEQ(0.1f, P2_HW_R_SHUNT_OHM);
    TEST_ASSERT_FLOAT_NEAR(0.24444f, P2_HW_VOUT_DIVIDER_RATIO, 1.0e-5f);
    TEST_ASSERT_FLOAT_NEAR(0.23256f, P2_HW_VIN_DIVIDER_RATIO, 1.0e-5f);
    /* Rev B: 8 V output reads 1.96 V at the ADC; VIN full scale is 14.2 V */
    TEST_ASSERT_FLOAT_NEAR(1.955f, 8.0f * P2_HW_VOUT_DIVIDER_RATIO, 0.001f);
    TEST_ASSERT_FLOAT_NEAR(14.19f, P2_HW_ADC_VREF_V / P2_HW_VIN_DIVIDER_RATIO, 0.01f);
    /* Rev B: LC resonance about 404 Hz */
    TEST_ASSERT_FLOAT_NEAR(404.0f,
                           1.0f / (2.0f * 3.14159265f * sqrtf(P2_HW_L_NOMINAL_H * P2_HW_COUT_NOMINAL_F)),
                           1.0f);
}

int main(void)
{
    printf("== test_config ==\n");
    RUN_TEST(test_control_timing);
    RUN_TEST(test_duty_and_gains);
    RUN_TEST(test_ramp_and_setpoints);
    RUN_TEST(test_fault_thresholds);
    RUN_TEST(test_hardware_parameters);
    return TEST_REPORT();
}
