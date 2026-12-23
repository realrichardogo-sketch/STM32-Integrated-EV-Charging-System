/*
 * test_meas.c - unit tests for the measurement module (src/meas.c).
 *
 * Coverage map (S1-4 authorization section 8):
 *   1 zero ADC input              test_zero_adc
 *   2 VOUT conversion             test_vout_conversion
 *   3 VIN conversion              test_vin_conversion
 *   4 current conversion          test_current_conversion
 *   5 ADC full scale / beyond     test_full_scale
 *   6 offset correction           test_offset_correction
 *   7 negative current            test_negative_current_clamped
 *   8/9/10 compensation           test_compensation_0a2, _0a5, _0a8 (ADC and physical path)
 *   11 uncorrected preserved      test_uncorrected_preserved
 *   12 invalid input / config     test_invalid_offset, test_invalid_inputs, test_null_pointers
 *   13 independence               test_independence
 *
 * Expected values are independent decimal literals (computed offline in double precision), not
 * re-evaluations of the production expression. Tolerances: 2e-6 V/A for float rounding of a
 * value computed from exact counts; half an LSB where a nominal physical value is compared with
 * its quantized reading.
 */
#include <stdint.h>

#include "config.h"
#include "meas.h"
#include "test_util.h"

#define LSB_VOUT  (0.0032967033f)   /* V per count, output channel  */
#define LSB_VIN   (0.0034652015f)   /* V per count, input channel   */
#define LSB_I     (0.00050366300f)  /* A per count, current channel */
#define FTOL      (2.0e-6f)         /* float rounding of a ~14 V value is ~1e-6 */

static meas_cal_t cal0_(void)
{
    meas_cal_t c;
    TEST_ASSERT_INT_EQ(MEAS_OK, meas_cal_init(&c));
    return c;
}

static meas_t from_adc_ok_(const meas_cal_t *c, uint16_t vout, uint16_t vin, uint16_t iout)
{
    const adc_raw_t raw = { vout, vin, iout };
    meas_t m;
    TEST_ASSERT_INT_EQ(MEAS_OK, meas_from_adc(c, &raw, &m));
    return m;
}

static void test_zero_adc(void)
{
    const meas_cal_t c = cal0_();
    const meas_t m = from_adc_ok_(&c, 0u, 0u, 0u);
    TEST_ASSERT_FLOAT_BITEQ(0.0f, m.vout_meas_v);
    TEST_ASSERT_FLOAT_BITEQ(0.0f, m.vout_load_v);
    TEST_ASSERT_FLOAT_BITEQ(0.0f, m.vin_v);
    TEST_ASSERT_FLOAT_BITEQ(0.0f, m.iout_a);
}

static void test_vout_conversion(void)
{
    const meas_cal_t c = cal0_();
    const meas_t m = from_adc_ok_(&c, 1517u, 0u, 0u);               /* 5 V nominal */
    TEST_ASSERT_FLOAT_NEAR(5.0010989f, m.vout_meas_v, FTOL);
    TEST_ASSERT_FLOAT_NEAR(5.0f, m.vout_meas_v, 0.5f * LSB_VOUT);
    TEST_ASSERT_FLOAT_NEAR(LSB_VOUT, from_adc_ok_(&c, 1u, 0u, 0u).vout_meas_v, 1.0e-9f);
}

static void test_vin_conversion(void)
{
    const meas_cal_t c = cal0_();
    const meas_t m = from_adc_ok_(&c, 0u, 3463u, 0u);               /* 12 V nominal */
    TEST_ASSERT_FLOAT_NEAR(11.999993f, m.vin_v, FTOL);
    TEST_ASSERT_FLOAT_NEAR(12.0f, m.vin_v, 0.5f * LSB_VIN);
    TEST_ASSERT_FLOAT_BITEQ(0.0f, m.vout_meas_v);                   /* channels do not mix */
    TEST_ASSERT_FLOAT_BITEQ(0.0f, m.iout_a);
}

static void test_current_conversion(void)
{
    const meas_cal_t c = cal0_();
    const meas_t m = from_adc_ok_(&c, 0u, 0u, 993u);                /* 0.5 A nominal */
    TEST_ASSERT_FLOAT_NEAR(0.50013736f, m.iout_a, FTOL);
    TEST_ASSERT_FLOAT_NEAR(0.5f, m.iout_a, 0.5f * LSB_I);
    TEST_ASSERT_FLOAT_NEAR(LSB_I, from_adc_ok_(&c, 0u, 0u, 1u).iout_a, 1.0e-9f);
}

static void test_full_scale(void)
{
    const meas_cal_t c = cal0_();
    const meas_t fs = from_adc_ok_(&c, 4095u, 4095u, 4095u);
    TEST_ASSERT_FLOAT_NEAR(13.5f, fs.vout_meas_v, FTOL);
    TEST_ASSERT_FLOAT_NEAR(14.19f, fs.vin_v, FTOL);
    TEST_ASSERT_FLOAT_NEAR(2.0625f, fs.iout_a, FTOL);
    TEST_ASSERT_FLOAT_NEAR(13.5f - 0.20625f, fs.vout_load_v, FTOL);

    /* Beyond 12 bits: saturated to full scale (fail-safe direction) and reported. */
    const uint16_t beyond[] = { 4096u, 65535u };
    for (unsigned k = 0u; k < 2u; ++k) {
        const adc_raw_t raw = { beyond[k], beyond[k], beyond[k] };
        meas_t m;
        TEST_ASSERT_INT_EQ(MEAS_ERR_RANGE, meas_from_adc(&c, &raw, &m));
        TEST_ASSERT_FLOAT_BITEQ(fs.vout_meas_v, m.vout_meas_v);
        TEST_ASSERT_FLOAT_BITEQ(fs.vin_v, m.vin_v);
        TEST_ASSERT_FLOAT_BITEQ(fs.iout_a, m.iout_a);
        TEST_ASSERT_FLOAT_BITEQ(fs.vout_load_v, m.vout_load_v);
    }
    /* One channel out of range is enough to report it; the others convert normally. */
    const adc_raw_t one = { 1517u, 4096u, 993u };
    meas_t m;
    TEST_ASSERT_INT_EQ(MEAS_ERR_RANGE, meas_from_adc(&c, &one, &m));
    TEST_ASSERT_FLOAT_NEAR(5.0010989f, m.vout_meas_v, FTOL);
    TEST_ASSERT_FLOAT_NEAR(14.19f, m.vin_v, FTOL);
}

static void test_offset_correction(void)
{
    meas_cal_t c = cal0_();
    TEST_ASSERT_INT_EQ(MEAS_OK, meas_cal_set_offset_a(&c, 0.03f));
    const meas_t m = from_adc_ok_(&c, 1517u, 0u, 993u);
    TEST_ASSERT_FLOAT_NEAR(0.47013736f, m.iout_a, FTOL);
    TEST_ASSERT_FLOAT_NEAR(5.0010989f - 0.047013736f, m.vout_load_v, FTOL);

    /* Offset taken from a zero-current ADC reading (60 counts = 30.22 mA). */
    TEST_ASSERT_INT_EQ(MEAS_OK, meas_cal_set_offset_from_adc(&c, 60u));
    TEST_ASSERT_FLOAT_NEAR(0.030219780f, c.current_offset_a, FTOL);
    TEST_ASSERT_FLOAT_NEAR(933.0f * LSB_I, from_adc_ok_(&c, 0u, 0u, 993u).iout_a, FTOL);
    TEST_ASSERT_FLOAT_BITEQ(0.0f, from_adc_ok_(&c, 0u, 0u, 60u).iout_a);   /* zero reads zero */

    /* Physical path applies the same offset. */
    meas_t p;
    TEST_ASSERT_INT_EQ(MEAS_OK, meas_from_physical(&c, 5.0f, 12.0f, 993.0f * LSB_I, &p));
    TEST_ASSERT_FLOAT_NEAR(933.0f * LSB_I, p.iout_a, FTOL);

    /* Largest accepted offset: 198 counts (0.0997 A). */
    TEST_ASSERT_INT_EQ(MEAS_OK, meas_cal_set_offset_from_adc(&c, 198u));
    TEST_ASSERT_INT_EQ(MEAS_OK, meas_cal_set_offset_a(&c, MEAS_OFFSET_MAX_A));
}

static void test_negative_current_clamped(void)
{
    meas_cal_t c = cal0_();
    TEST_ASSERT_INT_EQ(MEAS_OK, meas_cal_set_offset_a(&c, 0.05f));
    const meas_t m = from_adc_ok_(&c, 1517u, 0u, 50u);              /* 25.2 mA < offset */
    TEST_ASSERT_FLOAT_BITEQ(0.0f, m.iout_a);
    TEST_ASSERT_FLOAT_BITEQ(m.vout_meas_v, m.vout_load_v);          /* never raised above meas */

    meas_t p;
    TEST_ASSERT_INT_EQ(MEAS_OK, meas_from_physical(&c, 5.0f, 12.0f, 0.01f, &p));
    TEST_ASSERT_FLOAT_BITEQ(0.0f, p.iout_a);
    TEST_ASSERT_FLOAT_BITEQ(5.0f, p.vout_load_v);
}

/* Compensation at one current, through both paths. adc_counts is the nearest count to i_nom. */
static void check_compensation_(float i_nom, uint16_t adc_counts, float i_adc_exp)
{
    const meas_cal_t c = cal0_();
    const float drop = i_nom * 0.1f;                                 /* 20 / 50 / 80 mV */

    meas_t p;                                                        /* physical path: exact */
    TEST_ASSERT_INT_EQ(MEAS_OK, meas_from_physical(&c, 5.0f + drop, 12.0f, i_nom, &p));
    TEST_ASSERT_FLOAT_NEAR(drop, p.vout_meas_v - p.vout_load_v, 1.0e-6f);
    TEST_ASSERT_FLOAT_NEAR(5.0f, p.vout_load_v, FTOL);
    TEST_ASSERT_FLOAT_NEAR(5.0f + drop, p.vout_meas_v, FTOL);

    const meas_t m = from_adc_ok_(&c, 1517u, 3463u, adc_counts);    /* ADC path: quantized */
    TEST_ASSERT_FLOAT_NEAR(i_adc_exp, m.iout_a, FTOL);
    TEST_ASSERT_FLOAT_NEAR(0.1f * i_adc_exp, m.vout_meas_v - m.vout_load_v, 1.0e-6f);
    TEST_ASSERT_FLOAT_NEAR(drop, m.vout_meas_v - m.vout_load_v, 0.1f * 0.5f * LSB_I + 1.0e-6f);
}

static void test_compensation_0a2(void) { check_compensation_(0.2f, 397u, 0.19995421f); }
static void test_compensation_0a5(void) { check_compensation_(0.5f, 993u, 0.50013736f); }
static void test_compensation_0a8(void) { check_compensation_(0.8f, 1588u, 0.79981685f); }

static void test_uncorrected_preserved(void)
{
    const meas_cal_t c = cal0_();
    const meas_t m0 = from_adc_ok_(&c, 2482u, 3463u, 0u);           /* ~8.18 V, no current */
    const meas_t m8 = from_adc_ok_(&c, 2482u, 3463u, 1588u);        /* same, 0.8 A */
    TEST_ASSERT_FLOAT_BITEQ(m0.vout_meas_v, m8.vout_meas_v);        /* current does not touch it */
    TEST_ASSERT_FLOAT_NEAR(2482.0f * LSB_VOUT, m8.vout_meas_v, FTOL);
    TEST_ASSERT(m8.vout_load_v < m8.vout_meas_v);                   /* both values kept */
    TEST_ASSERT_FLOAT_NEAR(0.079981685f, m8.vout_meas_v - m8.vout_load_v, 1.0e-6f);

    meas_t p;
    TEST_ASSERT_INT_EQ(MEAS_OK, meas_from_physical(&c, 9.05f, 12.0f, 0.8f, &p));
    TEST_ASSERT_FLOAT_BITEQ(9.05f, p.vout_meas_v);                  /* D3: OV sees 9.05 V ...   */
    TEST_ASSERT(p.vout_load_v < P2_CFG_OV_ABS_V);                   /* ... corrected is below 9 */
}

static void test_invalid_offset(void)
{
    meas_cal_t c = cal0_();
    TEST_ASSERT_INT_EQ(MEAS_OK, meas_cal_set_offset_a(&c, 0.02f));
    const float bad[] = { NAN, INFINITY, -INFINITY, -0.001f, 0.1001f };
    for (unsigned k = 0u; k < sizeof bad / sizeof bad[0]; ++k) {
        TEST_ASSERT_INT_EQ(MEAS_ERR_PARAM, meas_cal_set_offset_a(&c, bad[k]));
        TEST_ASSERT_FLOAT_BITEQ(0.02f, c.current_offset_a);          /* previous offset kept */
    }
    TEST_ASSERT_INT_EQ(MEAS_ERR_PARAM, meas_cal_set_offset_from_adc(&c, 199u));   /* 0.1002 A */
    TEST_ASSERT_INT_EQ(MEAS_ERR_PARAM, meas_cal_set_offset_from_adc(&c, 4096u));
    TEST_ASSERT_FLOAT_BITEQ(0.02f, c.current_offset_a);

    /* A corrupted stored offset: reported, conversion uses 0 A (reads high). */
    const float corrupt[] = { NAN, -0.5f, 1.0f };
    for (unsigned k = 0u; k < 3u; ++k) {
        c.current_offset_a = corrupt[k];
        const adc_raw_t raw = { 1517u, 3463u, 993u };
        meas_t m;
        TEST_ASSERT_INT_EQ(MEAS_ERR_PARAM, meas_from_adc(&c, &raw, &m));
        TEST_ASSERT_FLOAT_NEAR(0.50013736f, m.iout_a, FTOL);
        TEST_ASSERT_INT_EQ(MEAS_ERR_PARAM, meas_from_physical(&c, 5.0f, 12.0f, 0.5f, &m));
        TEST_ASSERT_FLOAT_NEAR(0.5f, m.iout_a, FTOL);
    }
    /* PARAM takes precedence over RANGE. */
    c.current_offset_a = NAN;
    meas_t m;
    TEST_ASSERT_INT_EQ(MEAS_ERR_PARAM, meas_from_physical(&c, NAN, 12.0f, 0.5f, &m));
}

static void test_invalid_inputs(void)
{
    const meas_cal_t c = cal0_();
    meas_t m;
    /* Non-finite -> full scale (trips protection), negative -> 0, above range -> full scale. */
    TEST_ASSERT_INT_EQ(MEAS_ERR_RANGE, meas_from_physical(&c, NAN, 12.0f, 0.5f, &m));
    TEST_ASSERT_FLOAT_NEAR(13.5f, m.vout_meas_v, FTOL);
    TEST_ASSERT(m.vout_meas_v > P2_CFG_OV_ABS_V);
    TEST_ASSERT_FLOAT_NEAR(12.0f, m.vin_v, FTOL);

    TEST_ASSERT_INT_EQ(MEAS_ERR_RANGE, meas_from_physical(&c, 5.0f, INFINITY, -INFINITY, &m));
    TEST_ASSERT_FLOAT_NEAR(14.19f, m.vin_v, FTOL);
    TEST_ASSERT(m.vin_v > P2_CFG_VIN_OV_V);
    TEST_ASSERT_FLOAT_NEAR(2.0625f, m.iout_a, FTOL);                /* -Inf is non-finite */
    TEST_ASSERT(m.iout_a > P2_CFG_OC_AVG_A);

    TEST_ASSERT_INT_EQ(MEAS_ERR_RANGE, meas_from_physical(&c, -0.1f, 20.0f, 3.0f, &m));
    TEST_ASSERT_FLOAT_BITEQ(0.0f, m.vout_meas_v);
    TEST_ASSERT_FLOAT_NEAR(14.19f, m.vin_v, FTOL);
    TEST_ASSERT_FLOAT_NEAR(2.0625f, m.iout_a, FTOL);

    TEST_ASSERT_INT_EQ(MEAS_ERR_RANGE, meas_from_physical(&c, 5.0f, 12.0f, -0.01f, &m));
    TEST_ASSERT_FLOAT_BITEQ(0.0f, m.iout_a);
    TEST_ASSERT_FLOAT_BITEQ(5.0f, m.vout_load_v);

    TEST_ASSERT_INT_EQ(MEAS_OK, meas_from_physical(&c, 13.5f, 14.19f, 2.0625f, &m));   /* edges */
    TEST_ASSERT_INT_EQ(MEAS_OK, meas_from_physical(&c, 0.0f, 0.0f, 0.0f, &m));
}

static void test_null_pointers(void)
{
    const meas_cal_t c = cal0_();
    const adc_raw_t raw = { 0u, 0u, 0u };
    meas_t m;
    TEST_ASSERT_INT_EQ(MEAS_ERR_NULL, meas_cal_init(NULL));
    TEST_ASSERT_INT_EQ(MEAS_ERR_NULL, meas_cal_set_offset_a(NULL, 0.01f));
    TEST_ASSERT_INT_EQ(MEAS_ERR_NULL, meas_cal_set_offset_from_adc(NULL, 10u));
    TEST_ASSERT_INT_EQ(MEAS_ERR_NULL, meas_from_adc(&c, &raw, NULL));
    TEST_ASSERT_INT_EQ(MEAS_ERR_NULL, meas_from_physical(&c, 5.0f, 12.0f, 0.5f, NULL));

    /* Missing input with a valid output: output = full-scale readings (fail-safe). */
    TEST_ASSERT_INT_EQ(MEAS_ERR_NULL, meas_from_adc(&c, NULL, &m));
    TEST_ASSERT_FLOAT_NEAR(13.5f, m.vout_meas_v, FTOL);
    TEST_ASSERT_FLOAT_NEAR(14.19f, m.vin_v, FTOL);
    TEST_ASSERT_FLOAT_NEAR(2.0625f, m.iout_a, FTOL);
    m.vout_meas_v = 0.0f;
    TEST_ASSERT_INT_EQ(MEAS_ERR_NULL, meas_from_adc(NULL, &raw, &m));
    TEST_ASSERT_FLOAT_NEAR(13.5f, m.vout_meas_v, FTOL);
    m.vout_meas_v = 0.0f;
    TEST_ASSERT_INT_EQ(MEAS_ERR_NULL, meas_from_physical(NULL, 5.0f, 12.0f, 0.5f, &m));
    TEST_ASSERT_FLOAT_NEAR(13.5f, m.vout_meas_v, FTOL);
}

static void test_independence(void)
{
    meas_cal_t a = cal0_();
    meas_cal_t b = cal0_();
    TEST_ASSERT_INT_EQ(MEAS_OK, meas_cal_set_offset_a(&b, 0.05f));
    TEST_ASSERT_FLOAT_BITEQ(0.0f, a.current_offset_a);               /* b does not affect a */

    const meas_t ma = from_adc_ok_(&a, 1517u, 3463u, 993u);
    const meas_t mb = from_adc_ok_(&b, 1517u, 3463u, 993u);
    TEST_ASSERT_FLOAT_NEAR(0.05f, ma.iout_a - mb.iout_a, FTOL);
    TEST_ASSERT_FLOAT_BITEQ(ma.vout_meas_v, mb.vout_meas_v);

    /* No hidden state: an unrelated call in between does not change a repeated result. */
    (void)from_adc_ok_(&a, 4095u, 4095u, 4095u);
    const meas_t ma2 = from_adc_ok_(&a, 1517u, 3463u, 993u);
    TEST_ASSERT_FLOAT_BITEQ(ma.vout_meas_v, ma2.vout_meas_v);
    TEST_ASSERT_FLOAT_BITEQ(ma.vout_load_v, ma2.vout_load_v);
    TEST_ASSERT_FLOAT_BITEQ(ma.vin_v, ma2.vin_v);
    TEST_ASSERT_FLOAT_BITEQ(ma.iout_a, ma2.iout_a);

    /* Both paths agree for the same sensed values. */
    meas_t p;
    TEST_ASSERT_INT_EQ(MEAS_OK, meas_from_physical(&a, 1517.0f * LSB_VOUT, 3463.0f * LSB_VIN,
                                                   993.0f * LSB_I, &p));
    TEST_ASSERT_FLOAT_NEAR(ma.vout_load_v, p.vout_load_v, FTOL);
    TEST_ASSERT_FLOAT_NEAR(ma.vin_v, p.vin_v, FTOL);
    TEST_ASSERT_FLOAT_NEAR(ma.iout_a, p.iout_a, FTOL);
}

int main(void)
{
    printf("== test_meas ==\n");
    RUN_TEST(test_zero_adc);
    RUN_TEST(test_vout_conversion);
    RUN_TEST(test_vin_conversion);
    RUN_TEST(test_current_conversion);
    RUN_TEST(test_full_scale);
    RUN_TEST(test_offset_correction);
    RUN_TEST(test_negative_current_clamped);
    RUN_TEST(test_compensation_0a2);
    RUN_TEST(test_compensation_0a5);
    RUN_TEST(test_compensation_0a8);
    RUN_TEST(test_uncorrected_preserved);
    RUN_TEST(test_invalid_offset);
    RUN_TEST(test_invalid_inputs);
    RUN_TEST(test_null_pointers);
    RUN_TEST(test_independence);
    return TEST_REPORT();
}
