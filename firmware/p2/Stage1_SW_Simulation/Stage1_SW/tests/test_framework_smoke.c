/*
 * test_framework_smoke.c - verifies the unit-test infrastructure itself (S1-1 gate).
 * Every assertion macro is exercised in its passing form; the failure path is exercised by
 * temporarily counting a deliberate failure and then removing it from the total.
 */
#include "test_util.h"

static void test_macros_pass(void)
{
    TEST_ASSERT(1 == 1);
    TEST_ASSERT_INT_EQ(42, 40 + 2);
    TEST_ASSERT_FLOAT_NEAR(1.0f, 1.0f + 1.0e-7f, 1.0e-6f);
    TEST_ASSERT_FLOAT_BITEQ(0.5f, 0.25f + 0.25f);
}

static void test_failure_is_detected(void)
{
    int before = g_test_failures;
    TEST_ASSERT_INT_EQ(1, 2);                  /* deliberate failure: must be counted */
    int detected = (g_test_failures == before + 1);
    g_test_failures = before;                  /* undo the deliberate failure */
    TEST_ASSERT(detected);
}

int main(void)
{
    printf("== test_framework_smoke ==\n");
    RUN_TEST(test_macros_pass);
    RUN_TEST(test_failure_is_detected);
    return TEST_REPORT();
}
