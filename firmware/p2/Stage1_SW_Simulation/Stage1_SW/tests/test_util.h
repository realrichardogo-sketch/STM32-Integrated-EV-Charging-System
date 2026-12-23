/*
 * test_util.h - minimal, dependency-free unit-test helpers for Project 2 Stage 1 (host only).
 *
 * Each test executable defines test functions `static void test_xxx(void)` and calls them with
 * RUN_TEST(test_xxx) from main(), then returns TEST_REPORT(). A non-zero exit status marks the
 * CTest test as failed. Assertions never abort: every failure is printed with file/line and counted.
 *
 * These helpers are NOT part of the control library and are never compiled for the MCU.
 */
#ifndef P2_TEST_UTIL_H
#define P2_TEST_UTIL_H

#include <math.h>
#include <stdio.h>
#include <string.h>

static int g_test_failures;   /* per-executable counters (file scope, test harness only) */
static int g_test_checks;
static int g_tests_run;
static const char *g_test_current = "";

#define TEST_FAIL_MSG(...)                                                    \
    do {                                                                      \
        ++g_test_failures;                                                    \
        printf("  FAIL %s:%d [%s] ", __FILE__, __LINE__, g_test_current);     \
        printf(__VA_ARGS__);                                                  \
        printf("\n");                                                         \
    } while (0)

#define TEST_ASSERT(cond)                                                     \
    do {                                                                      \
        ++g_test_checks;                                                      \
        if (!(cond)) { TEST_FAIL_MSG("assertion failed: %s", #cond); }       \
    } while (0)

#define TEST_ASSERT_INT_EQ(exp, act)                                          \
    do {                                                                      \
        long long e_ = (long long)(exp), a_ = (long long)(act);               \
        ++g_test_checks;                                                      \
        if (e_ != a_) { TEST_FAIL_MSG("%s == %s: expected %lld, got %lld",   \
                                      #exp, #act, e_, a_); }                  \
    } while (0)

/* |act - exp| <= tol (absolute). Values are printed as double explicitly (no implicit promotion). */
#define TEST_ASSERT_FLOAT_NEAR(exp, act, tol)                                 \
    do {                                                                      \
        float e_ = (exp), a_ = (act), t_ = (tol);                             \
        ++g_test_checks;                                                      \
        if (!(fabsf(a_ - e_) <= t_)) {                                        \
            TEST_FAIL_MSG("%s ~= %s: expected %.9g, got %.9g (tol %.3g)",    \
                          #exp, #act, (double)e_, (double)a_, (double)t_);    \
        }                                                                     \
    } while (0)

/* Bit-exact float equality (used where the arithmetic is fully determined). */
#define TEST_ASSERT_FLOAT_BITEQ(exp, act)                                     \
    do {                                                                      \
        float e_ = (exp), a_ = (act);                                         \
        ++g_test_checks;                                                      \
        if (memcmp(&e_, &a_, sizeof e_) != 0) {                               \
            TEST_FAIL_MSG("%s bit-equal %s: expected %.9g, got %.9g",        \
                          #exp, #act, (double)e_, (double)a_);                \
        }                                                                     \
    } while (0)

#define RUN_TEST(fn)                                                          \
    do {                                                                      \
        int before_ = g_test_failures;                                        \
        g_test_current = #fn;                                                 \
        ++g_tests_run;                                                        \
        fn();                                                                 \
        printf("%s %s\n", (g_test_failures == before_) ? "[PASS]" : "[FAIL]", #fn); \
    } while (0)

#define TEST_REPORT()                                                         \
    (printf("%d tests, %d checks, %d failures\n", g_tests_run, g_test_checks, \
            g_test_failures),                                                 \
     (g_test_failures == 0) ? 0 : 1)

#endif /* P2_TEST_UTIL_H */
