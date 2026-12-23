/* p3_test.h - minimal check macros for the Project 3 host tests. */
#ifndef P3_TEST_H
#define P3_TEST_H

#include <stdio.h>
#include <stdlib.h>

static unsigned p3t_checks;
static unsigned p3t_fail;

#define CHECK(c) do { p3t_checks++; if (!(c)) { p3t_fail++; \
    printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); } } while (0)
#define CHECK_EQ(a, b) do { p3t_checks++; long long _a = (long long)(a), _b = (long long)(b); \
    if (_a != _b) { p3t_fail++; printf("FAIL %s:%d: %s == %s (%lld != %lld)\n", \
    __FILE__, __LINE__, #a, #b, _a, _b); } } while (0)
#define RUN(t) do { unsigned _f = p3t_fail; t(); printf("%-48s %s\n", #t, (p3t_fail == _f) ? "ok" : "FAILED"); } while (0)
#define DONE(name) do { printf("%s: %u checks, %u failures\n", name, p3t_checks, p3t_fail); \
    return (p3t_fail == 0u) ? 0 : 1; } while (0)

#endif
