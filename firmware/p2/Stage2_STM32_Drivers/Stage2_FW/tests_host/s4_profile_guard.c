/*
 * s4_profile_guard.c - compile-only checks of the Stage 4 build-profile guards (s4_profile.h).
 * Built by CTest with different -D sets: the forbidden combinations must FAIL to compile
 * (WILL_FAIL tests), the valid ones must compile (positive controls, so a failing include path
 * cannot pass a negative test by accident).
 */
#include "s4_profile.h"

#include <stdint.h>

static const uint32_t k_caps = S4_BUILD_CAPS;

uint32_t s4_profile_guard_caps(void);
uint32_t s4_profile_guard_caps(void)
{
    return k_caps;
}
