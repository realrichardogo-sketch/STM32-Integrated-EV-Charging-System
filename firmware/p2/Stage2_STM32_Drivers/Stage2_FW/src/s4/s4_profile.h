/*
 * s4_profile.h - build-time profile of a Stage 4 image. Included ONLY by main_s4.c (and by the
 *                host profile tests); the supervisor (s4_ctrl.c) receives the result as a
 *                const s4_config_t at init and cannot change it afterwards.
 *
 * Set by CMake per target (see CMakeLists.txt, Stage 4 section):
 *   P2_S4_PROFILE              1 = BENCH (isolated NUCLEO only), 2 = INTEGRATION       required
 *   P2_S4_ENABLE_OL            protected open loop                 bench 1, integration 0
 *   P2_S4_ENABLE_CL            closed loop (2 V / 5 V)             bench 1, integration 0
 *   P2_S4_ENABLE_8V            8 V target, open-loop duty > 0.45   0 in both (L1 not qualified)
 *   P2_S4_ENABLE_BENCH_PWM     bench fixed-duty PWM                bench 1; FORBIDDEN in integration
 *   P2_S4_OL_DUTY_MAX_X1E4     open-loop duty ceiling              4500 (0.45)
 *
 * The integration profile is power-disabled by default: it starts with ADC monitoring only.
 * Open loop / closed loop are enabled only by an explicit rebuild with -DP2_S4_ENABLE_OL=ON /
 * -DP2_S4_ENABLE_CL=ON (CMake options), which changes the reported capability word and the image
 * hash. There is no runtime command that changes a capability.
 */
#ifndef P2_S4_PROFILE_H
#define P2_S4_PROFILE_H

#include "s4_config.h"

#if !defined(P2_S4_PROFILE)
#error "P2_S4_PROFILE must be defined (1 = BENCH, 2 = INTEGRATION)"
#endif

#if (P2_S4_PROFILE == 1)
#  define P2_S4_PROFILE_NAME "BENCH"
#  if !defined(P2_S4_ENABLE_OL)
#    define P2_S4_ENABLE_OL 1
#  endif
#  if !defined(P2_S4_ENABLE_CL)
#    define P2_S4_ENABLE_CL 1
#  endif
#  if !defined(P2_S4_ENABLE_BENCH_PWM)
#    define P2_S4_ENABLE_BENCH_PWM 1
#  endif
#elif (P2_S4_PROFILE == 2)
#  define P2_S4_PROFILE_NAME "INTEGRATION"
#  if !defined(P2_S4_ENABLE_OL)
#    define P2_S4_ENABLE_OL 0
#  endif
#  if !defined(P2_S4_ENABLE_CL)
#    define P2_S4_ENABLE_CL 0
#  endif
#  if defined(P2_S4_ENABLE_BENCH_PWM) && (P2_S4_ENABLE_BENCH_PWM != 0)
#    error "Bench-only PWM must never be built into the INTEGRATION profile"
#  endif
#  undef P2_S4_ENABLE_BENCH_PWM
#  define P2_S4_ENABLE_BENCH_PWM 0
#else
#  error "P2_S4_PROFILE must be 1 (BENCH) or 2 (INTEGRATION)"
#endif

#if !defined(P2_S4_ENABLE_8V)
#  define P2_S4_ENABLE_8V 0
#endif
#if !defined(P2_S4_OL_DUTY_MAX_X1E4)
#  define P2_S4_OL_DUTY_MAX_X1E4 4500
#endif

#if (P2_S4_ENABLE_8V != 0) && (P2_S4_ENABLE_CL == 0) && (P2_S4_ENABLE_OL == 0)
#  error "P2_S4_ENABLE_8V needs open loop or closed loop"
#endif
#if (P2_S4_ENABLE_8V == 0) && (P2_S4_OL_DUTY_MAX_X1E4 > 4500)
#  error "Open-loop duty above 0.45 needs the 8 V release (P2_S4_ENABLE_8V, L1 qualification)"
#endif
#if (P2_S4_OL_DUTY_MAX_X1E4 > 8000) || (P2_S4_OL_DUTY_MAX_X1E4 < 100)
#  error "P2_S4_OL_DUTY_MAX_X1E4 must be within 100 .. 8000"
#endif

#define S4_BUILD_CAPS                                                         \
    (S4_CAP_ADC_MONITOR |                                                     \
     ((P2_S4_ENABLE_OL != 0) ? S4_CAP_OPEN_LOOP : 0u) |                       \
     ((P2_S4_ENABLE_CL != 0) ? S4_CAP_CLOSED_LOOP : 0u) |                     \
     ((P2_S4_ENABLE_8V != 0) ? S4_CAP_VSET_8V : 0u) |                         \
     ((P2_S4_ENABLE_BENCH_PWM != 0) ? S4_CAP_BENCH_PWM : 0u))

/* Initializer for s4_config_t (s4_ctrl.h). */
#define S4_BUILD_CONFIG_INIT                                                  \
    {                                                                         \
        .profile = (uint32_t)(P2_S4_PROFILE),                                 \
        .caps = (uint32_t)(S4_BUILD_CAPS),                                    \
        .ol_duty_max_x1e4 = (uint32_t)(P2_S4_OL_DUTY_MAX_X1E4),               \
        .ol_max_run_ticks = S4_OL_RUN_TICKS_DEFAULT,                          \
        .bench_max_run_ticks = S4_BENCH_RUN_TICKS_DEFAULT,                    \
    }

#endif /* P2_S4_PROFILE_H */
