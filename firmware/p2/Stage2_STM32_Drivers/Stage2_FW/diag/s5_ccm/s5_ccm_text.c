/*
 * s5_ccm_text.c - S5-03 DIAGNOSTIC ONLY: load the control-ISR call tree into CCM SRAM.
 *
 * Linked only into p2_s4_integration_ccm_diag_fw (diag/s5_ccm/CMakeLists.txt). The Stage 4
 * sources, the frozen Stage 1 library and the release image are unchanged; this file and the
 * linker script p2_s4_ccm_text.ld are the only differences.
 *
 * When: as a constructor, called by the vendor startup through __libc_init_array, i.e. after
 * SystemInit (PA8 already driven low) and after .data/.bss initialization, before main(). The
 * control ISR is enabled only inside main(), so no relocated code can run before the copy.
 *
 * What:
 *   1. copy the load image (flash, _siccm_text) to CCM SRAM [_sccm_text, _eccm_text);
 *   2. zero the rest of CCM SRAM, so every CCM word has defined contents and parity
 *      (RM0440: parity bits are written with the data; parity checking is off by default);
 *   3. write-protect every 1 KB CCM page that holds code (SYSCFG_SWPR, cleared only by a system
 *      reset), so a stray data write cannot modify the relocated code;
 *   4. DSB + ISB before any relocated instruction is fetched.
 * Volatile accesses keep the compiler from turning the loops into memcpy/memset calls.
 */
#include <stdint.h>
#include "stm32g4xx.h"

extern const uint32_t _siccm_text[];   /* LMA (flash)          - p2_s4_ccm_text.ld */
extern uint32_t _sccm_text[];          /* VMA start (CCM SRAM) - p2_s4_ccm_text.ld */
extern uint32_t _eccm_text[];          /* VMA end (CCM SRAM)   - p2_s4_ccm_text.ld */

#define S5_CCM_PAGE_BYTES (1024u)

/* Identification of the diagnostic image (arm-none-eabi-strings on ELF/BIN). */
__attribute__((used)) const char g_s5_ccm_build_id[] =
    "P2-S5-03 DIAGNOSTIC CCM_TEXT=1 - not a release image";

static void s5_ccm_text_load_(void) __attribute__((constructor));

static void s5_ccm_text_load_(void)
{
    const volatile uint32_t *src = _siccm_text;
    volatile uint32_t *dst = _sccm_text;
    volatile uint32_t *const end = _eccm_text;
    volatile uint32_t *const ccm_end = (volatile uint32_t *)(CCMSRAM_BASE + CCMSRAM_SIZE);

    /* Keeps the identification string in the image (--gc-sections), as main_s4.c does. */
    (void)*(const volatile char *)&g_s5_ccm_build_id[0];

    while (dst < end) {
        *dst = *src;
        ++dst;
        ++src;
    }
    while (dst < ccm_end) {
        *dst = 0u;
        ++dst;
    }

    const uint32_t used = (uint32_t)_eccm_text - CCMSRAM_BASE;
    const uint32_t pages = (used + S5_CCM_PAGE_BYTES - 1u) / S5_CCM_PAGE_BYTES;
    const uint32_t mask = (pages >= 32u) ? 0xFFFFFFFFu : ((1u << pages) - 1u);
    RCC->APB2ENR |= RCC_APB2ENR_SYSCFGEN;
    (void)RCC->APB2ENR;
    SYSCFG->SWPR = mask;

    __DSB();
    __ISB();
}
