/*
 * p3_meas.h - builds the Project 3 measurement snapshot from the Project 2 status block.
 * Pure C (shared by the firmware and the SIL).
 */
#ifndef P3_MEAS_H
#define P3_MEAS_H

#include <stdint.h>

#include "p3_types.h"
#include "s4_iface.h"     /* Project 2: s4_status_t */

/* st = one coherent status block (s4_status_from_tel() of one control tick); t_ms = HAL tick
 * captured by the control ISR for that tick. Invalid inputs (no tick yet, init error, ISR stall,
 * measurement status != MEAS_OK, non-finite value encoded as INT32_MIN by s4_milli) -> valid = 0. */
void p3_meas_from_status(p3_meas_t *m, const s4_status_t *st, uint32_t t_ms);

#endif /* P3_MEAS_H */
