/*
 * p3_evlog.h - Project 3 system event ring (latest 64 events), fault freeze-frame and the
 * persistence record format. Pure C, no HAL, single writer (foreground loop only; never the ISR).
 *
 * The Project 1 gbt_evlog_t (128 TP / step entries, freezes when full) stays enabled unchanged;
 * this ring records the system-level events (adapter, converter, stop, CAN state, operator).
 *
 * Persistence: only the record format (encode / validate) is implemented and host-tested. No
 * Flash backend is linked into the firmware (docs/KNOWN_LIMITATIONS.md: PERSISTENCE PENDING).
 */
#ifndef P3_EVLOG_H
#define P3_EVLOG_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "p3_types.h"

void p3_evlog_init(p3_evlog_t *l);
void p3_evlog_add(p3_evlog_t *l, uint32_t t_ms, uint16_t type, uint16_t prev, uint16_t next, uint32_t arg);
/* Number of events held (<= P3_EVLOG_LEN). */
uint32_t p3_evlog_count(const p3_evlog_t *l);
/* i = 0 is the OLDEST held event; false if i >= count. */
bool p3_evlog_get(const p3_evlog_t *l, uint32_t i, p3_event_t *out);
const char *p3_ev_name(uint32_t type);

uint32_t p3_crc32(const void *data, size_t len);
/* Seals ff (computes crc32 over the bytes before the crc32 field). */
void p3_freeze_seal(p3_freeze_t *ff);
bool p3_freeze_check(const p3_freeze_t *ff);

/* Persistence record: magic, version, length, payload (sealed freeze frame), crc32 of all before. */
#define P3_PERSIST_MAGIC   (0x50334646u)   /* "P3FF" */
#define P3_PERSIST_VERSION (1u)
typedef struct {
    uint32_t    magic;
    uint32_t    version;
    uint32_t    length;
    p3_freeze_t ff;
    uint32_t    crc32;
} p3_persist_rec_t;
void p3_persist_encode(const p3_freeze_t *ff, p3_persist_rec_t *rec);
/* true only for an intact record of this version; copies the payload out. */
bool p3_persist_decode(const p3_persist_rec_t *rec, p3_freeze_t *ff);

#endif /* P3_EVLOG_H */
