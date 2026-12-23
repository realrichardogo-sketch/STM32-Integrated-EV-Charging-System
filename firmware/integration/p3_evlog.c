/* p3_evlog.c - see p3_evlog.h */
#include "p3_evlog.h"

#include <string.h>

void p3_evlog_init(p3_evlog_t *l)
{
    memset(l, 0, sizeof *l);
}

void p3_evlog_add(p3_evlog_t *l, uint32_t t_ms, uint16_t type, uint16_t prev, uint16_t next, uint32_t arg)
{
    p3_event_t *e = &l->e[l->head];
    e->t_ms = t_ms;
    e->type = type;
    e->prev = prev;
    e->next = next;
    e->pad = 0u;
    e->arg = arg;
    l->head = (l->head + 1u) % P3_EVLOG_LEN;
    if (l->total != 0xFFFFFFFFu) {
        l->total++;
    }
}

uint32_t p3_evlog_count(const p3_evlog_t *l)
{
    return (l->total < P3_EVLOG_LEN) ? l->total : P3_EVLOG_LEN;
}

bool p3_evlog_get(const p3_evlog_t *l, uint32_t i, p3_event_t *out)
{
    const uint32_t n = p3_evlog_count(l);
    if (i >= n) {
        return false;
    }
    const uint32_t oldest = (n < P3_EVLOG_LEN) ? 0u : l->head;
    *out = l->e[(oldest + i) % P3_EVLOG_LEN];
    return true;
}

const char *p3_ev_name(uint32_t type)
{
    static const char *const n[] = {
        "NONE", "BOOT", "P1_STEP", "P1_PHASE", "OUT_CMD", "AD_STATE", "AD_REFUSE", "AD_FAULT",
        "CONV_STATE", "CONV_FAULT", "STOP_REQ", "COMM_TIMEOUT", "CAN_STATE", "ARM", "DISARM",
        "CLEAR", "RESTART", "OPER_STOP", "RX_OVERFLOW", "FREEZE", "CONV_REQ" };
    return (type < (sizeof n / sizeof n[0])) ? n[type] : "?";
}

uint32_t p3_crc32(const void *data, size_t len)
{
    const uint8_t *p = (const uint8_t *)data;
    uint32_t crc = 0xFFFFFFFFu;
    for (size_t i = 0u; i < len; ++i) {
        crc ^= p[i];
        for (unsigned b = 0u; b < 8u; ++b) {
            const uint32_t mask = (uint32_t)(-(int32_t)(crc & 1u));
            crc = (crc >> 1) ^ (0xEDB88320u & mask);
        }
    }
    return ~crc;
}

void p3_freeze_seal(p3_freeze_t *ff)
{
    ff->crc32 = p3_crc32(ff, offsetof(p3_freeze_t, crc32));
}

bool p3_freeze_check(const p3_freeze_t *ff)
{
    return (ff->valid == 1u) && (ff->crc32 == p3_crc32(ff, offsetof(p3_freeze_t, crc32)));
}

void p3_persist_encode(const p3_freeze_t *ff, p3_persist_rec_t *rec)
{
    memset(rec, 0, sizeof *rec);
    rec->magic = P3_PERSIST_MAGIC;
    rec->version = P3_PERSIST_VERSION;
    rec->length = (uint32_t)sizeof(p3_freeze_t);
    rec->ff = *ff;
    rec->crc32 = p3_crc32(rec, offsetof(p3_persist_rec_t, crc32));
}

bool p3_persist_decode(const p3_persist_rec_t *rec, p3_freeze_t *ff)
{
    if ((rec->magic != P3_PERSIST_MAGIC) || (rec->version != P3_PERSIST_VERSION) ||
        (rec->length != (uint32_t)sizeof(p3_freeze_t)) ||
        (rec->crc32 != p3_crc32(rec, offsetof(p3_persist_rec_t, crc32))) || !p3_freeze_check(&rec->ff)) {
        return false;
    }
    *ff = rec->ff;
    return true;
}
