/* orc_log.c - fault and snapshot ring buffers (WBS G12). Portable C99. */
#include "orc_log.h"

#include <string.h>

/* CRC-8/SAE-J1850: poly 0x1D, init 0xFF, xorout 0xFF. Same as the CAN E2E frames. */
uint8_t orc_crc8(const uint8_t *data, size_t len, uint8_t init)
{
    uint8_t crc = init;
    for (size_t i = 0; i < len; i++) {
        crc ^= data[i];
        for (int b = 0; b < 8; b++) {
            unsigned shifted = (unsigned)crc << 1;
            crc = (uint8_t)((crc & 0x80u) ? (shifted ^ 0x1Du) : shifted);
        }
    }
    return crc;
}

#define SER_LEN 17u

static void serialize(const orc_log_entry_t *e, uint8_t b[SER_LEN])
{
    b[0] = (uint8_t)e->t_ms;
    b[1] = (uint8_t)(e->t_ms >> 8);
    b[2] = (uint8_t)(e->t_ms >> 16);
    b[3] = (uint8_t)(e->t_ms >> 24);
    b[4] = (uint8_t)e->seq;
    b[5] = (uint8_t)(e->seq >> 8);
    b[6] = e->kind;
    b[7] = e->boot;
    b[8] = e->state;
    b[9] = e->cause;
    b[10] = e->detail;
    b[11] = (uint8_t)e->temp_c;
    b[12] = (uint8_t)e->v_bus_cv;
    b[13] = (uint8_t)(e->v_bus_cv >> 8);
    b[14] = (uint8_t)((uint16_t)e->i_bus_da & 0xFFu);
    b[15] = (uint8_t)((uint16_t)e->i_bus_da >> 8);
    b[16] = e->reserved;
}

static uint8_t entry_crc(const orc_log_entry_t *e)
{
    uint8_t b[SER_LEN];
    serialize(e, b);
    return (uint8_t)(orc_crc8(b, sizeof b, 0xFFu) ^ 0xFFu);
}

bool orc_log_entry_valid(const orc_log_entry_t *entry)
{
    return entry->crc == entry_crc(entry);
}

static void ring_reset(orc_ring_t *r, uint16_t capacity)
{
    memset(r, 0, sizeof *r);
    r->capacity = capacity;
}

static bool ring_sane(const orc_ring_t *r, uint16_t capacity)
{
    return r->capacity == capacity && r->head < capacity && r->count <= capacity;
}

static void reverse(orc_log_entry_t *e, uint16_t lo, uint16_t hi) /* [lo, hi) */
{
    while (hi > lo + 1u) {
        hi--;
        orc_log_entry_t t = e[lo];
        e[lo] = e[hi];
        e[hi] = t;
        lo++;
    }
}

/* Rotate so the oldest entry is at index 0, then drop entries whose CRC fails, keeping order.
 * In place (no large stack buffer). Returns number dropped. */
static uint32_t ring_scrub(orc_ring_t *r)
{
    uint16_t cap = r->capacity;
    uint16_t oldest = (uint16_t)((r->head + cap - r->count) % cap);
    if (oldest != 0u) {
        reverse(r->e, 0, oldest);
        reverse(r->e, oldest, cap);
        reverse(r->e, 0, cap);
    }
    uint16_t n = 0;
    uint32_t dropped = 0;
    for (uint16_t i = 0; i < r->count; i++) {
        if (orc_log_entry_valid(&r->e[i])) {
            r->e[n++] = r->e[i];
        } else {
            dropped++;
        }
    }
    r->count = n;
    r->head = (uint16_t)(n % cap);
    return dropped;
}

void orc_log_init(orc_log_t *log, bool restore)
{
    bool ok = restore && log->magic == ORC_LOG_MAGIC && log->version == ORC_LOG_VERSION &&
              ring_sane(&log->events, ORC_LOG_EVENTS) && ring_sane(&log->snaps, ORC_LOG_SNAPSHOTS);
    if (ok) {
        log->corrupt_dropped += ring_scrub(&log->events) + ring_scrub(&log->snaps);
        log->boot_count++;
        return;
    }
    memset(log, 0, sizeof *log);
    log->magic = ORC_LOG_MAGIC;
    log->version = ORC_LOG_VERSION;
    ring_reset(&log->events, ORC_LOG_EVENTS);
    ring_reset(&log->snaps, ORC_LOG_SNAPSHOTS);
}

void orc_log_put(orc_log_t *log, orc_log_entry_t *entry)
{
    orc_ring_t *r = (entry->kind == ORC_LOG_SNAPSHOT) ? &log->snaps : &log->events;
    entry->seq = r->next_seq++;
    entry->boot = (uint8_t)log->boot_count;
    entry->reserved = 0;
    entry->crc = entry_crc(entry);
    r->e[r->head] = *entry;
    r->head = (uint16_t)((r->head + 1u) % r->capacity);
    if (r->count < r->capacity) {
        r->count++;
    } else {
        r->overwritten++;
    }
}

bool orc_log_get(const orc_ring_t *ring, uint16_t idx, orc_log_entry_t *out)
{
    if (idx >= ring->count) {
        return false;
    }
    uint16_t oldest = (uint16_t)((ring->head + ring->capacity - ring->count) % ring->capacity);
    *out = ring->e[(oldest + idx) % ring->capacity];
    return true;
}
