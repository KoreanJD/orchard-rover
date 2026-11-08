/*
 * orc_log.h - fault and snapshot ring buffers with timestamps (WBS G12).
 *
 * Two rings so periodic snapshots never overwrite fault events:
 *   events:    state transitions, faults, rejected requests, watchdog trips (ORC_LOG_EVENTS)
 *   snapshots: voltage, current, temperature, state every ORC_LOG_SNAPSHOT_PERIOD_MS
 * Each entry has its own CRC-8 so a partially written or corrupted entry is detected after a
 * warm reset (the Zephyr wrapper places orc_log_t in .noinit RAM).
 */
#ifndef ORC_LOG_H
#define ORC_LOG_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "orc_config.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    ORC_LOG_BOOT = 0,
    ORC_LOG_TRANSITION = 1,
    ORC_LOG_FAULT = 2,      /* cause raised (may coincide with a transition) */
    ORC_LOG_REJECT = 3,     /* operator request or command rejected */
    ORC_LOG_WATCHDOG = 4,
    ORC_LOG_SNAPSHOT = 5
} orc_log_kind_t;

/* 16 bytes. Sent to the SBC as MCU_LOG_A + MCU_LOG_B (hardware/can/orchard_sbc.dbc). */
typedef struct {
    uint32_t t_ms;        /* ms since this boot */
    uint16_t seq;         /* per-ring sequence, wraps */
    uint8_t kind;         /* orc_log_kind_t */
    uint8_t boot;         /* boot counter (low 8 bits) */
    uint8_t state;        /* orc_state_t after the event */
    uint8_t cause;        /* orc_cause_t */
    uint8_t detail;       /* cause detail (node, rail, sensor index) */
    int8_t temp_c;        /* hottest monitored temperature, degC, saturated */
    uint16_t v_bus_cv;    /* pack / bus voltage, 0.01 V */
    int16_t i_bus_da;     /* bus current, 0.1 A */
    uint8_t reserved;
    uint8_t crc;          /* CRC-8 over bytes 0..14 */
} orc_log_entry_t;

typedef struct {
    orc_log_entry_t e[ORC_LOG_EVENTS > ORC_LOG_SNAPSHOTS ? ORC_LOG_EVENTS : ORC_LOG_SNAPSHOTS];
    uint16_t capacity;
    uint16_t head;        /* next write index */
    uint16_t count;
    uint16_t next_seq;
    uint32_t overwritten; /* entries lost to wrap-around */
} orc_ring_t;

typedef struct {
    uint32_t magic;
    uint16_t version;
    uint16_t boot_count;
    orc_ring_t events;
    orc_ring_t snaps;
    uint32_t corrupt_dropped; /* entries discarded at restore because CRC failed */
} orc_log_t;

#define ORC_LOG_MAGIC 0x4F52434Cu /* "ORCL" */
#define ORC_LOG_VERSION 1u

/* Fresh start, or keep valid contents after a warm reset when restore is true. */
void orc_log_init(orc_log_t *log, bool restore);
void orc_log_put(orc_log_t *log, orc_log_entry_t *entry); /* fills seq, boot, crc */
/* idx 0 = oldest. Returns false if idx >= count. */
bool orc_log_get(const orc_ring_t *ring, uint16_t idx, orc_log_entry_t *out);
bool orc_log_entry_valid(const orc_log_entry_t *entry);
uint8_t orc_crc8(const uint8_t *data, size_t len, uint8_t init);

#ifdef __cplusplus
}
#endif

#endif /* ORC_LOG_H */
