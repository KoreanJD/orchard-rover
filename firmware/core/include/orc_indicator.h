/*
 * orc_indicator.h - SF-11 body lamp + beeper drive pattern and their load diagnosis (portable, host-tested).
 *
 * Hardware (docs/mcu-board.md 2, 5; 2026-11-23): the MCB drives the beacon (LAMP_N) and the beeper (BUZ_N) with
 * low-side FETs (PB10, PB11). Each drain is read back through a 100k/15k divider on an I2C expander (TCA9538 0x70,
 * MCB). Off-state: the load pulls the drain to 24 V (reads high); an open load or a shorted FET reads low.
 * On-state: the conducting FET pulls the drain low; a FET that does not switch, or a missing 24 V, reads high
 * (missing 24 V reads low when off as well, so both states catch it).
 *
 * The body lamp is one colour (H-C10 is two wires): it shows "on / slow flash / fast flash / off". The full status
 * code (orc_lamp_t) goes to the operator display over the SBC link as before.
 */
#ifndef ORC_INDICATOR_H
#define ORC_INDICATOR_H

#include <stdbool.h>
#include <stdint.h>

#include "orc_safety.h"

#ifdef __cplusplus
extern "C" {
#endif

#define ORC_IND_SLOW_PERIOD_MS   1000u  /* ACTIVE: 1 Hz flash, beeper 150 ms per flash */
#define ORC_IND_FAST_PERIOD_MS    400u  /* TOOL (head may turn) and FAULT: 2.5 Hz flash */
#define ORC_IND_BEEP_MS           150u
#define ORC_IND_SETTLE_MS          20u  /* ignore read-back this long after a command edge (FET + divider RC) */
#define ORC_IND_FAULT_MS          100u  /* mismatch (or no read-back) this long = indicator fault */
#define ORC_IND_CH_LAMP             0
#define ORC_IND_CH_BEEP             1
#define ORC_IND_CH_COUNT            2

typedef struct {
    bool on[ORC_IND_CH_COUNT];
} orc_ind_drive_t;

/* Output levels for the lamp pattern at time now_ms (free running, phase from now_ms). */
orc_ind_drive_t orc_indicator_drive(orc_lamp_t lamp, uint32_t now_ms);

typedef struct {
    bool cmd[ORC_IND_CH_COUNT];
    uint32_t cmd_edge_ms[ORC_IND_CH_COUNT];
    uint32_t bad_since_ms[ORC_IND_CH_COUNT];
    bool bad_active[ORC_IND_CH_COUNT];
    uint32_t last_read_ms;
    bool have_read;
    bool fault;                 /* latched until reset: SF-11 asks for repair, not a retry */
    uint8_t fault_channel_mask; /* which channel(s) tripped */
    uint32_t started_ms;
} orc_ind_diag_t;

void orc_indicator_diag_init(orc_ind_diag_t *d, uint32_t now_ms);

/* Record the levels just written to the FET gates (call every tick, after the outputs are applied). */
void orc_indicator_diag_command(orc_ind_diag_t *d, const orc_ind_drive_t *drv, uint32_t now_ms);

/* One read-back sample: drain_high[ch] taken at sample_ms (from the expander thread). Samples within
 * ORC_IND_SETTLE_MS after a command edge on that channel are not judged. */
void orc_indicator_diag_sample(orc_ind_diag_t *d, const bool drain_high[ORC_IND_CH_COUNT], uint32_t sample_ms);

/* Evaluate at now_ms: false once a channel mismatched for ORC_IND_FAULT_MS, or no read-back for that long
 * (after the first ORC_IND_FAULT_MS from start). This is orc_inputs_t.indicator_ok. */
bool orc_indicator_ok(orc_ind_diag_t *d, uint32_t now_ms);

#ifdef __cplusplus
}
#endif

#endif /* ORC_INDICATOR_H */
