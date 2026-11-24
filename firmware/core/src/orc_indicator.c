/*
 * orc_indicator.c - SF-11 lamp/beeper drive pattern and load diagnosis. See orc_indicator.h.
 */
#include "orc_indicator.h"

#include <string.h>

static bool phase_on(uint32_t now_ms, uint32_t period_ms, uint32_t on_ms)
{
    return (now_ms % period_ms) < on_ms;
}

orc_ind_drive_t orc_indicator_drive(orc_lamp_t lamp, uint32_t now_ms)
{
    orc_ind_drive_t d;
    memset(&d, 0, sizeof d);
    switch (lamp) {
    case ORC_LAMP_READY:
    case ORC_LAMP_STOP:
        d.on[ORC_IND_CH_LAMP] = true; /* steady (colour only on the operator display) */
        break;
    case ORC_LAMP_ACTIVE:
        d.on[ORC_IND_CH_LAMP] = phase_on(now_ms, ORC_IND_SLOW_PERIOD_MS, ORC_IND_SLOW_PERIOD_MS / 2u);
        d.on[ORC_IND_CH_BEEP] = phase_on(now_ms, ORC_IND_SLOW_PERIOD_MS, ORC_IND_BEEP_MS);
        break;
    case ORC_LAMP_TOOL:
        d.on[ORC_IND_CH_LAMP] = phase_on(now_ms, ORC_IND_FAST_PERIOD_MS, ORC_IND_FAST_PERIOD_MS / 2u);
        d.on[ORC_IND_CH_BEEP] = phase_on(now_ms, ORC_IND_FAST_PERIOD_MS, ORC_IND_BEEP_MS);
        break;
    case ORC_LAMP_FAULT:
        d.on[ORC_IND_CH_LAMP] = phase_on(now_ms, ORC_IND_FAST_PERIOD_MS, ORC_IND_FAST_PERIOD_MS / 2u);
        break;
    case ORC_LAMP_OFF:
    default:
        break;
    }
    return d;
}

void orc_indicator_diag_init(orc_ind_diag_t *d, uint32_t now_ms)
{
    memset(d, 0, sizeof *d);
    d->started_ms = now_ms;
    for (int ch = 0; ch < ORC_IND_CH_COUNT; ch++) {
        d->cmd_edge_ms[ch] = now_ms;
    }
}

void orc_indicator_diag_command(orc_ind_diag_t *d, const orc_ind_drive_t *drv, uint32_t now_ms)
{
    for (int ch = 0; ch < ORC_IND_CH_COUNT; ch++) {
        if (drv->on[ch] != d->cmd[ch]) {
            d->cmd[ch] = drv->on[ch];
            d->cmd_edge_ms[ch] = now_ms;
        }
    }
}

void orc_indicator_diag_sample(orc_ind_diag_t *d, const bool drain_high[ORC_IND_CH_COUNT], uint32_t sample_ms)
{
    d->last_read_ms = sample_ms;
    d->have_read = true;
    for (int ch = 0; ch < ORC_IND_CH_COUNT; ch++) {
        /* judge only samples taken after the channel settled at its current command */
        if ((int32_t)(sample_ms - d->cmd_edge_ms[ch]) < (int32_t)ORC_IND_SETTLE_MS) {
            continue;
        }
        bool expect_high = !d->cmd[ch];   /* off: load pulls up; on: FET pulls down */
        bool bad = drain_high[ch] != expect_high;
        if (bad && !d->bad_active[ch]) {
            d->bad_active[ch] = true;
            d->bad_since_ms[ch] = sample_ms;
        } else if (!bad) {
            d->bad_active[ch] = false;
        }
    }
}

bool orc_indicator_ok(orc_ind_diag_t *d, uint32_t now_ms)
{
    if (d->fault) {
        return false;
    }
    for (int ch = 0; ch < ORC_IND_CH_COUNT; ch++) {
        if (d->bad_active[ch] && now_ms - d->bad_since_ms[ch] >= ORC_IND_FAULT_MS) {
            d->fault = true;
            d->fault_channel_mask |= (uint8_t)(1u << ch);
        }
    }
    uint32_t ref = d->have_read ? d->last_read_ms : d->started_ms;
    if (now_ms - ref >= ORC_IND_FAULT_MS) {
        if (d->have_read) {
            d->fault = true; /* read-back stopped (expander or I2C fault) */
        }
        return false;        /* before the first sample: not yet ok, not latched */
    }
    return !d->fault && d->have_read;
}
