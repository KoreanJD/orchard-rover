/*
 * sim.h - simulated-time plant for host tests of the safety core.
 *
 * One call to sim_tick() = 1 ms. Periodic CAN sources are delivered at their DBC rates, the
 * operator frame every 20 ms. A simple plant closes the loop: contactors follow their coils,
 * rails follow the switches, wheels stop when braked.
 */
#ifndef ORC_SIM_H
#define ORC_SIM_H

#include <stdio.h>
#include <string.h>

#include "orc_codec.h"
#include "orc_safety.h"

typedef struct {
    orc_ctx_t c;
    orc_log_t log;
    orc_inputs_t in;
    uint32_t now;
    const orc_outputs_t *o;
    bool feed[ORC_SRC_COUNT];
    uint32_t period[ORC_SRC_COUNT];
    uint32_t last_rx[ORC_SRC_COUNT];
    bool op_feed;
    orc_op_cmd_t op;
    uint32_t last_op_origin;
    bool arm_motion;          /* joints report moving while commanded to track/ramp */
    int32_t stuck_erpm;       /* wheels keep turning regardless of command (fault injection) */
    bool plant_rails;         /* rails follow switches (default) */
    uint32_t sr_arm_open_at;
    bool sr_arm_prev;
    bool skip_plant_k1;
    /* 24V_A (arm DC-DC output, PSB U25 sense): up a24_rise_ms after the DC-DC is enabled with input */
    uint32_t a24_rise_ms;     /* DC-DC start + bank charge (default 160 ms, provisional) */
    bool a24_fail;            /* fault injection: DC-DC output collapsed (short, DC-DC failure) */
    bool a24_sense_stuck_ok;  /* fault injection: sense reads present regardless */
    bool a24_live_prev;
    uint32_t a24_on_at, a24_off_at;
} sim_t;

static void sim_plant(sim_t *s)
{
    const orc_outputs_t *o = s->o;
    orc_inputs_t *in = &s->in;
    if (o == NULL) {
        return;
    }
    if (!s->skip_plant_k1) {
        in->k1_closed = o->k1_coil && in->sr_drive_closed;
    }
    bool bus_live = (in->k1_closed || o->k2_precharge) && in->sr_drive_closed;
    in->v_after_k1_cv = bus_live ? in->v_pack_cv : 0;
    for (int i = 0; i < 6; i++) {
        in->wheel_erpm[i] = s->stuck_erpm ? s->stuck_erpm : (o->vesc_brake ? 0 : o->wheel_erpm_cmd[i]);
        in->joint_moving[i] = s->arm_motion && (o->arm_mode == ORC_ARM_TRACK || o->arm_mode == ORC_ARM_RAMP);
    }
    in->tool_power_sensed = o->tool_enable;
    if (s->sr_arm_prev && !in->sr_arm_closed) {
        s->sr_arm_open_at = s->now;
    }
    s->sr_arm_prev = in->sr_arm_closed;
    /* 24V_A: DC-DC remote on/off = SR channel B AND MCU leg; input after K1 */
    bool a24_live = in->sr_arm_closed && in->k1_closed && o->arm_dcdc_enable && !s->a24_fail;
    if (a24_live && !s->a24_live_prev) {
        s->a24_on_at = s->now;
    }
    if (!a24_live && s->a24_live_prev) {
        s->a24_off_at = s->now;
    }
    s->a24_live_prev = a24_live;
    bool a24_up = a24_live && s->now - s->a24_on_at >= s->a24_rise_ms;
    in->arm_rail_ok = a24_up || s->a24_sense_stuck_ok;
    if (s->plant_rails) {
        bool arm_live = in->sr_arm_closed && in->k1_closed;
        uint32_t since_open = s->now - s->sr_arm_open_at;
        uint32_t since_off = s->now - s->a24_off_at;
        uint16_t bank = a24_up ? 2350 : (since_off < 780u ? 2000 : 0); /* bleed 0.78 s */
        in->rail_cv[ORC_RAIL_WHEEL_BRAKE] = (in->sr_drive_closed && o->wheel_brake_release) ? 2400 : 0;
        in->rail_cv[ORC_RAIL_ARM_BRAKE] = (in->sr_arm_closed && o->arm_brake_release) ? 2400 : 0;
        in->rail_cv[ORC_RAIL_24VA_PRE] = a24_up ? 2350 : 0;
        in->rail_cv[ORC_RAIL_24VA_BANK] = bank;
        in->rail_cv[ORC_RAIL_J2_PRE] = arm_live ? 2950 : 0;
        in->rail_cv[ORC_RAIL_J2_BANK] = arm_live ? 2950 : (since_open < 310u ? 2400 : 0);
    }
}

static void sim_init(sim_t *s)
{
    memset(s, 0, sizeof *s);
    orc_log_init(&s->log, false);
    orc_init(&s->c, &s->log, 0);
    orc_inputs_t *in = &s->in;
    orc_inputs_safe_default(in);
    in->sr_drive_closed = true; /* body reset already pressed */
    in->sr_arm_closed = true;
    in->chg_node_closed[0] = in->chg_node_closed[1] = true; /* charge-port cover closed */
    in->v_pack_cv = 3700;
    in->i_bus_da = 120;
    in->t_batt_dc = 300;
    in->t_box_dc = 350;
    in->acc_mmps2[2] = 9810;
    in->position_trust_ok = true;
    in->arm_stowed = true;
    in->tool_latched = true;
    in->indicator_ok = true;
    in->self_test_ok = true;
    for (int i = 0; i < 6; i++) {
        in->joint_moving[i] = false;
        in->vesc_temp_fet_dc[i] = 400;
        in->vesc_temp_motor_dc[i] = 450;
    }
    {
        const int16_t stow[6] = ORC_STOW_POSE_CDEG; /* stowed T3 (180 / 60 / -120 / 0 / 60 / 0) */
        memcpy(in->joint_pos_cdeg, stow, sizeof stow);
    }
    const uint32_t per[ORC_SRC_COUNT] = {20, 20, 20, 50, 100, 10, 10, 10, 10, 10, 10, 10, 10, 10, 10, 10, 10};
    for (int i = 0; i < ORC_SRC_COUNT; i++) {
        s->period[i] = per[i];
        s->feed[i] = true;
    }
    s->op_feed = true;
    s->plant_rails = true;
    s->sr_arm_prev = true;
    s->a24_rise_ms = 160;
    s->a24_off_at = (uint32_t)-1000; /* bank empty at power-on */
}

static void sim_tick(sim_t *s)
{
    s->now += 1;
    for (int i = 0; i < ORC_SRC_COUNT; i++) {
        if (s->feed[i] && s->now % s->period[i] == 0u) {
            orc_rx(&s->c, (orc_src_t)i, s->now);
            s->last_rx[i] = s->now;
        }
    }
    if (s->op_feed && s->now % ORC_OP_FRAME_PERIOD_MS == 0u) {
        orc_rx_operator(&s->c, &s->op, s->now);
        s->last_op_origin = s->now - s->op.age_ms;
    }
    sim_plant(s);
    s->o = orc_step(&s->c, &s->in, s->now);
}

static void sim_run(sim_t *s, uint32_t ms)
{
    for (uint32_t i = 0; i < ms; i++) {
        sim_tick(s);
    }
}

typedef bool (*sim_pred_t)(const sim_t *s);

/* Run until pred holds or limit ms pass. Returns the time pred first held, or UINT32_MAX. */
static uint32_t sim_until(sim_t *s, sim_pred_t pred, uint32_t limit)
{
    for (uint32_t i = 0; i < limit; i++) {
        sim_tick(s);
        if (pred(s)) {
            return s->now;
        }
    }
    return UINT32_MAX;
}

/* Send one request as a 0 -> req edge, then release to NONE. */
static void sim_request(sim_t *s, orc_request_t req)
{
    s->op.request = ORC_REQ_NONE;
    sim_run(s, ORC_OP_FRAME_PERIOD_MS + 1);
    s->op.request = (uint8_t)req;
    sim_run(s, ORC_OP_FRAME_PERIOD_MS + 1);
    s->op.request = ORC_REQ_NONE;
    sim_run(s, ORC_OP_FRAME_PERIOD_MS + 5); /* NONE delivered: next request is an edge again */
}

static void sim_to_ready(sim_t *s)
{
    sim_run(s, 120);
    sim_request(s, ORC_REQ_ENABLE);
    sim_run(s, 10 + s->a24_rise_ms); /* 24V_A up before any ARM request (guard detail 8) */
}

#endif /* ORC_SIM_H */
