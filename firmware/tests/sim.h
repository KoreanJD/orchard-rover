/*
 * sim.h - simulated-time plant for host tests of the safety core.
 *
 * One call to sim_tick() = 1 ms. Periodic CAN sources are delivered at their DBC rates, the
 * operator frame every 20 ms. A simple plant closes the loop: contactors follow their coils,
 * rails follow the switches, wheels stop when braked.
 */
#ifndef ORC_SIM_H
#define ORC_SIM_H

#include <math.h>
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
    /* phase 1 weeder plant: slide drive + gateway profile, head VESC + head physics (all in float, test only) */
    double slide_mm, slide_v;  /* physical position (head centre from body side) and speed */
    bool slide_homed;          /* gateway found the home switch since the drive powered up */
    bool slide_up_prev;
    bool tree_ahead;           /* feeler deflected by a trunk */
    bool swing;                /* swing-away arm deflected */
    bool slide_fault_inj;      /* fault injection: drive fault */
    bool slide_dead;           /* fault injection: drive stops reporting */
    bool home_switch_broken;   /* fault injection: home switch never closes */
    double head_rpm;           /* physical head speed */
    double head_brake_rpm_s;   /* VESC brake deceleration (default 8000 rpm/s, 잠정) */
    double head_coast_rpm_s;   /* unpowered coast-down (line drag, default 1500 rpm/s, 잠정) */
    bool head_powered_prev;
    uint32_t head_on_at;
    int32_t head_report_erpm;  /* what the gateway last heard */
    uint32_t head_report_at;
    bool head_reporting;
    uint32_t slide_seen_at;
} sim_t;

#if ORC_PHASE1
/* Slide drive + gateway CSP profile (speed, acceleration limits) and head VESC, closed loop with the core outputs. */
static void sim_weeder(sim_t *s)
{
    const orc_outputs_t *o = s->o;
    orc_inputs_t *in = &s->in;
    const double dt = 0.001;
    bool bus = in->k1_closed && in->sr_drive_closed; /* 36V_T = K1 + KT (SR channel B immediate) */
    bool slide_up = bus && !s->slide_dead;
    if (slide_up && !s->slide_up_prev) {
        s->slide_homed = false; /* drive (re)booted: position unknown */
    }
    s->slide_up_prev = slide_up;
    bool home_sw = s->slide_mm <= ORC_SLIDE_STOW_MM + 2.0 && !s->home_switch_broken;
    double v_target = 0.0;
    if (slide_up && o->slide_enable) {
        if (o->slide_mode == ORC_SL_HOMING && !s->slide_homed) {
            v_target = -(double)o->slide_speed_mmps;
        } else if (s->slide_homed) {
            double err = (double)o->slide_target_mm - s->slide_mm;
            double vmax = (double)o->slide_speed_mmps;
            double vb = sqrt(2.0 * ORC_SLIDE_ACCEL_MMPS2 * fabs(err));
            v_target = (vb < vmax ? vb : vmax) * (err < 0 ? -1.0 : 1.0);
            if (fabs(err) < 0.5) v_target = 0.0;
        }
    }
    double dv = ORC_SLIDE_ACCEL_MMPS2 * dt;
    if (!(slide_up && o->slide_enable)) {
        s->slide_v = 0.0; /* motor brake */
    } else if (v_target > s->slide_v + dv) {
        s->slide_v += dv;
    } else if (v_target < s->slide_v - dv) {
        s->slide_v -= dv;
    } else {
        s->slide_v = v_target;
    }
    s->slide_mm += s->slide_v * dt;
    if (s->slide_mm < ORC_SLIDE_MIN_MM - 5.0) s->slide_mm = ORC_SLIDE_MIN_MM - 5.0; /* hard stop */
    if (s->slide_mm > ORC_SLIDE_MAX_MM + 5.0) s->slide_mm = ORC_SLIDE_MAX_MM + 5.0;
    home_sw = s->slide_mm <= ORC_SLIDE_STOW_MM + 2.0 && !s->home_switch_broken;
    if (slide_up && home_sw && !s->slide_homed) {
        s->slide_homed = true; /* gateway: offset so this point reads ORC_SLIDE_STOW_MM */
        s->slide_mm = ORC_SLIDE_STOW_MM;
    }
    s->feed[ORC_SRC_SLIDE] = slide_up;
    in->slide_pos_mm = (int16_t)lround(s->slide_mm);
    in->slide_homed = slide_up && s->slide_homed;
    in->slide_home_sw = slide_up && home_sw;
    /* gateway: a silent drive is not "moving" (unpowered = motor brake; staleness is judged as G3), and its
     * sensors read tripped once TPDO2 is older than ORC_TO_SLIDE_MS */
    if (slide_up) s->slide_seen_at = s->now;
    bool sensors_ok = s->now - s->slide_seen_at < ORC_TO_SLIDE_MS;
    in->slide_moving = slide_up && fabs(s->slide_v) > 20.0;
    in->feeler_hit = !sensors_ok || s->tree_ahead;
    in->swing_tripped = !sensors_ok || s->swing;
    in->slide_fault = s->slide_fault_inj;

    /* head: KHD (TOOL_EN) after KT; VESC boots, then follows SET_RPM or brakes; unpowered it coasts */
    bool powered = bus && o->tool_enable;
    if (powered && !s->head_powered_prev) s->head_on_at = s->now;
    s->head_powered_prev = powered;
    bool booted = powered && s->now - s->head_on_at >= 300u; /* faster than ORC_HEAD_BOOT_MS on purpose */
    double target_rpm = (booted && !o->head_brake) ? (double)o->head_erpm_cmd / ORC_HEAD_POLE_PAIRS : 0.0;
    if (booted && !o->head_brake) {
        double step = 5000.0 * dt; /* spin-up 1 s */
        s->head_rpm += (target_rpm > s->head_rpm + step) ? step : (target_rpm < s->head_rpm - step ? -step : target_rpm - s->head_rpm);
    } else {
        double dec = (booted ? s->head_brake_rpm_s : s->head_coast_rpm_s) * dt;
        s->head_rpm = s->head_rpm > dec ? s->head_rpm - dec : 0.0;
    }
    s->head_reporting = booted;
    s->feed[ORC_SRC_HEAD] = booted;
    if (booted) {
        s->head_report_erpm = (int32_t)lround(s->head_rpm * ORC_HEAD_POLE_PAIRS);
        s->head_report_at = s->now;
    }
    /* gateway rule: a silent head keeps its last speed for ORC_REQ_HEAD_STOP_MS (it may be coasting) */
    in->head_erpm = (s->now - s->head_report_at < ORC_REQ_HEAD_STOP_MS) ? s->head_report_erpm : 0;
    in->tool_power_sensed = o->tool_enable;
}
#endif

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
#if ORC_PHASE1
    sim_weeder(s);
#endif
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
    const uint32_t per[ORC_SRC_COUNT] = {20, 20, 20, 50, 100, 10, 10, 10, 10, 10, 10, 10, 10, 10, 10, 10, 10,
#if ORC_PHASE1
                                         10, 10 /* slide TPDO1+2, head STATUS */
#endif
    };
    for (int i = 0; i < ORC_SRC_COUNT; i++) {
        s->period[i] = per[i];
        s->feed[i] = true;
    }
    s->op_feed = true;
    s->plant_rails = true;
    s->sr_arm_prev = true;
    s->a24_rise_ms = 160;
    s->a24_off_at = (uint32_t)-1000; /* bank empty at power-on */
    s->slide_mm = ORC_SLIDE_STOW_MM; /* parked on the home switch */
    s->head_brake_rpm_s = 8000.0;
    s->head_coast_rpm_s = 1500.0;
    s->head_report_at = (uint32_t)-100000;
#if ORC_PHASE1
    s->feed[ORC_SRC_SLIDE] = false; /* follow the plant */
    s->feed[ORC_SRC_HEAD] = false;
    s->op.tool_hold = false;
#endif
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
