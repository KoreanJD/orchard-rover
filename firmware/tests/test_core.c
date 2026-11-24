/*
 * test_core.c - host unit tests for the portable safety core (WBS G3, G11, G12, F6).
 *
 * Build: gcc -std=c99 -Wall -Wextra -Werror -I../core/include ../core/src/(all).c test_core.c -lm
 * Run:   ./test_core            -> PASS/FAIL lines, TIMING lines, summary; exit code = failures
 *        ./test_core --dump     -> JSON lines (message table + sample frames) for the pytest DBC check
 *
 * TIMING <name> <measured_ms> <limit_ms> lines are parsed by tests/test_firmware_core.py.
 * measured values are simulated time of this core plus the hardware budget items named in the
 * line (docs/safety-circuit.md 5); hardware items are estimates until J7 measurements.
 */
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "orc_codec.h"
#include "orc_gateway.h"
#include "orc_indicator.h"
#include "orc_log.h"
#include "orc_safety.h"
#include "sim.h"

static int g_fail, g_checks;
static const char *g_test;

#define CHECK(cond)                                                                    \
    do {                                                                               \
        g_checks++;                                                                    \
        if (!(cond)) {                                                                 \
            g_fail++;                                                                  \
            printf("  FAIL %s:%d in %s: %s\n", __FILE__, __LINE__, g_test, #cond);     \
        }                                                                              \
    } while (0)

#define CHECK_EQ(a, b)                                                                  \
    do {                                                                                \
        g_checks++;                                                                     \
        long _a = (long)(a), _b = (long)(b);                                            \
        if (_a != _b) {                                                                 \
            g_fail++;                                                                   \
            printf("  FAIL %s:%d in %s: %s == %ld, expected %s == %ld\n", __FILE__,      \
                   __LINE__, g_test, #a, _a, #b, _b);                                   \
        }                                                                               \
    } while (0)

#define RUN(fn)                                                         \
    do {                                                                \
        g_test = #fn;                                                   \
        int _f0 = g_fail;                                               \
        fn();                                                           \
        printf("%s %s\n", g_fail == _f0 ? "PASS" : "FAIL", #fn);        \
    } while (0)

static void timing(const char *name, uint32_t measured, uint32_t limit)
{
    printf("TIMING %s %u %u\n", name, (unsigned)measured, (unsigned)limit);
    g_checks++;
    if (measured > limit) {
        g_fail++;
        printf("  FAIL timing %s: %u > %u ms\n", name, (unsigned)measured, (unsigned)limit);
    }
}

#if !ORC_PHASE1 /* phase 2 build: arm + shears (the tests below were written before the 2026-11-19 scope change) */
/* ---- predicates ---- */
static bool p_safe_stop(const sim_t *s)
{
    return s->o->state == ORC_ST_SAFE_STOP_CAT0 || s->o->state == ORC_ST_SAFE_STOP_CAT1;
}
static bool p_fault(const sim_t *s) { return s->o->state == ORC_ST_FAULT; }
static bool p_wheel_braking(const sim_t *s) { return s->o->vesc_brake && !s->o->wheel_brake_release; }
static bool p_arm_brake_engaged(const sim_t *s) { return !s->o->arm_brake_release; }
static bool p_arm_power_off(const sim_t *s) { return !s->o->arm_power_enable; }
static bool p_tool_off(const sim_t *s) { return !s->o->tool_enable; }
static bool p_not_tool(const sim_t *s) { return s->o->state != ORC_ST_TOOL; }

static void to_drive(sim_t *s)
{
    sim_to_ready(s);
    sim_request(s, ORC_REQ_DRIVE);
    s->op.deadman = true;
    s->op.v_mmps = 500;
    sim_run(s, 600);
}

static void to_arm(sim_t *s)
{
    sim_to_ready(s);
    sim_request(s, ORC_REQ_ARM);
    s->arm_motion = true;
    orc_arm_cmd_t cmd = {{0, 7000, -11000, 0, 5000, 0}};
    CHECK(orc_rx_arm_cmd(&s->c, &cmd, s->now));
    sim_run(s, 200);
}

static void to_tool(sim_t *s)
{
    to_arm(s);
    s->op.tool_hold = true;
    sim_request(s, ORC_REQ_TOOL);
}

/* ===================================================================================== */
static void test_power_on_default_inoperable(void) /* SF-11 */
{
    sim_t s;
    sim_init(&s);
    sim_run(&s, 50);
    CHECK_EQ(s.o->state, ORC_ST_INOPERABLE);
    CHECK_EQ(s.o->lamp, ORC_LAMP_OFF);
    CHECK(!s.o->k1_coil && !s.o->k2_precharge && !s.o->wheel_brake_release && !s.o->arm_brake_release);
    CHECK(!s.o->arm_power_enable && !s.o->tool_enable);
    /* a request held since power-on is not an edge: it must not enable */
    sim_t t;
    sim_init(&t);
    t.op.request = ORC_REQ_ENABLE;
    sim_run(&t, 200);
    CHECK_EQ(t.o->state, ORC_ST_INOPERABLE);
}

static void test_enable_and_precharge(void)
{
    sim_t s;
    sim_init(&s);
    sim_to_ready(&s);
    CHECK_EQ(s.o->state, ORC_ST_READY);
    CHECK(s.o->k1_coil && !s.o->k2_precharge);
    CHECK(s.in.k1_closed);
    CHECK(!s.o->wheel_brake_release && !s.o->arm_brake_release); /* READY keeps brakes engaged */
    CHECK_EQ(s.o->lamp, ORC_LAMP_READY);
    sim_request(&s, ORC_REQ_DISABLE);
    CHECK_EQ(s.o->state, ORC_ST_INOPERABLE);
    CHECK(!s.o->k1_coil);
}

static void test_enable_guards(void)
{
    sim_t s;
    sim_init(&s);
    s.in.sr_drive_closed = false; /* chain open */
    sim_run(&s, 100);
    sim_request(&s, ORC_REQ_ENABLE);
    CHECK_EQ(s.o->state, ORC_ST_INOPERABLE);
    s.in.sr_drive_closed = true;
    s.in.indicator_ok = false; /* SF-11: no active state with a broken lamp */
    sim_request(&s, ORC_REQ_ENABLE);
    CHECK_EQ(s.o->state, ORC_ST_INOPERABLE);
    s.in.indicator_ok = true;
    s.in.charger_connected = true; /* SF-06 */
    sim_request(&s, ORC_REQ_ENABLE);
    CHECK_EQ(s.o->state, ORC_ST_INOPERABLE);
    s.in.charger_connected = false;
    s.feed[ORC_SRC_SBC_HB] = false;
    sim_run(&s, 100);
    sim_request(&s, ORC_REQ_ENABLE);
    CHECK_EQ(s.o->state, ORC_ST_INOPERABLE);
    s.feed[ORC_SRC_SBC_HB] = true;
    sim_run(&s, 40);
    sim_request(&s, ORC_REQ_ENABLE);
    CHECK_EQ(s.o->state, ORC_ST_READY);
}

static void test_transition_table(void)
{
    /* expected edges; everything else forbidden */
    static const uint8_t exp[ORC_ST_COUNT][ORC_ST_COUNT] = {
        /*            INOP RDY DRV ARM TOOL SS0 SS1 FLT */
        /* INOP */ {0, 1, 0, 0, 0, 0, 0, 1},
        /* RDY  */ {1, 0, 1, 1, 0, 1, 1, 1},
        /* DRV  */ {0, 1, 0, 0, 0, 1, 1, 1},
        /* ARM  */ {0, 1, 0, 0, 1, 1, 1, 1},
        /* TOOL */ {0, 0, 0, 1, 0, 1, 1, 1},
        /* SS0  */ {0, 1, 0, 0, 0, 0, 0, 1},
        /* SS1  */ {0, 1, 0, 0, 0, 1, 0, 1},
        /* FLT  */ {1, 0, 0, 0, 0, 0, 0, 0},
    };
    for (int a = 0; a < ORC_ST_COUNT; a++) {
        for (int b = 0; b < ORC_ST_COUNT; b++) {
            CHECK_EQ(orc_transition_allowed((orc_state_t)a, (orc_state_t)b), exp[a][b]);
        }
    }
    /* no direct path from a stop or INOPERABLE into motion */
    for (int m = ORC_ST_DRIVE; m <= ORC_ST_TOOL; m++) {
        CHECK(!orc_transition_allowed(ORC_ST_INOPERABLE, (orc_state_t)m));
        CHECK(!orc_transition_allowed(ORC_ST_SAFE_STOP_CAT0, (orc_state_t)m));
        CHECK(!orc_transition_allowed(ORC_ST_SAFE_STOP_CAT1, (orc_state_t)m));
        CHECK(!orc_transition_allowed(ORC_ST_FAULT, (orc_state_t)m));
    }
}

static void test_request_edge_only(void)
{
    sim_t s;
    sim_init(&s);
    sim_to_ready(&s);
    s.op.request = ORC_REQ_DRIVE; /* held */
    sim_run(&s, 100);
    CHECK_EQ(s.o->state, ORC_ST_DRIVE);
    sim_t *p = &s;
    p->op.request = ORC_REQ_NONE;
    sim_run(p, 30);
    sim_request(p, ORC_REQ_IDLE);
    CHECK_EQ(p->o->state, ORC_ST_READY);
    /* invalid request in this state is rejected and logged */
    sim_request(p, ORC_REQ_TOOL);
    CHECK_EQ(p->o->state, ORC_ST_READY);
    orc_log_entry_t e;
    CHECK(orc_log_get(&p->log.events, (uint16_t)(p->log.events.count - 1u), &e));
    CHECK_EQ(e.kind, ORC_LOG_REJECT);
}

/* ---- SF-02 / G11 ------------------------------------------------------------------ */
static void link_loss_case(uint8_t age_ms, const char *label)
{
    sim_t s;
    sim_init(&s);
    s.op.age_ms = age_ms;
    to_drive(&s);
    CHECK_EQ(s.o->state, ORC_ST_DRIVE);
    CHECK(s.o->wheel_brake_release && !s.o->vesc_brake);
    CHECK(s.o->wheel_erpm_cmd[0] > 0);
    s.op_feed = false; /* radio link lost right after the last frame */
    uint32_t t_loss = s.last_op_origin;
    uint32_t t_brake = sim_until(&s, p_wheel_braking, 1000);
    CHECK(t_brake != UINT32_MAX);
    CHECK_EQ(s.o->state, ORC_ST_SAFE_STOP_CAT1);
    CHECK_EQ(s.o->cause, ORC_C_OP_LINK_LOSS);
    CHECK(!s.o->tool_enable);
    uint32_t sw = t_brake - t_loss;
    char name[96];
    snprintf(name, sizeof name, "SF-02_link_loss_to_electric_brake_cmd_%s", label);
    timing(name, sw + ORC_CIR_CAN_FRAME_MS, ORC_REQ_LINK_LOSS_TO_BRAKE_MS);
    snprintf(name, sizeof name, "SF-02_link_loss_to_spring_brake_engaged_%s", label);
    timing(name, sw + ORC_CIR_BRAKE_SWITCH_MS + ORC_CIR_WHEEL_BRAKE_ENGAGE_MS, ORC_REQ_LINK_LOSS_TO_BRAKE_MS);
}

static void test_sf02_link_loss_drive(void)
{
    link_loss_case(0, "age0");
    link_loss_case(30, "age30"); /* operator packet forwarded 30 ms late by the SBC */
}

static void test_sf02_stale_age_does_not_refresh(void)
{
    sim_t s;
    sim_init(&s);
    to_drive(&s);
    s.op.age_ms = ORC_OP_LINK_TIMEOUT_MS; /* SBC keeps sending, but the operator data is old */
    uint32_t t0 = s.last_op_origin;
    uint32_t t = sim_until(&s, p_safe_stop, 500);
    CHECK(t != UINT32_MAX);
    timing("SF-02_stale_operator_data_to_stop", t - t0, ORC_REQ_LINK_LOSS_TO_BRAKE_MS);
}

static void test_sf02_reconnect_does_not_resume(void)
{
    sim_t s;
    sim_init(&s);
    to_drive(&s);
    s.op_feed = false;
    sim_run(&s, 300);
    CHECK_EQ(s.o->state, ORC_ST_SAFE_STOP_CAT1);
    /* link returns with RESUME already held: not an edge -> stays stopped */
    s.op.request = ORC_REQ_RESUME;
    s.op_feed = true;
    sim_run(&s, 300);
    CHECK_EQ(s.o->state, ORC_ST_SAFE_STOP_CAT1);
    CHECK(s.o->stop_complete);
    /* deliberate re-operation: release, press again -> READY (never straight back to DRIVE) */
    sim_request(&s, ORC_REQ_RESUME);
    CHECK_EQ(s.o->state, ORC_ST_READY);
    CHECK(!s.o->wheel_brake_release);
}

static void test_sf02_arm_cat1_ramp(void)
{
    sim_t s;
    sim_init(&s);
    to_arm(&s);
    CHECK_EQ(s.o->state, ORC_ST_ARM);
    CHECK(s.o->arm_power_enable && s.o->arm_brake_release);
    CHECK_EQ(s.o->arm_mode, ORC_ARM_TRACK);
    s.op_feed = false;
    uint32_t t_loss = s.last_op_origin;
    uint32_t t_stop = sim_until(&s, p_safe_stop, 500);
    CHECK_EQ(s.o->state, ORC_ST_SAFE_STOP_CAT1);
    CHECK_EQ(s.o->arm_mode, ORC_ARM_RAMP);
    CHECK(s.o->arm_brake_release && s.o->arm_power_enable);
    uint16_t sp0 = s.o->arm_speed_permille;
    sim_run(&s, 50);
    CHECK(s.o->arm_speed_permille < sp0); /* ramping down */
    uint32_t t_brake = sim_until(&s, p_arm_brake_engaged, 500);
    uint32_t t_off = sim_until(&s, p_arm_power_off, 500);
    CHECK(t_off - t_brake >= ORC_CIR_ARM_BRAKE_ENGAGE_MS); /* D9: DRV_EN held until the brake grips */
    timing("SF-02_arm_link_loss_to_ramp_start", t_stop - t_loss, ORC_REQ_LINK_LOSS_TO_BRAKE_MS);
    timing("CAT1_arm_brake_engaged_inside_SR_delay", (t_brake - t_stop) + ORC_CIR_ARM_BRAKE_ENGAGE_MS,
           ORC_CIR_SR_ARM_DELAY_MS);
    sim_run(&s, 100);
    CHECK(s.o->stop_complete);
}

/* ---- SF-03 / G3 ------------------------------------------------------------------- */
static uint32_t source_loss(orc_src_t src, int mode)
{
    sim_t s;
    sim_init(&s);
    if (mode == 0) to_drive(&s);
    else if (mode == 1) to_arm(&s);
    else to_tool(&s);
    CHECK(s.o->state == ORC_ST_DRIVE || s.o->state == ORC_ST_ARM || s.o->state == ORC_ST_TOOL);
    s.feed[src] = false;
    uint32_t t0 = s.last_rx[src];
    uint32_t t = sim_until(&s, p_safe_stop, 1000);
    CHECK(t != UINT32_MAX);
    return t - t0;
}

static void test_sf03_internal_comm_loss(void)
{
    uint32_t worst = 0;
    char name[64];
    for (int src = 0; src < ORC_SRC_COUNT; src++) {
        if (src == ORC_SRC_POWER_BUS) {
            continue; /* data freshness only (100 ms period), covered below */
        }
        int mode = (src == ORC_SRC_TOOL) ? 2 : (src >= ORC_SRC_MKS0 ? 1 : 0);
        uint32_t t = source_loss((orc_src_t)src, mode);
        snprintf(name, sizeof name, "SF-03_comm_loss_src%02d_to_safe_stop", src);
        timing(name, t, ORC_REQ_COMM_LOSS_TO_SAFESTOP_MS);
        if (t > worst) worst = t;
    }
    timing("SF-03_comm_loss_worst_to_safe_stop", worst, ORC_REQ_COMM_LOSS_TO_SAFESTOP_MS);
    /* every configured timeout leaves room for one tick inside G3 */
    for (int src = 0; src < ORC_SRC_COUNT; src++) {
        if (src != ORC_SRC_POWER_BUS) {
            CHECK(orc_src_timeout_ms((orc_src_t)src) + ORC_TICK_MS < ORC_REQ_COMM_LOSS_TO_SAFESTOP_MS);
        }
    }
}

static void test_sf03_mks_loss_is_cat0(void)
{
    sim_t s;
    sim_init(&s);
    to_arm(&s);
    s.feed[ORC_SRC_MKS2] = false;
    sim_until(&s, p_safe_stop, 500);
    CHECK_EQ(s.o->state, ORC_ST_SAFE_STOP_CAT0);
    CHECK_EQ(s.o->cause, ORC_C_MKS_TIMEOUT);
    CHECK_EQ(s.o->cause_detail, 2);
    CHECK(!s.o->arm_brake_release); /* brakes immediately: arm cannot be ramped without its bus */
    CHECK(s.o->arm_power_enable);   /* drivers hold until the brake grips */
    sim_run(&s, ORC_ARM_POWER_OFF_AFTER_BRAKE_MS + 2);
    CHECK(!s.o->arm_power_enable);
}

static void test_sf03_cat1_escalates_to_cat0(void)
{
    sim_t s;
    sim_init(&s);
    to_arm(&s);
    s.op_feed = false;
    sim_until(&s, p_safe_stop, 500);
    CHECK_EQ(s.o->state, ORC_ST_SAFE_STOP_CAT1);
    s.in.position_trust_ok = false; /* encoder fault during the ramp */
    sim_run(&s, 2);
    CHECK_EQ(s.o->state, ORC_ST_SAFE_STOP_CAT0);
    CHECK(!s.o->arm_brake_release);
}

static void test_sf03_watchdog_pulse(void)
{
    sim_t s;
    sim_init(&s);
    orc_wd_register(&s.c, ORC_TASK_CAN_RX, 20, 0);
    /* healthy: KW toggles every 5 ms, IWDG fed */
    int toggles = 0;
    bool prev = false;
    for (int i = 0; i < 100; i++) {
        orc_wd_checkin(&s.c, ORC_TASK_CAN_RX, s.now);
        sim_tick(&s);
        if (i && s.o->kw_pulse != prev) toggles++;
        prev = s.o->kw_pulse;
        CHECK(s.o->iwdg_feed);
    }
    CHECK(toggles >= 18 && toggles <= 20);
    /* CAN RX task stalls: last check-in now */
    uint32_t t_stall = s.now;
    uint32_t t_last_toggle = s.now;
    bool level = s.o->kw_pulse;
    bool fed = true;
    for (int i = 0; i < 100; i++) {
        sim_tick(&s);
        if (s.o->kw_pulse != level) {
            level = s.o->kw_pulse;
            t_last_toggle = s.now;
        }
        if (!s.o->iwdg_feed) fed = false;
    }
    CHECK(!fed);
    CHECK_EQ(s.o->state, ORC_ST_FAULT);
    CHECK_EQ(s.c.cause, ORC_C_WATCHDOG);
    /* KW relay opens 20 ms after the last edge [CIR]; SR then cuts */
    timing("SF-03_task_stall_to_SR_open", (t_last_toggle - t_stall) + ORC_CIR_KW_EXPIRY_MS + ORC_CIR_SR_RESPONSE_MS,
           ORC_REQ_COMM_LOSS_TO_SAFESTOP_MS);
}

static void test_sf03_loop_overrun_and_bad_time(void)
{
    sim_t s;
    sim_init(&s);
    sim_to_ready(&s);
    s.now += 10; /* missed 10 ticks */
    sim_tick(&s);
    sim_tick(&s);
    CHECK_EQ(s.o->state, ORC_ST_FAULT);
    CHECK_EQ(s.c.cause, ORC_C_LOOP_OVERRUN);

    sim_t t;
    sim_init(&t);
    sim_to_ready(&t);
    orc_step(&t.c, &t.in, t.now - 5); /* clock went backwards */
    sim_tick(&t);
    CHECK_EQ(t.o->state, ORC_ST_FAULT);
    CHECK_EQ(t.c.cause, ORC_C_BAD_TIME);
}

/* ---- SF-01 (MCU mirror of the hard-wired chain) ----------------------------------- */
static void test_sf01_estop_chain_mirror(void)
{
    sim_t s;
    sim_init(&s);
    to_arm(&s);
    s.in.sr_drive_closed = false; /* undelayed SR outputs open, delayed arm outputs still closed */
    uint32_t t0 = s.now;
    uint32_t t = sim_until(&s, p_safe_stop, 100);
    CHECK_EQ(s.o->state, ORC_ST_SAFE_STOP_CAT1);
    CHECK_EQ(s.o->cause, ORC_C_ESTOP_CHAIN);
    CHECK(p_wheel_braking(&s));
    timing("SF-01_chain_open_to_MCU_stop_entry", t - t0, 10);
    uint32_t tb = sim_until(&s, p_arm_brake_engaged, 500);
    timing("SF-01_cat1_arm_brake_engaged_before_SR_delay", (tb - t0) + ORC_CIR_ARM_BRAKE_ENGAGE_MS,
           ORC_CIR_SR_ARM_DELAY_MS);
    s.in.sr_arm_closed = false; /* delayed output opens at 250 ms */
    sim_run(&s, 300);
    CHECK(!s.o->k1_coil); /* SR open: precharge sequencer off */
    /* body reset closes the chain; still needs a deliberate RESUME */
    s.in.sr_drive_closed = s.in.sr_arm_closed = true;
    sim_run(&s, 100);
    CHECK_EQ(s.o->state, ORC_ST_SAFE_STOP_CAT1);
    sim_request(&s, ORC_REQ_RESUME);
    CHECK_EQ(s.o->state, ORC_ST_READY);
    /* hardware budget from safety-circuit 5 (not this firmware): */
    timing("S19_button_to_brake_start_hw_budget", 5 + ORC_CIR_SR_RESPONSE_MS + ORC_CIR_BRAKE_SWITCH_MS +
           ORC_CIR_WHEEL_BRAKE_ENGAGE_MS, ORC_REQ_ESTOP_TO_BRAKE_START_MS);
}

/* ---- SF-04 ------------------------------------------------------------------------- */
static void test_sf04_undervoltage(void)
{
    sim_t s;
    sim_init(&s);
    to_drive(&s);
    s.in.v_pack_cv = 2900;
    uint32_t t0 = s.now;
    uint32_t t = sim_until(&s, p_safe_stop, 500);
    CHECK_EQ(s.o->state, ORC_ST_SAFE_STOP_CAT0);
    CHECK_EQ(s.o->cause, ORC_C_UNDERVOLTAGE);
    CHECK(p_wheel_braking(&s));
    timing("SF-04_undervoltage_judgement", t - t0, ORC_UNDERVOLT_MS + ORC_TICK_MS + 1);
    timing("SF-04_undervoltage_to_brake_engaged", (t - t0) + ORC_CIR_BRAKE_SWITCH_MS + ORC_CIR_WHEEL_BRAKE_ENGAGE_MS,
           ORC_REQ_SF04_BRAKE_MS);
    /* short dip below 100 ms is tolerated */
    sim_t u;
    sim_init(&u);
    to_drive(&u);
    u.in.v_pack_cv = 2900;
    sim_run(&u, 80);
    u.in.v_pack_cv = 3700;
    sim_run(&u, 100);
    CHECK_EQ(u.o->state, ORC_ST_DRIVE);
}

/* ---- SF-05 ------------------------------------------------------------------------- */
static void set_tilt_deg(sim_t *s, double deg)
{
    double r = deg * 3.14159265358979 / 180.0;
    s->in.acc_mmps2[0] = (int32_t)(9810.0 * sin(r));
    s->in.acc_mmps2[1] = 0;
    s->in.acc_mmps2[2] = (int32_t)(9810.0 * cos(r));
}

static void test_sf05_tilt(void)
{
    int32_t a[3] = {0, 0, 9810};
    CHECK_EQ(orc_tilt_cdeg(a), 0);
    a[0] = 2539; a[2] = 9476; /* 15 deg */
    CHECK(orc_tilt_cdeg(a) >= 1495 && orc_tilt_cdeg(a) <= 1505);
    a[0] = 0; a[2] = 100;
    CHECK_EQ(orc_tilt_cdeg(a), -1); /* implausible magnitude = IMU fault */

    sim_t s;
    sim_init(&s);
    to_arm(&s);
    set_tilt_deg(&s, 13.5);
    sim_run(&s, 300);
    CHECK_EQ(s.o->state, ORC_ST_ARM);
    CHECK(s.o->status_flags & ORC_SF_TILT_WARN);
    set_tilt_deg(&s, 16.0);
    uint32_t t0 = s.now;
    uint32_t t = sim_until(&s, p_safe_stop, 1000);
    CHECK_EQ(s.o->cause, ORC_C_TILT_ARM);
    timing("SF-05_tilt15_persist_plus_response", t - t0, ORC_TILT_PERSIST_MS + ORC_REQ_SF05_RESPONSE_MS);
    CHECK(t - t0 >= ORC_TILT_PERSIST_MS); /* not before the 200 ms persistence */

    /* fold-only: ARM request on the slope is allowed, but only toward the transport pose */
    sim_run(&s, 300);
    sim_request(&s, ORC_REQ_RESUME);
    CHECK_EQ(s.o->state, ORC_ST_READY);
    s.in.joint_pos_cdeg[1] = 3000; /* J2 deployed at 30 deg (stow T3: 60) */
    sim_request(&s, ORC_REQ_ARM);
    CHECK_EQ(s.o->state, ORC_ST_ARM);
    CHECK(s.c.stow_only);
    orc_arm_cmd_t away = {{18000, 2000, -12000, 0, 6000, 0}};
    orc_arm_cmd_t fold = {{18000, 5000, -12000, 0, 6000, 0}};
    orc_arm_cmd_t j1_away = {{17000, 5000, -12000, 0, 6000, 0}}; /* J1 leaves T3's 180 deg */
    CHECK(!orc_rx_arm_cmd(&s.c, &away, s.now));
    CHECK(!orc_rx_arm_cmd(&s.c, &j1_away, s.now));
    CHECK(orc_rx_arm_cmd(&s.c, &fold, s.now));
    sim_request(&s, ORC_REQ_TOOL);
    CHECK_EQ(s.o->state, ORC_ST_ARM); /* no tool on a slope */

    /* drive keeps going at 17 deg, stops above 18 deg */
    sim_t d;
    sim_init(&d);
    to_drive(&d);
    set_tilt_deg(&d, 17.0);
    sim_run(&d, 400);
    CHECK_EQ(d.o->state, ORC_ST_DRIVE);
    set_tilt_deg(&d, 19.0);
    t0 = d.now;
    t = sim_until(&d, p_safe_stop, 1000);
    CHECK_EQ(d.o->cause, ORC_C_TILT_DRIVE);
    timing("SF-05_tilt18_drive_persist_plus_response", t - t0, ORC_TILT_PERSIST_MS + ORC_REQ_SF05_RESPONSE_MS);

    /* IMU frames stop: arm deploy forbidden -> stop inside G3 */
    sim_t i;
    sim_init(&i);
    to_arm(&i);
    i.feed[ORC_SRC_IMU] = false;
    t0 = i.last_rx[ORC_SRC_IMU];
    t = sim_until(&i, p_safe_stop, 500);
    timing("SF-05_imu_loss_to_stop", t - t0, ORC_REQ_COMM_LOSS_TO_SAFESTOP_MS);
}

/* ---- SF-06 ------------------------------------------------------------------------- */
static void test_sf06_charger(void)
{
    sim_t s;
    sim_init(&s);
    to_drive(&s);
    s.in.charger_connected = true;
    uint32_t t0 = s.now;
    uint32_t t = sim_until(&s, p_wheel_braking, 500);
    CHECK_EQ(s.o->cause, ORC_C_CHARGER);
    timing("SF-06_charger_to_drive_permit_off", t - t0, ORC_REQ_SF06_RESPONSE_MS);
    sim_t r;
    sim_init(&r);
    sim_to_ready(&r);
    r.in.charger_connected = true;
    sim_run(&r, 3);
    CHECK_EQ(r.o->state, ORC_ST_INOPERABLE);
    CHECK(!r.o->k1_coil);
    CHECK_EQ(r.o->cause_detail, 0); /* CHG_DET only, cover nodes closed: aux contact / line fault */
    sim_request(&r, ORC_REQ_ENABLE);
    CHECK_EQ(r.o->state, ORC_ST_INOPERABLE); /* enable refused while connected */
    CHECK(!r.o->arm_power_enable && !r.o->tool_enable && !r.o->wheel_brake_release && !r.o->arm_brake_release);

    /* ARM and TOOL: charger (cover opened, CHG_DET high) -> stop, drive/arm/tool enables off, brakes held */
    for (int tool = 0; tool < 2; tool++) {
        sim_t a;
        sim_init(&a);
        if (tool) to_tool(&a); else to_arm(&a);
        a.in.charger_connected = true;
        uint32_t ta = a.now;
        uint32_t tt = sim_until(&a, p_safe_stop, 500);
        CHECK_EQ(a.o->cause, ORC_C_CHARGER);
        CHECK(!a.o->tool_enable);
        timing(tool ? "SF-06_charger_to_stop_tool" : "SF-06_charger_to_stop_arm", tt - ta, ORC_REQ_SF06_RESPONSE_MS);
        uint32_t tb = sim_until(&a, p_arm_brake_engaged, 500);
        timing(tool ? "SF-06_charger_to_arm_brake_cmd_tool" : "SF-06_charger_to_arm_brake_cmd_arm", tb - ta,
               ORC_CAT1_RAMP_MS + ORC_TICK_MS);
        sim_run(&a, 500);
        CHECK(!a.o->arm_power_enable && !a.o->wheel_brake_release && !a.o->arm_brake_release && !a.o->tool_enable);
        sim_request(&a, ORC_REQ_RESUME);
        CHECK(a.o->state != ORC_ST_ARM && a.o->state != ORC_ST_TOOL && a.o->state != ORC_ST_DRIVE);
        sim_request(&a, ORC_REQ_ARM);
        CHECK(a.o->state != ORC_ST_ARM);
    }

    /* chain-node diagnostics: the cover opens both channels -> SR open, ESTOP_CHAIN names the cover */
    sim_t c;
    sim_init(&c);
    to_arm(&c);
    c.in.chg_node_closed[0] = c.in.chg_node_closed[1] = false;
    c.in.sr_drive_closed = false;
    c.in.charger_connected = true;
    sim_until(&c, p_safe_stop, 100);
    CHECK_EQ(c.o->cause, ORC_C_ESTOP_CHAIN);
    CHECK_EQ(c.o->cause_detail, ORC_CHAIN_D_COVER1 | ORC_CHAIN_D_COVER2);
    /* chain opened elsewhere (button): cover nodes still closed -> detail 0 */
    sim_t e;
    sim_init(&e);
    to_arm(&e);
    e.in.sr_drive_closed = false;
    sim_until(&e, p_safe_stop, 100);
    CHECK_EQ(e.o->cause, ORC_C_ESTOP_CHAIN);
    CHECK_EQ(e.o->cause_detail, 0);
    /* one channel only (wiring / one cover contact): named */
    sim_t h;
    sim_init(&h);
    to_arm(&h);
    h.in.chg_node_closed[1] = false;
    h.in.sr_arm_closed = false;
    sim_until(&h, p_safe_stop, 100);
    CHECK_EQ(h.o->cause_detail, ORC_CHAIN_D_COVER2);
}

/* ---- SF-07 ------------------------------------------------------------------------- */
static void test_sf07_joint_limits(void)
{
    sim_t s;
    sim_init(&s);
    to_arm(&s);
    orc_arm_cmd_t bad = {{0, 9500, -11000, 0, 5000, 0}}; /* J2 95 deg > 90 */
    orc_arm_cmd_t good = {{1000, 8900, -11900, 17900, -10900, -17900}};
    uint32_t rej0 = s.c.arm_cmd_rejects;
    CHECK(!orc_rx_arm_cmd(&s.c, &bad, s.now));
    CHECK_EQ(s.c.arm_cmd_rejects, rej0 + 1u);
    sim_tick(&s);
    CHECK_EQ(s.o->arm_target_cdeg[1], 7000); /* last valid target kept in the same cycle */
    CHECK(orc_rx_arm_cmd(&s.c, &good, s.now));
    sim_tick(&s);
    CHECK_EQ(s.o->arm_target_cdeg[1], 8900);
    timing("SF-07_reject_within_one_cycle", ORC_TICK_MS, 10);
    CHECK(!orc_joint_target_ok(0, 18001) && orc_joint_target_ok(0, 18000));
    CHECK(!orc_joint_target_ok(1, -2001) && orc_joint_target_ok(1, -2000));
    CHECK(!orc_joint_target_ok(4, 11001) && !orc_joint_target_ok(6, 0));
}

/* ---- SF-08 ------------------------------------------------------------------------- */
static void test_sf08_drive_needs_stow(void)
{
    sim_t s;
    sim_init(&s);
    to_drive(&s);
    s.in.arm_stowed = false;
    uint32_t t0 = s.now;
    uint32_t t = sim_until(&s, p_wheel_braking, 500);
    CHECK_EQ(s.o->cause, ORC_C_ARM_NOT_STOWED);
    timing("SF-08_unstowed_to_drive_cmd_zero", t - t0, ORC_REQ_SF08_RESPONSE_MS);
    for (int i = 0; i < 6; i++) CHECK_EQ(s.o->wheel_erpm_cmd[i], 0);
    sim_run(&s, 300);
    sim_request(&s, ORC_REQ_RESUME);
    CHECK_EQ(s.o->state, ORC_ST_READY);
    sim_request(&s, ORC_REQ_DRIVE);
    CHECK_EQ(s.o->state, ORC_ST_READY); /* rejected while not stowed */
}

/* ---- SF-09 ------------------------------------------------------------------------- */
static void test_sf09_tool_hold_to_run(void)
{
    sim_t s;
    sim_init(&s);
    to_tool(&s);
    CHECK_EQ(s.o->state, ORC_ST_TOOL);
    CHECK(s.o->tool_enable);
    CHECK_EQ(s.o->lamp, ORC_LAMP_TOOL);
    s.op.tool_hold = false; /* operator lets go: next frame carries it */
    uint32_t t0 = s.now;
    uint32_t t = sim_until(&s, p_tool_off, 500);
    CHECK_EQ(s.o->state, ORC_ST_ARM);
    timing("SF-09_hold_release_to_tool_power_off", t - t0, ORC_REQ_SF09_RESPONSE_MS);
    s.op.tool_hold = true;
    sim_run(&s, 100);
    CHECK_EQ(s.o->state, ORC_ST_ARM); /* no automatic restart */

    sim_t l;
    sim_init(&l);
    to_tool(&l);
    l.op_feed = false;
    t0 = l.last_op_origin;
    t = sim_until(&l, p_not_tool, 500);
    CHECK(!l.o->tool_enable);
    timing("SF-09_link_loss_to_tool_power_off", t - t0, ORC_REQ_SF09_RESPONSE_MS);
}

/* ---- SF-10 ------------------------------------------------------------------------- */
static void test_sf10_position_trust(void)
{
    sim_t s;
    sim_init(&s);
    to_arm(&s);
    s.in.position_trust_ok = false;
    uint32_t t0 = s.now;
    uint32_t t = sim_until(&s, p_arm_brake_engaged, 200);
    CHECK_EQ(s.o->state, ORC_ST_SAFE_STOP_CAT0);
    CHECK_EQ(s.o->cause, ORC_C_POSITION_TRUST);
    timing("SF-10_trust_loss_to_joint_stop", t - t0, ORC_REQ_SF10_RESPONSE_MS);
    sim_request(&s, ORC_REQ_RESUME);
    sim_request(&s, ORC_REQ_ARM);
    CHECK(s.o->state != ORC_ST_ARM); /* ARM refused until trust restored (homing) */
}

/* ---- SF-11 ------------------------------------------------------------------------- */
static void test_sf11_lamp_per_state(void)
{
    sim_t s;
    sim_init(&s);
    CHECK_EQ(s.c.state, ORC_ST_INOPERABLE);
    to_drive(&s);
    CHECK_EQ(s.o->lamp, ORC_LAMP_ACTIVE);
    s.op_feed = false;
    sim_run(&s, 100);
    CHECK_EQ(s.o->lamp, ORC_LAMP_STOP);
    CHECK(s.o->fault_flags & ORC_FF_OP_LINK);
    CHECK(!(s.o->status_flags & ORC_SF_OP_LINK_OK));
    /* every cause maps to one heartbeat fault bit group: operator can tell the type apart */
    CHECK_EQ(ORC_STATUS_PERIOD_MS <= ORC_REQ_SF11_DISPLAY_MS, 1);
    timing("SF-11_status_frame_period", ORC_STATUS_PERIOD_MS + ORC_TICK_MS, ORC_REQ_SF11_DISPLAY_MS);
}

/* ---- SF-12 ------------------------------------------------------------------------- */
static void test_sf12_electrical(void)
{
    struct {
        const char *name;
        int what;
    } cases[] = {{"SF-12_overvoltage", 0}, {"SF-12_overcurrent", 1}, {"SF-12_overtemp_fet", 2},
                 {"SF-12_driver_fault", 3}, {"SF-12_power_board_fault", 4}};
    for (unsigned k = 0; k < sizeof cases / sizeof cases[0]; k++) {
        sim_t s;
        sim_init(&s);
        to_drive(&s);
        uint32_t t0 = s.now;
        switch (cases[k].what) {
        case 0: s.in.v_pack_cv = ORC_OVERVOLT_CV + 100; break;
        case 1: s.in.i_bus_da = ORC_OVERCURRENT_DA + 10; break;
        case 2: s.in.vesc_temp_fet_dc[3] = ORC_TEMP_FET_MAX_DC + 10; break;
        case 3: s.in.driver_fault_mask = 0x40; break;
        default: s.in.power_fault_flags = 0x01; break;
        }
        uint32_t t = sim_until(&s, p_fault, 500);
        CHECK(t != UINT32_MAX);
        timing(cases[k].name, t - t0, ORC_REQ_SF12_RESPONSE_MS);
        CHECK(p_wheel_braking(&s));
        sim_run(&s, 2);
        CHECK(!s.o->k1_coil);
        /* KW pulse stops in FAULT -> SR opens through KW, IWDG still fed (CPU healthy) */
        bool level = s.o->kw_pulse;
        bool toggled = false;
        for (int i = 0; i < 50; i++) {
            sim_tick(&s);
            if (s.o->kw_pulse != level) toggled = true;
            CHECK(s.o->iwdg_feed);
        }
        CHECK(!toggled);
        /* RESET refused while the condition persists, accepted after it clears */
        sim_request(&s, ORC_REQ_RESET);
        CHECK_EQ(s.o->state, ORC_ST_FAULT);
        orc_inputs_t fresh = s.in;
        fresh.v_pack_cv = 3700;
        fresh.i_bus_da = 0;
        fresh.vesc_temp_fet_dc[3] = 400;
        fresh.driver_fault_mask = 0;
        fresh.power_fault_flags = 0;
        s.in = fresh;
        sim_run(&s, 200);
        sim_request(&s, ORC_REQ_RESET);
        CHECK_EQ(s.o->state, ORC_ST_INOPERABLE);
    }
}

/* ---- residual voltage, K1, precharge, safe-stop timeout ------------------------------ */
static void test_residual_voltage_monitors(void)
{
    /* brake rail stays live after release was withdrawn (shorted functional switch) */
    sim_t s;
    sim_init(&s);
    to_drive(&s);
    s.plant_rails = false;
    s.in.rail_cv[ORC_RAIL_WHEEL_BRAKE] = 2400;
    s.op_feed = false; /* any stop withdraws wheel brake release */
    uint32_t t0 = sim_until(&s, p_wheel_braking, 500);
    uint32_t t = sim_until(&s, p_fault, 500);
    CHECK_EQ(s.c.cause, ORC_C_RESIDUAL_VOLTAGE);
    CHECK_EQ(s.c.cause_detail, ORC_RAIL_WHEEL_BRAKE);
    timing("residual_brake_rail_judgement", t - t0, ORC_RESIDUAL_BRAKE_MS + 2);

    /* hold-up bank discharges in 0.78 s: normal, no fault (1.0 s judgement) */
    sim_t b;
    sim_init(&b);
    to_arm(&b);
    b.in.sr_arm_closed = false;
    b.in.sr_drive_closed = false;
    sim_run(&b, 1500);
    CHECK(b.o->state != ORC_ST_FAULT);
    /* bleed open: bank stays above 5 V -> fault at 1.0 s */
    sim_t c;
    sim_init(&c);
    to_arm(&c);
    c.plant_rails = false;
    memset(c.in.rail_cv, 0, sizeof c.in.rail_cv);
    c.in.rail_cv[ORC_RAIL_24VA_BANK] = 1800;
    c.in.sr_arm_closed = false;
    c.in.sr_drive_closed = false;
    t0 = c.now;
    t = sim_until(&c, p_fault, 2000);
    CHECK_EQ(c.c.cause, ORC_C_RESIDUAL_VOLTAGE);
    CHECK_EQ(c.c.cause_detail, ORC_RAIL_24VA_BANK);
    CHECK(t - t0 >= ORC_RESIDUAL_BANK_MS);
    timing("residual_bank_judgement", t - t0, ORC_RESIDUAL_BANK_MS + 2);
}

static void test_k1_stuck_and_precharge(void)
{
    sim_t s;
    sim_init(&s);
    sim_to_ready(&s);
    s.skip_plant_k1 = true;
    s.in.k1_closed = true; /* welded */
    sim_request(&s, ORC_REQ_DISABLE);
    sim_run(&s, 100);
    CHECK_EQ(s.c.state, ORC_ST_FAULT);
    CHECK_EQ(s.c.cause, ORC_C_K1_STUCK);

    sim_t p;
    sim_init(&p);
    p.in.v_pack_cv = 3700;
    sim_run(&p, 120);
    p.skip_plant_k1 = true;
    p.plant_rails = true;
    /* precharge never reaches 90 % (open K2 path): emulate by forcing v_after_k1 low each tick */
    p.op.request = ORC_REQ_NONE;
    sim_run(&p, 25);
    p.op.request = ORC_REQ_ENABLE;
    for (int i = 0; i < 2500 && p.c.state != ORC_ST_FAULT; i++) {
        p.now += 1;
        for (int k = 0; k < ORC_SRC_COUNT; k++)
            if (p.now % p.period[k] == 0u) orc_rx(&p.c, (orc_src_t)k, p.now);
        if (p.now % 20u == 0u) orc_rx_operator(&p.c, &p.op, p.now);
        if (i == 30) p.op.request = ORC_REQ_NONE;
        p.in.v_after_k1_cv = 1000;
        p.in.k1_closed = false;
        p.o = orc_step(&p.c, &p.in, p.now);
    }
    CHECK_EQ(p.c.state, ORC_ST_FAULT);
    CHECK_EQ(p.c.cause, ORC_C_PRECHARGE_TIMEOUT);
}

static void test_safe_stop_timeout(void)
{
    sim_t s;
    sim_init(&s);
    to_drive(&s);
    s.op_feed = false;
    s.stuck_erpm = 800; /* wheels keep turning (brake failed) */
    sim_until(&s, p_safe_stop, 500);
    uint32_t t0 = s.now;
    uint32_t t = sim_until(&s, p_fault, 5000);
    CHECK_EQ(s.c.cause, ORC_C_SAFE_STOP_TIMEOUT);
    CHECK(t - t0 >= ORC_SAFE_STOP_TIMEOUT_MS);
}

/* ---- drive control loop ------------------------------------------------------------- */
static void test_drive_kinematics_and_slew(void)
{
    sim_t s;
    sim_init(&s);
    sim_to_ready(&s);
    sim_request(&s, ORC_REQ_DRIVE);
    s.op.deadman = true;
    s.op.v_mmps = 1000;
    sim_run(&s, 500);
    int32_t half = s.o->wheel_erpm_cmd[0];
    sim_run(&s, 600);
    int32_t full = s.o->wheel_erpm_cmd[0];
    /* 1 m/s: 1000/125 rad/s * 60/2pi * 32 * 4 = 9778 erpm */
    CHECK(full >= 9770 && full <= 9786);
    CHECK(half > 4000 && half < 5200); /* slew 1 m/s^2 */
    s.op.v_mmps = 3000; /* over limit -> clamped */
    sim_run(&s, 2500);
    CHECK(s.o->wheel_erpm_cmd[0] <= 9786);
    s.op.v_mmps = 0;
    s.op.w_mradps = 1000; /* spin: left back, right forward */
    sim_run(&s, 2000);
    CHECK(s.o->wheel_erpm_cmd[0] < 0 && s.o->wheel_erpm_cmd[3] > 0);
    CHECK_EQ(s.o->wheel_erpm_cmd[0], -s.o->wheel_erpm_cmd[5]);
    s.op.deadman = false; /* released: commands slew to zero, no state change */
    sim_run(&s, 1200);
    CHECK_EQ(s.o->wheel_erpm_cmd[3], 0);
    CHECK_EQ(s.o->state, ORC_ST_DRIVE);
}

/* ---- G12 logging --------------------------------------------------------------------- */
static void test_log_ring_and_restore(void)
{
    static orc_log_t log;
    orc_log_init(&log, false);
    for (int i = 0; i < 200; i++) {
        orc_log_entry_t e;
        memset(&e, 0, sizeof e);
        e.t_ms = (uint32_t)(1000 + i);
        e.kind = ORC_LOG_FAULT;
        e.cause = (uint8_t)(i % 30);
        orc_log_put(&log, &e);
    }
    CHECK_EQ(log.events.count, ORC_LOG_EVENTS);
    CHECK_EQ(log.events.overwritten, 200 - ORC_LOG_EVENTS);
    orc_log_entry_t first, last;
    CHECK(orc_log_get(&log.events, 0, &first));
    CHECK(orc_log_get(&log.events, (uint16_t)(ORC_LOG_EVENTS - 1u), &last));
    CHECK_EQ(first.seq, 200 - ORC_LOG_EVENTS);
    CHECK_EQ(last.seq, 199);
    CHECK_EQ(last.t_ms, 1199);
    CHECK(orc_log_entry_valid(&first));
    /* corrupt one entry in RAM, then warm restart */
    log.events.e[5].cause ^= 0x55;
    orc_log_init(&log, true);
    CHECK_EQ(log.boot_count, 1);
    CHECK_EQ(log.events.count, ORC_LOG_EVENTS - 1);
    CHECK_EQ(log.corrupt_dropped, 1);
    CHECK(orc_log_get(&log.events, 0, &first));
    CHECK_EQ(first.seq, 200 - ORC_LOG_EVENTS); /* order kept after rotation */
    for (uint16_t i = 1; i < log.events.count; i++) {
        orc_log_entry_t a, b;
        orc_log_get(&log.events, (uint16_t)(i - 1u), &a);
        orc_log_get(&log.events, i, &b);
        CHECK(b.seq > a.seq);
    }
    orc_log_entry_t n;
    memset(&n, 0, sizeof n);
    n.kind = ORC_LOG_BOOT;
    orc_log_put(&log, &n);
    orc_log_get(&log.events, (uint16_t)(log.events.count - 1u), &n);
    CHECK_EQ(n.boot, 1);
    /* garbage magic -> clean start */
    log.magic = 0;
    orc_log_init(&log, true);
    CHECK_EQ(log.events.count, 0);
    CHECK_EQ(log.boot_count, 0);
}

static void test_log_records_g12_fields(void)
{
    sim_t s;
    sim_init(&s);
    s.in.i_bus_da = 234;
    s.in.vesc_temp_motor_dc[2] = 612;
    to_drive(&s);
    s.op_feed = false;
    sim_run(&s, 200);
    bool found = false;
    for (uint16_t i = 0; i < s.log.events.count; i++) {
        orc_log_entry_t e;
        orc_log_get(&s.log.events, i, &e);
        CHECK(orc_log_entry_valid(&e));
        if (e.kind == ORC_LOG_TRANSITION && e.cause == ORC_C_OP_LINK_LOSS) {
            found = true;
            CHECK_EQ(e.state, ORC_ST_SAFE_STOP_CAT1);
            CHECK_EQ(e.v_bus_cv, 3700);   /* voltage */
            CHECK_EQ(e.i_bus_da, 234);    /* current */
            CHECK_EQ(e.temp_c, 61);       /* hottest temperature */
            CHECK(e.t_ms > 600 && e.t_ms < s.now); /* timestamp */
        }
    }
    CHECK(found);
    CHECK(s.log.snaps.count >= 1);
    orc_log_entry_t snap;
    CHECK(orc_log_get(&s.log.snaps, 0, &snap));
    CHECK_EQ(snap.kind, ORC_LOG_SNAPSHOT);
    CHECK_EQ(snap.t_ms % ORC_LOG_SNAPSHOT_PERIOD_MS, 0);
    /* periodic snapshots never push fault events out */
    sim_run(&s, 200000);
    CHECK_EQ(s.log.snaps.count, ORC_LOG_SNAPSHOTS);
    found = false;
    for (uint16_t i = 0; i < s.log.events.count; i++) {
        orc_log_entry_t e;
        orc_log_get(&s.log.events, i, &e);
        if (e.cause == ORC_C_OP_LINK_LOSS) found = true;
    }
    CHECK(found);
}

/* ---- codec ------------------------------------------------------------------------- */
/* ---- 24V_A collapse detection and the MCU leg of the arm DC-DC remote on/off (2026-11-18) ---- */
static bool p_dcdc_on(const sim_t *s) { return s->o->arm_dcdc_enable; }

static void settle_arm(sim_t *s)
{
    to_arm(s);
    sim_run(s, ORC_A24_STARTUP_MS); /* well past the start-up window */
    CHECK_EQ(s->o->state, ORC_ST_ARM);
}

static void test_arm_rail_dcdc_enable_sequence(void)
{
    /* MCU leg: off in INOPERABLE and during precharge (the DC-DC never starts on the precharge resistor),
     * on only once K1 is closed */
    sim_t s;
    sim_init(&s);
    sim_run(&s, 120);
    CHECK(!s.o->arm_dcdc_enable);
    CHECK_EQ(s.o->status2_flags, 0);
    s.op.request = ORC_REQ_NONE;
    sim_run(&s, ORC_OP_FRAME_PERIOD_MS + 1);
    s.op.request = ORC_REQ_ENABLE;
    bool on_without_k1 = false, seen_precharge = false;
    for (int i = 0; i < 200; i++) {
        sim_tick(&s);
        if (s.o->k2_precharge) seen_precharge = true;
        if (s.o->arm_dcdc_enable && (!s.o->k1_coil || s.o->k2_precharge)) on_without_k1 = true;
    }
    s.op.request = ORC_REQ_NONE;
    CHECK(seen_precharge);
    CHECK(!on_without_k1);
    CHECK_EQ(s.o->state, ORC_ST_READY);
    CHECK(s.o->arm_dcdc_enable);
    sim_run(&s, s.a24_rise_ms + 5);
    CHECK(s.in.arm_rail_ok);
    CHECK_EQ(s.o->status2_flags, ORC_SF2_ARM_RAIL_OK | ORC_SF2_ARM_DCDC_EN);
    /* DISABLE -> INOPERABLE: MCU leg off in the same tick */
    sim_request(&s, ORC_REQ_DISABLE);
    CHECK_EQ(s.o->state, ORC_ST_INOPERABLE);
    CHECK(!s.o->arm_dcdc_enable);
    CHECK(!s.in.arm_rail_ok);

    /* ARM is refused while 24V_A is not up yet (collapse is not judged during start-up) */
    sim_t r;
    sim_init(&r);
    r.a24_rise_ms = 1000; /* slow DC-DC start: no fault inside the start-up window */
    sim_run(&r, 120);
    sim_request(&r, ORC_REQ_ENABLE);
    CHECK_EQ(r.o->state, ORC_ST_READY);
    CHECK(!r.in.arm_rail_ok);
    sim_request(&r, ORC_REQ_ARM);
    CHECK_EQ(r.o->state, ORC_ST_READY);
    sim_run(&r, 1500);
    CHECK_EQ(r.o->state, ORC_ST_READY); /* 1000 ms rise is inside ORC_A24_STARTUP_MS */
    CHECK(r.in.arm_rail_ok);
    sim_request(&r, ORC_REQ_ARM);
    CHECK_EQ(r.o->state, ORC_ST_ARM);
}

static void test_arm_rail_collapse_while_closed(void)
{
    /* DC-DC output collapses (short behind the bank, DC-DC failure) while the chain is closed and the arm works */
    sim_t s;
    sim_init(&s);
    settle_arm(&s);
    CHECK(s.o->arm_dcdc_enable && s.o->arm_brake_release && s.o->arm_power_enable);
    s.a24_fail = true;
    uint32_t t0 = s.now;
    uint32_t t_fault = sim_until(&s, p_fault, 200);
    CHECK_EQ(s.c.cause, ORC_C_ARM_RAIL_COLLAPSE);
    CHECK_EQ(s.c.cause_detail, 0); /* ADC also reads 0 V: a real collapse, not a sense fault */
    CHECK(s.o->fault_flags & ORC_FF_ELECTRICAL);
    CHECK(!s.o->arm_dcdc_enable); /* MCU leg cuts the DC-DC in the fault tick (fire prevention) */
    CHECK(!s.o->k1_coil);
    CHECK(!s.o->arm_brake_release); /* CAT0 arm stop: brakes now */
    CHECK_EQ(s.o->status2_flags & ORC_SF2_ARM_DCDC_EN, 0);
    timing("a24_collapse_to_fault", t_fault - t0, ORC_A24_COLLAPSE_MS + 2);
    /* drivers live on the 141 mF bank: brakes must grip before the bank runs out (D9) */
    uint32_t t_off = sim_until(&s, p_arm_power_off, 200);
    timing("a24_collapse_arm_brake_grip", t_fault - t0 + ORC_CIR_ARM_BRAKE_ENGAGE_MS, ORC_CIR_HOLDUP_24VA_MS);
    timing("a24_collapse_drv_en_off", t_off - t0, ORC_CIR_HOLDUP_24VA_MS);
    CHECK(t_off - t_fault >= ORC_ARM_POWER_OFF_AFTER_BRAKE_MS);
    /* latched: the MCU leg stays off, no restart into the short */
    sim_run(&s, 3000);
    CHECK_EQ(s.o->state, ORC_ST_FAULT);
    CHECK(!s.o->arm_dcdc_enable);
    /* RESET is accepted (the DC-DC is off so nothing re-latches); ENABLE starts the DC-DC again and the fault
     * comes back after the start-up window if the short is still there */
    s.arm_motion = false;
    sim_request(&s, ORC_REQ_RESET);
    CHECK_EQ(s.o->state, ORC_ST_INOPERABLE);
    s.op.request = ORC_REQ_NONE;
    sim_run(&s, ORC_OP_FRAME_PERIOD_MS + 1);
    s.op.request = ORC_REQ_ENABLE;
    uint32_t t_on = sim_until(&s, p_dcdc_on, 200);
    s.op.request = ORC_REQ_NONE;
    CHECK(t_on != UINT32_MAX);
    CHECK_EQ(s.o->state, ORC_ST_READY);
    uint32_t t_again = sim_until(&s, p_fault, 3000);
    CHECK_EQ(s.c.cause, ORC_C_ARM_RAIL_COLLAPSE);
    CHECK(t_again - t_on >= ORC_A24_STARTUP_MS);
    timing("a24_no_rise_to_fault", t_again - t_on, ORC_A24_STARTUP_MS + ORC_A24_COLLAPSE_MS + 2);

    /* sense line open (ribbon, U25) while the ADC still sees 24 V: same fault, detail = ADC volts */
    sim_t o;
    sim_init(&o);
    settle_arm(&o);
    o.a24_fail = false;
    o.plant_rails = false; /* ADC keeps 23.5 V */
    o.in.rail_cv[ORC_RAIL_24VA_PRE] = 2350;
    /* emulate the open sense: override after each plant step */
    for (int i = 0; i < 50 && o.c.state != ORC_ST_FAULT; i++) {
        o.now += 1;
        for (int k = 0; k < ORC_SRC_COUNT; k++)
            if (o.feed[k] && o.now % o.period[k] == 0u) orc_rx(&o.c, (orc_src_t)k, o.now);
        if (o.now % ORC_OP_FRAME_PERIOD_MS == 0u) orc_rx_operator(&o.c, &o.op, o.now);
        sim_plant(&o);
        o.in.arm_rail_ok = false;
        o.o = orc_step(&o.c, &o.in, o.now);
    }
    CHECK_EQ(o.c.state, ORC_ST_FAULT);
    CHECK_EQ(o.c.cause, ORC_C_ARM_RAIL_COLLAPSE);
    CHECK_EQ(o.c.cause_detail, 23);

    /* a dip shorter than the debounce does not trip */
    sim_t d;
    sim_init(&d);
    settle_arm(&d);
    d.a24_rise_ms = 0;
    d.a24_fail = true;
    sim_run(&d, ORC_A24_COLLAPSE_MS - 2);
    d.a24_fail = false;
    sim_run(&d, 100);
    CHECK_EQ(d.o->state, ORC_ST_ARM);
}

static void test_arm_rail_normal_shutdowns(void)
{
    /* E-stop: undelayed SR outputs open, the delayed channel B (DC-DC remote off) 0.25 s later. 24V_A falls as
     * designed and the bank holds the drivers. This is the normal path: no ARM_RAIL_COLLAPSE. */
    sim_t s;
    sim_init(&s);
    settle_arm(&s);
    s.in.sr_drive_closed = false;
    sim_run(&s, ORC_CIR_SR_ARM_DELAY_MS);
    s.a24_fail = true;       /* DC-DC output collapses a few ms before the SR read-back shows channel B open */
    sim_run(&s, 8);
    s.in.sr_arm_closed = false;
    sim_run(&s, 1500);
    CHECK(s.o->state != ORC_ST_FAULT);
    CHECK_EQ(s.c.cause, ORC_C_ESTOP_CHAIN);
    CHECK(!s.in.arm_rail_ok);

    /* both SR groups read open in the same tick (fast stop): also normal */
    sim_t b;
    sim_init(&b);
    settle_arm(&b);
    b.in.sr_drive_closed = false;
    b.in.sr_arm_closed = false;
    sim_run(&b, 1500);
    CHECK(b.o->state != ORC_ST_FAULT);
    CHECK_EQ(b.c.cause, ORC_C_ESTOP_CHAIN);

    /* operator soft stop and IDLE keep the DC-DC on (drivers must report positions) and nothing trips */
    sim_t c;
    sim_init(&c);
    settle_arm(&c);
    c.arm_motion = false;
    sim_request(&c, ORC_REQ_STOP);
    sim_run(&c, 2000);
    CHECK_EQ(c.o->state, ORC_ST_SAFE_STOP_CAT1);
    CHECK(c.o->arm_dcdc_enable);
    CHECK(c.in.arm_rail_ok);

    /* pack sags below the undervoltage limit: the DC-DC drops out with it; that is SF-04, not a rail collapse */
    sim_t u;
    sim_init(&u);
    settle_arm(&u);
    u.in.v_pack_cv = 2500;
    u.a24_fail = true;
    sim_run(&u, 300);
    CHECK(u.c.cause != ORC_C_ARM_RAIL_COLLAPSE);
    CHECK_EQ(u.c.cause, ORC_C_UNDERVOLTAGE);

    /* the MCU leg cannot keep 24V_A off on its own: if 24V_A stays up after the MCU switched it off (shorted Q17
     * or U10 output), the residual monitor latches a fault. DISABLE opens K1 too, so use a stuck ADC value. */
    sim_t q;
    sim_init(&q);
    sim_to_ready(&q);
    q.plant_rails = false;
    q.in.rail_cv[ORC_RAIL_24VA_PRE] = 2350;
    q.in.rail_cv[ORC_RAIL_24VA_BANK] = 0;
    sim_request(&q, ORC_REQ_DISABLE);
    sim_run(&q, ORC_RESIDUAL_PRE_DIODE_MS + 5);
    CHECK_EQ(q.o->state, ORC_ST_FAULT);
    CHECK_EQ(q.c.cause, ORC_C_RESIDUAL_VOLTAGE);
    CHECK_EQ(q.c.cause_detail, ORC_RAIL_24VA_PRE);
}

static void test_codec_frames(void)
{
    orc_frame_t f;
    orc_enc_vesc_rpm(&f, 5, -1000);
    CHECK(f.ext && f.id == ((3u << 8) | 16u) && f.dlc == 4);
    CHECK(f.data[0] == 0xFF && f.data[1] == 0xFF && f.data[2] == 0xFC && f.data[3] == 0x18);
    orc_enc_mks_f7(&f, 0);
    CHECK_EQ(f.id, 0x101);
    CHECK(f.dlc == 2 && f.data[0] == 0xF7 && f.data[1] == (uint8_t)(0x101 + 0xF7));
    orc_enc_mks_f6(&f, 0, true, 320, 2);
    CHECK(f.data[1] == 0x81 && f.data[2] == 0x40 && f.data[3] == 0x02);
    /* manual example uses ID 1: 01 F6 81 40 02 BA -> our checksum differs only by the ID */
    CHECK_EQ(f.data[4], (uint8_t)(0xBA - 1 + 0x101));
    orc_enc_mks_f5(&f, 0, 600, 2, 0x4000);
    CHECK(f.data[0] == 0xF5 && f.data[1] == 0x02 && f.data[2] == 0x58 && f.data[3] == 0x02);
    CHECK(f.data[4] == 0x00 && f.data[5] == 0x40 && f.data[6] == 0x00);
    CHECK_EQ(f.data[7], (uint8_t)(0x92 - 1 + 0x101));

    /* CANopen J2 (CiA 301 / 402, little-endian) */
    orc_enc_co_nmt(&f, ORC_NMT_START, ORC_CO_J2_NODE);
    CHECK(f.id == 0 && f.dlc == 2 && f.data[0] == 0x01 && f.data[1] == 0x22);
    /* MKS drivers take ID 0 as broadcast but check (0 + bytes) & 0xFF: no NMT command may pass */
    const uint8_t nmt_cmds[5] = {ORC_NMT_START, ORC_NMT_STOP, ORC_NMT_PRE_OP, ORC_NMT_RESET_NODE, ORC_NMT_RESET_COMM};
    for (int i = 0; i < 5; i++) {
        orc_enc_co_nmt(&f, nmt_cmds[i], ORC_CO_J2_NODE);
        CHECK(f.data[0] != f.data[1]);
    }
    orc_enc_co_sync(&f);
    CHECK(f.id == 0x80 && f.dlc == 0 && !f.ext);
    orc_enc_co_heartbeat(&f, ORC_CO_MASTER_NODE, ORC_NMT_ST_OPERATIONAL);
    CHECK(f.id == 0x701 && f.dlc == 1 && f.data[0] == 0x05);
    orc_enc_j2_rpdo1(&f, ORC_CW_ENABLE_OP, -123456);
    CHECK(f.id == 0x222 && f.dlc == 6 && f.data[0] == 0x0F && f.data[1] == 0x00);
    CHECK(f.data[2] == 0xC0 && f.data[3] == 0x1D && f.data[4] == 0xFE && f.data[5] == 0xFF); /* -123456 LE */
    orc_enc_j2_sdo_write(&f, 0x6060, 0, 8, 1);
    CHECK(f.id == 0x622 && f.dlc == 8);
    CHECK(f.data[0] == 0x2F && f.data[1] == 0x60 && f.data[2] == 0x60 && f.data[3] == 0 && f.data[4] == 8);
    orc_enc_j2_sdo_write(&f, 0x1016, 1, 0x00010064u, 4);
    CHECK(f.data[0] == 0x23 && f.data[1] == 0x16 && f.data[2] == 0x10 && f.data[3] == 1);
    CHECK(f.data[4] == 0x64 && f.data[5] == 0x00 && f.data[6] == 0x01 && f.data[7] == 0x00);
    orc_enc_j2_sdo_write(&f, 0x1017, 0, 100, 2);
    CHECK(f.data[0] == 0x2B && f.data[4] == 100 && f.data[5] == 0);
    CHECK_EQ(orc_ds402_state(0x0250), ORC_DS_SWITCH_ON_DISABLED);
    CHECK_EQ(orc_ds402_state(0x0231), ORC_DS_READY_TO_SWITCH_ON);
    CHECK_EQ(orc_ds402_state(0x0233), ORC_DS_SWITCHED_ON);
    CHECK_EQ(orc_ds402_state(0x1637), ORC_DS_OPERATION_ENABLED);
    CHECK_EQ(orc_ds402_state(0x0217), ORC_DS_QUICK_STOP_ACTIVE);
    CHECK_EQ(orc_ds402_state(0x021F), ORC_DS_FAULT_REACTION_ACTIVE);
    CHECK_EQ(orc_ds402_state(0x0218), ORC_DS_FAULT);
    CHECK_EQ(orc_ds402_state(0x0200), ORC_DS_NOT_READY);
    /* 31H on ID 0x102 is not J2 any more */
    orc_frame_t m2;
    memset(&m2, 0, sizeof m2);
    m2.id = 0x102;
    m2.dlc = 8;
    m2.data[0] = 0x31;
    uint32_t sum2 = m2.id + 0x31u;
    m2.data[7] = (uint8_t)sum2;
    uint8_t j2i;
    int64_t c2;
    CHECK(!orc_dec_mks_31(&m2, &j2i, &c2));

    /* E2E */
    orc_frame_t g;
    memset(&g, 0, sizeof g);
    g.id = ORC_ID_SBC_OP_DRIVE;
    g.dlc = 8;
    g.data[0] = 7;
    g.data[1] = 0x13; /* DRIVE request + deadman */
    g.data[2] = 0xF4; g.data[3] = 0x01; /* 500 mm/s */
    orc_e2e_seal(&g);
    orc_e2e_t st;
    memset(&st, 0, sizeof st);
    CHECK(orc_e2e_accept(&st, &g));
    CHECK(!orc_e2e_accept(&st, &g)); /* same counter: frozen sender */
    CHECK_EQ(st.repeat_errors, 1);
    g.data[0] = 8;
    g.data[3] ^= 1; /* corrupted payload, stale CRC */
    CHECK(!orc_e2e_accept(&st, &g));
    CHECK_EQ(st.crc_errors, 1);
    orc_e2e_seal(&g);
    CHECK(orc_e2e_accept(&st, &g));
    g.id = ORC_ID_SBC_OP_ARM_A; /* same bytes on another ID: CRC includes the ID */
    g.data[0] = 9;
    orc_e2e_seal(&g);
    g.id = ORC_ID_SBC_OP_DRIVE;
    CHECK(!orc_e2e_accept(&st, &g));
    orc_op_cmd_t cmd;
    g.data[1] = 0x13;
    CHECK(orc_dec_op_drive(&g, &cmd));
    CHECK(cmd.request == ORC_REQ_DRIVE && cmd.deadman && !cmd.tool_hold);

    /* decode int48 negative MKS 31H */
    orc_frame_t m;
    memset(&m, 0, sizeof m);
    m.id = 0x103;
    m.dlc = 8;
    m.data[0] = 0x31;
    int64_t v = -16384;
    for (int i = 6; i >= 1; i--) { m.data[i] = (uint8_t)(v & 0xFF); v >>= 8; }
    uint32_t sum = m.id;
    for (int i = 0; i < 7; i++) sum += m.data[i];
    m.data[7] = (uint8_t)sum;
    uint8_t j;
    int64_t counts;
    CHECK(orc_dec_mks_31(&m, &j, &counts));
    CHECK(j == 2 && counts == -16384);
}

/* ===================================================================================== */
/* ---- gateway: SBC targets -> driver frames, driver feedback -> SBC (orc_gateway.c) ---- */
static void test_gateway_conversions(void)
{
    orc_gw_t g;
    orc_gw_init(&g);
    /* J1 90 deg: 9000 x 45 x 16384 / 36000 = 184320 counts */
    CHECK_EQ(orc_gw_joint_counts(&g.cfg, 0, 9000), 184320);
    CHECK_EQ(orc_gw_joint_cdeg(&g.cfg, 0, 184320), 9000);
    /* J2 ratio 250, DMA882-CAN 10000 counts/rev (잠정): -20 deg = -20 / 360 x 250 x 10000 */
    CHECK_EQ(orc_gw_joint_counts(&g.cfg, 1, -2000), -138889);
    CHECK_EQ(orc_gw_joint_cdeg(&g.cfg, 1, -138889), -2000);
    CHECK_EQ(orc_gw_joint_counts(&g.cfg, 1, 6000), 416667); /* T3 stow */
    /* motor sign and zero offset are applied only here: ROS angle + -> motor counts - */
    g.cfg.joint_sign[2] = -1;
    g.cfg.joint_offset_cdeg[2] = 500;
    CHECK_EQ(orc_gw_joint_counts(&g.cfg, 2, 1500), -(1000 * 45 * 16384 + 18000) / 36000);
    CHECK_EQ(orc_gw_joint_cdeg(&g.cfg, 2, orc_gw_joint_counts(&g.cfg, 2, 1500)), 1500);
    CHECK_EQ(orc_gw_joint_counts(&g.cfg, 2, 500), 0);
    /* MKS 24 bit clamp (F5 absolute axis); J2 is int32 */
    CHECK_EQ(orc_gw_joint_counts(&g.cfg, 0, 1000000), 8388607);
    CHECK_EQ(orc_gw_joint_counts(&g.cfg, 1, 100000), 6944444);
    /* wheels: forward (+) on both sides; the right motors are mirrored */
    orc_gw_init(&g);
    CHECK_EQ(orc_gw_wheel_motor_erpm(&g.cfg, 0, 9778), 9778);
    CHECK_EQ(orc_gw_wheel_motor_erpm(&g.cfg, 3, 9778), -9778);
    /* 9778 erpm = 1 m/s = 8 rad/s at r 125 mm, ratio 32, 4 pole pairs */
    CHECK_EQ(orc_gw_wheel_mradps(&g.cfg, 0, 9778), 8000);
    CHECK_EQ(orc_gw_wheel_mradps(&g.cfg, 4, -9778), 8000);
    CHECK_EQ(orc_gw_wheel_mradps(&g.cfg, 5, 9778), -8000);
    CHECK_EQ(orc_gw_wheel_mradps(&g.cfg, 0, 2000000), INT16_MAX);
}

/* ---- J2 drive model: a CiA 301 / CiA 402 node as the gateway expects it (DMA882-CAN behaviour 잠정) ---- */
typedef struct {
    bool powered;           /* false: silent (no power, cable cut) */
    uint8_t nmt;            /* ORC_NMT_ST_* */
    uint16_t sw;            /* statusword */
    int32_t pos;            /* open loop: follows the CSP set-point */
    uint16_t cw_rx, cw_prev;
    int32_t tgt_rx;
    bool rpdo_new;
    uint8_t mode;           /* 0x6060 written by SDO */
    int sdo_count, abort_at;/* abort the n-th SDO (-1: never) */
    bool fault_now;         /* inject a drive fault at the next SYNC */
    uint32_t last_hb;
    orc_frame_t out[8];
    int nout;
} j2sim_t;

static void j2_out(j2sim_t *d, const orc_frame_t *f)
{
    if (d->nout < 8) d->out[d->nout++] = *f;
}

static void j2_frame(j2sim_t *d, uint32_t id, uint8_t dlc, const uint8_t *data)
{
    orc_frame_t f;
    memset(&f, 0, sizeof f);
    f.id = id;
    f.dlc = dlc;
    memcpy(f.data, data, dlc);
    j2_out(d, &f);
}

static void j2_init(j2sim_t *d, int32_t pos)
{
    memset(d, 0, sizeof *d);
    d->powered = true;
    d->nmt = ORC_NMT_ST_PRE_OP;
    d->sw = 0x0250; /* switch on disabled */
    d->pos = pos;
    d->abort_at = -1;
}

static void j2_boot(j2sim_t *d)
{
    d->nmt = ORC_NMT_ST_PRE_OP;
    d->sw = 0x0250;
    d->mode = 0;
    d->sdo_count = 0;
    uint8_t b = ORC_NMT_ST_BOOTUP;
    j2_frame(d, ORC_ID_J2_HB, 1, &b);
}

/* CiA 402 device control: next statusword from controlword */
static uint16_t j2_402(uint16_t sw, uint16_t cw, uint16_t cw_prev)
{
    orc_ds402_t st = orc_ds402_state(sw);
    if (st == ORC_DS_FAULT) return ((cw & 0x80u) && !(cw_prev & 0x80u)) ? 0x0250 : sw;
    if (!(cw & 0x02u)) return 0x0250;                          /* disable voltage */
    if ((cw & 0x87u) == 0x06u) return 0x0231;                  /* shutdown */
    switch (st) {
    case ORC_DS_READY_TO_SWITCH_ON: return ((cw & 0x8Fu) == 0x07u || (cw & 0x8Fu) == 0x0Fu) ? 0x0233 : sw;
    case ORC_DS_SWITCHED_ON: return ((cw & 0x8Fu) == 0x0Fu) ? 0x1637 : sw;
    case ORC_DS_OPERATION_ENABLED:
        if ((cw & 0x86u) == 0x02u) return 0x1617;               /* quick stop */
        return ((cw & 0x8Fu) == 0x07u) ? 0x0233 : sw;
    case ORC_DS_QUICK_STOP_ACTIVE: return ((cw & 0x8Fu) == 0x0Fu) ? 0x1637 : sw;
    default: return sw;
    }
}

/* one MCU frame on the arm bus reaches the drive */
static void j2_rx(j2sim_t *d, const orc_frame_t *f, uint32_t now)
{
    if (!d->powered) return;
    if (f->id == ORC_ID_CO_NMT && f->dlc == 2 && (f->data[1] == ORC_CO_J2_NODE || f->data[1] == 0)) {
        switch (f->data[0]) {
        case ORC_NMT_RESET_COMM:
        case ORC_NMT_RESET_NODE: j2_boot(d); break;
        case ORC_NMT_START: d->nmt = ORC_NMT_ST_OPERATIONAL; break;
        case ORC_NMT_STOP: d->nmt = ORC_NMT_ST_STOPPED; break;
        case ORC_NMT_PRE_OP: d->nmt = ORC_NMT_ST_PRE_OP; break;
        default: break;
        }
    } else if (f->id == ORC_ID_J2_SDO_RX && f->dlc == 8 && d->nmt != ORC_NMT_ST_STOPPED) {
        uint8_t r[8] = {0x60, f->data[1], f->data[2], f->data[3], 0, 0, 0, 0};
        if (d->sdo_count++ == d->abort_at) {
            r[0] = 0x80;
            r[4] = 0x30; r[5] = 0x00; r[6] = 0x09; r[7] = 0x06; /* 0x06090030 value range exceeded */
        } else if (f->data[1] == 0x60 && f->data[2] == 0x60) {
            d->mode = f->data[4];
        }
        j2_frame(d, ORC_ID_J2_SDO_TX, 8, r);
    } else if (f->id == ORC_ID_J2_RPDO1 && f->dlc == 6 && d->nmt == ORC_NMT_ST_OPERATIONAL) {
        d->cw_rx = (uint16_t)(f->data[0] | (f->data[1] << 8));
        d->tgt_rx = (int32_t)((uint32_t)f->data[2] | ((uint32_t)f->data[3] << 8) | ((uint32_t)f->data[4] << 16) |
                              ((uint32_t)f->data[5] << 24));
        d->rpdo_new = true;
    } else if (f->id == ORC_ID_CO_SYNC && d->nmt == ORC_NMT_ST_OPERATIONAL) {
        if (d->fault_now) {
            d->fault_now = false;
            d->sw = 0x0218;
            uint8_t e[8] = {0x10, 0x23, 0x01, 0, 0, 0, 0, 0}; /* 0x2310 continuous over current */
            j2_frame(d, ORC_ID_J2_EMCY, 8, e);
        } else if (d->rpdo_new) {
            d->sw = j2_402(d->sw, d->cw_rx, d->cw_prev);
            d->cw_prev = d->cw_rx;
            if (orc_ds402_state(d->sw) == ORC_DS_OPERATION_ENABLED && d->mode == 8) d->pos = d->tgt_rx;
            d->rpdo_new = false;
        }
        uint8_t t[8] = {(uint8_t)d->sw, (uint8_t)(d->sw >> 8), (uint8_t)d->pos, (uint8_t)(d->pos >> 8),
                        (uint8_t)(d->pos >> 16), (uint8_t)((uint32_t)d->pos >> 24),
                        (uint8_t)(orc_ds402_state(d->sw) == ORC_DS_FAULT ? 0x10 : 0),
                        (uint8_t)(orc_ds402_state(d->sw) == ORC_DS_FAULT ? 0x23 : 0)};
        j2_frame(d, ORC_ID_J2_TPDO1, 8, t);
    }
    if (now - d->last_hb >= ORC_CO_J2_HB_MS) {
        d->last_hb = now;
        j2_frame(d, ORC_ID_J2_HB, 1, &d->nmt);
    }
}

typedef struct {
    sim_t s;
    orc_gw_t g;
    uint8_t cnt_op, cnt_a, cnt_b;
    orc_tx_t tx[ORC_GW_TX_MAX];
    size_t ntx;
    bool op_via_sbc;   /* operator frames through the gateway every 20 ms */
    j2sim_t j2;        /* J2 CANopen drive on the arm bus */
    uint32_t j2_pos_reports;
    uint32_t t_arm_power, t_j2_enabled; /* first ms with DRV_EN on, first ms J2 is operation enabled after it */
} gwsim_t;

static void gw_put16(uint8_t *p, int16_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)((uint16_t)v >> 8); }

static void gw_send_op(gwsim_t *x)
{
    orc_frame_t f;
    memset(&f, 0, sizeof f);
    f.id = ORC_ID_SBC_OP_DRIVE;
    f.dlc = 8;
    f.data[0] = x->cnt_op++;
    f.data[1] = (uint8_t)((x->s.op.request & 0x0Fu) | (x->s.op.deadman ? 0x10u : 0u) | (x->s.op.tool_hold ? 0x20u : 0u));
    gw_put16(&f.data[2], x->s.op.v_mmps);
    gw_put16(&f.data[4], x->s.op.w_mradps);
    f.data[6] = x->s.op.age_ms;
    orc_e2e_seal(&f);
    CHECK(orc_gw_rx_sbc(&x->g, &x->s.c, &f, x->s.now));
}

static void gw_arm_frame(orc_frame_t *f, uint8_t half, uint8_t counter, const int16_t t[6])
{
    memset(f, 0, sizeof *f);
    f->id = half ? ORC_ID_SBC_OP_ARM_B : ORC_ID_SBC_OP_ARM_A;
    f->dlc = 8;
    f->data[0] = counter;
    for (int i = 0; i < 3; i++) gw_put16(&f->data[1 + 2 * i], t[3 * half + i]);
    orc_e2e_seal(f);
}

static void gw_send_arm(gwsim_t *x, const int16_t t[6])
{
    orc_frame_t f;
    gw_arm_frame(&f, 0, x->cnt_a++, t);
    CHECK(orc_gw_rx_sbc(&x->g, &x->s.c, &f, x->s.now));
    gw_arm_frame(&f, 1, x->cnt_b++, t);
    CHECK(orc_gw_rx_sbc(&x->g, &x->s.c, &f, x->s.now));
}

/* one ms: frames delivered before the call carry the previous ms as receive time */
static void gw_tick(gwsim_t *x)
{
    if (x->op_via_sbc && x->s.now % ORC_OP_FRAME_PERIOD_MS == 0u) {
        gw_send_op(x);
    }
    /* J2 replies of the last ms -> gateway, as main.c handle_arm does */
    for (int i = 0; i < x->j2.nout; i++) {
        int32_t cdeg;
        if (orc_gw_rx_arm(&x->g, &x->j2.out[i], x->s.now, &cdeg) == ORC_GW_RX_J2_POS) {
            x->s.feed[ORC_SRC_MKS1] = false; /* from now on joint source 1 = J2 TPDO1 only */
            x->s.in.joint_pos_cdeg[1] = (int16_t)cdeg;
            orc_rx(&x->s.c, ORC_SRC_MKS1, x->s.now);
            x->j2_pos_reports++;
        }
    }
    x->j2.nout = 0;
    x->s.in.driver_fault_mask = (uint8_t)((x->s.in.driver_fault_mask & ~0x02u) | (orc_gw_j2_fault(&x->g) ? 0x02u : 0u));
    sim_tick(&x->s);
    x->ntx = orc_gw_schedule(&x->g, &x->s.c, x->s.o, &x->s.in, x->s.now, NULL, x->tx);
    for (size_t i = 0; i < x->ntx; i++) {
        if (x->tx[i].bus == ORC_BUS_ARM) j2_rx(&x->j2, &x->tx[i].f, x->s.now);
    }
    if (!x->t_arm_power && x->s.o->arm_power_enable) x->t_arm_power = x->s.now;
    if (x->t_arm_power && !x->t_j2_enabled && orc_ds402_state(x->j2.sw) == ORC_DS_OPERATION_ENABLED)
        x->t_j2_enabled = x->s.now;
}

static const orc_frame_t *gw_find(const gwsim_t *x, orc_bus_t bus, uint32_t id)
{
    for (size_t i = 0; i < x->ntx; i++) {
        if (x->tx[i].bus == bus && x->tx[i].f.id == id) return &x->tx[i].f;
    }
    return NULL;
}

static int32_t rpdo_target(const orc_frame_t *f)
{
    return (int32_t)((uint32_t)f->data[2] | ((uint32_t)f->data[3] << 8) | ((uint32_t)f->data[4] << 16) |
                     ((uint32_t)f->data[5] << 24));
}

static uint16_t rpdo_cw(const orc_frame_t *f) { return (uint16_t)(f->data[0] | (f->data[1] << 8)); }

static int32_t f5_counts(const orc_frame_t *f)
{
    int32_t a = (f->data[4] << 16) | (f->data[5] << 8) | f->data[6];
    return (a & 0x800000) ? a - 0x1000000 : a;
}

static int32_t vesc_erpm(const orc_frame_t *f)
{
    return (int32_t)(((uint32_t)f->data[0] << 24) | ((uint32_t)f->data[1] << 16) | ((uint32_t)f->data[2] << 8) |
                     f->data[3]);
}

static void gw_init(gwsim_t *x)
{
    memset(x, 0, sizeof *x);
    sim_init(&x->s);
    orc_gw_init(&x->g);
    j2_init(&x->j2, orc_gw_joint_counts(&x->g.cfg, 1, x->s.in.joint_pos_cdeg[1]));
}

static void gw_to_arm(gwsim_t *x)
{
    gw_init(x);
    to_arm(&x->s);          /* requests through the sim's operator path */
    x->s.op_feed = false;   /* from here on the operator arrives as SBC_OP_DRIVE frames */
    x->op_via_sbc = true;
    /* J2: NMT reset, boot-up, 23 SDO writes at one per 10 ms, NMT start, CiA 402 enable */
    for (int i = 0; i < 400; i++) gw_tick(x);
}

static bool j2_settled(gwsim_t *x, int32_t counts, int ms)
{
    for (int i = 0; i < ms; i++) {
        gw_tick(x);
        if (x->g.j2.sp == counts && x->g.j2.sp_v == 0 && x->j2.pos == counts) return true;
    }
    return false;
}

/* sim_request through gateway ticks (the J2 drive keeps answering SYNC) */
static void gw_request(gwsim_t *x, orc_request_t req)
{
    x->s.op.request = ORC_REQ_NONE;
    for (uint32_t i = 0; i < ORC_OP_FRAME_PERIOD_MS + 1u; i++) gw_tick(x);
    x->s.op.request = (uint8_t)req;
    for (uint32_t i = 0; i < ORC_OP_FRAME_PERIOD_MS + 1u; i++) gw_tick(x);
    x->s.op.request = ORC_REQ_NONE;
    for (uint32_t i = 0; i < ORC_OP_FRAME_PERIOD_MS + 5u; i++) gw_tick(x);
}

static void test_gateway_arm_forwarding(void)
{
    gwsim_t x;
    gw_to_arm(&x);
    CHECK_EQ(x.s.o->state, ORC_ST_ARM);
    x.g.cfg.joint_sign[2] = -1; /* J3 mirrored motor: ROS + must become motor - */
    const int16_t t[6] = {1000, 7500, -10000, 500, 4000, -900};
    gw_send_arm(&x, t);
    CHECK_EQ(x.g.arm_forwarded, 1);
    int seen = 0;
    for (int ms = 0; ms < 10; ms++) {
        gw_tick(&x);
        uint32_t slot = x.s.now % 10u;
        if (slot < 6u && slot != ORC_MKS_J2) {
            const orc_frame_t *f = gw_find(&x, ORC_BUS_ARM, ORC_ID_MKS_BASE + 1u + slot);
            CHECK(f != NULL && f->data[0] == 0xF5);
            if (f) {
                CHECK_EQ(f5_counts(f), orc_gw_joint_counts(&x.g.cfg, (uint8_t)slot, t[slot]));
                CHECK_EQ((f->data[1] << 8) | f->data[2], x.g.cfg.joint_speed_rpm[slot]);
                seen++;
            }
        } else if (slot == ORC_MKS_J2) {
            /* J2: CANopen RPDO1, operation enabled, set-point moving toward the target */
            CHECK(gw_find(&x, ORC_BUS_ARM, ORC_ID_MKS_BASE + 2u) == NULL);
            const orc_frame_t *f = gw_find(&x, ORC_BUS_ARM, ORC_ID_J2_RPDO1);
            CHECK(f != NULL && f->dlc == 6);
            if (f) {
                CHECK_EQ(rpdo_cw(f), ORC_CW_ENABLE_OP);
                CHECK(rpdo_target(f) > orc_gw_joint_counts(&x.g.cfg, 1, 6000));
                seen++;
            }
        }
    }
    CHECK_EQ(seen, 6);
    CHECK(j2_settled(&x, orc_gw_joint_counts(&x.g.cfg, 1, t[1]), 2000)); /* J2 reaches 75 deg exactly */
    CHECK_EQ(x.s.in.joint_pos_cdeg[1], 7500);                            /* TPDO1 -> joint angle */
    CHECK(orc_gw_joint_counts(&x.g.cfg, 2, -10000) > 0); /* J3 -100 deg -> motor counts + */
    /* SF-07: outside motion_check.LIMITS -> whole command rejected, drivers keep the last target */
    const int16_t bad[6] = {1000, 9500, -10000, 500, 4000, -900};
    gw_send_arm(&x, bad);
    CHECK_EQ(x.g.arm_rejected, 1);
    for (int ms = 0; ms < 10; ms++) {
        gw_tick(&x);
        const orc_frame_t *f = gw_find(&x, ORC_BUS_ARM, ORC_ID_J2_RPDO1);
        if (f) CHECK_EQ(rpdo_target(f), orc_gw_joint_counts(&x.g.cfg, 1, 7500));
        const orc_frame_t *d = gw_find(&x, ORC_BUS_SBC, ORC_ID_MCU_DRIVER);
        if (d) CHECK_EQ(d->data[6], (uint8_t)x.s.c.arm_cmd_rejects); /* reported to the SBC */
    }
    /* corrupted CRC, or B without A: ignored */
    orc_frame_t f;
    const int16_t t2[6] = {2000, 7500, -10000, 500, 4000, -900};
    gw_arm_frame(&f, 0, x.cnt_a++, t2);
    f.data[2] ^= 0x01;
    orc_gw_rx_sbc(&x.g, &x.s.c, &f, x.s.now);
    gw_arm_frame(&f, 1, x.cnt_b++, t2);
    orc_gw_rx_sbc(&x.g, &x.s.c, &f, x.s.now);
    CHECK_EQ(x.g.arm_forwarded, 1);
    CHECK_EQ(x.s.c.arm_cmd.target_cdeg[0], 1000);
    /* operator STOP through the SBC frame: CAT1 ramp, then HOLD (F6) or OFF, never F5 again */
    x.s.op.request = ORC_REQ_NONE;
    for (int ms = 0; ms < 25; ms++) gw_tick(&x);
    x.s.op.request = ORC_REQ_STOP;
    for (int ms = 0; ms < 25; ms++) gw_tick(&x);
    CHECK_EQ(x.s.o->state, ORC_ST_SAFE_STOP_CAT1);
    for (int ms = 0; ms < 300; ms++) gw_tick(&x);
    int32_t held = x.g.j2.sp;
    for (int ms = 0; ms < 10; ms++) {
        gw_tick(&x);
        const orc_frame_t *m = gw_find(&x, ORC_BUS_ARM, ORC_ID_MKS_BASE + 1u + (x.s.now % 10u));
        CHECK(m == NULL || m->data[0] == 0xF6);
        const orc_frame_t *r = gw_find(&x, ORC_BUS_ARM, ORC_ID_J2_RPDO1);
        if (r) CHECK_EQ(rpdo_target(r), held); /* J2 set-point frozen (HOLD) or power stage off (OFF) */
    }
}

static void test_gateway_drive_forwarding(void)
{
    gwsim_t x;
    gw_init(&x);
    to_drive(&x.s);
    x.s.op_feed = false;
    x.op_via_sbc = true;
    for (int i = 0; i < 1200; i++) gw_tick(&x); /* v 500 mm/s, slewed */
    CHECK_EQ(x.s.o->state, ORC_ST_DRIVE);
    int checked = 0;
    for (int ms = 0; ms < 10; ms++) {
        gw_tick(&x);
        uint32_t slot = x.s.now % 10u;
        if (slot >= 6u) continue;
        const orc_frame_t *f = gw_find(&x, ORC_BUS_CHASSIS, (3u << 8) | (ORC_VESC_ID0 + slot));
        CHECK(f != NULL && f->ext);
        if (f) {
            int32_t e = vesc_erpm(f);
            CHECK(slot < 3u ? e > 4000 : e < -4000); /* forward: left motors +, right motors - */
            checked++;
        }
    }
    CHECK_EQ(checked, 6);
    /* feedback to the SBC uses the ROS sign again (+ on both sides) */
    for (uint8_t i = 0; i < 6u; i++) x.s.in.wheel_erpm[i] = orc_gw_wheel_motor_erpm(&x.g.cfg, i, 4889);
    x.s.stuck_erpm = 0;
    int fb = 0;
    for (int ms = 0; ms < 10; ms++) {
        x.ntx = orc_gw_schedule(&x.g, &x.s.c, x.s.o, &x.s.in, x.s.now + 1u + (uint32_t)ms, NULL, x.tx);
        const orc_frame_t *w = gw_find(&x, ORC_BUS_SBC, ORC_ID_MCU_WHEEL_B);
        if (w) {
            CHECK_EQ((int16_t)(w->data[1] | (w->data[2] << 8)), 4000); /* FR 4 rad/s = 0.5 m/s */
            fb++;
        }
    }
    CHECK_EQ(fb, 1);
    /* deadman released through the SBC frame: wheels slew to 0, SET_RPM 0, state stays DRIVE */
    x.s.op.deadman = false;
    for (int i = 0; i < 700; i++) gw_tick(&x);
    for (int ms = 0; ms < 10; ms++) {
        gw_tick(&x);
        const orc_frame_t *f = gw_find(&x, ORC_BUS_CHASSIS, (3u << 8) | (ORC_VESC_ID0 + 4u));
        if (f) CHECK_EQ(vesc_erpm(f), 0);
    }
    CHECK_EQ(x.s.o->state, ORC_ST_DRIVE);
    /* SBC frames stop: operator link loss -> VESC brake frames within G11 */
    x.op_via_sbc = false;
    uint32_t t0 = x.s.now;
    uint32_t t_brake = 0;
    for (int ms = 0; ms < 200 && !t_brake; ms++) {
        gw_tick(&x);
        if (gw_find(&x, ORC_BUS_CHASSIS, (2u << 8) | (ORC_VESC_ID0 + (x.s.now % 10u)))) t_brake = x.s.now;
    }
    CHECK(t_brake != 0);
    timing("GW_sbc_frames_stop_to_vesc_brake_frame", t_brake - t0, ORC_REQ_LINK_LOSS_TO_BRAKE_MS);
}

/* SBC -> MCU -> driver: latency the gateway adds, worst over arrival phase and joint */
static void test_gateway_latency(void)
{
    uint32_t worst_arm = 0, worst_drive = 0, worst_fb = 0;
    for (uint32_t phase = 0; phase < 10u; phase++) {
        gwsim_t x;
        gw_to_arm(&x);
        CHECK(j2_settled(&x, orc_gw_joint_counts(&x.g.cfg, 1, 7000), 2000)); /* to_arm target J2 70 deg */
        while (x.s.now % 10u != phase) gw_tick(&x);
        const int16_t t[6] = {1500, 8000, -11000, 300, 5000, 200};
        gw_send_arm(&x, t);
        uint32_t t_rx = x.s.now;
        bool done[6] = {false, false, false, false, false, false};
        for (int ms = 0; ms < 30; ms++) {
            gw_tick(&x);
            for (uint8_t j = 0; j < 6u; j++) {
                if (j == ORC_MKS_J2) {
                    /* CSP: the first RPDO1 whose set-point heads to the new target (80 > 70 deg) */
                    const orc_frame_t *r = gw_find(&x, ORC_BUS_ARM, ORC_ID_J2_RPDO1);
                    if (!done[j] && r && rpdo_cw(r) == ORC_CW_ENABLE_OP &&
                        rpdo_target(r) > orc_gw_joint_counts(&x.g.cfg, 1, 7000)) {
                        done[j] = true;
                        if (x.s.now - t_rx > worst_arm) worst_arm = x.s.now - t_rx;
                    }
                    continue;
                }
                const orc_frame_t *f = gw_find(&x, ORC_BUS_ARM, ORC_ID_MKS_BASE + 1u + j);
                if (!done[j] && f && f->data[0] == 0xF5 && f5_counts(f) == orc_gw_joint_counts(&x.g.cfg, j, t[j])) {
                    done[j] = true;
                    if (x.s.now - t_rx > worst_arm) worst_arm = x.s.now - t_rx;
                }
            }
        }
        for (int j = 0; j < 6; j++) CHECK(done[j]);
        /* feedback: a new joint position reaches the next MCU_JOINT frame */
        x.s.in.joint_pos_cdeg[4] = 5123;
        uint32_t t_in = x.s.now;
        bool fb = false;
        for (int ms = 0; ms < 20 && !fb; ms++) {
            gw_tick(&x);
            const orc_frame_t *f = gw_find(&x, ORC_BUS_SBC, ORC_ID_MCU_JOINT_B);
            if (f && (int16_t)(f->data[3] | (f->data[4] << 8)) == 5123) {
                fb = true;
                if (x.s.now - t_in > worst_fb) worst_fb = x.s.now - t_in;
            }
        }
        CHECK(fb);
        /* drive */
        gwsim_t d;
        gw_init(&d);
        to_drive(&d.s);
        d.s.op_feed = false;
        d.op_via_sbc = true;
        d.s.op.v_mmps = 0;
        for (int i = 0; i < 800; i++) gw_tick(&d);
        while (d.s.now % 10u != phase) gw_tick(&d);
        d.s.op.v_mmps = 800;
        gw_send_op(&d);
        uint32_t t_op = d.s.now;
        bool ok = false;
        for (int ms = 0; ms < 30 && !ok; ms++) {
            gw_tick(&d);
            const orc_frame_t *f = gw_find(&d, ORC_BUS_CHASSIS, (3u << 8) | (ORC_VESC_ID0 + (d.s.now % 10u)));
            if (f && vesc_erpm(f) != 0) {
                ok = true;
                if (d.s.now - t_op > worst_drive) worst_drive = d.s.now - t_op;
            }
        }
        CHECK(ok);
    }
    printf("GATEWAY worst: SBC arm cmd -> MKS frame %u ms, SBC drive cmd -> VESC frame %u ms, "
           "driver feedback -> MCU_JOINT %u ms\n", (unsigned)worst_arm, (unsigned)worst_drive, (unsigned)worst_fb);
    /* budget: one 100 Hz period plus one 1 ms tick [FW] */
    timing("GW_sbc_arm_cmd_to_mks_frame", worst_arm, ORC_CMD_PERIOD_MS + ORC_TICK_MS);
    timing("GW_sbc_drive_cmd_to_vesc_frame", worst_drive, ORC_CMD_PERIOD_MS + ORC_TICK_MS);
    timing("GW_driver_feedback_to_sbc_frame", worst_fb, ORC_FB_PERIOD_MS + ORC_TICK_MS);
}

static void test_gateway_driver_status(void)
{
    gwsim_t x;
    gw_to_arm(&x);
    x.s.in.vesc_temp_fet_dc[4] = 812;
    x.s.in.driver_fault_mask = 0x04u;
    orc_drv_status_t d;
    orc_gw_driver_status(&x.s.c, &x.s.in, x.s.now, &d);
    CHECK_EQ(d.joint_stale, 0);
    CHECK_EQ(d.wheel_stale, 0);
    CHECK_EQ(d.hot_wheel, 5);
    CHECK_EQ(d.temp_fet_max_c, 81);
    CHECK_EQ(d.joint_fault, 0x04);
    CHECK_EQ(d.wheel_fault, 0);
    x.s.in.driver_fault_mask = 0x40u;
    orc_gw_driver_status(&x.s.c, &x.s.in, x.s.now, &d);
    CHECK_EQ(d.wheel_fault, 0x3F);
    /* J4 driver silent: stale bit after ORC_TO_MKS_MS (same judgement as the core's G3 timeout) */
    orc_ctx_t c = x.s.c;
    uint32_t last = c.rx[ORC_SRC_MKS3].last_ms;
    orc_gw_driver_status(&c, &x.s.in, last + ORC_TO_MKS_MS - 1u, &d);
    CHECK_EQ(d.joint_stale & 0x08, 0);
    orc_gw_driver_status(&c, &x.s.in, last + ORC_TO_MKS_MS, &d);
    CHECK_EQ(d.joint_stale & 0x08, 0x08);
    /* every SBC feedback frame is E2E sealed with its own rolling counter */
    orc_e2e_t st[5];
    memset(st, 0, sizeof st);
    int frames = 0;
    for (int ms = 0; ms < 40; ms++) {
        gw_tick(&x);
        for (size_t i = 0; i < x.ntx; i++) {
            uint32_t id = x.tx[i].f.id;
            if (x.tx[i].bus == ORC_BUS_SBC && id >= ORC_ID_MCU_JOINT_A && id <= ORC_ID_MCU_DRIVER) {
                CHECK(orc_e2e_accept(&st[id - ORC_ID_MCU_JOINT_A], &x.tx[i].f));
                frames++;
            }
        }
    }
    CHECK_EQ(frames, 20); /* 5 frames x 100 Hz x 40 ms */
}

/* J2 DMA882-CAN over CANopen: boot, SDO setup, NMT, CiA 402 enable, CSP set-point, SYNC, heartbeat, faults */
static void test_gateway_j2_canopen(void)
{
    gwsim_t x;
    gw_init(&x);
    sim_to_ready(&x.s);
    /* 1. boot: NMT reset communication, then the SDO table in order, then NMT start */
    int sdo = 0, nmt_reset = 0, nmt_start = 0, arm_per_ms_max = 0;
    bool mode_csp = false, hb_consumer = false;
    uint32_t t_start = 0, t_boot0 = x.s.now;
    for (int ms = 0; ms < 600; ms++) {
        gw_tick(&x);
        int arm = 0;
        for (size_t i = 0; i < x.ntx; i++) {
            const orc_frame_t *f = &x.tx[i].f;
            if (x.tx[i].bus != ORC_BUS_ARM) continue;
            arm++;
            if (f->id == ORC_ID_CO_NMT && f->data[0] == ORC_NMT_RESET_COMM) nmt_reset++;
            if (f->id == ORC_ID_CO_NMT && f->data[0] == ORC_NMT_START) {
                nmt_start++;
                t_start = x.s.now;
            }
            if (f->id == ORC_ID_J2_SDO_RX) {
                sdo++;
                uint16_t idx = (uint16_t)(f->data[1] | (f->data[2] << 8));
                if (idx == 0x6060 && f->data[4] == 8) mode_csp = true;
                if (idx == 0x1016 && f->data[3] == 1 && f->data[6] == ORC_CO_MASTER_NODE &&
                    (f->data[4] | (f->data[5] << 8)) == ORC_CO_J2_HB_CONSUMER_MS) hb_consumer = true;
            }
        }
        if (arm > arm_per_ms_max) arm_per_ms_max = arm;
    }
    CHECK_EQ(nmt_reset, 1);
    CHECK_EQ(sdo, (int)orc_gw_j2_setup_len());
    CHECK(mode_csp && hb_consumer);
    CHECK_EQ(nmt_start, 1);
    CHECK_EQ(x.g.j2.phase, ORC_CO_RUN);
    CHECK_EQ(x.j2.nmt, ORC_NMT_ST_OPERATIONAL);
    CHECK(t_start > t_boot0 && t_start - t_boot0 < 400); /* reset + 23 SDO at 10 ms + start */
    CHECK_EQ(arm_per_ms_max, 1); /* one arm frame per ms: FDCAN TX buffers never overflow */
    CHECK(x.j2_pos_reports > 10); /* TPDO1 on every SYNC */
    CHECK_EQ(orc_gw_j2_fault(&x.g), 0);

    /* 2. schedule: SYNC every 10 ms in slot 9, MCU heartbeat every 20 ms in slot 8, RPDO1 in slot 1 */
    int sync = 0, hb = 0, rpdo = 0;
    for (int ms = 0; ms < 100; ms++) {
        gw_tick(&x);
        if (gw_find(&x, ORC_BUS_ARM, ORC_ID_CO_SYNC)) {
            sync++;
            CHECK_EQ(x.s.now % 10u, 9);
        }
        const orc_frame_t *h = gw_find(&x, ORC_BUS_ARM, ORC_ID_MCU_CO_HB);
        if (h) {
            hb++;
            CHECK(x.s.now % 10u == 8u && h->data[0] == ORC_NMT_ST_OPERATIONAL);
        }
        if (gw_find(&x, ORC_BUS_ARM, ORC_ID_J2_RPDO1)) {
            rpdo++;
            CHECK_EQ(x.s.now % 10u, ORC_MKS_J2);
        }
    }
    CHECK_EQ(sync, 10);
    CHECK_EQ(hb, 5);
    CHECK_EQ(rpdo, 10);
    CHECK_EQ(x.g.j2.controlword, ORC_CW_SHUTDOWN); /* READY: arm unpowered, power stage off */

    /* 3. ARM: CiA 402 enable inside the brake release delay, then CSP set-point within speed / accel limits */
    gw_request(&x, ORC_REQ_ARM); /* through gw ticks: J2 keeps reporting (joint source 1) */
    x.s.arm_motion = true;
    for (int ms = 0; ms < 300 && !x.t_j2_enabled; ms++) gw_tick(&x);
    uint32_t t_on = x.t_arm_power, t_en = x.t_j2_enabled;
    CHECK(t_on && t_en && t_en > t_on);
    timing("J2_canopen_enable_after_arm_power", t_en - t_on, ORC_CO_ENABLE_TIMEOUT_MS);
    CHECK(t_en - t_on < ORC_ARM_BRAKE_RELEASE_DELAY_MS);
    orc_arm_cmd_t cmd = {{18000, 9000, -12000, 0, 6000, 0}};
    CHECK(orc_rx_arm_cmd(&x.s.c, &cmd, x.s.now));
    const int32_t vmax = 1125 * 10000 / 6000; /* 1875 counts per 10 ms at the J2 spec speed */
    int32_t prev = x.g.j2.sp, prev_v = 0, vpeak = 0;
    bool limits_ok = true;
    for (int ms = 0; ms < 3000; ms++) {
        gw_tick(&x);
        const orc_frame_t *r = gw_find(&x, ORC_BUS_ARM, ORC_ID_J2_RPDO1);
        if (!r) continue;
        int32_t v = rpdo_target(r) - prev;
        if (v > vmax || v < -vmax || v - prev_v > ORC_CO_J2_ACC_COUNTS || prev_v - v > ORC_CO_J2_ACC_COUNTS)
            limits_ok = false;
        if (v > vpeak) vpeak = v;
        prev = rpdo_target(r);
        prev_v = v;
    }
    CHECK(limits_ok);
    CHECK_EQ(vpeak, vmax);
    CHECK_EQ(prev, orc_gw_joint_counts(&x.g.cfg, 1, 9000)); /* lands exactly on 90 deg */
    CHECK_EQ(x.s.in.joint_pos_cdeg[1], 9000);
    CHECK_EQ(x.s.o->state, ORC_ST_ARM);

    /* 4. drive fault (EMCY + statusword fault) -> driver fault bit 1 -> core stop inside SF-12 */
    x.j2.fault_now = true;
    uint32_t t0 = x.s.now;
    uint32_t t = UINT32_MAX;
    for (int ms = 0; ms < 200 && t == UINT32_MAX; ms++) {
        gw_tick(&x);
        if (p_safe_stop(&x.s) || p_fault(&x.s)) t = x.s.now;
    }
    CHECK(t != UINT32_MAX);
    CHECK(orc_gw_j2_fault(&x.g) & (ORC_J2F_DRIVE | ORC_J2F_EMCY));
    CHECK_EQ(x.s.o->cause, ORC_C_DRIVER_FAULT);
    timing("SF-12_j2_canopen_fault_to_stop", t - t0, ORC_REQ_SF12_RESPONSE_MS);
    /* arm unpowered later: fault reset edge (0x80) is sent, fault bits clear */
    bool reset_sent = false;
    for (int ms = 0; ms < 2000; ms++) {
        gw_tick(&x);
        const orc_frame_t *r = gw_find(&x, ORC_BUS_ARM, ORC_ID_J2_RPDO1);
        if (r && rpdo_cw(r) == ORC_CW_FAULT_RESET) reset_sent = true;
    }
    CHECK(reset_sent);
    CHECK(orc_ds402_state(x.j2.sw) != ORC_DS_FAULT);
    CHECK_EQ(orc_gw_j2_fault(&x.g), 0);

    /* 5. J2 silent while the arm works (power / cable) -> joint source 1 stale -> CAT0 inside G3 */
    gwsim_t y;
    gw_to_arm(&y);
    CHECK_EQ(y.s.o->state, ORC_ST_ARM);
    CHECK(!y.s.feed[ORC_SRC_MKS1]);
    y.j2.powered = false;
    y.j2.nout = 0;
    t0 = y.s.now;
    t = UINT32_MAX;
    for (int ms = 0; ms < 300 && t == UINT32_MAX; ms++) {
        gw_tick(&y);
        if (p_safe_stop(&y.s)) t = y.s.now;
    }
    CHECK_EQ(y.s.o->state, ORC_ST_SAFE_STOP_CAT0);
    CHECK_EQ(y.s.o->cause, ORC_C_MKS_TIMEOUT);
    CHECK_EQ(y.s.o->cause_detail, 1);
    timing("SF-03_j2_tpdo_loss_to_safe_stop", t - t0, ORC_REQ_COMM_LOSS_TO_SAFESTOP_MS);
    /* power back: boot-up heartbeat -> the gateway runs the whole setup again */
    y.j2.powered = true;
    j2_boot(&y.j2);
    uint32_t boots = y.g.j2.boots;
    for (int ms = 0; ms < 600; ms++) gw_tick(&y);
    CHECK_EQ(y.g.j2.boots, boots + 1u);
    CHECK_EQ(y.g.j2.phase, ORC_CO_RUN);
    CHECK_EQ(y.j2.mode, 8);

    /* 6. SDO abort during setup -> setup fault (not silently running unconfigured) */
    gwsim_t z;
    gw_init(&z);
    z.j2.abort_at = 5; /* 0x6060 */
    sim_to_ready(&z.s);
    for (int ms = 0; ms < 400; ms++) gw_tick(&z);
    CHECK_EQ(z.g.j2.phase, ORC_CO_SETUP_FAILED);
    CHECK_EQ(z.g.j2.sdo_abort, 0x06090030u);
    CHECK(orc_gw_j2_fault(&z.g) & ORC_J2F_SETUP);
    CHECK(gw_find(&z, ORC_BUS_ARM, ORC_ID_J2_RPDO1) == NULL);

    /* 7. no SDO reply at all -> retries, then setup fault */
    gwsim_t w;
    gw_init(&w);
    sim_to_ready(&w.s);
    for (int ms = 0; ms < 30; ms++) gw_tick(&w); /* boot-up seen */
    w.j2.powered = false;
    for (int ms = 0; ms < 600; ms++) gw_tick(&w);
    CHECK_EQ(w.g.j2.phase, ORC_CO_SETUP_FAILED);
}

#endif /* !ORC_PHASE1 */

#if ORC_PHASE1
/* ===================================================================================== */
/* Phase 1 build (ORC_PHASE=1): side weeder, no arm. docs/safety-functions.md SF-15, docs/weeder-design.md.      */
/* ===================================================================================== */
static bool p1_safe_stop(const sim_t *s)
{
    return s->o->state == ORC_ST_SAFE_STOP_CAT0 || s->o->state == ORC_ST_SAFE_STOP_CAT1;
}
static bool p1_fault(const sim_t *s) { return s->o->state == ORC_ST_FAULT; }
static bool p1_wheel_braking(const sim_t *s) { return s->o->vesc_brake && !s->o->wheel_brake_release; }
static bool p1_head_brake(const sim_t *s) { return s->o->head_brake; }
static bool p1_head_still(const sim_t *s) { return s->head_rpm < 1.0; }
static bool p1_slide_hold_head_brake(const sim_t *s) { return !s->o->slide_enable && s->o->head_brake; }
static bool p1_head_running(const sim_t *s) { return s->head_rpm > 3900.0; }

static void p1_to_patrol(sim_t *s)
{
    sim_to_ready(s);
    sim_request(s, ORC_REQ_DRIVE);
    s->op.deadman = true;
    s->op.v_mmps = 500;
    sim_run(s, 600);
}

static void p1_weed_cmd(sim_t *s, int16_t target_mm, uint16_t rpm)
{
    orc_weed_cmd_t cmd = {target_mm, rpm};
    CHECK(orc_rx_weed_cmd(&s->c, &cmd, s->now));
}

/* WEED with the head running on the row line, robot standing */
static void p1_to_weed(sim_t *s)
{
    sim_to_ready(s);
    p1_weed_cmd(s, 900, 0);
    sim_request(s, ORC_REQ_WEED);
    s->op.tool_hold = true;
    sim_run(s, ORC_HEAD_BOOT_MS + 1800u);
}

static int32_t p1_wheel_mmps(const sim_t *s)
{
    /* inverse of the core erpm conversion, core convention (+ = forward) */
    double erpm = s->in.wheel_erpm[0];
    return (int32_t)lround(erpm * 2.0 * 3.14159265358979 * ORC_WHEEL_RADIUS_MM /
                           (60.0 * ORC_DRIVE_RATIO * ORC_MOTOR_POLE_PAIRS));
}

static void test_p1_transition_table(void)
{
    /* phase 1 adds WEED (8): READY <-> WEED, WEED -> stops / FAULT. ARM and TOOL edges stay in the table
     * (shared code) but the guards reject ARM and TOOL requests. */
    static const uint8_t exp[ORC_ST_COUNT][ORC_ST_COUNT] = {
        /*            INOP RDY DRV ARM TOOL SS0 SS1 FLT WEED */
        /* INOP */ {0, 1, 0, 0, 0, 0, 0, 1, 0},
        /* RDY  */ {1, 0, 1, 1, 0, 1, 1, 1, 1},
        /* DRV  */ {0, 1, 0, 0, 0, 1, 1, 1, 0},
        /* ARM  */ {0, 1, 0, 0, 1, 1, 1, 1, 0},
        /* TOOL */ {0, 0, 0, 1, 0, 1, 1, 1, 0},
        /* SS0  */ {0, 1, 0, 0, 0, 0, 0, 1, 0},
        /* SS1  */ {0, 1, 0, 0, 0, 1, 0, 1, 0},
        /* FLT  */ {1, 0, 0, 0, 0, 0, 0, 0, 0},
        /* WEED */ {0, 1, 0, 0, 0, 1, 1, 1, 0},
    };
    for (int a = 0; a < ORC_ST_COUNT; a++) {
        for (int b = 0; b < ORC_ST_COUNT; b++) {
            CHECK_EQ(orc_transition_allowed((orc_state_t)a, (orc_state_t)b), exp[a][b]);
        }
    }
    CHECK(!orc_transition_allowed(ORC_ST_INOPERABLE, ORC_ST_WEED));
    CHECK(!orc_transition_allowed(ORC_ST_SAFE_STOP_CAT1, ORC_ST_WEED));
    CHECK(!orc_transition_allowed(ORC_ST_DRIVE, ORC_ST_WEED)); /* patrol -> weed only through READY */
}

static void test_p1_no_arm(void)
{
    sim_t s;
    sim_init(&s);
    /* no arm nodes: MKS / J2 / tool node never report, the arm is never "trusted" or "stowed" */
    for (int j = 0; j < 6; j++) s.feed[ORC_SRC_MKS0 + j] = false;
    s.feed[ORC_SRC_TOOL] = false;
    s.in.position_trust_ok = false;
    s.in.arm_stowed = false;
    for (int j = 0; j < 6; j++) s.in.joint_moving[j] = true;
    sim_to_ready(&s);
    CHECK_EQ(s.o->state, ORC_ST_READY);
    sim_request(&s, ORC_REQ_ARM);
    CHECK_EQ(s.o->state, ORC_ST_READY); /* guard 9: not in this build */
    orc_log_entry_t e;
    CHECK(orc_log_get(&s.log.events, (uint16_t)(s.log.events.count - 1u), &e));
    CHECK_EQ(e.kind, ORC_LOG_REJECT);
    CHECK_EQ(e.detail, (ORC_REQ_ARM << 4) | 9);
    sim_request(&s, ORC_REQ_TOOL);
    CHECK_EQ(s.o->state, ORC_ST_READY);
    /* 24V_A sense reads "not present" for ever: no ARM_RAIL_COLLAPSE, arm DC-DC leg never on */
    CHECK(!s.in.arm_rail_ok);
    sim_run(&s, 5000);
    CHECK_EQ(s.o->state, ORC_ST_READY);
    CHECK(!s.o->arm_dcdc_enable && !s.o->arm_power_enable && !s.o->arm_brake_release);
    CHECK(!(s.o->status2_flags & ORC_SF2_ARM_DCDC_EN));
    /* patrol and its stop still work without any arm source */
    sim_request(&s, ORC_REQ_DRIVE);
    s.op.deadman = true;
    s.op.v_mmps = 500;
    sim_run(&s, 3000);
    CHECK_EQ(s.o->state, ORC_ST_DRIVE);
    CHECK(s.o->wheel_erpm_cmd[0] > 0);
    s.op_feed = false;
    sim_run(&s, 4000); /* CAT1 without arm sources must not escalate to CAT0 (MKS) nor time out */
    CHECK_EQ(s.o->state, ORC_ST_SAFE_STOP_CAT1);
    CHECK_EQ(s.o->cause, ORC_C_OP_LINK_LOSS);
    CHECK(s.o->stop_complete);
    CHECK(!s.o->arm_dcdc_enable);
}

static void test_p1_patrol_needs_stowed_weeder(void)
{
    sim_t s;
    sim_init(&s);
    s.slide_mm = 700.0; /* slide left out */
    sim_to_ready(&s);
    sim_request(&s, ORC_REQ_DRIVE);
    CHECK_EQ(s.o->state, ORC_ST_READY); /* S9 / SF-08 phase 1: not on the stow switch */
    s.slide_mm = ORC_SLIDE_STOW_MM;
    sim_run(&s, 30);
    sim_request(&s, ORC_REQ_DRIVE);
    CHECK_EQ(s.o->state, ORC_ST_DRIVE);
    CHECK_EQ(s.o->weeder_mode, ORC_WM_PATROL);
    s.op.deadman = true;
    s.op.v_mmps = 1500; /* patrol keeps the 1 m/s limit */
    sim_run(&s, 2000);
    CHECK_EQ(p1_wheel_mmps(&s), ORC_MAX_SPEED_MMPS);
    CHECK(!s.o->tool_enable && !s.o->slide_enable && s.o->head_brake);
    /* slide pushed off the switch while patrolling -> drive command 0 */
    s.slide_mm = 470.0;
    uint32_t t0 = s.now;
    uint32_t t = sim_until(&s, p1_wheel_braking, 500);
    CHECK_EQ(s.o->cause, ORC_C_ARM_NOT_STOWED);
    timing("P1_SF-08_slide_off_stow_to_drive_cmd_zero", t - t0, ORC_REQ_SF08_RESPONSE_MS);
}

static void test_p1_weed_entry_homing_and_track(void)
{
    sim_t s;
    sim_init(&s);
    s.slide_mm = 700.0; /* position unknown after power-up: drive must home */
    sim_to_ready(&s);
    p1_weed_cmd(&s, 900, 0);
    sim_request(&s, ORC_REQ_WEED);
    CHECK_EQ(s.o->state, ORC_ST_WEED);
    CHECK_EQ(s.o->weeder_mode, ORC_WM_WEED);
    CHECK_EQ(s.o->lamp, ORC_LAMP_TOOL);
    CHECK_EQ(s.o->slide_mode, ORC_SL_HOMING);
    CHECK_EQ(s.o->slide_speed_mmps, ORC_SLIDE_HOME_SPEED_MMPS);
    CHECK(s.o->head_brake);
    sim_run(&s, 6000); /* 250 mm at 50 mm/s */
    CHECK(s.in.slide_homed);
    CHECK_EQ(s.o->slide_mode, ORC_SL_PARK); /* no hold switch: head stays off, slide parked */
    CHECK(s.o->head_brake && s.head_rpm < 1.0);
    /* operator holds the head switch: head relay already closed, VESC booted -> head runs, slide to the row line */
    s.op.tool_hold = true;
    uint32_t t0 = s.now;
    uint32_t t = sim_until(&s, p1_head_running, 3000);
    CHECK(t != UINT32_MAX);
    CHECK(t - t0 < 1200u);
    sim_run(&s, 500);
    CHECK_EQ(s.o->slide_mode, ORC_SL_TRACK);
    CHECK(fabs(s.slide_mm - 900.0) < 1.0);
    CHECK(s.o->tool_enable && !s.o->head_brake);
    CHECK_EQ(s.o->head_erpm_cmd, ORC_HEAD_RPM_DEFAULT * ORC_HEAD_POLE_PAIRS);
    CHECK(s.o->weeder_flags & ORC_WF_HEAD_RUN);
    /* operator speed and an out-of-range target */
    p1_weed_cmd(&s, 550, 3500);
    orc_weed_cmd_t bad = {1000, 0};
    CHECK(!orc_rx_weed_cmd(&s.c, &bad, s.now));
    bad.slide_target_mm = 900;
    bad.head_rpm = ORC_HEAD_RPM_MAX + 1;
    CHECK(!orc_rx_weed_cmd(&s.c, &bad, s.now));
    sim_run(&s, 1500);
    CHECK(fabs(s.slide_mm - 550.0) < 1.0);
    CHECK_EQ(s.o->head_erpm_cmd, 3500 * ORC_HEAD_POLE_PAIRS);

    /* home switch never closes -> weeder fault after the homing timeout */
    sim_t h;
    sim_init(&h);
    h.slide_mm = 700.0;
    h.home_switch_broken = true;
    sim_to_ready(&h);
    sim_request(&h, ORC_REQ_WEED);
    uint32_t th = sim_until(&h, p1_fault, ORC_SLIDE_HOME_TIMEOUT_MS + 1000u);
    CHECK(th != UINT32_MAX);
    CHECK_EQ(h.o->cause, ORC_C_WEEDER_FAULT);
    CHECK_EQ(h.o->cause_detail, 3);
}

static void test_p1_weed_speed_limit(void)
{
    sim_t s;
    sim_init(&s);
    p1_to_weed(&s);
    CHECK_EQ(s.o->state, ORC_ST_WEED);
    s.op.deadman = true;
    s.op.v_mmps = 1000;
    sim_run(&s, 1500);
    CHECK_EQ(p1_wheel_mmps(&s), ORC_WEED_MAX_SPEED_MMPS); /* S22 0.25 m/s, dodge needs <= 0.35 */
    CHECK(ORC_WEED_MAX_SPEED_MMPS <= ORC_WEED_DODGE_SPEED_MAX_MMPS);
    s.op.v_mmps = -300; /* the feeler only looks ahead: no reverse while weeding */
    sim_run(&s, 1500);
    CHECK_EQ(p1_wheel_mmps(&s), 0);
    s.op.v_mmps = 0;
    s.op.w_mradps = 2000; /* turning on the spot is still limited to 0.25 m/s at the wheels */
    sim_run(&s, 1500);
    CHECK(abs(s.o->wheel_erpm_cmd[0]) <= abs(s.o->wheel_erpm_cmd[3]) + 1);
    CHECK(abs(p1_wheel_mmps(&s)) <= ORC_WEED_MAX_SPEED_MMPS);
}

static void test_p1_feeler_dodge(void)
{
    sim_t s;
    sim_init(&s);
    p1_to_weed(&s);
    s.op.deadman = true;
    s.op.v_mmps = ORC_WEED_MAX_SPEED_MMPS;
    sim_run(&s, 1000);
    CHECK_EQ(p1_wheel_mmps(&s), ORC_WEED_MAX_SPEED_MMPS);
    CHECK(fabs(s.slide_mm - 900.0) < 1.0);
    /* trunk on the row line (900 mm). weeder.dodge_check model: at contact the trunk centre is one feeler lead ahead
     * of the head centre; the feeler lets go once the trunk centre is one diameter past the contact point. */
    double x = ORC_WEED_FEELER_LEAD_MM, dmin = 1e9;
    const double contact = ORC_WEED_TRUNK_R_MM + ORC_WEED_HEAD_R_MM; /* 255 mm: closer = head touches the trunk */
    s.tree_ahead = true;
    uint32_t t_hit = s.now, t_clear = 0, t_release = 0, t_back = 0;
    bool head_ran = true;
    for (int ms = 0; ms < 8000; ms++) {
        sim_tick(&s);
        x -= p1_wheel_mmps(&s) * 0.001;
        if (s.tree_ahead && x <= ORC_WEED_FEELER_LEAD_MM - 2.0 * ORC_WEED_TRUNK_R_MM) {
            s.tree_ahead = false;
            t_release = s.now;
        }
        double lat = 900.0 - s.slide_mm;
        double d = sqrt(x * x + lat * lat);
        if (fabs(x) < contact + 100.0 && d < dmin) dmin = d;
        if (!t_clear && s.slide_mm <= 900.0 - ORC_WEED_RETRACT_MM + 5.0) t_clear = s.now;
        if (t_release && !t_back && s.o->slide_mode == ORC_SL_TRACK) t_back = s.now;
        if (!(s.o->weeder_flags & ORC_WF_HEAD_RUN)) head_ran = false;
    }
    CHECK(t_clear && t_release && t_back);
    CHECK(head_ran); /* the head keeps cutting while it dodges */
    CHECK(dmin >= contact);
    /* weeder.dodge_check: (lead - trunk r - head r - margin) / v - detect = 0.93 s at 0.25 m/s */
    uint32_t avail = (uint32_t)((ORC_WEED_FEELER_LEAD_MM - ORC_WEED_TRUNK_R_MM - ORC_WEED_HEAD_R_MM -
                                 ORC_WEED_TRUNK_MARGIN_MM) * 1000 / ORC_WEED_MAX_SPEED_MMPS) - ORC_WEED_DETECT_MS;
    timing("SF-15_feeler_to_dodge_clear", (t_clear - t_hit) + ORC_WEED_DETECT_MS, avail + ORC_WEED_DETECT_MS);
    /* the head goes back out only after ORC_WEED_RETURN_MM of travel after the feeler let go */
    double travel = (t_back - t_release) * ORC_WEED_MAX_SPEED_MMPS / 1000.0;
    CHECK(travel >= ORC_WEED_RETURN_MM - 5.0 && travel <= ORC_WEED_RETURN_MM + 10.0);
    CHECK(fabs(s.slide_mm - 900.0) < 1.0);
    printf("  dodge: clear %u ms, min distance %.0f mm (contact %.0f), back after %.0f mm\n",
           (unsigned)(t_clear - t_hit), dmin, contact, travel);
}

static void test_p1_swing_trip(void)
{
    sim_t s;
    sim_init(&s);
    p1_to_weed(&s);
    s.op.deadman = true;
    s.op.v_mmps = ORC_WEED_MAX_SPEED_MMPS;
    sim_run(&s, 500);
    s.swing = true;
    uint32_t t0 = s.now;
    uint32_t t = sim_until(&s, p1_slide_hold_head_brake, 500);
    CHECK_EQ(s.o->state, ORC_ST_SAFE_STOP_CAT1);
    CHECK_EQ(s.o->cause, ORC_C_SWING_TRIP);
    CHECK(p1_wheel_braking(&s));
    timing("SF-15_swing_to_slide_hold_and_head_brake", t - t0, ORC_REQ_SWING_TO_STOP_MS);
    uint32_t ts = sim_until(&s, p1_head_still, 5000);
    timing("SF-15_head_standstill_after_swing_trip", ts - t0, ORC_REQ_HEAD_STOP_MS);
    sim_run(&s, 100);
    CHECK(!s.o->tool_enable); /* head relay opens once the head stopped */
    CHECK(s.o->stop_complete);
    /* arm still deflected: RESUME then WEED is refused */
    s.op.deadman = false;
    sim_request(&s, ORC_REQ_RESUME);
    CHECK_EQ(s.o->state, ORC_ST_READY);
    sim_request(&s, ORC_REQ_WEED);
    CHECK_EQ(s.o->state, ORC_ST_READY);
    s.swing = false;
    sim_run(&s, 30);
    sim_request(&s, ORC_REQ_WEED);
    CHECK_EQ(s.o->state, ORC_ST_WEED);
}

static void test_p1_head_stop_paths(void)
{
    /* 1. operator lets go of the head switch: brake command, slide parks, head stops, relay opens */
    sim_t s;
    sim_init(&s);
    p1_to_weed(&s);
    CHECK(p1_head_running(&s));
    s.op.tool_hold = false;
    uint32_t t0 = s.now;
    uint32_t tb = sim_until(&s, p1_head_brake, 500);
    timing("SF-15_hold_release_to_head_brake_cmd", tb - t0, ORC_REQ_HEAD_BRAKE_CMD_MS);
    uint32_t ts = sim_until(&s, p1_head_still, 5000);
    timing("SF-15_head_standstill_after_release", ts - t0, ORC_REQ_HEAD_STOP_MS);
    CHECK_EQ(s.o->state, ORC_ST_WEED);
    CHECK_EQ(s.o->slide_mode, ORC_SL_PARK);
    sim_run(&s, 1500);
    CHECK(s.in.slide_home_sw);
    /* WEED -> READY once parked on the home switch with the head stopped; the head relay then opens */
    sim_request(&s, ORC_REQ_IDLE);
    CHECK_EQ(s.o->state, ORC_ST_READY);
    sim_run(&s, 2);
    CHECK(!s.o->tool_enable);
    sim_t w;
    sim_init(&w);
    p1_to_weed(&w);
    sim_request(&w, ORC_REQ_IDLE); /* head running, slide out */
    CHECK_EQ(w.o->state, ORC_ST_WEED);

    /* 2. radio link lost: CAT1, wheels and head brake inside G11 */
    sim_t l;
    sim_init(&l);
    p1_to_weed(&l);
    l.op.deadman = true;
    l.op.v_mmps = ORC_WEED_MAX_SPEED_MMPS;
    sim_run(&l, 800);
    l.op_feed = false;
    t0 = l.last_op_origin;
    uint32_t tw = sim_until(&l, p1_wheel_braking, 500);
    CHECK_EQ(l.o->state, ORC_ST_SAFE_STOP_CAT1);
    CHECK_EQ(l.o->cause, ORC_C_OP_LINK_LOSS);
    CHECK(l.o->head_brake && !l.o->slide_enable);
    timing("P1_SF-02_link_loss_to_electric_brake_cmd", tw - t0 + ORC_CIR_CAN_FRAME_MS, ORC_REQ_LINK_LOSS_TO_BRAKE_MS);
    timing("P1_SF-02_link_loss_to_spring_brake_engaged",
           tw - t0 + ORC_CIR_BRAKE_SWITCH_MS + ORC_CIR_WHEEL_BRAKE_ENGAGE_MS, ORC_REQ_LINK_LOSS_TO_BRAKE_MS);
    timing("SF-15_link_loss_to_head_brake_cmd", tw - t0 + ORC_CIR_CAN_FRAME_MS, ORC_REQ_HEAD_BRAKE_CMD_MS);
    ts = sim_until(&l, p1_head_still, 5000);
    timing("SF-15_head_standstill_after_link_loss", ts - t0, ORC_REQ_HEAD_STOP_MS);
    sim_run(&l, 200);
    CHECK(!l.o->tool_enable && l.o->stop_complete);

    /* 3. E-stop / receiver safety output: SR opens KT, the head VESC loses power and the head coasts (category 0).
     *    Coast-down 1500 rpm/s is a plant assumption (line drag), to be measured in J7-15. */
    sim_t e;
    sim_init(&e);
    p1_to_weed(&e);
    e.in.sr_drive_closed = false;
    t0 = e.now;
    uint32_t te = sim_until(&e, p1_safe_stop, 50);
    CHECK_EQ(e.o->cause, ORC_C_ESTOP_CHAIN);
    timing("P1_SF-01_chain_open_to_MCU_stop_entry", te - t0, 10);
    ts = sim_until(&e, p1_head_still, 5000);
    timing("SF-15_head_standstill_after_estop_coast", ts - t0, ORC_REQ_HEAD_STOP_MS);
    CHECK(!e.o->tool_enable);
    sim_run(&e, 3500);
    CHECK_EQ(e.o->state, ORC_ST_SAFE_STOP_CAT1); /* coasting head is not a safe-stop timeout */
}

static void test_p1_head_needs_hold_link_and_boot(void)
{
    sim_t s;
    sim_init(&s);
    sim_to_ready(&s);
    sim_request(&s, ORC_REQ_WEED); /* no weeder command yet */
    s.op.tool_hold = true;
    sim_run(&s, 3000);
    CHECK_EQ(s.o->state, ORC_ST_WEED);
    CHECK(s.o->head_brake && s.head_rpm < 1.0); /* no SBC_OP_WEED received: head stays off */
    p1_weed_cmd(&s, 900, 0);
    /* relay closed at WEED entry, booted long ago: runs at once */
    uint32_t t = sim_until(&s, p1_head_running, 2000);
    CHECK(t != UINT32_MAX);
    /* re-entry: head waits ORC_HEAD_BOOT_MS after the relay closes */
    s.op.tool_hold = false;
    sim_run(&s, 2500);
    sim_request(&s, ORC_REQ_IDLE);
    CHECK_EQ(s.o->state, ORC_ST_READY); /* parked, head stopped */
    CHECK(!s.o->tool_enable);
    /* patrol never powers the head */
    sim_t p;
    sim_init(&p);
    p1_to_patrol(&p);
    p.op.tool_hold = true;
    sim_run(&p, 2000);
    CHECK(!p.o->tool_enable && p.o->head_brake && p.head_rpm < 1.0);
}

static void test_p1_comm_loss(void)
{
    uint32_t worst = 0;
    char name[80];
    const orc_src_t drive_src[] = {ORC_SRC_SBC_HB, ORC_SRC_POWER_HB, ORC_SRC_IMU, ORC_SRC_VESC0, ORC_SRC_VESC1,
                                   ORC_SRC_VESC2, ORC_SRC_VESC3, ORC_SRC_VESC4, ORC_SRC_VESC5, ORC_SRC_SLIDE};
    for (size_t i = 0; i < sizeof drive_src / sizeof drive_src[0]; i++) {
        sim_t s;
        sim_init(&s);
        p1_to_patrol(&s);
        CHECK_EQ(s.o->state, ORC_ST_DRIVE);
        orc_src_t src = drive_src[i];
        uint32_t t0 = s.last_rx[src];
        if (src == ORC_SRC_SLIDE) s.slide_dead = true;
        else s.feed[src] = false;
        uint32_t t = sim_until(&s, p1_safe_stop, 1000);
        CHECK(t != UINT32_MAX);
        snprintf(name, sizeof name, "P1_SF-03_comm_loss_src%02d_in_patrol", (int)src);
        timing(name, t - t0, ORC_REQ_COMM_LOSS_TO_SAFESTOP_MS);
        if (t - t0 > worst) worst = t - t0;
    }
    /* weeding: slide drive and head VESC */
    for (int k = 0; k < 2; k++) {
        sim_t s;
        sim_init(&s);
        p1_to_weed(&s);
        CHECK(p1_head_running(&s));
        uint32_t t0 = s.last_rx[k ? ORC_SRC_HEAD : ORC_SRC_SLIDE];
        if (k) {
            s.head_brake_rpm_s = s.head_brake_rpm_s; /* head VESC silent but powered */
            s.feed[ORC_SRC_HEAD] = false;
        } else {
            s.slide_dead = true;
        }
        uint32_t t = UINT32_MAX;
        for (int ms = 0; ms < 1000 && t == UINT32_MAX; ms++) {
            if (k) s.feed[ORC_SRC_HEAD] = false; /* the plant re-enables it every tick */
            sim_tick(&s);
            if (k) {
                s.feed[ORC_SRC_HEAD] = false;
            }
            if (p1_safe_stop(&s)) t = s.now;
        }
        CHECK(t != UINT32_MAX);
        CHECK_EQ(s.o->cause, k ? ORC_C_HEAD_TIMEOUT : ORC_C_SLIDE_TIMEOUT);
        snprintf(name, sizeof name, "P1_SF-03_%s_loss_while_weeding", k ? "head" : "slide");
        timing(name, t - t0, ORC_REQ_COMM_LOSS_TO_SAFESTOP_MS);
        if (t - t0 > worst) worst = t - t0;
    }
    timing("P1_SF-03_comm_loss_worst_to_safe_stop", worst, ORC_REQ_COMM_LOSS_TO_SAFESTOP_MS);
}

static void test_p1_weeder_fault_and_tilt(void)
{
    sim_t s;
    sim_init(&s);
    p1_to_weed(&s);
    s.slide_fault_inj = true;
    uint32_t t0 = s.now;
    uint32_t t = sim_until(&s, p1_fault, 200);
    CHECK_EQ(s.o->cause, ORC_C_WEEDER_FAULT);
    CHECK_EQ(s.o->cause_detail, 1);
    timing("P1_SF-12_slide_drive_fault_to_stop", t - t0, ORC_REQ_SF12_RESPONSE_MS);
    CHECK(s.o->head_brake && !s.o->slide_enable);

    sim_t h;
    sim_init(&h);
    p1_to_weed(&h);
    h.in.head_temp_motor_dc = 1050; /* head motor 105 degC */
    t0 = h.now;
    t = sim_until(&h, p1_fault, 200);
    CHECK_EQ(h.o->cause, ORC_C_OVERTEMP);
    CHECK_EQ(h.o->cause_detail, 16);
    timing("P1_SF-12_head_overtemp_to_stop", t - t0, ORC_REQ_SF12_RESPONSE_MS);

    sim_t g;
    sim_init(&g);
    p1_to_weed(&g);
    double r = 16.0 * 3.14159265358979 / 180.0; /* 16 deg: weeding above 15 deg is not allowed (SF-05) */
    g.in.acc_mmps2[0] = (int32_t)(9810.0 * sin(r));
    g.in.acc_mmps2[2] = (int32_t)(9810.0 * cos(r));
    sim_until(&g, p1_safe_stop, 500);
    CHECK_EQ(g.o->state, ORC_ST_SAFE_STOP_CAT1);
    CHECK_EQ(g.o->cause, ORC_C_TILT_ARM);
}

static int32_t rpdo_target_p1(const orc_frame_t *f)
{
    return (int32_t)((uint32_t)f->data[2] | ((uint32_t)f->data[3] << 8) | ((uint32_t)f->data[4] << 16) |
                     ((uint32_t)f->data[5] << 24));
}

static int32_t vesc_erpm_p1(const orc_frame_t *f)
{
    return (int32_t)(((uint32_t)f->data[0] << 24) | ((uint32_t)f->data[1] << 16) | ((uint32_t)f->data[2] << 8) |
                     f->data[3]);
}

/* ---- phase 1 gateway: slide CANopen node, head VESC, MCU_WEEDER ------------------------------------------- */
typedef struct {
    bool powered;
    uint8_t nmt;
    uint16_t sw, cw_prev;
    int32_t pos;          /* counts */
    int32_t home_counts;  /* home switch closes at or below this count */
    uint32_t di_extra;    /* feeler / swing bits */
    int sdo_count;
    uint32_t last_hb;
    orc_frame_t out[4];
    int nout;
    bool stuck; /* SF-16 test: carriage held, the position stops following */
} slsim_t;

static void sl_frame(slsim_t *d, uint32_t id, uint8_t dlc, const uint8_t *b)
{
    orc_frame_t *f = &d->out[d->nout++];
    memset(f, 0, sizeof *f);
    f->id = id;
    f->dlc = dlc;
    memcpy(f->data, b, dlc);
}

static void sl_boot(slsim_t *d)
{
    d->nmt = ORC_NMT_ST_PRE_OP;
    d->sw = 0x0250;
    d->sdo_count = 0;
    uint8_t b = ORC_NMT_ST_BOOTUP;
    sl_frame(d, ORC_ID_SLIDE_HB, 1, &b);
}

static void sl_rx(slsim_t *d, const orc_frame_t *f, uint32_t now)
{
    if (!d->powered) return;
    if (f->id == ORC_ID_CO_NMT && f->data[1] == ORC_CO_SLIDE_NODE) {
        if (f->data[0] == ORC_NMT_RESET_COMM) sl_boot(d);
        if (f->data[0] == ORC_NMT_START) d->nmt = ORC_NMT_ST_OPERATIONAL;
    } else if (f->id == ORC_ID_SLIDE_SDO_RX) {
        uint8_t r[8] = {0x60, f->data[1], f->data[2], f->data[3], 0, 0, 0, 0};
        d->sdo_count++;
        sl_frame(d, ORC_ID_SLIDE_SDO_TX, 8, r);
    } else if (f->id == ORC_ID_SLIDE_RPDO1 && d->nmt == ORC_NMT_ST_OPERATIONAL) {
        uint16_t cw = (uint16_t)(f->data[0] | (f->data[1] << 8));
        int32_t tgt = (int32_t)((uint32_t)f->data[2] | ((uint32_t)f->data[3] << 8) | ((uint32_t)f->data[4] << 16) |
                                ((uint32_t)f->data[5] << 24));
        orc_ds402_t st = orc_ds402_state(d->sw);
        if ((cw & 0x87u) == 0x06u) d->sw = 0x0231;
        else if (st == ORC_DS_READY_TO_SWITCH_ON && (cw & 0x8Fu) == 0x07u) d->sw = 0x0233;
        else if ((st == ORC_DS_SWITCHED_ON || st == ORC_DS_READY_TO_SWITCH_ON) && (cw & 0x8Fu) == 0x0Fu) d->sw = 0x1637;
        if (orc_ds402_state(d->sw) == ORC_DS_OPERATION_ENABLED && !d->stuck) d->pos = tgt;
        d->cw_prev = cw;
    } else if (f->id == ORC_ID_CO_SYNC && d->nmt == ORC_NMT_ST_OPERATIONAL) {
        uint8_t t[8] = {(uint8_t)d->sw, (uint8_t)(d->sw >> 8), (uint8_t)d->pos, (uint8_t)(d->pos >> 8),
                        (uint8_t)(d->pos >> 16), (uint8_t)((uint32_t)d->pos >> 24), 0, 0};
        sl_frame(d, ORC_ID_SLIDE_TPDO1, 8, t);
        uint32_t di = d->di_extra | (d->pos <= d->home_counts ? ORC_SLIDE_DI_HOME : 0u);
        uint8_t t2[4] = {(uint8_t)di, (uint8_t)(di >> 8), (uint8_t)(di >> 16), (uint8_t)(di >> 24)};
        sl_frame(d, ORC_ID_SLIDE_TPDO2, 4, t2);
    }
    if (now - d->last_hb >= ORC_CO_J2_HB_MS) {
        d->last_hb = now;
        sl_frame(d, ORC_ID_SLIDE_HB, 1, &d->nmt);
    }
}

static void test_p1_gateway_weeder(void)
{
    orc_gw_t g;
    orc_gw_init(&g);
    slsim_t d;
    memset(&d, 0, sizeof d);
    d.powered = true;
    d.pos = 123456;              /* arbitrary encoder count at power-up */
    d.home_counts = 123456 - 30000; /* home switch 180 mm further in */
    orc_outputs_t o;
    memset(&o, 0, sizeof o);
    orc_inputs_t in;
    orc_inputs_safe_default(&in);
    orc_ctx_t c;
    orc_init(&c, NULL, 0);
    orc_tx_t tx[ORC_GW_TX_MAX];
    int sdo = 0, tool_per_ms_max = 0, head_frames = 0, weeder_frames = 0, joint_frames = 0;
    bool map_di = false;
    uint32_t cur_permille = 0, follow_win = 0;
    uint32_t now = 0;
    int32_t prev_sp = 0, prev_v = 0, vpeak = 0;
    bool limits_ok = true;
    for (int ms = 0; ms < 25000; ms++) {
        now++;
        for (int i = 0; i < d.nout; i++) {
            orc_gw_rx_t r = orc_gw_rx_tool(&g, &d.out[i], now);
            CHECK(r != ORC_GW_RX_NONE);
        }
        d.nout = 0;
        orc_gw_weeder_inputs(&g, now, &in);
        /* a tiny core stand-in: home, then go to 900 mm, head off then on */
        o.slide_enable = ms > 1000;
        o.slide_mode = in.slide_homed ? ORC_SL_TRACK : ORC_SL_HOMING;
        o.slide_speed_mmps = in.slide_homed ? ORC_SLIDE_SPEED_MMPS : ORC_SLIDE_HOME_SPEED_MMPS;
        o.slide_target_mm = 900;
        o.tool_enable = ms > 20000;
        o.head_brake = ms < 22000;
        o.head_erpm_cmd = o.head_brake ? 0 : 28000;
        size_t n = orc_gw_schedule(&g, &c, &o, &in, now, NULL, tx);
        int tool = 0;
        for (size_t i = 0; i < n; i++) {
            const orc_frame_t *f = &tx[i].f;
            if (tx[i].bus == ORC_BUS_SBC && f->id == ORC_ID_MCU_WEEDER) weeder_frames++;
            if (tx[i].bus == ORC_BUS_SBC && (f->id == ORC_ID_MCU_JOINT_A || f->id == ORC_ID_MCU_JOINT_B))
                joint_frames++;
            if (tx[i].bus != ORC_BUS_ARM) continue;
            tool++;
            CHECK(f->id != ORC_ID_TOOL_CMD && f->id != ORC_ID_J2_RPDO1 && !(f->id > 0x100 && f->id < 0x107));
            if (f->id == ORC_ID_SLIDE_SDO_RX) {
                sdo++;
                uint16_t idx = (uint16_t)(f->data[1] | (f->data[2] << 8));
                if (idx == 0x1A01 && f->data[3] == 1 && f->data[7] == 0x60 && f->data[6] == 0xFD) map_di = true;
                uint32_t val = (uint32_t)f->data[4] | ((uint32_t)f->data[5] << 8) | ((uint32_t)f->data[6] << 16) |
                               ((uint32_t)f->data[7] << 24);
                if (idx == 0x6073) cur_permille = val;
                if (idx == 0x6065) follow_win = val;
            }
            if (f->id == ORC_ID_SLIDE_RPDO1 && in.slide_homed && ms > 1000) {
                int32_t sp = rpdo_target_p1(f);
                int32_t v = sp - prev_sp;
                const int32_t vmax = ORC_SLIDE_SPEED_MMPS * ORC_SLIDE_COUNTS_PER_REV / ORC_SLIDE_MM_PER_REV / 100;
                const int32_t acc = 50;
                if (!prev_sp) v = 0; /* first homed sample: no previous set-point */
                if (v > vmax + 1 || v < -vmax - 1 || v - prev_v > acc || prev_v - v > acc) limits_ok = false;
                if (v > vpeak) vpeak = v;
                prev_sp = sp;
                prev_v = v;
            }
            if ((f->id & 0xFFu) == ORC_VESC_HEAD_ID && f->ext) {
                head_frames++;
                CHECK(o.tool_enable);
            }
            sl_rx(&d, f, now);
        }
        if (tool > tool_per_ms_max) tool_per_ms_max = tool;
    }
    CHECK_EQ(sdo, (int)orc_gw_slide_setup_len());
    CHECK(map_di);
    CHECK_EQ(g.wd.co.phase, ORC_CO_RUN);
    CHECK_EQ(orc_gw_slide_fault(&g), 0);
    CHECK_EQ(tool_per_ms_max, 1);
    CHECK(in.slide_homed);
    CHECK(limits_ok);
    {
        const int32_t v800 = ORC_SLIDE_SPEED_MMPS * ORC_SLIDE_COUNTS_PER_REV / ORC_SLIDE_MM_PER_REV / 100;
        CHECK(vpeak >= v800 - 2 && vpeak <= v800 + 1); /* 800 mm/s in counts per 10 ms */
    }
    /* SF-16 drive settings: 45 % current (thrust <= 92.9 N), 20 mm following window */
    CHECK_EQ(cur_permille, ORC_SLIDE_CURRENT_PERMILLE);
    CHECK_EQ(follow_win, (uint32_t)ORC_SLIDE_FOLLOW_MM * ORC_SLIDE_COUNTS_PER_REV / ORC_SLIDE_MM_PER_REV);
    CHECK_EQ(in.slide_pos_mm, 900);
    CHECK(!in.slide_home_sw && !in.feeler_hit && !in.swing_tripped);
    CHECK_EQ(joint_frames, 0);
    CHECK(weeder_frames >= 1240 && weeder_frames <= 1251); /* 50 Hz */
    CHECK(head_frames >= 495 && head_frames <= 501);      /* 100 Hz while the head relay is closed */
    /* home switch offset: the switch point reads ORC_SLIDE_STOW_MM */
    CHECK_EQ(orc_gw_slide_mm(&g, d.home_counts), ORC_SLIDE_STOW_MM);
    /* feeler and swing bits, and fail-safe when TPDO2 stops */
    d.di_extra = ORC_SLIDE_DI_FEELER;
    for (int ms = 0; ms < 30; ms++) {
        now++;
        for (int i = 0; i < d.nout; i++) orc_gw_rx_tool(&g, &d.out[i], now);
        d.nout = 0;
        size_t n = orc_gw_schedule(&g, &c, &o, &in, now, NULL, tx);
        for (size_t i = 0; i < n; i++) if (tx[i].bus == ORC_BUS_ARM) sl_rx(&d, &tx[i].f, now);
    }
    orc_gw_weeder_inputs(&g, now, &in);
    CHECK(in.feeler_hit && !in.swing_tripped);
    orc_gw_weeder_inputs(&g, now + ORC_TO_SLIDE_MS, &in);
    CHECK(in.feeler_hit && in.swing_tripped && !in.slide_home_sw && !in.slide_moving && !in.slide_homed);
    /* head frames: brake vs rpm, VESC id 21 */
    orc_frame_t f;
    o.head_brake = true;
    orc_gw_head_frame(&g, &o, &f);
    CHECK(f.ext && f.id == ((ORC_VESC_SET_CURRENT_BRAKE << 8) | ORC_VESC_HEAD_ID) && vesc_erpm_p1(&f) == ORC_HEAD_BRAKE_MA);
    o.head_brake = false;
    o.head_erpm_cmd = 28000;
    orc_gw_head_frame(&g, &o, &f);
    CHECK(f.id == ((ORC_VESC_SET_RPM << 8) | ORC_VESC_HEAD_ID) && vesc_erpm_p1(&f) == 28000);
    /* a silent head counts as turning for ORC_REQ_HEAD_STOP_MS (may be coasting), then 0 */
    orc_frame_t st;
    memset(&st, 0, sizeof st);
    st.id = ((uint32_t)ORC_VESC_STATUS << 8) | ORC_VESC_HEAD_ID;
    st.ext = true;
    st.dlc = 8;
    st.data[2] = 0x6D; st.data[3] = 0x60; /* 28000 erpm big-endian */
    CHECK_EQ(orc_gw_rx_tool(&g, &st, now), ORC_GW_RX_HEAD);
    orc_gw_weeder_inputs(&g, now + ORC_REQ_HEAD_STOP_MS - 1u, &in);
    CHECK_EQ(in.head_erpm, 28000);
    orc_gw_weeder_inputs(&g, now + ORC_REQ_HEAD_STOP_MS, &in);
    CHECK_EQ(in.head_erpm, 0);
    /* SF-16: carriage held while commanded 300 mm away -> following fault, latched; 3 m/s^2 reaches 20 mm in
     * 115 ms, + ORC_SLIDE_FOLLOW_MS -> about 165 ms, inside 0.2 s */
    d.di_extra = 0;
    for (int ms = 0; ms < 100; ms++) { /* fresh TPDOs again, slide settled at 900 */
        now++;
        for (int i = 0; i < d.nout; i++) orc_gw_rx_tool(&g, &d.out[i], now);
        d.nout = 0;
        orc_gw_weeder_inputs(&g, now, &in);
        size_t n = orc_gw_schedule(&g, &c, &o, &in, now, NULL, tx);
        for (size_t i = 0; i < n; i++) if (tx[i].bus == ORC_BUS_ARM) sl_rx(&d, &tx[i].f, now);
    }
    CHECK_EQ(orc_gw_slide_fault(&g), 0);
    d.stuck = true;
    o.slide_target_mm = 600;
    int fault_ms = -1;
    for (int ms = 0; ms < 400; ms++) {
        now++;
        for (int i = 0; i < d.nout; i++) orc_gw_rx_tool(&g, &d.out[i], now);
        d.nout = 0;
        orc_gw_weeder_inputs(&g, now, &in);
        if (fault_ms < 0 && (orc_gw_slide_fault(&g) & ORC_J2F_FOLLOW)) fault_ms = ms;
        size_t n = orc_gw_schedule(&g, &c, &o, &in, now, NULL, tx);
        for (size_t i = 0; i < n; i++) if (tx[i].bus == ORC_BUS_ARM) sl_rx(&d, &tx[i].f, now);
    }
    CHECK(fault_ms >= 100 && fault_ms <= 200);
    CHECK(in.slide_fault);
    d.stuck = false; /* released: the latch holds until the drive reboots */
    for (int ms = 0; ms < 50; ms++) {
        now++;
        for (int i = 0; i < d.nout; i++) orc_gw_rx_tool(&g, &d.out[i], now);
        d.nout = 0;
        size_t n = orc_gw_schedule(&g, &c, &o, &in, now, NULL, tx);
        for (size_t i = 0; i < n; i++) if (tx[i].bus == ORC_BUS_ARM) sl_rx(&d, &tx[i].f, now);
    }
    CHECK(orc_gw_slide_fault(&g) & ORC_J2F_FOLLOW);
    /* drive reboot (36V_T cycled): homing again, SF-16 latch cleared */
    sl_boot(&d);
    for (int i = 0; i < d.nout; i++) orc_gw_rx_tool(&g, &d.out[i], now);
    d.nout = 0;
    CHECK(!g.wd.homed && g.wd.co.phase == ORC_CO_SETUP);
    CHECK_EQ(orc_gw_slide_fault(&g) & ORC_J2F_FOLLOW, 0);
}

static void test_p1_sbc_weed_frame(void)
{
    orc_gw_t g;
    orc_gw_init(&g);
    orc_ctx_t c;
    orc_init(&c, NULL, 0);
    orc_frame_t f;
    memset(&f, 0, sizeof f);
    f.id = ORC_ID_SBC_OP_WEED;
    f.dlc = 8;
    f.data[0] = 1;
    f.data[1] = 0x84; f.data[2] = 0x03; /* 900 mm */
    f.data[3] = 0xA0; f.data[4] = 0x0F; /* 4000 rpm */
    orc_e2e_seal(&f);
    CHECK(orc_gw_rx_sbc(&g, &c, &f, 10));
    CHECK(c.weed.cmd_valid && c.weed.cmd.slide_target_mm == 900 && c.weed.cmd.head_rpm == 4000);
    CHECK(orc_gw_rx_sbc(&g, &c, &f, 30)); /* same counter: frozen sender, ignored */
    CHECK_EQ(g.weed_forwarded, 1);
    f.data[0] = 2;
    f.data[1] = 0xE8; f.data[2] = 0x03; /* 1000 mm: outside the stroke */
    orc_e2e_seal(&f);
    CHECK(orc_gw_rx_sbc(&g, &c, &f, 50));
    CHECK_EQ(g.weed_rejected, 1);
    CHECK_EQ(c.weed.cmd.slide_target_mm, 900);
    f.data[0] = 3;
    f.data[7] ^= 0xFF; /* CRC error */
    CHECK(orc_gw_rx_sbc(&g, &c, &f, 70));
    CHECK_EQ(g.weed_forwarded + g.weed_rejected, 2);
}
#endif /* ORC_PHASE1 */

static void hex(const orc_frame_t *f, char *out)
{
    for (int i = 0; i < f->dlc; i++) sprintf(out + 2 * i, "%02X", f->data[i]);
    out[2 * f->dlc] = 0;
}

static void dump_frame(const char *msg, const orc_frame_t *f, const char *expect_json)
{
    char h[17];
    hex(f, h);
    printf("{\"frame\":\"%s\",\"id\":%u,\"ext\":%s,\"dlc\":%u,\"data\":\"%s\",\"expect\":%s}\n", msg,
           (unsigned)f->id, f->ext ? "true" : "false", f->dlc, h, expect_json);
}

static int dump(void)
{
    for (size_t i = 0; i < orc_msg_count; i++) {
        const orc_msg_def_t *d = &orc_msg_table[i];
        printf("{\"table\":\"%s\",\"id\":%u,\"ext\":%s,\"dlc\":%u,\"bus\":%u,\"tx\":%s,\"dbc\":\"%s\"}\n", d->name,
               (unsigned)d->id, d->ext ? "true" : "false", d->dlc, d->bus_mask, d->mcu_tx ? "true" : "false", d->dbc);
    }
    printf("{\"const\":\"ORC_OP_LINK_TIMEOUT_MS\",\"value\":%u}\n", ORC_OP_LINK_TIMEOUT_MS);
    printf("{\"const\":\"ORC_TO_SBC_HB_MS\",\"value\":%u}\n", ORC_TO_SBC_HB_MS);
    printf("{\"const\":\"ORC_TO_POWER_HB_MS\",\"value\":%u}\n", ORC_TO_POWER_HB_MS);
    printf("{\"const\":\"ORC_TO_IMU_MS\",\"value\":%u}\n", ORC_TO_IMU_MS);
    printf("{\"const\":\"ORC_TO_VESC_MS\",\"value\":%u}\n", ORC_TO_VESC_MS);
    printf("{\"const\":\"ORC_TO_MKS_MS\",\"value\":%u}\n", ORC_TO_MKS_MS);
    printf("{\"const\":\"ORC_TO_TOOL_MS\",\"value\":%u}\n", ORC_TO_TOOL_MS);

    orc_frame_t f, b;
    orc_outputs_t o;
    memset(&o, 0, sizeof o);
    o.state = ORC_ST_SAFE_STOP_CAT1;
    o.fault_flags = ORC_FF_OP_LINK | ORC_FF_ESTOP;
    o.cause = ORC_C_OP_LINK_LOSS;
    o.cause_detail = 3;
    o.status_flags = ORC_SF_COMM_OK | ORC_SF_STOP_COMPLETE;
    o.lamp = ORC_LAMP_STOP;
    o.status2_flags = ORC_SF2_ARM_RAIL_OK;
    orc_enc_safety_heartbeat(&f, 42, &o);
    dump_frame("SAFETY_HEARTBEAT", &f, "{\"hb_counter\":42,\"robot_state\":6,\"fault_flags\":5}");
    orc_enc_mcu_status(&f, 17, &o, 1234);
    dump_frame("MCU_STATUS", &f,
               "{\"counter\":17,\"state\":6,\"cause\":4,\"cause_detail\":3,\"comm_ok\":1,\"stop_complete\":1,"
               "\"op_link_ok\":0,\"lamp\":4,\"tilt\":12.3,\"arm_rail_ok\":1,\"arm_dcdc_en\":0}");
    orc_enc_mcu_snapshot(&f, 3712, -56, 48, 3698);
    dump_frame("MCU_SNAPSHOT", &f, "{\"v_bus\":37.12,\"i_bus\":-5.6,\"temp_max\":48,\"v_after_k1\":36.98}");
    orc_log_entry_t e;
    memset(&e, 0, sizeof e);
    e.seq = 513;
    e.t_ms = 123456789u;
    e.state = ORC_ST_FAULT;
    e.cause = ORC_C_OVERTEMP;
    e.kind = ORC_LOG_FAULT;
    e.boot = 3;
    e.detail = 9;
    e.temp_c = -12;
    e.v_bus_cv = 3712;
    e.i_bus_da = -345;
    orc_enc_mcu_log(&f, &b, &e);
    dump_frame("MCU_LOG_A", &f, "{\"seq\":513,\"t_ms\":123456789,\"state\":7,\"cause\":14}");
    dump_frame("MCU_LOG_B", &b, "{\"seq\":513,\"kind\":2,\"boot\":3,\"detail\":9,\"temp\":-12,\"v_bus\":37.0,\"i_bus\":-34.5}");
    orc_enc_tool_cmd(&f, 9, true, false, 150);
    dump_frame("TOOL_CMD", &f, "{\"tool_counter\":9,\"tool_enable\":1,\"tool_trigger\":0,\"tool_speed\":75.0}");
    orc_enc_vesc_rpm(&f, 0, 9167);
    dump_frame("VESC_FL_SET_RPM", &f, "{\"erpm\":9167}");
    orc_enc_vesc_brake(&f, 4, 20000);
    dump_frame("VESC_MR_SET_CURRENT_BRAKE", &f, "{\"brake_current\":20.0}");
    orc_enc_mks_f5(&f, 0, 600, 2, -16384);
    dump_frame("MKS_J1", &f, "{\"mks_code\":245,\"f5_speed\":600,\"f5_acc\":2,\"f5_abs_axis\":-16384}");
    orc_enc_j2_rpdo1(&f, ORC_CW_ENABLE_OP, -416667);
    dump_frame("J2_RPDO1", &f, "{\"controlword\":15,\"target_position\":-416667}");
    orc_enc_co_nmt(&f, ORC_NMT_START, ORC_CO_J2_NODE);
    dump_frame("CANOPEN_NMT", &f, "{\"nmt_command\":1,\"nmt_node_id\":34}");
    orc_enc_co_sync(&f);
    dump_frame("CANOPEN_SYNC", &f, "{}");
    orc_enc_co_heartbeat(&f, ORC_CO_MASTER_NODE, ORC_NMT_ST_OPERATIONAL);
    dump_frame("MCU_CO_HEARTBEAT", &f, "{\"nmt_state\":5}");
    orc_enc_j2_sdo_write(&f, 0x1016, 1, 0x00010064u, 4);
    dump_frame("J2_SDO_RX", &f, "{\"sdo_cmd\":35,\"sdo_index\":4118,\"sdo_subindex\":1,\"sdo_data\":65636}");
    orc_enc_mks_f6(&f, 2, true, 320, 2);
    dump_frame("MKS_J3", &f, "{\"mks_code\":246,\"f6_dir\":1,\"f6_speed\":320,\"f6_acc\":2}");
    const int16_t jp[3] = {-17999, 8950, 12};
    orc_enc_mcu_joint(&f, 0, 77, jp);
    dump_frame("MCU_JOINT_A", &f, "{\"counter\":77,\"j1_pos\":-179.99,\"j2_pos\":89.5,\"j3_pos\":0.12}");
    const int16_t wv[3] = {4000, -1270, 32767};
    orc_enc_mcu_wheel(&f, 1, 3, wv);
    dump_frame("MCU_WHEEL_B", &f, "{\"counter\":3,\"fr_vel\":4.0,\"mr_vel\":-1.27,\"rr_vel\":32.767}");
    orc_drv_status_t ds = {0x08u, 0x21u, 5u, 0x3Fu, 0x15u, -7, 200u};
    orc_enc_mcu_driver(&f, 250, &ds);
    dump_frame("MCU_DRIVER", &f,
               "{\"counter\":250,\"joint_stale\":8,\"wheel_stale\":33,\"hot_wheel\":5,\"joint_fault\":63,"
               "\"wheel_fault\":21,\"temp_fet_max\":-7,\"arm_rejects\":200}");

    /* phase 1 weeder frames (codec is the same in both builds) */
    orc_enc_mcu_weeder(&f, 12, ORC_WM_WEED, ORC_SL_DODGE, ORC_WF_HOMED | ORC_WF_FEELER | ORC_WF_HEAD_RUN, 595, -4000);
    dump_frame("MCU_WEEDER", &f,
               "{\"counter\":12,\"mode\":2,\"slide_state\":4,\"homed\":1,\"home_sw\":0,\"feeler\":1,\"swing\":0,"
               "\"head_run\":1,\"head_turning\":0,\"slide_stale\":0,\"head_stale\":0,\"slide_pos\":595,\"head_rpm\":-4000}");
    orc_enc_co_rpdo1(&f, ORC_CO_SLIDE_NODE, ORC_CW_ENABLE_OP, -150000);
    dump_frame("SLIDE_RPDO1", &f, "{\"controlword\":15,\"target_position\":-150000}");
    orc_enc_co_sdo_write(&f, ORC_CO_SLIDE_NODE, 0x1A01, 1, 0x60FD0020u, 4);
    dump_frame("SLIDE_SDO_RX", &f, "{\"sdo_cmd\":35,\"sdo_index\":6657,\"sdo_subindex\":1,\"sdo_data\":1627193376}");
    orc_enc_vesc_rpm_id(&f, ORC_VESC_HEAD_ID, 28000);
    dump_frame("VESC_HEAD_SET_RPM", &f, "{\"erpm\":28000}");
    orc_enc_vesc_brake_id(&f, ORC_VESC_HEAD_ID, ORC_HEAD_BRAKE_MA);
    dump_frame("VESC_HEAD_SET_CURRENT_BRAKE", &f, "{\"brake_current\":10.0}");

    /* decoders: the pytest side encodes with cantools and checks these decoded values */
    printf("{\"decode_check\":\"ready\"}\n");
    return 0;
}

/* --decode <name> <hex>: decode a frame made by cantools and print the result as JSON */
static int hexval(char c) { return (c >= '0' && c <= '9') ? c - '0' : ((c | 32) - 'a' + 10); }

static int decode(const char *name, const char *hx)
{
    orc_frame_t f;
    memset(&f, 0, sizeof f);
    f.dlc = (uint8_t)(strlen(hx) / 2);
    for (int i = 0; i < f.dlc; i++) f.data[i] = (uint8_t)(hexval(hx[2 * i]) * 16 + hexval(hx[2 * i + 1]));
    for (size_t i = 0; i < orc_msg_count; i++) {
        if (strcmp(orc_msg_table[i].name, name) == 0) {
            f.id = orc_msg_table[i].id;
            f.ext = orc_msg_table[i].ext;
        }
    }
    orc_e2e_t st;
    memset(&st, 0, sizeof st);
    if (strcmp(name, "SBC_OP_DRIVE") == 0) {
        orc_op_cmd_t c;
        bool e2e = orc_e2e_accept(&st, &f);
        if (!orc_dec_op_drive(&f, &c)) return 2;
        printf("{\"e2e\":%d,\"request\":%u,\"deadman\":%d,\"tool_hold\":%d,\"v\":%d,\"w\":%d,\"op_age\":%u}\n", e2e,
               c.request, c.deadman, c.tool_hold, c.v_mmps, c.w_mradps, c.age_ms);
    } else if (strcmp(name, "SBC_OP_ARM_A") == 0 || strcmp(name, "SBC_OP_ARM_B") == 0) {
        uint8_t j0;
        int16_t t[3];
        bool e2e = orc_e2e_accept(&st, &f);
        if (!orc_dec_op_arm(&f, &j0, t)) return 2;
        printf("{\"e2e\":%d,\"first\":%u,\"t0\":%d,\"t1\":%d,\"t2\":%d}\n", e2e, j0, t[0], t[1], t[2]);
    } else if (strcmp(name, "SBC_HEARTBEAT") == 0) {
        uint8_t ss;
        bool e2e = orc_e2e_accept(&st, &f);
        if (!orc_dec_sbc_heartbeat(&f, &ss)) return 2;
        printf("{\"e2e\":%d,\"sbc_state\":%u}\n", e2e, ss);
    } else if (strcmp(name, "SBC_LOG_REQ") == 0) {
        uint8_t ring, count;
        uint16_t from;
        if (!orc_dec_log_req(&f, &ring, &from, &count)) return 2;
        printf("{\"ring\":%u,\"from_seq\":%u,\"count\":%u}\n", ring, from, count);
    } else if (strncmp(name, "VESC_", 5) == 0 && !strstr(name, "HEAD") && strstr(name, "_STATUS_4")) {
        uint8_t w;
        int16_t tf, tm;
        if (!orc_dec_vesc_status4(&f, &w, &tf, &tm)) return 2;
        printf("{\"wheel\":%u,\"temp_fet\":%d,\"temp_motor\":%d}\n", w, tf, tm);
    } else if (strncmp(name, "VESC_", 5) == 0 && !strstr(name, "HEAD") && strstr(name, "_STATUS_5")) {
        uint8_t w;
        int16_t v;
        if (!orc_dec_vesc_status5(&f, &w, &v)) return 2;
        printf("{\"wheel\":%u,\"v_in\":%d}\n", w, v);
    } else if (strncmp(name, "VESC_", 5) == 0 && !strstr(name, "HEAD") && strstr(name, "_STATUS")) {
        uint8_t w;
        int32_t erpm;
        int16_t cur;
        if (!orc_dec_vesc_status(&f, &w, &erpm, &cur)) return 2;
        printf("{\"wheel\":%u,\"erpm\":%d,\"current\":%d}\n", w, erpm, cur);
    } else if (strcmp(name, "SAFETY_POWER_HB") == 0) {
        bool es, k1;
        uint8_t ff;
        if (!orc_dec_power_hb(&f, &es, &k1, &ff)) return 2;
        printf("{\"estop_chain_ok\":%d,\"k1_closed\":%d,\"fault_flags\":%u}\n", es, k1, ff);
    } else if (strcmp(name, "POWER_BUS") == 0) {
        uint16_t v;
        int16_t i, t;
        uint8_t ff;
        if (!orc_dec_power_bus(&f, &v, &i, &t, &ff)) return 2;
        printf("{\"v_bus\":%u,\"i_bus\":%d,\"t_batt\":%d,\"fault_flags\":%u}\n", v, i, t, ff);
    } else if (strcmp(name, "POWER_BRANCH") == 0) {
        int16_t t;
        if (!orc_dec_power_branch(&f, &t)) return 2;
        printf("{\"t_box\":%d}\n", t);
    } else if (strcmp(name, "IMU_ACCEL") == 0) {
        int32_t a[3];
        if (!orc_dec_imu_accel(&f, a)) return 2;
        printf("{\"ax\":%d,\"ay\":%d,\"az\":%d}\n", a[0], a[1], a[2]);
    } else if (strcmp(name, "TOOL_STATUS") == 0) {
        uint8_t s, ff;
        int16_t t;
        if (!orc_dec_tool_status(&f, &s, &t, &ff)) return 2;
        printf("{\"tool_state\":%u,\"tool_temp\":%d,\"fault_flags\":%u}\n", s, t, ff);
    } else if (strcmp(name, "J2_TPDO1") == 0) {
        uint16_t sw, ec;
        int32_t pos;
        if (!orc_dec_j2_tpdo1(&f, &sw, &pos, &ec)) return 2;
        printf("{\"statusword\":%u,\"position_actual\":%d,\"error_code\":%u}\n", sw, pos, ec);
    } else if (strcmp(name, "J2_EMCY") == 0) {
        uint16_t ec;
        uint8_t er;
        if (!orc_dec_j2_emcy(&f, &ec, &er)) return 2;
        printf("{\"emcy_error_code\":%u,\"emcy_error_register\":%u}\n", ec, er);
    } else if (strcmp(name, "J2_HEARTBEAT") == 0) {
        uint8_t nst;
        if (!orc_dec_j2_heartbeat(&f, &nst)) return 2;
        printf("{\"nmt_state\":%u}\n", nst);
    } else if (strcmp(name, "J2_SDO_TX") == 0) {
        uint8_t cmd, sub;
        uint16_t idx;
        uint32_t d;
        if (!orc_dec_j2_sdo_reply(&f, &cmd, &idx, &sub, &d)) return 2;
        printf("{\"sdo_cmd\":%u,\"sdo_index\":%u,\"sdo_subindex\":%u,\"sdo_data\":%lu}\n", cmd, idx, sub,
               (unsigned long)d);
    } else if (strcmp(name, "SBC_OP_WEED") == 0) {
        orc_weed_cmd_t w;
        bool e2e = orc_e2e_accept(&st, &f);
        if (!orc_dec_op_weed(&f, &w)) return 2;
        printf("{\"e2e\":%d,\"slide_target\":%d,\"head_rpm\":%u}\n", e2e, w.slide_target_mm, w.head_rpm);
    } else if (strcmp(name, "SLIDE_TPDO1") == 0) {
        uint16_t sw, ec;
        int32_t pos;
        if (!orc_dec_co_tpdo1(&f, ORC_CO_SLIDE_NODE, &sw, &pos, &ec)) return 2;
        printf("{\"statusword\":%u,\"position_actual\":%d,\"error_code\":%u}\n", sw, pos, ec);
    } else if (strcmp(name, "SLIDE_TPDO2") == 0) {
        uint32_t di;
        if (!orc_dec_slide_tpdo2(&f, &di)) return 2;
        printf("{\"digital_inputs\":%lu}\n", (unsigned long)di);
    } else if (strcmp(name, "SLIDE_HEARTBEAT") == 0) {
        uint8_t nst;
        if (!orc_dec_co_heartbeat(&f, ORC_CO_SLIDE_NODE, &nst)) return 2;
        printf("{\"nmt_state\":%u}\n", nst);
    } else if (strcmp(name, "VESC_HEAD_STATUS") == 0) {
        int32_t erpm;
        int16_t cur;
        if (!orc_dec_vesc_status_id(&f, ORC_VESC_HEAD_ID, &erpm, &cur)) return 2;
        printf("{\"erpm\":%d,\"current\":%d}\n", erpm, cur);
    } else if (strcmp(name, "VESC_HEAD_STATUS_4") == 0) {
        int16_t tf, tm;
        if (!orc_dec_vesc_status4_id(&f, ORC_VESC_HEAD_ID, &tf, &tm)) return 2;
        printf("{\"temp_fet\":%d,\"temp_motor\":%d}\n", tf, tm);
    } else if (strncmp(name, "MKS_J", 5) == 0) {
        uint8_t j;
        int64_t c;
        if (!orc_dec_mks_31(&f, &j, &c)) return 2;
        printf("{\"joint\":%u,\"r31_value\":%lld}\n", j, (long long)c);
    } else {
        return 3;
    }
    return 0;
}

/* SF-11 lamp/beeper drive and read-back diagnosis (orc_indicator, 2026-11-23). Phase independent. */
static void ind_feed(orc_ind_diag_t *d, orc_lamp_t lamp, uint32_t t0, uint32_t t1, int fault_ch, bool fault_high)
{
    for (uint32_t t = t0; t < t1; t++) {
        orc_ind_drive_t drv = orc_indicator_drive(lamp, t);
        orc_indicator_diag_command(d, &drv, t);
        if (t % 5u == 0u) { /* expander read every 5 ms, sample taken now */
            bool hi[ORC_IND_CH_COUNT];
            for (int ch = 0; ch < ORC_IND_CH_COUNT; ch++) {
                hi[ch] = (ch == fault_ch) ? fault_high : !d->cmd[ch];
            }
            orc_indicator_diag_sample(d, hi, t);
        }
    }
}

static void test_sf11_indicator(void)
{
    /* patterns */
    orc_ind_drive_t a = orc_indicator_drive(ORC_LAMP_OFF, 123);
    CHECK(!a.on[0] && !a.on[1]);
    a = orc_indicator_drive(ORC_LAMP_READY, 777);
    CHECK(a.on[0] && !a.on[1]);
    CHECK(orc_indicator_drive(ORC_LAMP_ACTIVE, 100).on[1] && !orc_indicator_drive(ORC_LAMP_ACTIVE, 300).on[1]);
    CHECK(orc_indicator_drive(ORC_LAMP_ACTIVE, 100).on[0] && !orc_indicator_drive(ORC_LAMP_ACTIVE, 700).on[0]);
    CHECK(orc_indicator_drive(ORC_LAMP_TOOL, 50).on[1] && !orc_indicator_drive(ORC_LAMP_TOOL, 250).on[0]);
    CHECK(!orc_indicator_drive(ORC_LAMP_FAULT, 50).on[1]);

    /* healthy loads through every pattern: stays ok, never latches */
    orc_ind_diag_t d;
    orc_indicator_diag_init(&d, 0);
    CHECK(!orc_indicator_ok(&d, 0));                   /* no read-back yet */
    ind_feed(&d, ORC_LAMP_READY, 0, 500, -1, false);
    CHECK(orc_indicator_ok(&d, 500));
    ind_feed(&d, ORC_LAMP_ACTIVE, 500, 3000, -1, false);
    ind_feed(&d, ORC_LAMP_TOOL, 3000, 6000, -1, false);
    CHECK(orc_indicator_ok(&d, 6000));
    CHECK(!d.fault);

    /* open beeper (drain stays low when off): fault within 100 ms + one read, latched */
    orc_indicator_diag_init(&d, 0);
    ind_feed(&d, ORC_LAMP_READY, 0, 300, ORC_IND_CH_BEEP, false);
    CHECK(!orc_indicator_ok(&d, 300));
    CHECK(d.fault && (d.fault_channel_mask & (1u << ORC_IND_CH_BEEP)));
    ind_feed(&d, ORC_LAMP_READY, 300, 600, -1, false);  /* load reconnected: still latched */
    CHECK(!orc_indicator_ok(&d, 600));

    /* lamp FET that never conducts (drain high while on) */
    orc_indicator_diag_init(&d, 0);
    ind_feed(&d, ORC_LAMP_READY, 0, 300, ORC_IND_CH_LAMP, true);
    CHECK(!orc_indicator_ok(&d, 300) && (d.fault_channel_mask & 1u));

    /* a glitch shorter than 100 ms does not trip */
    orc_indicator_diag_init(&d, 0);
    ind_feed(&d, ORC_LAMP_READY, 0, 200, -1, false);
    ind_feed(&d, ORC_LAMP_READY, 200, 260, ORC_IND_CH_LAMP, true);
    ind_feed(&d, ORC_LAMP_READY, 260, 500, -1, false);
    CHECK(orc_indicator_ok(&d, 500));

    /* read-back stops (expander / I2C) -> fault after 100 ms */
    orc_indicator_diag_init(&d, 0);
    ind_feed(&d, ORC_LAMP_READY, 0, 200, -1, false);
    CHECK(orc_indicator_ok(&d, 200));
    CHECK(!orc_indicator_ok(&d, 300));
    CHECK(d.fault);
}

int main(int argc, char **argv)
{
    if (argc > 1 && strcmp(argv[1], "--dump") == 0) {
        return dump();
    }
    if (argc > 3 && strcmp(argv[1], "--decode") == 0) {
        /* --decode NAME HEX [NAME HEX ...]: one JSON line per pair */
        for (int i = 2; i + 1 < argc; i += 2) {
            int rc = decode(argv[i], argv[i + 1]);
            if (rc != 0) printf("{\"error\":%d}\n", rc);
        }
        return 0;
    }
#if !ORC_PHASE1
    RUN(test_power_on_default_inoperable);
    RUN(test_enable_and_precharge);
    RUN(test_enable_guards);
    RUN(test_transition_table);
    RUN(test_request_edge_only);
    RUN(test_sf02_link_loss_drive);
    RUN(test_sf02_stale_age_does_not_refresh);
    RUN(test_sf02_reconnect_does_not_resume);
    RUN(test_sf02_arm_cat1_ramp);
    RUN(test_sf03_internal_comm_loss);
    RUN(test_sf03_mks_loss_is_cat0);
    RUN(test_sf03_cat1_escalates_to_cat0);
    RUN(test_sf03_watchdog_pulse);
    RUN(test_sf03_loop_overrun_and_bad_time);
    RUN(test_sf01_estop_chain_mirror);
    RUN(test_sf04_undervoltage);
    RUN(test_sf05_tilt);
    RUN(test_sf06_charger);
    RUN(test_sf07_joint_limits);
    RUN(test_sf08_drive_needs_stow);
    RUN(test_sf09_tool_hold_to_run);
    RUN(test_sf10_position_trust);
    RUN(test_sf11_lamp_per_state);
    RUN(test_sf12_electrical);
    RUN(test_residual_voltage_monitors);
    RUN(test_k1_stuck_and_precharge);
    RUN(test_arm_rail_dcdc_enable_sequence);
    RUN(test_arm_rail_collapse_while_closed);
    RUN(test_arm_rail_normal_shutdowns);
    RUN(test_safe_stop_timeout);
    RUN(test_drive_kinematics_and_slew);
    RUN(test_log_ring_and_restore);
    RUN(test_log_records_g12_fields);
    RUN(test_codec_frames);
    RUN(test_gateway_conversions);
    RUN(test_gateway_arm_forwarding);
    RUN(test_gateway_drive_forwarding);
    RUN(test_gateway_latency);
    RUN(test_gateway_driver_status);
    RUN(test_gateway_j2_canopen);
#else
    RUN(test_p1_transition_table);
    RUN(test_p1_no_arm);
    RUN(test_p1_patrol_needs_stowed_weeder);
    RUN(test_p1_weed_entry_homing_and_track);
    RUN(test_p1_weed_speed_limit);
    RUN(test_p1_feeler_dodge);
    RUN(test_p1_swing_trip);
    RUN(test_p1_head_stop_paths);
    RUN(test_p1_head_needs_hold_link_and_boot);
    RUN(test_p1_comm_loss);
    RUN(test_p1_weeder_fault_and_tilt);
    RUN(test_p1_gateway_weeder);
    RUN(test_p1_sbc_weed_frame);
#endif
    RUN(test_sf11_indicator);
    printf("SUMMARY checks=%d failures=%d\n", g_checks, g_fail);
    return g_fail == 0 ? 0 : 1;
}
