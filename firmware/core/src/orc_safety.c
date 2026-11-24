/*
 * orc_safety.c - safety state machine and control loop core (WBS G3, G11, G12). Portable C99.
 *
 * Order inside one tick (orc_step):
 *   1. time checks (monotonic, overrun)          -> FAULT
 *   2. persistence timers (voltage, current, temperature, tilt)
 *   3. fault triggers                             -> FAULT (latched)
 *   4. stop triggers per state                    -> SAFE_STOP_CAT1 / CAT0, READY -> INOPERABLE
 *   5. operator request (edge, only if no transition this tick)
 *   6. outputs for the state, stop ramps, precharge
 *   7. residual-voltage and K1 monitors (use this tick's outputs)
 *   8. watchdog pulse / IWDG feed, status, snapshot log
 * Safety judgements always run before requests, and only one transition happens per tick.
 */
#include "orc_safety.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#define ELAPSED(now, t) ((uint32_t)((uint32_t)(now) - (uint32_t)(t)))
#define REQ_UNKNOWN 0xFFu

static const int16_t k_limits[6][2] = ORC_JOINT_LIMITS_CDEG;
static const int16_t k_stow[6] = ORC_STOW_POSE_CDEG;

static const uint32_t k_src_timeout[ORC_SRC_COUNT] = {
    [ORC_SRC_SBC_HB] = ORC_TO_SBC_HB_MS,
    [ORC_SRC_POWER_HB] = ORC_TO_POWER_HB_MS,
    [ORC_SRC_IMU] = ORC_TO_IMU_MS,
    [ORC_SRC_TOOL] = ORC_TO_TOOL_MS,
    [ORC_SRC_POWER_BUS] = ORC_TO_POWER_BUS_MS,
    [ORC_SRC_VESC0] = ORC_TO_VESC_MS, [ORC_SRC_VESC1] = ORC_TO_VESC_MS, [ORC_SRC_VESC2] = ORC_TO_VESC_MS,
    [ORC_SRC_VESC3] = ORC_TO_VESC_MS, [ORC_SRC_VESC4] = ORC_TO_VESC_MS, [ORC_SRC_VESC5] = ORC_TO_VESC_MS,
    [ORC_SRC_MKS0] = ORC_TO_MKS_MS, [ORC_SRC_MKS1] = ORC_TO_MKS_MS, [ORC_SRC_MKS2] = ORC_TO_MKS_MS,
    [ORC_SRC_MKS3] = ORC_TO_MKS_MS, [ORC_SRC_MKS4] = ORC_TO_MKS_MS, [ORC_SRC_MKS5] = ORC_TO_MKS_MS,
#if ORC_PHASE1
    [ORC_SRC_SLIDE] = ORC_TO_SLIDE_MS, [ORC_SRC_HEAD] = ORC_TO_HEAD_MS,
#endif
};

#define S(x) (1u << (x))
#if ORC_PHASE1
#define MOTION (S(ORC_ST_DRIVE) | S(ORC_ST_ARM) | S(ORC_ST_TOOL) | S(ORC_ST_WEED))
#else
#define MOTION (S(ORC_ST_DRIVE) | S(ORC_ST_ARM) | S(ORC_ST_TOOL))
#endif
#define POWERED (S(ORC_ST_READY) | MOTION | S(ORC_ST_SAFE_STOP_CAT0) | S(ORC_ST_SAFE_STOP_CAT1))

/* States in which a stale source triggers a stop (G3). Elsewhere it only blocks requests. */
static uint32_t src_required_states(orc_src_t s)
{
    switch (s) {
    case ORC_SRC_SBC_HB:
        return S(ORC_ST_READY) | MOTION;
    case ORC_SRC_POWER_HB:
    case ORC_SRC_POWER_BUS:
        return S(ORC_ST_READY) | MOTION;
    case ORC_SRC_IMU:
        return MOTION;
    case ORC_SRC_TOOL:
        return ORC_PHASE1 ? 0u : S(ORC_ST_TOOL); /* phase 1 has no pruner tool node */
#if ORC_PHASE1
    case ORC_SRC_SLIDE:
        return S(ORC_ST_DRIVE) | S(ORC_ST_WEED); /* patrol needs the stow switch, weeding the position */
    case ORC_SRC_HEAD:
        return 0u; /* dynamic: WEED once the head VESC has booted (stale_source) */
#endif
    default:
        if (s >= ORC_SRC_VESC0 && s <= ORC_SRC_VESC5) {
            return MOTION;
        }
        /* MKS: the arm is driven in ARM/TOOL and during a CAT1 ramp. Phase 1 has no arm. */
        return ORC_PHASE1 ? 0u : (S(ORC_ST_ARM) | S(ORC_ST_TOOL) | S(ORC_ST_SAFE_STOP_CAT1));
    }
}

#if ORC_PHASE1
#define READY_TO_WEED S(ORC_ST_WEED)
#else
#define READY_TO_WEED 0u
#endif
static const uint16_t k_allowed[ORC_ST_COUNT] = {
    [ORC_ST_INOPERABLE] = S(ORC_ST_READY) | S(ORC_ST_FAULT),
    [ORC_ST_READY] = S(ORC_ST_INOPERABLE) | S(ORC_ST_DRIVE) | S(ORC_ST_ARM) | S(ORC_ST_SAFE_STOP_CAT0) |
                     S(ORC_ST_SAFE_STOP_CAT1) | S(ORC_ST_FAULT) | READY_TO_WEED,
    [ORC_ST_DRIVE] = S(ORC_ST_READY) | S(ORC_ST_SAFE_STOP_CAT0) | S(ORC_ST_SAFE_STOP_CAT1) | S(ORC_ST_FAULT),
    [ORC_ST_ARM] = S(ORC_ST_READY) | S(ORC_ST_TOOL) | S(ORC_ST_SAFE_STOP_CAT0) | S(ORC_ST_SAFE_STOP_CAT1) |
                   S(ORC_ST_FAULT),
    [ORC_ST_TOOL] = S(ORC_ST_ARM) | S(ORC_ST_SAFE_STOP_CAT0) | S(ORC_ST_SAFE_STOP_CAT1) | S(ORC_ST_FAULT),
    [ORC_ST_SAFE_STOP_CAT0] = S(ORC_ST_READY) | S(ORC_ST_FAULT),
    [ORC_ST_SAFE_STOP_CAT1] = S(ORC_ST_SAFE_STOP_CAT0) | S(ORC_ST_READY) | S(ORC_ST_FAULT),
    [ORC_ST_FAULT] = S(ORC_ST_INOPERABLE),
#if ORC_PHASE1
    [ORC_ST_WEED] = S(ORC_ST_READY) | S(ORC_ST_SAFE_STOP_CAT0) | S(ORC_ST_SAFE_STOP_CAT1) | S(ORC_ST_FAULT),
#endif
};

bool orc_transition_allowed(orc_state_t from, orc_state_t to)
{
    if ((unsigned)from >= ORC_ST_COUNT || (unsigned)to >= ORC_ST_COUNT) {
        return false;
    }
    return (k_allowed[from] & S(to)) != 0u;
}

const char *orc_state_name(orc_state_t s)
{
    static const char *const names[ORC_ST_COUNT] = {"INOPERABLE", "READY", "DRIVE", "ARM", "TOOL",
                                                    "SAFE_STOP_CAT0", "SAFE_STOP_CAT1", "FAULT",
#if ORC_PHASE1
                                                    "WEED"
#endif
    };
    return ((unsigned)s < ORC_ST_COUNT) ? names[s] : "?";
}

const char *orc_cause_name(orc_cause_t c)
{
    static const char *const names[ORC_C_COUNT] = {
        "NONE", "POWER_ON", "REQUEST", "ESTOP_CHAIN", "OP_LINK_LOSS", "SBC_TIMEOUT", "POWER_HB_TIMEOUT",
        "IMU_TIMEOUT", "VESC_TIMEOUT", "MKS_TIMEOUT", "TOOL_TIMEOUT", "UNDERVOLTAGE", "OVERVOLTAGE",
        "OVERCURRENT", "OVERTEMP", "DRIVER_FAULT", "TILT_ARM", "TILT_DRIVE", "CHARGER", "ARM_NOT_STOWED",
        "POSITION_TRUST", "TOOL_HOLD_RELEASED", "INDICATOR_FAULT", "SELF_TEST_TIMEOUT", "SAFE_STOP_TIMEOUT",
        "RESIDUAL_VOLTAGE", "K1_STUCK", "PRECHARGE_TIMEOUT", "WATCHDOG", "LOOP_OVERRUN", "BAD_TIME",
        "FORBIDDEN_TRANSITION", "CMD_LIMIT", "GUARD", "IMU_FAULT", "ARM_RAIL_COLLAPSE", "SLIDE_TIMEOUT",
        "HEAD_TIMEOUT", "SWING_TRIP", "WEEDER_FAULT"};
    return ((unsigned)c < ORC_C_COUNT) ? names[c] : "?";
}

uint32_t orc_src_timeout_ms(orc_src_t src)
{
    return ((unsigned)src < ORC_SRC_COUNT) ? k_src_timeout[src] : 0u;
}

void orc_inputs_safe_default(orc_inputs_t *in)
{
    memset(in, 0, sizeof *in);
    /* zeros already mean: chain open, K1 open, no trust, not stowed, indicator failed, self-test
     * not passed. Joints are reported moving until proven otherwise. */
    for (int i = 0; i < 6; i++) {
        in->joint_moving[i] = true;
    }
    /* weeder: sensors read tripped and the slide moving until the drive reports */
    in->slide_moving = true;
    in->feeler_hit = true;
    in->swing_tripped = true;
}

/* ------------------------------------------------------------------------------------- */
/* logging helpers                                                                        */
/* ------------------------------------------------------------------------------------- */
static int8_t sat_temp_c(int16_t dc)
{
    int v = dc / 10;
    return (int8_t)(v > 127 ? 127 : (v < -128 ? -128 : v));
}

static int16_t hottest_dc(const orc_inputs_t *in)
{
    int16_t t = in->t_batt_dc;
    if (in->t_box_dc > t) t = in->t_box_dc;
    if (in->tool_temp_dc > t) t = in->tool_temp_dc;
    if (in->head_temp_fet_dc > t) t = in->head_temp_fet_dc;
    if (in->head_temp_motor_dc > t) t = in->head_temp_motor_dc;
    for (int i = 0; i < 6; i++) {
        if (in->vesc_temp_fet_dc[i] > t) t = in->vesc_temp_fet_dc[i];
        if (in->vesc_temp_motor_dc[i] > t) t = in->vesc_temp_motor_dc[i];
    }
    return t;
}

static void log_event(orc_ctx_t *c, orc_log_kind_t kind, orc_cause_t cause, uint8_t detail, uint32_t now)
{
    if (c->log == NULL) {
        return;
    }
    orc_log_entry_t e;
    memset(&e, 0, sizeof e);
    e.t_ms = ELAPSED(now, c->boot_ms);
    e.kind = (uint8_t)kind;
    e.state = (uint8_t)c->state;
    e.cause = (uint8_t)cause;
    e.detail = detail;
    if (c->cur_in != NULL) {
        e.temp_c = sat_temp_c(hottest_dc(c->cur_in));
        e.v_bus_cv = c->cur_in->v_pack_cv;
        e.i_bus_da = c->cur_in->i_bus_da;
    }
    orc_log_put(c->log, &e);
}

/* ------------------------------------------------------------------------------------- */
/* init and receive                                                                       */
/* ------------------------------------------------------------------------------------- */
void orc_init(orc_ctx_t *c, orc_log_t *log, uint32_t now_ms)
{
    memset(c, 0, sizeof *c);
    c->state = ORC_ST_INOPERABLE; /* SF-11: power-on default */
    c->cause = ORC_C_POWER_ON;
    c->entered_ms = now_ms;
    c->boot_ms = now_ms;
    c->last_step_ms = now_ms;
    c->last_req = REQ_UNKNOWN;
    c->log = log;
    c->last_snapshot_ms = now_ms;
    c->tilt_cdeg = -1;
    log_event(c, ORC_LOG_BOOT, ORC_C_POWER_ON, 0, now_ms);
}

void orc_rx(orc_ctx_t *c, orc_src_t src, uint32_t now_ms)
{
    if ((unsigned)src < ORC_SRC_COUNT) {
        c->rx[src].last_ms = now_ms;
        c->rx[src].seen = true;
    }
}

bool orc_src_fresh(const orc_ctx_t *c, orc_src_t src, uint32_t now_ms)
{
    return c->rx[src].seen && ELAPSED(now_ms, c->rx[src].last_ms) < k_src_timeout[src];
}

bool orc_op_link_ok(const orc_ctx_t *c, uint32_t now_ms)
{
    return c->op_seen && ELAPSED(now_ms, c->op_origin_ms) < ORC_OP_LINK_TIMEOUT_MS;
}

void orc_rx_operator(orc_ctx_t *c, const orc_op_cmd_t *cmd, uint32_t now_ms)
{
    if (cmd->age_ms >= ORC_OP_LINK_TIMEOUT_MS) {
        return; /* already stale at the SBC: does not refresh the link */
    }
    bool was_ok = orc_op_link_ok(c, now_ms);
    c->op = *cmd;
    c->op_origin_ms = now_ms - cmd->age_ms;
    c->op_seen = true;
    if (!was_ok) {
        /* after a gap the first frames cannot trigger a request: NONE must be seen first (SF-02) */
        c->last_req = REQ_UNKNOWN;
    }
    uint8_t r = cmd->request;
    if (r >= ORC_REQ_COUNT) {
        r = ORC_REQ_NONE;
    }
    if (c->last_req == ORC_REQ_NONE && r != ORC_REQ_NONE) {
        c->pending_req = r;
    }
    if (c->last_req != REQ_UNKNOWN || r == ORC_REQ_NONE) {
        c->last_req = r;
    }
}

bool orc_joint_target_ok(uint8_t joint, int16_t target_cdeg)
{
    return joint < 6u && target_cdeg >= k_limits[joint][0] && target_cdeg <= k_limits[joint][1];
}

static int32_t iabs32(int32_t v) { return v < 0 ? -v : v; }

bool orc_rx_arm_cmd(orc_ctx_t *c, const orc_arm_cmd_t *cmd, uint32_t now_ms)
{
    for (uint8_t j = 0; j < 6u; j++) {
        bool ok = orc_joint_target_ok(j, cmd->target_cdeg[j]);
        if (ok && c->stow_only) {
            /* SF-05: on a slope the arm may only fold toward the transport pose */
            int32_t to_target = iabs32((int32_t)cmd->target_cdeg[j] - k_stow[j]);
            int32_t to_now = iabs32((int32_t)c->joint_pos_cdeg[j] - k_stow[j]);
            ok = to_target <= to_now + ORC_STOW_TOL_CDEG;
        }
        if (!ok) {
            c->arm_cmd_rejects++;
            log_event(c, ORC_LOG_REJECT, ORC_C_CMD_LIMIT, j, now_ms);
            return false; /* SF-07: whole command rejected, last valid target kept */
        }
    }
    c->arm_cmd = *cmd;
    c->arm_cmd_valid = true;
    return true;
}

int32_t orc_head_rpm_to_erpm(int32_t rpm)
{
    return rpm * ORC_HEAD_POLE_PAIRS;
}

bool orc_rx_weed_cmd(orc_ctx_t *c, const orc_weed_cmd_t *cmd, uint32_t now_ms)
{
    if (cmd->slide_target_mm < ORC_SLIDE_MIN_MM || cmd->slide_target_mm > ORC_SLIDE_MAX_MM ||
        cmd->head_rpm > ORC_HEAD_RPM_MAX) {
        c->weed.cmd_rejects++;
        log_event(c, ORC_LOG_REJECT, ORC_C_CMD_LIMIT, 0x80u, now_ms);
        return false; /* last valid command kept */
    }
    c->weed.cmd = *cmd;
    c->weed.cmd_valid = true;
    return true;
}

void orc_wd_register(orc_ctx_t *c, orc_task_t task, uint32_t max_gap_ms, uint32_t now_ms)
{
    if ((unsigned)task < ORC_WD_TASK_MAX) {
        c->wd[task].max_gap_ms = max_gap_ms;
        c->wd[task].last_ms = now_ms;
        c->wd[task].registered = true;
    }
}

void orc_wd_checkin(orc_ctx_t *c, orc_task_t task, uint32_t now_ms)
{
    if ((unsigned)task < ORC_WD_TASK_MAX) {
        c->wd[task].last_ms = now_ms;
    }
}

/* ------------------------------------------------------------------------------------- */
/* derived conditions                                                                     */
/* ------------------------------------------------------------------------------------- */
int32_t orc_tilt_cdeg(const int32_t acc_mmps2[3])
{
    /* single precision: the Cortex-M4F FPU does float only */
    float ax = (float)acc_mmps2[0], ay = (float)acc_mmps2[1], az = (float)acc_mmps2[2];
    float mag = sqrtf(ax * ax + ay * ay + az * az);
    if (mag < 5000.0f || mag > 15000.0f) {
        return -1; /* implausible: IMU fault (not 1 g within +-50 %) */
    }
    float cosv = az / mag;
    if (cosv > 1.0f) cosv = 1.0f;
    if (cosv < -1.0f) cosv = -1.0f;
    return (int32_t)(acosf(cosv) * (18000.0f / 3.14159265f) + 0.5f);
}

static bool wheels_stopped(const orc_inputs_t *in)
{
    for (int i = 0; i < 6; i++) {
        if (iabs32(in->wheel_erpm[i]) >= ORC_WHEEL_STOPPED_ERPM) {
            return false;
        }
    }
    return true;
}

#if ORC_PHASE1
static bool head_turning(const orc_inputs_t *in)
{
    return iabs32(in->head_erpm) > ORC_HEAD_TURNING_RPM * ORC_HEAD_POLE_PAIRS;
}
#endif

/* Phase 1 has no arm: "arm stopped" means the weeder slide is still. The head is judged on its own (SF-15: it may
 * coast after KT opens, 3 s target, measured in J7), so it is not part of the safe-stop timeout. */
static bool arm_stopped(const orc_inputs_t *in)
{
#if ORC_PHASE1
    return !in->slide_moving;
#else
    for (int i = 0; i < 6; i++) {
        if (in->joint_moving[i]) {
            return false;
        }
    }
    return true;
#endif
}

/* persistence: returns true once cond has held for hold_ms */
static bool persist(bool cond, bool *active, uint32_t *since, uint32_t now, uint32_t hold_ms)
{
    if (!cond) {
        *active = false;
        return false;
    }
    if (!*active) {
        *active = true;
        *since = now;
    }
    return ELAPSED(now, *since) >= hold_ms;
}

typedef struct {
    bool uv, ov, oc, ot;
    uint8_t ot_index;
    bool imu_fault;
    bool deploy_forbidden;
    bool link_ok;
} cond_t;

static void update_conditions(orc_ctx_t *c, const orc_inputs_t *in, uint32_t now, cond_t *k)
{
    uint16_t vmax = in->v_pack_cv > in->v_after_k1_cv ? in->v_pack_cv : in->v_after_k1_cv;
    k->ov = persist(vmax > ORC_OVERVOLT_CV, &c->ov_active, &c->ov_since, now, ORC_OVERVOLT_MS);
    k->uv = persist(c->pc == ORC_PC_ON && in->v_after_k1_cv < ORC_UNDERVOLT_CV, &c->uv_active, &c->uv_since,
                    now, ORC_UNDERVOLT_MS);
    k->oc = persist(iabs32(in->i_bus_da) > ORC_OVERCURRENT_DA, &c->oc_active, &c->oc_since, now,
                    ORC_OVERCURRENT_MS);

    /* temperatures: index 0-5 FET, 6-11 motor, 12 battery, 13 box, 14 tool, 15 head FET, 16 head motor */
    int16_t t[17];
    const int16_t lim[17] = {ORC_TEMP_FET_MAX_DC, ORC_TEMP_FET_MAX_DC, ORC_TEMP_FET_MAX_DC,
                             ORC_TEMP_FET_MAX_DC, ORC_TEMP_FET_MAX_DC, ORC_TEMP_FET_MAX_DC,
                             ORC_TEMP_MOTOR_MAX_DC, ORC_TEMP_MOTOR_MAX_DC, ORC_TEMP_MOTOR_MAX_DC,
                             ORC_TEMP_MOTOR_MAX_DC, ORC_TEMP_MOTOR_MAX_DC, ORC_TEMP_MOTOR_MAX_DC,
                             ORC_TEMP_BATT_MAX_DC, ORC_TEMP_BOX_MAX_DC, ORC_TEMP_TOOL_MAX_DC,
                             ORC_TEMP_FET_MAX_DC, ORC_TEMP_MOTOR_MAX_DC};
    for (int i = 0; i < 6; i++) {
        t[i] = in->vesc_temp_fet_dc[i];
        t[6 + i] = in->vesc_temp_motor_dc[i];
    }
    t[12] = in->t_batt_dc;
    t[13] = in->t_box_dc;
    t[14] = in->tool_temp_dc;
    t[15] = in->head_temp_fet_dc;
    t[16] = in->head_temp_motor_dc;
    bool hot = false;
    k->ot_index = 0;
    for (uint8_t i = 0; i < 17u; i++) {
        if (t[i] > lim[i]) {
            hot = true;
            k->ot_index = i;
            break;
        }
    }
    k->ot = persist(hot, &c->temp_active, &c->temp_since, now, ORC_TEMP_MS);

    /* tilt (SF-05) */
    c->tilt_cdeg = orc_tilt_cdeg(in->acc_mmps2);
    bool imu_fresh = orc_src_fresh(c, ORC_SRC_IMU, now);
    k->imu_fault = c->tilt_cdeg < 0 || !imu_fresh;
    int32_t tilt = k->imu_fault ? 0 : c->tilt_cdeg;
    c->tilt_warn = !k->imu_fault && tilt > ORC_TILT_WARN_CDEG;
    c->tilt_arm_judged = persist(!k->imu_fault && tilt > ORC_TILT_ARM_CDEG, &c->tilt_arm_active,
                                 &c->tilt_arm_since, now, ORC_TILT_PERSIST_MS);
    c->tilt_drive_judged = persist(!k->imu_fault && tilt > ORC_TILT_DRIVE_CDEG, &c->tilt_drive_active,
                                   &c->tilt_drive_since, now, ORC_TILT_PERSIST_MS);
    k->deploy_forbidden = c->tilt_arm_judged || k->imu_fault;
    k->link_ok = orc_op_link_ok(c, now);
}

/* First stale source that matters in state st, or ORC_SRC_COUNT. */
static orc_src_t stale_source(const orc_ctx_t *c, orc_state_t st, uint32_t now)
{
    for (int s = 0; s < ORC_SRC_COUNT; s++) {
        if ((src_required_states((orc_src_t)s) & S(st)) && !orc_src_fresh(c, (orc_src_t)s, now)) {
            return (orc_src_t)s;
        }
    }
#if ORC_PHASE1
    /* head VESC: powered by TOOL_EN (relay KHD) only in WEED; watched once it has had time to boot */
    if (st == ORC_ST_WEED && c->out.tool_enable && ELAPSED(now, c->weed.head_power_on_ms) >= ORC_HEAD_BOOT_MS &&
        !orc_src_fresh(c, ORC_SRC_HEAD, now)) {
        return ORC_SRC_HEAD;
    }
#endif
    return ORC_SRC_COUNT;
}

static orc_cause_t src_cause(orc_src_t s, uint8_t *detail)
{
    *detail = 0;
    switch (s) {
    case ORC_SRC_SBC_HB: return ORC_C_SBC_TIMEOUT;
    case ORC_SRC_POWER_HB: return ORC_C_POWER_HB_TIMEOUT;
    case ORC_SRC_POWER_BUS: *detail = 1; return ORC_C_POWER_HB_TIMEOUT;
    case ORC_SRC_IMU: return ORC_C_IMU_TIMEOUT;
    case ORC_SRC_TOOL: return ORC_C_TOOL_TIMEOUT;
#if ORC_PHASE1
    case ORC_SRC_SLIDE: return ORC_C_SLIDE_TIMEOUT;
    case ORC_SRC_HEAD: return ORC_C_HEAD_TIMEOUT;
#endif
    default:
        if (s >= ORC_SRC_VESC0 && s <= ORC_SRC_VESC5) {
            *detail = (uint8_t)(s - ORC_SRC_VESC0);
            return ORC_C_VESC_TIMEOUT;
        }
        *detail = (uint8_t)(s - ORC_SRC_MKS0);
        return ORC_C_MKS_TIMEOUT;
    }
}

/* ------------------------------------------------------------------------------------- */
/* transitions                                                                            */
/* ------------------------------------------------------------------------------------- */
static bool is_stop(orc_state_t s)
{
    return s == ORC_ST_SAFE_STOP_CAT0 || s == ORC_ST_SAFE_STOP_CAT1 || s == ORC_ST_FAULT;
}

static void enter(orc_ctx_t *c, orc_state_t to, orc_cause_t cause, uint8_t detail, uint32_t now)
{
    if (!orc_transition_allowed(c->state, to)) {
        /* code defect guard: never take an unlisted edge, stop instead */
        detail = (uint8_t)((c->state << 4) | (to & 0x0F));
        cause = ORC_C_FORBIDDEN_TRANSITION;
        to = ORC_ST_FAULT;
        if (c->state == ORC_ST_FAULT) {
            return;
        }
    }
    orc_state_t from = c->state;
    if (is_stop(to) && !is_stop(from)) {
        c->arm_active_at_stop = c->out.arm_power_enable;
    }
    if (is_stop(to) || to == ORC_ST_INOPERABLE) {
        c->last_req = REQ_UNKNOWN; /* operator must release and press again */
        c->pending_req = ORC_REQ_NONE;
    }
    if (to != ORC_ST_ARM && to != ORC_ST_TOOL) {
        c->stow_only = false;
    }
    if (c->state != to) {
        /* weeder sub-state starts over on every state change (phase 1) */
        c->weed.slide = ORC_SL_OFF;
        c->weed.feeler_released = false;
        c->weed.return_travel_um = 0;
        c->weed.homing_active = false;
    }
    if (to == ORC_ST_FAULT) {
        /* the cause is now recorded; monitors re-latch it next tick if the condition persists */
        c->trip_cause = ORC_C_NONE;
        c->pc_timeout = false;
    }
    c->state = to;
    c->cause = cause;
    c->cause_detail = detail;
    c->entered_ms = now;
    log_event(c, (to == ORC_ST_FAULT) ? ORC_LOG_FAULT : ORC_LOG_TRANSITION, cause, detail, now);
}

typedef struct {
    orc_cause_t cause;
    uint8_t detail;
} why_t;

static why_t fault_trigger(orc_ctx_t *c, const orc_inputs_t *in, const cond_t *k, uint32_t now)
{
    why_t w = {ORC_C_NONE, 0};
    if (c->wd_tripped) {
        w.cause = ORC_C_WATCHDOG;
    } else if (c->trip_cause != ORC_C_NONE) {
        w.cause = c->trip_cause; /* latched by residual/K1 monitors or time checks */
        w.detail = c->trip_detail;
    } else if (k->ov) {
        w.cause = ORC_C_OVERVOLTAGE;
    } else if (k->oc) {
        w.cause = ORC_C_OVERCURRENT;
    } else if (k->ot) {
        w.cause = ORC_C_OVERTEMP;
        w.detail = k->ot_index;
    } else if (in->driver_fault_mask != 0u) {
        w.cause = ORC_C_DRIVER_FAULT;
        w.detail = in->driver_fault_mask;
    } else if (in->power_fault_flags != 0u) {
        w.cause = ORC_C_DRIVER_FAULT;
        w.detail = 0x80u;
    } else if (in->tool_fault_flags != 0u && c->state == ORC_ST_TOOL) {
        w.cause = ORC_C_DRIVER_FAULT;
        w.detail = 0x40u;
    } else if (ORC_PHASE1 && in->slide_fault) {
        w.cause = ORC_C_WEEDER_FAULT;
        w.detail = 1;
    } else if (c->pc_timeout) {
        w.cause = ORC_C_PRECHARGE_TIMEOUT;
    } else if (c->state == ORC_ST_INOPERABLE && !in->self_test_ok &&
               ELAPSED(now, c->entered_ms) >= ORC_SELF_TEST_TIMEOUT_MS) {
        w.cause = ORC_C_SELF_TEST_TIMEOUT;
    } else if ((c->state == ORC_ST_SAFE_STOP_CAT0 || c->state == ORC_ST_SAFE_STOP_CAT1) &&
               !(wheels_stopped(in) && arm_stopped(in)) && ELAPSED(now, c->entered_ms) >= ORC_SAFE_STOP_TIMEOUT_MS) {
        w.cause = ORC_C_SAFE_STOP_TIMEOUT;
    }
    return w;
}

/* S9 transport pose: phase 2 arm stowed (SF-08), phase 1 weeder slide on its home (stow) switch */
static bool stowed(const orc_inputs_t *in)
{
    return ORC_PHASE1 ? in->slide_home_sw : in->arm_stowed;
}

/* tool power sensed: phase 2 pruner node, phase 1 head relay read-back or head still turning */
static bool tool_powered(const orc_inputs_t *in)
{
#if ORC_PHASE1
    return in->tool_power_sensed || head_turning(in);
#else
    return in->tool_power_sensed;
#endif
}

/* E6 charge-port cover nodes that read open (ORC_CHAIN_D_*) */
static uint8_t cover_open_bits(const orc_inputs_t *in)
{
    return (uint8_t)((in->chg_node_closed[0] ? 0u : ORC_CHAIN_D_COVER1) |
                     (in->chg_node_closed[1] ? 0u : ORC_CHAIN_D_COVER2));
}

/* Reasons to stop in state st. cat0 is set when the arm must stop without a ramp. */
static why_t stop_trigger(const orc_ctx_t *c, const orc_inputs_t *in, const cond_t *k, orc_state_t st,
                          uint32_t now, bool *cat0)
{
    why_t w = {ORC_C_NONE, 0};
    *cat0 = false;
    bool motion = (S(st) & MOTION) != 0u;
    bool arm_on = !ORC_PHASE1 && (st == ORC_ST_ARM || st == ORC_ST_TOOL);

    if (!in->sr_drive_closed || !in->sr_arm_closed) {
        w.cause = ORC_C_ESTOP_CHAIN;
        w.detail = cover_open_bits(in); /* names the charge-port cover when it opened the chain */
        return w;
    }
    /* CAT0 group: arm cannot be ramped under control */
    if (k->uv) {
        *cat0 = true;
        w.cause = ORC_C_UNDERVOLTAGE;
        return w;
    }
    if (!ORC_PHASE1 && (arm_on || st == ORC_ST_SAFE_STOP_CAT1) && !in->position_trust_ok) {
        *cat0 = true;
        w.cause = ORC_C_POSITION_TRUST;
        return w;
    }
    orc_src_t s = stale_source(c, st, now);
    if (s >= ORC_SRC_MKS0 && s <= ORC_SRC_MKS5) {
        *cat0 = true;
        w.cause = src_cause(s, &w.detail);
        return w;
    }
    if (st == ORC_ST_SAFE_STOP_CAT1) {
        return w; /* already stopping; only escalation to CAT0 matters */
    }
    /* CAT1 group */
    if (motion && !k->link_ok) {
        w.cause = ORC_C_OP_LINK_LOSS;
        return w;
    }
    if (s != ORC_SRC_COUNT) {
        w.cause = src_cause(s, &w.detail);
        return w;
    }
    if ((motion || st == ORC_ST_READY) && in->charger_connected) {
        w.cause = ORC_C_CHARGER;
        w.detail = cover_open_bits(in);
        return w;
    }
    if (arm_on && !c->stow_only && k->deploy_forbidden) {
        w.cause = k->imu_fault ? ORC_C_IMU_FAULT : ORC_C_TILT_ARM;
        return w;
    }
#if ORC_PHASE1
    if (st == ORC_ST_WEED) {
        /* SF-15: swing-away arm hit something. SF-05: weeding above 15 deg (or without IMU) is not allowed */
        if (in->swing_tripped) {
            w.cause = ORC_C_SWING_TRIP;
        } else if (k->deploy_forbidden) {
            w.cause = k->imu_fault ? ORC_C_IMU_FAULT : ORC_C_TILT_ARM;
        }
        return w;
    }
#endif
    if (st == ORC_ST_DRIVE) {
        if (k->imu_fault) {
            w.cause = ORC_C_IMU_FAULT;
        } else if (c->tilt_drive_judged) {
            w.cause = ORC_C_TILT_DRIVE;
        } else if (!stowed(in)) {
            w.cause = ORC_C_ARM_NOT_STOWED; /* phase 1: weeder slide not on the home (stow) switch */
        } else if (tool_powered(in)) {
            w.cause = ORC_C_GUARD;
            w.detail = 5;
        }
    }
    return w;
}

/* Guard result: cause NONE = accepted. detail for ORC_C_GUARD:
 * 1 not stopped, 2 main power not ready, 3 self test, 4 tool not latched / hold, 5 tool powered,
 * 6 request not valid in this state, 7 fault still active, 8 24V_A not up (ARM), 9 not in this build phase,
 * 10 weeder not parked (WEED -> READY) */
static why_t guard(orc_ctx_t *c, const orc_inputs_t *in, const cond_t *k, uint8_t req, orc_state_t *to,
                   uint32_t now)
{
    why_t w = {ORC_C_NONE, 0};
    orc_state_t st = c->state;
    bool stopped = wheels_stopped(in) && arm_stopped(in);
    bool cat0;
    *to = st;

#define REJECT(cz, d)            \
    do {                         \
        w.cause = (cz);          \
        w.detail = (uint8_t)(d); \
        return w;                \
    } while (0)

    switch (req) {
    case ORC_REQ_ENABLE:
        if (st != ORC_ST_INOPERABLE) REJECT(ORC_C_GUARD, 6);
        if (!in->self_test_ok) REJECT(ORC_C_GUARD, 3);
        if (!in->sr_drive_closed || !in->sr_arm_closed) REJECT(ORC_C_ESTOP_CHAIN, cover_open_bits(in));
        if (!in->indicator_ok) REJECT(ORC_C_INDICATOR_FAULT, 0);
        if (in->charger_connected) REJECT(ORC_C_CHARGER, cover_open_bits(in));
        if (!k->link_ok) REJECT(ORC_C_OP_LINK_LOSS, 0);
        if (!orc_src_fresh(c, ORC_SRC_SBC_HB, now)) REJECT(ORC_C_SBC_TIMEOUT, 0);
        *to = ORC_ST_READY;
        return w;
    case ORC_REQ_DISABLE:
        if (st != ORC_ST_READY) REJECT(ORC_C_GUARD, 6);
        *to = ORC_ST_INOPERABLE;
        return w;
    case ORC_REQ_DRIVE:
    case ORC_REQ_ARM: {
        if (ORC_PHASE1 && req == ORC_REQ_ARM) REJECT(ORC_C_GUARD, 9); /* no arm in phase 1 */
        if (st != ORC_ST_READY) REJECT(ORC_C_GUARD, 6);
        orc_state_t target = (req == ORC_REQ_DRIVE) ? ORC_ST_DRIVE : ORC_ST_ARM;
        if (!in->indicator_ok) REJECT(ORC_C_INDICATOR_FAULT, 0);
        if (c->pc != ORC_PC_ON || !in->k1_closed) REJECT(ORC_C_GUARD, 2);
        if (req == ORC_REQ_DRIVE) {
            if (!stopped) REJECT(ORC_C_GUARD, 1);
            if (!stowed(in)) REJECT(ORC_C_ARM_NOT_STOWED, 0);
            if (tool_powered(in)) REJECT(ORC_C_GUARD, 5);
        } else {
            if (!wheels_stopped(in)) REJECT(ORC_C_GUARD, 1);
            if (!in->arm_rail_ok) REJECT(ORC_C_GUARD, 8); /* collapse is not judged during start-up */
            if (!in->position_trust_ok) REJECT(ORC_C_POSITION_TRUST, 0);
        }
        bool saved_stow = c->stow_only;
        c->stow_only = (target == ORC_ST_ARM) && k->deploy_forbidden; /* SF-05 fold-only entry */
        why_t s = stop_trigger(c, in, k, target, now, &cat0);
        if (s.cause != ORC_C_NONE) {
            c->stow_only = saved_stow;
            return s;
        }
        *to = target;
        return w;
    }
#if ORC_PHASE1
    case ORC_REQ_WEED: {
        if (st != ORC_ST_READY) REJECT(ORC_C_GUARD, 6);
        if (!in->indicator_ok) REJECT(ORC_C_INDICATOR_FAULT, 0);
        if (c->pc != ORC_PC_ON || !in->k1_closed) REJECT(ORC_C_GUARD, 2);
        if (!stopped) REJECT(ORC_C_GUARD, 1);
        if (in->swing_tripped) REJECT(ORC_C_SWING_TRIP, 0);
        why_t s = stop_trigger(c, in, k, ORC_ST_WEED, now, &cat0);
        if (s.cause != ORC_C_NONE) return s;
        *to = ORC_ST_WEED;
        return w;
    }
#endif
    case ORC_REQ_TOOL:
        if (ORC_PHASE1) REJECT(ORC_C_GUARD, 9);
        if (st != ORC_ST_ARM) REJECT(ORC_C_GUARD, 6);
        if (c->stow_only) REJECT(ORC_C_TILT_ARM, 0);
        if (!in->tool_latched || !c->op.tool_hold) REJECT(ORC_C_GUARD, 4);
        if (!orc_src_fresh(c, ORC_SRC_TOOL, now)) REJECT(ORC_C_TOOL_TIMEOUT, 0);
        *to = ORC_ST_TOOL;
        return w;
    case ORC_REQ_IDLE:
        if (st == ORC_ST_TOOL) {
            *to = ORC_ST_ARM;
            return w;
        }
#if ORC_PHASE1
        if (st == ORC_ST_WEED) {
            if (!stopped) REJECT(ORC_C_GUARD, 1);
            if (!in->slide_home_sw || head_turning(in)) REJECT(ORC_C_GUARD, 10); /* parked, head stopped */
            *to = ORC_ST_READY;
            return w;
        }
#endif
        if (st != ORC_ST_DRIVE && st != ORC_ST_ARM) REJECT(ORC_C_GUARD, 6);
        if (!stopped) REJECT(ORC_C_GUARD, 1);
        *to = ORC_ST_READY;
        return w;
    case ORC_REQ_RESUME: {
        if (st != ORC_ST_SAFE_STOP_CAT0 && st != ORC_ST_SAFE_STOP_CAT1) REJECT(ORC_C_GUARD, 6);
        if (!stopped) REJECT(ORC_C_GUARD, 1);
        if (!k->link_ok) REJECT(ORC_C_OP_LINK_LOSS, 0);
        why_t s = stop_trigger(c, in, k, ORC_ST_READY, now, &cat0);
        if (s.cause != ORC_C_NONE) return s;
        if (in->charger_connected) REJECT(ORC_C_CHARGER, 0);
        *to = ORC_ST_READY;
        return w;
    }
    case ORC_REQ_RESET: {
        if (st != ORC_ST_FAULT) REJECT(ORC_C_GUARD, 6);
        if (!stopped) REJECT(ORC_C_GUARD, 1);
        why_t f = fault_trigger(c, in, k, now);
        if (f.cause != ORC_C_NONE) {
            w.cause = ORC_C_GUARD;
            w.detail = 7;
            return w;
        }
        *to = ORC_ST_INOPERABLE;
        return w;
    }
    case ORC_REQ_STOP:
        if (!(S(st) & (S(ORC_ST_READY) | MOTION))) REJECT(ORC_C_GUARD, 6);
        *to = ORC_ST_SAFE_STOP_CAT1;
        return w;
    default:
        REJECT(ORC_C_GUARD, 6);
    }
#undef REJECT
}

/* ------------------------------------------------------------------------------------- */
/* outputs                                                                                */
/* ------------------------------------------------------------------------------------- */
static int32_t mmps_to_erpm(int32_t v_mmps)
{
    /* erpm = v / r * 60 / (2 pi) * ratio * pole_pairs ; r in mm */
    int64_t num = (int64_t)v_mmps * 60 * ORC_DRIVE_RATIO * ORC_MOTOR_POLE_PAIRS * 1000000LL;
    int64_t den = (int64_t)6283185 * ORC_WHEEL_RADIUS_MM;
    return (int32_t)(num / den);
}

static int32_t slew(int32_t cur, int32_t target, int32_t step)
{
    if (target > cur + step) return cur + step;
    if (target < cur - step) return cur - step;
    return target;
}

/* vmax: fastest wheel side, mm/s. allow_reverse false: v < 0 is cut to 0 (weeding: the feeler only looks ahead). */
static void drive_outputs(orc_ctx_t *c, orc_outputs_t *o, bool link_ok, uint32_t dt_ms, int32_t vmax,
                          bool allow_reverse)
{
    int32_t vl = 0, vr = 0;
    if (link_ok && c->op.deadman) {
        int32_t v = c->op.v_mmps;
        if (!allow_reverse && v < 0) v = 0;
        int32_t dw = (int32_t)(((int64_t)c->op.w_mradps * ORC_TRACK_WIDTH_MM) / 2000);
        vl = v - dw;
        vr = v + dw;
        int32_t m = iabs32(vl) > iabs32(vr) ? iabs32(vl) : iabs32(vr);
        if (m > vmax) {
            vl = (int32_t)((int64_t)vl * vmax / m);
            vr = (int32_t)((int64_t)vr * vmax / m);
        }
    }
    int32_t step = (int32_t)((ORC_MAX_ACCEL_MMPS2 * (dt_ms ? dt_ms : 1u)) / 1000u);
    if (step < 1) step = 1;
    c->v_left_mmps = slew(c->v_left_mmps, vl, step);
    c->v_right_mmps = slew(c->v_right_mmps, vr, step);
    int32_t el = mmps_to_erpm(c->v_left_mmps), er = mmps_to_erpm(c->v_right_mmps);
    for (int i = 0; i < 3; i++) {
        o->wheel_erpm_cmd[i] = el;
        o->wheel_erpm_cmd[3 + i] = er;
    }
    o->wheel_brake_release = true;
    o->vesc_brake = false;
}

static void wheels_stop(orc_ctx_t *c, orc_outputs_t *o)
{
    c->v_left_mmps = c->v_right_mmps = 0;
    for (int i = 0; i < 6; i++) o->wheel_erpm_cmd[i] = 0;
    o->wheel_brake_release = false; /* spring brakes engage */
    o->vesc_brake = true;           /* electrical braking starts at the same tick */
}

static void arm_track(orc_ctx_t *c, orc_outputs_t *o, uint32_t now, const orc_inputs_t *in)
{
    o->arm_power_enable = true;
    bool powered_long_enough = c->out.arm_power_enable &&
                               ELAPSED(now, c->arm_power_on_ms) >= ORC_ARM_BRAKE_RELEASE_DELAY_MS;
    o->arm_brake_release = powered_long_enough;
    o->arm_speed_permille = 1000;
    if (powered_long_enough && c->arm_cmd_valid) {
        o->arm_mode = ORC_ARM_TRACK;
        memcpy(o->arm_target_cdeg, c->arm_cmd.target_cdeg, sizeof o->arm_target_cdeg);
    } else {
        o->arm_mode = ORC_ARM_HOLD;
        memcpy(o->arm_target_cdeg, in->joint_pos_cdeg, sizeof o->arm_target_cdeg);
    }
}

/* Arm part of a stop. ramp=true: CAT1 controlled ramp then brake. */
static void arm_stop(orc_ctx_t *c, orc_outputs_t *o, uint32_t now, bool ramp, const orc_inputs_t *in)
{
    memcpy(o->arm_target_cdeg, in->joint_pos_cdeg, sizeof o->arm_target_cdeg);
    if (!c->arm_active_at_stop) {
        o->arm_mode = ORC_ARM_OFF;
        return; /* brakes already engaged, nothing powered (power-hold rule may still apply) */
    }
    uint32_t t = ELAPSED(now, c->entered_ms);
    if (ramp && c->state == ORC_ST_SAFE_STOP_CAT1 && t < ORC_CAT1_RAMP_MS) {
        o->arm_power_enable = true;
        o->arm_brake_release = c->out.arm_brake_release;
        o->arm_mode = ORC_ARM_RAMP;
        o->arm_speed_permille = (uint16_t)(1000u - (1000u * t) / ORC_CAT1_RAMP_MS);
        if (c->arm_cmd_valid) {
            memcpy(o->arm_target_cdeg, c->arm_cmd.target_cdeg, sizeof o->arm_target_cdeg);
        }
        return;
    }
    o->arm_mode = ORC_ARM_HOLD;
    o->arm_speed_permille = 0;
    o->arm_brake_release = false; /* power-hold rule below keeps DRV_EN until brakes grip */
}

static void state_outputs(orc_ctx_t *c, orc_outputs_t *o, const orc_inputs_t *in, const cond_t *k,
                          uint32_t now, uint32_t dt)
{
    switch (c->state) {
    case ORC_ST_DRIVE:
        drive_outputs(c, o, k->link_ok, dt, ORC_MAX_SPEED_MMPS, true);
        break;
#if ORC_PHASE1
    case ORC_ST_WEED:
        drive_outputs(c, o, k->link_ok, dt, ORC_WEED_MAX_SPEED_MMPS, false); /* S22, SF-15 dodge timing */
        break;
#endif
    case ORC_ST_ARM:
        wheels_stop(c, o);
        arm_track(c, o, now, in);
        break;
    case ORC_ST_TOOL:
        wheels_stop(c, o);
        arm_track(c, o, now, in);
        o->tool_enable = k->link_ok && c->op.tool_hold && in->tool_latched;
        break;
    case ORC_ST_SAFE_STOP_CAT1:
        wheels_stop(c, o);
        arm_stop(c, o, now, true, in);
        break;
    case ORC_ST_SAFE_STOP_CAT0:
    case ORC_ST_FAULT:
        wheels_stop(c, o);
        arm_stop(c, o, now, false, in);
        break;
    case ORC_ST_READY:
    case ORC_ST_INOPERABLE:
    default:
        wheels_stop(c, o);
        o->vesc_brake = (c->state == ORC_ST_READY);
        memcpy(o->arm_target_cdeg, in->joint_pos_cdeg, sizeof o->arm_target_cdeg);
        break;
    }

    /* D9 power-hold rule: when the arm brake is (re)engaged, DRV_EN stays on until the brake grips */
    if (c->out.arm_brake_release && !o->arm_brake_release) {
        c->arm_brake_at_ms = now;
        c->arm_brake_cmd_engaged = true;
    }
    if (!o->arm_power_enable && c->out.arm_power_enable && c->arm_brake_cmd_engaged &&
        ELAPSED(now, c->arm_brake_at_ms) < ORC_ARM_POWER_OFF_AFTER_BRAKE_MS) {
        o->arm_power_enable = true;
        o->arm_mode = ORC_ARM_HOLD;
    }
    if (o->arm_brake_release) {
        c->arm_brake_cmd_engaged = false;
    }
    if (o->arm_power_enable && !c->out.arm_power_enable) {
        c->arm_power_on_ms = now;
    }
}

#if ORC_PHASE1
/* wheel erpm (core convention, + = forward on both sides) -> mm/s */
static int32_t erpm_to_mmps(int32_t erpm)
{
    int64_t num = (int64_t)erpm * 6283185LL * ORC_WHEEL_RADIUS_MM;
    int64_t den = 60LL * ORC_DRIVE_RATIO * ORC_MOTOR_POLE_PAIRS * 1000000LL;
    return (int32_t)(num / den);
}

static int32_t forward_mmps(const orc_inputs_t *in)
{
    int64_t sum = 0;
    for (int i = 0; i < 6; i++) {
        sum += in->wheel_erpm[i];
    }
    return erpm_to_mmps((int32_t)(sum / 6));
}

/* Phase 1 side weeder (SF-15, docs/weeder-design.md). Runs after state_outputs and owns the slide, the head and
 * TOOL_EN, which in phase 1 drives the head relay KHD (head VESC power, in series with KT / SR channel B).
 *   WEED, slide not homed      HOMING: the gateway creeps inward to the home switch, head off
 *   WEED, head not allowed     PARK: slide to the stow switch, head brake. Head allowed = link, hold switch
 *                              (tool_hold), weeder command, swing arm home, head VESC booted and reporting
 *   WEED, head allowed         TRACK: slide on the operator target. Feeler hit -> DODGE (target - 305 mm) until
 *                              the robot has travelled ORC_WEED_RETURN_MM after the feeler let go
 *   any other state            OFF: slide disabled (motor brake), head brake, KHD opens once the head has stopped
 *                              or ORC_HEAD_BRAKE_WINDOW_MS has passed */
static void weeder_outputs(orc_ctx_t *c, orc_outputs_t *o, const orc_inputs_t *in, const cond_t *k, uint32_t now,
                           uint32_t dt)
{
    orc_state_t st = c->state;
    bool weed = st == ORC_ST_WEED;
    o->weeder_mode = (uint8_t)(weed ? ORC_WM_WEED : (st == ORC_ST_DRIVE ? ORC_WM_PATROL : ORC_WM_OFF));

    bool power_want = weed && k->link_ok && !in->swing_tripped;
    bool booted = c->out.tool_enable && ELAPSED(now, c->weed.head_power_on_ms) >= ORC_HEAD_BOOT_MS;
    bool head_fresh = orc_src_fresh(c, ORC_SRC_HEAD, now);

    orc_slide_mode_t sl = ORC_SL_OFF;
    bool run = false;
    int32_t tgt = c->weed.cmd_valid ? c->weed.cmd.slide_target_mm : ORC_SLIDE_STOW_MM;
    if (weed && !in->slide_homed) {
        sl = ORC_SL_HOMING;
        if (!c->weed.homing_active) {
            c->weed.homing_active = true;
            c->weed.homing_since = now;
        } else if (ELAPSED(now, c->weed.homing_since) >= ORC_SLIDE_HOME_TIMEOUT_MS && c->trip_cause == ORC_C_NONE) {
            c->trip_cause = ORC_C_WEEDER_FAULT; /* home switch never seen: drive, belt or switch fault */
            c->trip_detail = 3;
        }
    } else if (weed) {
        c->weed.homing_active = false;
        run = power_want && c->op.tool_hold && c->weed.cmd_valid && booted && head_fresh;
        if (!run) {
            sl = ORC_SL_PARK;
            c->weed.feeler_released = false;
            c->weed.return_travel_um = 0;
        } else if (in->feeler_hit) {
            sl = ORC_SL_DODGE; /* trunk ahead: pull the head in now */
            c->weed.feeler_released = false;
            c->weed.return_travel_um = 0;
        } else if (c->weed.slide == ORC_SL_DODGE) {
            sl = ORC_SL_DODGE;
            c->weed.feeler_released = true;
            c->weed.return_travel_um += forward_mmps(in) * (int32_t)dt; /* mm/s x ms = um */
            if (c->weed.return_travel_um >= (int32_t)ORC_WEED_RETURN_MM * 1000) {
                sl = ORC_SL_TRACK; /* trunk is behind the head: back out to the target */
                c->weed.feeler_released = false;
                c->weed.return_travel_um = 0;
            }
        } else {
            sl = ORC_SL_TRACK;
        }
    }
    c->weed.slide = sl;
    int32_t dodge = tgt - ORC_WEED_RETRACT_MM;
    if (dodge < ORC_SLIDE_MIN_MM) dodge = ORC_SLIDE_MIN_MM;
    c->weed.dodge_target_mm = (int16_t)dodge;
    int32_t target = in->slide_pos_mm; /* OFF, HOMING: the gateway holds or creeps */
    if (sl == ORC_SL_PARK) target = ORC_SLIDE_STOW_MM;
    if (sl == ORC_SL_TRACK) target = tgt;
    if (sl == ORC_SL_DODGE) target = dodge;
    o->slide_mode = (uint8_t)sl;
    o->slide_enable = sl != ORC_SL_OFF;
    o->slide_target_mm = (int16_t)target;
    o->slide_speed_mmps = (sl == ORC_SL_HOMING) ? ORC_SLIDE_HOME_SPEED_MMPS : ORC_SLIDE_SPEED_MMPS;

    /* head: run on the command speed, otherwise brake (VESC SET_CURRENT_BRAKE) */
    int32_t rpm = (c->weed.cmd.head_rpm != 0u) ? c->weed.cmd.head_rpm : ORC_HEAD_RPM_DEFAULT;
    o->head_brake = !run;
    o->head_erpm_cmd = run ? orc_head_rpm_to_erpm(rpm) : 0;

    /* TOOL_EN = head relay KHD. Kept closed after a stop only while the head still turns (active braking needs VESC
     * power) and at most ORC_HEAD_BRAKE_WINDOW_MS. An SR stop opens KT anyway and the head coasts (category 0). */
    if (power_want) {
        o->tool_enable = true;
        c->weed.head_stopping = false;
    } else if (c->out.tool_enable && head_turning(in) && in->sr_drive_closed) {
        if (!c->weed.head_stopping) {
            c->weed.head_stopping = true;
            c->weed.head_stop_since = now;
        }
        o->tool_enable = ELAPSED(now, c->weed.head_stop_since) < ORC_HEAD_BRAKE_WINDOW_MS;
    } else {
        o->tool_enable = false;
        c->weed.head_stopping = false;
    }
    if (o->tool_enable && !c->out.tool_enable) {
        c->weed.head_power_on_ms = now;
    }

    uint8_t f = 0;
    if (in->slide_homed) f |= ORC_WF_HOMED;
    if (in->slide_home_sw) f |= ORC_WF_HOME_SW;
    if (in->feeler_hit) f |= ORC_WF_FEELER;
    if (in->swing_tripped) f |= ORC_WF_SWING;
    if (run) f |= ORC_WF_HEAD_RUN;
    if (head_turning(in)) f |= ORC_WF_HEAD_TURNING;
    if (!orc_src_fresh(c, ORC_SRC_SLIDE, now)) f |= ORC_WF_SLIDE_STALE;
    if (!head_fresh) f |= ORC_WF_HEAD_STALE;
    o->weeder_flags = f;
}
#endif

static void precharge(orc_ctx_t *c, orc_outputs_t *o, const orc_inputs_t *in, uint32_t now)
{
    bool want = (S(c->state) & POWERED) != 0u && in->sr_drive_closed;
    if (!want) {
        c->pc = ORC_PC_OFF;
    } else if (c->pc == ORC_PC_OFF) {
        c->pc = ORC_PC_PRECHARGE;
        c->pc_since = now;
    } else if (c->pc == ORC_PC_PRECHARGE) {
        uint32_t need = ((uint32_t)in->v_pack_cv * ORC_PRECHARGE_RATIO_PERMILLE) / 1000u;
        if (in->v_pack_cv >= ORC_UNDERVOLT_CV && in->v_after_k1_cv >= need) {
            c->pc = ORC_PC_ON;
        } else if (ELAPSED(now, c->pc_since) >= ORC_PRECHARGE_TIMEOUT_MS) {
            c->pc_timeout = true;
            c->pc = ORC_PC_OFF;
        }
    }
    o->k2_precharge = c->pc == ORC_PC_PRECHARGE;
    o->k1_coil = c->pc == ORC_PC_ON;
}

/* Residual voltage and K1 monitors (safety-circuit 2, 2026-11-07). Reference time is the tick the
 * cut was commanded or the SR output read open. */
static void residual_monitors(orc_ctx_t *c, const orc_outputs_t *o, const orc_inputs_t *in, uint32_t now)
{
    bool off[ORC_RAIL_COUNT];
    off[ORC_RAIL_WHEEL_BRAKE] = !in->sr_drive_closed || !o->wheel_brake_release;
    off[ORC_RAIL_ARM_BRAKE] = !in->sr_arm_closed || !o->arm_brake_release;
    /* 24V_A falls when either leg of the DC-DC remote on/off opens (SR channel B or the MCU leg, PSB Q17).
     * Checking the MCU leg here is the diagnostic for a shorted Q17 / U10 output. */
    off[ORC_RAIL_24VA_PRE] = !in->sr_arm_closed || !o->arm_dcdc_enable;
    off[ORC_RAIL_24VA_BANK] = !in->sr_arm_closed || !o->arm_dcdc_enable;
    off[ORC_RAIL_J2_PRE] = !in->sr_arm_closed;
    off[ORC_RAIL_J2_BANK] = !in->sr_arm_closed;
    static const uint32_t deadline[ORC_RAIL_COUNT] = {ORC_RESIDUAL_BRAKE_MS, ORC_RESIDUAL_BRAKE_MS,
                                                      ORC_RESIDUAL_PRE_DIODE_MS, ORC_RESIDUAL_BANK_MS,
                                                      ORC_RESIDUAL_PRE_DIODE_MS, ORC_RESIDUAL_BANK_MS};
    for (int r = 0; r < ORC_RAIL_COUNT; r++) {
        bool late = persist(off[r], &c->rail_off_active[r], &c->rail_off_since[r], now, deadline[r]);
        if (late && in->rail_cv[r] > ORC_RESIDUAL_LIMIT_CV && c->trip_cause == ORC_C_NONE) {
            c->trip_cause = ORC_C_RESIDUAL_VOLTAGE;
            c->trip_detail = (uint8_t)r;
        }
    }
    bool k1_should_open = !in->sr_drive_closed || !o->k1_coil;
    if (persist(k1_should_open, &c->k1_open_active, &c->k1_open_since, now, ORC_K1_OPEN_CHECK_MS) &&
        in->k1_closed && c->trip_cause == ORC_C_NONE) {
        c->trip_cause = ORC_C_K1_STUCK;
        c->trip_detail = 0;
    }
}

/* 24V_A collapse (2026-11-18). 24V_A should be up when both SR channel groups are closed, K1 is closed, the MCU
 * kept the DC-DC enabled last tick and the bus is above the undervoltage limit. The SR delayed channel B (DC-DC
 * remote on/off) opens only 0.25 s after the undelayed channels, so a chain stop always makes "expected" false
 * before the DC-DC is switched off: a normal relay-open shutdown never counts. The sense is on A_IN (before the
 * ideal diode), so an unexpected collapse is seen while the 141 mF bank still powers the drivers for 114 ms:
 * judgement 10 ms + DRV_EN power-hold 60 ms fit inside it (D9). */
static void arm_rail_monitor(orc_ctx_t *c, const orc_inputs_t *in, uint32_t now)
{
    if (ORC_PHASE1) {
        return; /* no arm DC-DC in phase 1 (PSB DNP variant): 24V_A is never expected, a low sense is normal */
    }
    bool expected = in->sr_drive_closed && in->sr_arm_closed && in->k1_closed && c->out.arm_dcdc_enable &&
                    in->v_after_k1_cv >= ORC_UNDERVOLT_CV;
    bool settled = persist(expected, &c->a24_exp_active, &c->a24_exp_since, now, ORC_A24_STARTUP_MS);
    bool lost = persist(settled && !in->arm_rail_ok, &c->a24_low_active, &c->a24_low_since, now,
                        ORC_A24_COLLAPSE_MS);
    if (lost && c->trip_cause == ORC_C_NONE) {
        uint32_t v = in->rail_cv[ORC_RAIL_24VA_PRE] / 100u; /* ADC view: tells a real collapse from a sense fault */
        c->trip_cause = ORC_C_ARM_RAIL_COLLAPSE;
        c->trip_detail = (uint8_t)(v > 255u ? 255u : v);
    }
}

static void watchdog(orc_ctx_t *c, orc_outputs_t *o, uint32_t now)
{
    for (int t = 0; t < (int)ORC_WD_TASK_MAX; t++) {
        if (c->wd[t].registered && ELAPSED(now, c->wd[t].last_ms) > c->wd[t].max_gap_ms && !c->wd_tripped) {
            c->wd_tripped = true;
            log_event(c, ORC_LOG_WATCHDOG, ORC_C_WATCHDOG, (uint8_t)t, now);
        }
    }
    bool pulse = !c->wd_tripped && c->state != ORC_ST_FAULT;
    if (pulse && ELAPSED(now, c->kw_toggled_ms) >= ORC_KW_HALF_PERIOD_MS) {
        c->kw_level = !c->kw_level;
        c->kw_toggled_ms = now;
    }
    o->kw_pulse = c->kw_level;
    o->iwdg_feed = !c->wd_tripped; /* a software integrity fault resets the MCU via IWDG */
}

static uint8_t fault_flags_for(orc_cause_t cz)
{
    switch (cz) {
    case ORC_C_OP_LINK_LOSS: return ORC_FF_OP_LINK;
    case ORC_C_SBC_TIMEOUT: case ORC_C_POWER_HB_TIMEOUT: case ORC_C_IMU_TIMEOUT:
    case ORC_C_VESC_TIMEOUT: case ORC_C_MKS_TIMEOUT: case ORC_C_TOOL_TIMEOUT:
    case ORC_C_SLIDE_TIMEOUT: case ORC_C_HEAD_TIMEOUT:
        return ORC_FF_COMM;
    case ORC_C_ESTOP_CHAIN: return ORC_FF_ESTOP;
    case ORC_C_UNDERVOLTAGE: case ORC_C_OVERVOLTAGE: case ORC_C_OVERCURRENT: case ORC_C_OVERTEMP:
    case ORC_C_DRIVER_FAULT: case ORC_C_PRECHARGE_TIMEOUT: case ORC_C_K1_STUCK: case ORC_C_ARM_RAIL_COLLAPSE:
    case ORC_C_WEEDER_FAULT:
        return ORC_FF_ELECTRICAL;
    case ORC_C_TILT_ARM: case ORC_C_TILT_DRIVE: case ORC_C_IMU_FAULT: return ORC_FF_TILT;
    case ORC_C_WATCHDOG: case ORC_C_LOOP_OVERRUN: case ORC_C_BAD_TIME: return ORC_FF_WATCHDOG;
    case ORC_C_RESIDUAL_VOLTAGE: return ORC_FF_RESIDUAL;
    case ORC_C_NONE: case ORC_C_POWER_ON: case ORC_C_REQUEST: return 0u;
    default: return ORC_FF_OTHER;
    }
}

static orc_lamp_t lamp_for(orc_state_t s)
{
    switch (s) {
    case ORC_ST_READY: return ORC_LAMP_READY;
    case ORC_ST_DRIVE: case ORC_ST_ARM: return ORC_LAMP_ACTIVE;
    case ORC_ST_TOOL: return ORC_LAMP_TOOL;
#if ORC_PHASE1
    case ORC_ST_WEED: return ORC_LAMP_TOOL; /* head may turn: fast flashing amber + beeper */
#endif
    case ORC_ST_SAFE_STOP_CAT0: case ORC_ST_SAFE_STOP_CAT1: return ORC_LAMP_STOP;
    case ORC_ST_FAULT: return ORC_LAMP_FAULT;
    default: return ORC_LAMP_OFF;
    }
}

/* ------------------------------------------------------------------------------------- */
/* step                                                                                   */
/* ------------------------------------------------------------------------------------- */
const orc_outputs_t *orc_step(orc_ctx_t *c, const orc_inputs_t *in, uint32_t now)
{
    c->cur_in = in;
    uint32_t dt = ELAPSED(now, c->last_step_ms);
    if (c->started && dt > 0x80000000u) {
        if (c->trip_cause == ORC_C_NONE) {
            c->trip_cause = ORC_C_BAD_TIME; /* time went backwards */
            c->trip_detail = 0;
        }
        dt = 0;
    } else {
        if (c->started && dt > ORC_LOOP_OVERRUN_MS && c->trip_cause == ORC_C_NONE) {
            c->trip_cause = ORC_C_LOOP_OVERRUN;
            c->trip_detail = (uint8_t)(dt > 255u ? 255u : dt);
        }
        c->last_step_ms = now;
    }
    c->started = true;
    orc_wd_checkin(c, ORC_TASK_CTRL, now);
    memcpy(c->joint_pos_cdeg, in->joint_pos_cdeg, sizeof c->joint_pos_cdeg);

    cond_t k;
    update_conditions(c, in, now, &k);
    arm_rail_monitor(c, in, now);
    orc_state_t before = c->state;

    /* 3. faults */
    if (c->state != ORC_ST_FAULT) {
        why_t f = fault_trigger(c, in, &k, now);
        if (f.cause != ORC_C_NONE) {
            enter(c, ORC_ST_FAULT, f.cause, f.detail, now);
        }
    }

    /* 4. stops */
    if (c->state == before && c->state != ORC_ST_FAULT && c->state != ORC_ST_INOPERABLE &&
        c->state != ORC_ST_SAFE_STOP_CAT0) {
        bool cat0;
        why_t s = stop_trigger(c, in, &k, c->state, now, &cat0);
        if (s.cause != ORC_C_NONE) {
            if (c->state == ORC_ST_READY && !cat0 &&
                (s.cause == ORC_C_SBC_TIMEOUT || s.cause == ORC_C_CHARGER)) {
                enter(c, ORC_ST_INOPERABLE, s.cause, s.detail, now); /* nothing moving: power off */
            } else if (c->state == ORC_ST_SAFE_STOP_CAT1) {
                if (cat0) enter(c, ORC_ST_SAFE_STOP_CAT0, s.cause, s.detail, now);
            } else {
                enter(c, cat0 ? ORC_ST_SAFE_STOP_CAT0 : ORC_ST_SAFE_STOP_CAT1, s.cause, s.detail, now);
            }
        } else if (c->state == ORC_ST_TOOL && (!c->op.tool_hold || !in->tool_latched)) {
            enter(c, ORC_ST_ARM, ORC_C_TOOL_HOLD_RELEASED, 0, now); /* SF-09 */
        }
    }

    /* 5. operator request: edge-triggered, one per tick, never in the tick of another transition */
    if (c->pending_req != ORC_REQ_NONE) {
        uint8_t req = c->pending_req;
        c->pending_req = ORC_REQ_NONE;
        if (c->state != before) {
            log_event(c, ORC_LOG_REJECT, ORC_C_GUARD, req, now);
        } else {
            orc_state_t to;
            why_t g = guard(c, in, &k, req, &to, now);
            if (g.cause == ORC_C_NONE && to != c->state) {
                enter(c, to, ORC_C_REQUEST, req, now);
            } else if (g.cause != ORC_C_NONE) {
                log_event(c, ORC_LOG_REJECT, g.cause, (uint8_t)((req << 4) | (g.detail & 0x0F)), now);
            }
        }
    }

    /* 6. outputs */
    orc_outputs_t o;
    memset(&o, 0, sizeof o);
    state_outputs(c, &o, in, &k, now, dt);
#if ORC_PHASE1
    weeder_outputs(c, &o, in, &k, now, dt);
#endif
    precharge(c, &o, in, now);
    /* MCU leg of the arm DC-DC remote on/off. On only after K1 closed (the DC-DC never starts on the precharge
     * resistor), off in FAULT and INOPERABLE. PSB Q17 is in series with SR channel B: this can only cut.
     * Phase 1: no arm DC-DC (Q17 not fitted), always off. */
    o.arm_dcdc_enable = !ORC_PHASE1 && c->pc == ORC_PC_ON && (S(c->state) & POWERED) != 0u;

    /* 7. monitors that need this tick's outputs */
    residual_monitors(c, &o, in, now);

    /* 8. watchdog and status */
    watchdog(c, &o, now);
    o.state = c->state;
    o.cause = c->cause;
    o.cause_detail = c->cause_detail;
    o.lamp = lamp_for(c->state);
    o.stop_complete = is_stop(c->state) && wheels_stopped(in) && arm_stopped(in) && !o.arm_power_enable;
#if ORC_PHASE1
    o.stop_complete = o.stop_complete && !o.tool_enable && !head_turning(in);
#endif
    o.fault_flags = fault_flags_for(c->cause);
    if (!in->sr_drive_closed || !in->sr_arm_closed) o.fault_flags |= ORC_FF_ESTOP;
    if (c->wd_tripped) o.fault_flags |= ORC_FF_WATCHDOG;
    uint8_t f = 0;
    if (k.link_ok) f |= ORC_SF_OP_LINK_OK;
#if ORC_PHASE1
    if (stale_source(c, ORC_ST_WEED, now) == ORC_SRC_COUNT) /* WEED needs every phase 1 G3 source */
        f |= ORC_SF_COMM_OK;
#else
    if (stale_source(c, ORC_ST_ARM, now) == ORC_SRC_COUNT) /* ARM needs every G3 source but the tool */
        f |= ORC_SF_COMM_OK;
#endif
    if (in->sr_drive_closed && in->sr_arm_closed) f |= ORC_SF_ESTOP_CHAIN_OK;
    if (c->tilt_warn) f |= ORC_SF_TILT_WARN;
    if (k.deploy_forbidden) f |= ORC_SF_DEPLOY_FORBID;
    if (c->pc == ORC_PC_ON && in->k1_closed) f |= ORC_SF_MAIN_POWER_ON;
    if (o.stop_complete) f |= ORC_SF_STOP_COMPLETE;
    if (c->log != NULL && c->log->events.overwritten) f |= ORC_SF_LOG_OVERFLOW;
    o.status_flags = f;
    o.status2_flags = (uint8_t)((in->arm_rail_ok ? ORC_SF2_ARM_RAIL_OK : 0u) |
                                (o.arm_dcdc_enable ? ORC_SF2_ARM_DCDC_EN : 0u));
    c->out = o;

    if (c->log != NULL && ELAPSED(now, c->last_snapshot_ms) >= ORC_LOG_SNAPSHOT_PERIOD_MS) {
        c->last_snapshot_ms = now;
        log_event(c, ORC_LOG_SNAPSHOT, c->cause, (uint8_t)o.lamp, now);
    }
    c->cur_in = NULL;
    return &c->out;
}
