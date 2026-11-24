/* orc_gateway.c - SBC <-> driver gateway of the MCU (WBS G3, G4, F6). Portable C99. */
#include "orc_gateway.h"

#include <string.h>

static const uint16_t k_ratio[6] = ORC_JOINT_RATIO;
static const int8_t k_jsign[6] = ORC_JOINT_SIGN;
static const int16_t k_joff[6] = ORC_JOINT_OFFSET_CDEG;
static const uint16_t k_speed[6] = ORC_JOINT_SPEED_RPM;
static const int8_t k_wsign[6] = ORC_WHEEL_SIGN;
static const uint16_t k_cpr[6] = ORC_JOINT_COUNTS_PER_REV;

/* CANopen SDO setup tables (CiA 301 / CiA 402 object indexes; that the drives accept each one is 잠정) */
typedef struct {
    uint16_t index;
    uint8_t sub;
    uint8_t size;
    uint32_t value;
} co_sdo_t;

typedef struct {
    uint8_t node;
    const co_sdo_t *setup;
    size_t n;
} co_node_t;

#define PDO_OFF 0x80000000u
/* J2 (Leadshine DMA882-CAN, phase 2) */
static const co_sdo_t k_co_setup[] = {
    {0x1017, 0, 2, ORC_CO_J2_HB_MS},                                                  /* heartbeat producer */
    {0x1016, 1, 4, ((uint32_t)ORC_CO_MASTER_NODE << 16) | ORC_CO_J2_HB_CONSUMER_MS}, /* consume MCU hb */
    {0x6007, 0, 2, (uint16_t)ORC_CO_ABORT_OPTION},       /* comm loss -> quick stop */
    {0x605A, 0, 2, (uint16_t)ORC_CO_QUICKSTOP_OPTION},   /* quick stop: ramp, then hold */
    {0x6085, 0, 4, ORC_CO_J2_QS_DECEL},                  /* quick stop deceleration */
    {0x6060, 0, 1, 8},                                   /* cyclic synchronous position */
    {0x60C2, 1, 1, ORC_CMD_PERIOD_MS},                   /* interpolation period 10 x 10^-3 s */
    {0x60C2, 2, 1, 0xFDu},                               /* index -3 (int8) */
    {0x1400, 1, 4, PDO_OFF | ORC_ID_J2_RPDO1},           /* RPDO1: off, map, sync type 1, on */
    {0x1600, 0, 1, 0},
    {0x1600, 1, 4, 0x60400010u},                         /* controlword u16 */
    {0x1600, 2, 4, 0x607A0020u},                         /* target position i32 */
    {0x1600, 0, 1, 2},
    {0x1400, 2, 1, 1},
    {0x1400, 1, 4, ORC_ID_J2_RPDO1},
    {0x1800, 1, 4, PDO_OFF | ORC_ID_J2_TPDO1},           /* TPDO1: off, map, sync type 1, on */
    {0x1A00, 0, 1, 0},
    {0x1A00, 1, 4, 0x60410010u},                         /* statusword u16 */
    {0x1A00, 2, 4, 0x60640020u},                         /* position actual i32 */
    {0x1A00, 3, 4, 0x603F0010u},                         /* error code u16 */
    {0x1A00, 0, 1, 3},
    {0x1800, 2, 1, 1},
    {0x1800, 1, 4, ORC_ID_J2_TPDO1},
};
#define CO_SETUP_N (sizeof k_co_setup / sizeof k_co_setup[0])

/* phase 1 weeder slide (CiA 402 closed-loop stepper on 36V_T, WD-03, 잠정): same as J2 plus TPDO2 = 0x60FD digital
 * inputs (home switch, feeler, swing angle switch). Quick stop 3 m/s^2 = 500 000 counts/s^2. */
#define SLIDE_QS_DECEL ((uint32_t)ORC_SLIDE_ACCEL_MMPS2 * ORC_SLIDE_COUNTS_PER_REV / ORC_SLIDE_MM_PER_REV)
#define SLIDE_FOLLOW_COUNTS ((uint32_t)ORC_SLIDE_FOLLOW_MM * ORC_SLIDE_COUNTS_PER_REV / ORC_SLIDE_MM_PER_REV)
static const co_sdo_t k_slide_setup[] = {
    {0x1017, 0, 2, ORC_CO_J2_HB_MS},
    {0x1016, 1, 4, ((uint32_t)ORC_CO_MASTER_NODE << 16) | ORC_CO_J2_HB_CONSUMER_MS},
    {0x6007, 0, 2, (uint16_t)ORC_CO_ABORT_OPTION},
    {0x605A, 0, 2, (uint16_t)ORC_CO_QUICKSTOP_OPTION},
    {0x6085, 0, 4, SLIDE_QS_DECEL},
    {0x6060, 0, 1, 8},
    {0x60C2, 1, 1, ORC_CMD_PERIOD_MS},
    {0x60C2, 2, 1, 0xFDu},
    {0x1400, 1, 4, PDO_OFF | ORC_ID_SLIDE_RPDO1},
    {0x1600, 0, 1, 0},
    {0x1600, 1, 4, 0x60400010u},
    {0x1600, 2, 4, 0x607A0020u},
    {0x1600, 0, 1, 2},
    {0x1400, 2, 1, 1},
    {0x1400, 1, 4, ORC_ID_SLIDE_RPDO1},
    {0x1800, 1, 4, PDO_OFF | ORC_ID_SLIDE_TPDO1},
    {0x1A00, 0, 1, 0},
    {0x1A00, 1, 4, 0x60410010u},
    {0x1A00, 2, 4, 0x60640020u},
    {0x1A00, 3, 4, 0x603F0010u},
    {0x1A00, 0, 1, 3},
    {0x1800, 2, 1, 1},
    {0x1800, 1, 4, ORC_ID_SLIDE_TPDO1},
    {0x1801, 1, 4, PDO_OFF | ORC_ID_SLIDE_TPDO2},        /* TPDO2: digital inputs u32, sync type 1 */
    {0x1A01, 0, 1, 0},
    {0x1A01, 1, 4, 0x60FD0020u},
    {0x1A01, 0, 1, 1},
    {0x1801, 2, 1, 1},
    {0x1801, 1, 4, ORC_ID_SLIDE_TPDO2},
    /* SF-16 (2026-11-24): current limit -> thrust <= 92.9 N, drive's own following error window */
    {0x6075, 0, 4, ORC_SLIDE_MOTOR_RATED_MA},                                  /* motor rated current mA */
    {0x6073, 0, 2, ORC_SLIDE_CURRENT_PERMILLE},                                /* max current per mille */
    {0x6065, 0, 4, SLIDE_FOLLOW_COUNTS},                                       /* following error window */
    {0x6066, 0, 2, ORC_SLIDE_FOLLOW_DRIVE_MS},                                 /* following error time-out */
};
#define SLIDE_SETUP_N (sizeof k_slide_setup / sizeof k_slide_setup[0])

static const co_node_t k_j2_node = {ORC_CO_J2_NODE, k_co_setup, CO_SETUP_N};
static const co_node_t k_slide_node = {ORC_CO_SLIDE_NODE, k_slide_setup, SLIDE_SETUP_N};

size_t orc_gw_j2_setup_len(void) { return CO_SETUP_N; }
size_t orc_gw_slide_setup_len(void) { return SLIDE_SETUP_N; }

void orc_gw_init(orc_gw_t *g)
{
    memset(g, 0, sizeof *g);
    memcpy(g->cfg.joint_ratio, k_ratio, sizeof k_ratio);
    memcpy(g->cfg.joint_sign, k_jsign, sizeof k_jsign);
    memcpy(g->cfg.joint_offset_cdeg, k_joff, sizeof k_joff);
    memcpy(g->cfg.joint_speed_rpm, k_speed, sizeof k_speed);
    memcpy(g->cfg.joint_cpr, k_cpr, sizeof k_cpr);
    memcpy(g->cfg.wheel_sign, k_wsign, sizeof k_wsign);
    g->cfg.mks_acc = ORC_MKS_ACC;
    g->cfg.vesc_brake_ma = ORC_VESC_BRAKE_MA;
}

/* round-half-away-from-zero division, den > 0 */
static int64_t div_round(int64_t num, int64_t den)
{
    return num >= 0 ? (num + den / 2) / den : -((-num + den / 2) / den);
}

static int32_t clamp32(int64_t v, int32_t lo, int32_t hi)
{
    return v < lo ? lo : (v > hi ? hi : (int32_t)v);
}

int32_t orc_gw_joint_counts(const orc_gw_cfg_t *cfg, uint8_t j, int32_t cdeg)
{
    int64_t num = (int64_t)cfg->joint_sign[j] * ((int64_t)cdeg - cfg->joint_offset_cdeg[j]) * cfg->joint_ratio[j] *
                  cfg->joint_cpr[j];
    if (j == ORC_MKS_J2) {
        return clamp32(div_round(num, 36000), INT32_MIN + 1, INT32_MAX);
    }
    return clamp32(div_round(num, 36000), -8388607, 8388607); /* MKS F5: 24-bit absolute axis */
}

int32_t orc_gw_joint_cdeg(const orc_gw_cfg_t *cfg, uint8_t j, int64_t counts)
{
    int64_t den = (int64_t)cfg->joint_ratio[j] * cfg->joint_cpr[j];
    int64_t cdeg = cfg->joint_sign[j] * div_round(counts * 36000, den) + cfg->joint_offset_cdeg[j];
    return clamp32(cdeg, INT32_MIN, INT32_MAX);
}

int32_t orc_gw_wheel_motor_erpm(const orc_gw_cfg_t *cfg, uint8_t w, int32_t wheel_erpm)
{
    return cfg->wheel_sign[w] < 0 ? -wheel_erpm : wheel_erpm;
}

int16_t orc_gw_wheel_mradps(const orc_gw_cfg_t *cfg, uint8_t w, int32_t motor_erpm)
{
    /* rad/s = erpm / (pole_pairs x ratio) x 2 pi / 60 ; x1000 -> mrad/s */
    int64_t num = (int64_t)cfg->wheel_sign[w] * motor_erpm * 6283185LL;
    int64_t den = 60LL * ORC_MOTOR_POLE_PAIRS * ORC_DRIVE_RATIO * 1000LL;
    return (int16_t)clamp32(div_round(num, den), INT16_MIN, INT16_MAX);
}

/* ---- SBC -> core ---------------------------------------------------------------------- */
bool orc_gw_rx_sbc(orc_gw_t *g, orc_ctx_t *c, const orc_frame_t *f, uint32_t now_ms)
{
    uint8_t u8, first;
    int16_t tgt[3];
    orc_op_cmd_t op;
    switch (f->id) {
    case ORC_ID_SBC_HEARTBEAT:
        if (orc_e2e_accept(&g->e2e_hb, f) && orc_dec_sbc_heartbeat(f, &u8)) {
            orc_rx(c, ORC_SRC_SBC_HB, now_ms);
        }
        return true;
    case ORC_ID_SBC_OP_DRIVE:
        if (orc_e2e_accept(&g->e2e_op, f) && orc_dec_op_drive(f, &op)) {
            orc_rx_operator(c, &op, now_ms);
        }
        return true;
    case ORC_ID_SBC_OP_WEED: {
        orc_weed_cmd_t wc;
        if (orc_e2e_accept(&g->e2e_weed, f) && orc_dec_op_weed(f, &wc)) {
            if (orc_rx_weed_cmd(c, &wc, now_ms)) {
                g->weed_forwarded++;
            } else {
                g->weed_rejected++;
            }
        }
        return true;
    }
    case ORC_ID_SBC_OP_ARM_A:
    case ORC_ID_SBC_OP_ARM_B:
        if (orc_e2e_accept(f->id == ORC_ID_SBC_OP_ARM_A ? &g->e2e_arm_a : &g->e2e_arm_b, f) &&
            orc_dec_op_arm(f, &first, tgt)) {
            memcpy(&g->arm_target[first], tgt, sizeof tgt);
            if (first == 0) {
                g->arm_half_a = true;
            } else if (g->arm_half_a) { /* A then B completes one command */
                orc_arm_cmd_t cmd;
                memcpy(cmd.target_cdeg, g->arm_target, sizeof cmd.target_cdeg);
                if (orc_rx_arm_cmd(c, &cmd, now_ms)) {
                    g->arm_forwarded++;
                } else {
                    g->arm_rejected++;
                }
                g->arm_half_a = false;
            }
        }
        return true;
    default:
        return false;
    }
}

/* ---- core -> drivers ------------------------------------------------------------------ */
bool orc_gw_joint_frame(const orc_gw_t *g, const orc_outputs_t *o, uint8_t j, orc_frame_t *f)
{
    if (j == ORC_MKS_J2) {
        return false; /* CANopen: orc_gw_j2_frame */
    }
    switch (o->arm_mode) {
    case ORC_ARM_TRACK:
    case ORC_ARM_RAMP: {
        uint32_t sp = ((uint32_t)g->cfg.joint_speed_rpm[j] * o->arm_speed_permille) / 1000u;
        orc_enc_mks_f5(f, j, (uint16_t)(sp < 1u ? 1u : sp), g->cfg.mks_acc,
                       orc_gw_joint_counts(&g->cfg, j, o->arm_target_cdeg[j]));
        return true;
    }
    case ORC_ARM_HOLD:
        orc_enc_mks_f6(f, j, false, 0, 0); /* speed 0, acc 0: stop now and hold */
        return true;
    default:
        return false; /* OFF: drivers unpowered */
    }
}

/* ---- CANopen engine (J2 phase 2, weeder slide phase 1) ---------------------------------- */
static uint64_t isqrt64(uint64_t v)
{
    uint64_t r = 0, bit = 1ull << 62;
    while (bit > v) bit >>= 2;
    while (bit != 0u) {
        if (v >= r + bit) {
            v -= r + bit;
            r = (r >> 1) + bit;
        } else {
            r >>= 1;
        }
        bit >>= 2;
    }
    return r;
}

static int64_t iabs64(int64_t v) { return v < 0 ? -v : v; }

static void co_phase(orc_co_t *co, orc_co_phase_t p, uint32_t now)
{
    co->phase = p;
    co->phase_ms = now;
}

/* One 10 ms step of the CSP set-point toward target: speed limit vmax (counts per period), acceleration limit a
 * (counts per period per period), exact landing. */
static void co_slew(orc_co_t *co, int32_t target, int64_t vmax, int64_t a)
{
    if (vmax < 1) vmax = 1;
    int64_t err = (int64_t)target - co->sp;
    int64_t v;
    if (iabs64(err) <= a && iabs64(co->sp_v) <= a) {
        v = err; /* land exactly */
    } else {
        int64_t vb = (int64_t)isqrt64((uint64_t)(2 * a) * (uint64_t)iabs64(err)); /* can still stop in |err| */
        int64_t vd = vb < vmax ? vb : vmax;
        if (err < 0) vd = -vd;
        int64_t lo = (int64_t)co->sp_v - a, hi = (int64_t)co->sp_v + a;
        v = vd < lo ? lo : (vd > hi ? hi : vd);
        if (v > vmax) v = vmax; /* CAT1 ramp: the speed limit may shrink faster than a */
        if (v < -vmax) v = -vmax;
    }
    co->sp = clamp32((int64_t)co->sp + v, INT32_MIN + 1, INT32_MAX);
    co->sp_v = (int32_t)v;
}

/* CiA 402 enable sequence. want = power stage on. Returns the controlword for this period. */
static uint16_t co_cw(orc_co_t *co, bool want, uint32_t now)
{
    orc_ds402_t st = orc_ds402_state(co->statusword);
    uint16_t cw;
    if (!want) {
        co->enable_timeout = false;
        if (st == ORC_DS_FAULT) {
            /* fault reset needs a 0 -> 1 edge of bit 7; only while unpowered (like an MKS power cycle) */
            cw = (co->controlword & ORC_CW_FAULT_RESET) ? ORC_CW_DISABLE_VOLTAGE : ORC_CW_FAULT_RESET;
        } else {
            cw = ORC_CW_SHUTDOWN; /* power stage off, ready to switch on */
            if (st != ORC_DS_FAULT_REACTION_ACTIVE) co->emcy_active = false;
        }
    } else {
        if (!co->want_prev) co->want_ms = now;
        switch (st) {
        case ORC_DS_SWITCH_ON_DISABLED: cw = ORC_CW_SHUTDOWN; break;
        case ORC_DS_READY_TO_SWITCH_ON: cw = ORC_CW_SWITCH_ON; break;
        case ORC_DS_SWITCHED_ON:
        case ORC_DS_OPERATION_ENABLED:
        case ORC_DS_QUICK_STOP_ACTIVE: cw = ORC_CW_ENABLE_OP; break;
        default: cw = ORC_CW_DISABLE_VOLTAGE; break; /* fault: reported, no automatic reset while powered */
        }
        if (st != ORC_DS_OPERATION_ENABLED && (uint32_t)(now - co->want_ms) > ORC_CO_ENABLE_TIMEOUT_MS) {
            co->enable_timeout = true;
        }
    }
    co->want_prev = want;
    return cw;
}

/* CSP set-point: follows the drive while it is not enabled (no jump at enable), slews when move, else stops. */
static void co_setpoint(orc_co_t *co, bool want, bool move, int32_t target, int64_t vmax, int64_t a)
{
    if (!want || orc_ds402_state(co->statusword) != ORC_DS_OPERATION_ENABLED) {
        co->sp = co->pos_actual;
        co->sp_v = 0;
    } else if (move) {
        co_slew(co, target, vmax, a);
    } else {
        co->sp_v = 0; /* HOLD: stop now and hold (same as MKS F6 speed 0) */
    }
}

/* NMT and SDO frames until the node runs. Returns true when f holds a frame. Does nothing in RUN. */
static bool co_bring_up(orc_co_t *co, const co_node_t *nd, uint32_t now_ms, orc_frame_t *f)
{
    switch (co->phase) {
    case ORC_CO_WAIT_BOOT:
        if (!co->reset_sent || (uint32_t)(now_ms - co->phase_ms) >= ORC_CO_BOOT_RETRY_MS) {
            orc_enc_co_nmt(f, ORC_NMT_RESET_COMM, nd->node);
            co->reset_sent = true;
            co->phase_ms = now_ms;
            return true;
        }
        return false;
    case ORC_CO_SETUP:
        if (co->sdo_wait) {
            if ((uint32_t)(now_ms - co->sdo_sent_ms) < ORC_CO_SDO_TIMEOUT_MS) return false;
            if (++co->sdo_tries >= ORC_CO_SDO_TRIES) {
                co->sdo_wait = false;
                co_phase(co, ORC_CO_SETUP_FAILED, now_ms);
                return false;
            }
        }
        if (co->sdo_idx < nd->n) {
            const co_sdo_t *e = &nd->setup[co->sdo_idx];
            orc_enc_co_sdo_write(f, nd->node, e->index, e->sub, e->value, e->size);
            co->sdo_wait = true;
            co->sdo_sent_ms = now_ms;
            return true;
        }
        orc_enc_co_nmt(f, ORC_NMT_START, nd->node);
        co_phase(co, ORC_CO_RUN, now_ms);
        co->want_prev = false;
        return true;
    case ORC_CO_START:
        orc_enc_co_nmt(f, ORC_NMT_START, nd->node);
        co_phase(co, ORC_CO_RUN, now_ms);
        co->want_prev = false;
        return true;
    default:
        return false; /* RUN: caller sends RPDO1. SETUP_FAILED: fault until the drive boots again */
    }
}

static uint8_t co_fault(const orc_co_t *co)
{
    uint8_t m = 0;
    if (co->phase == ORC_CO_SETUP_FAILED) m |= ORC_J2F_SETUP;
    if (co->phase == ORC_CO_RUN && co->want_prev) {
        orc_ds402_t st = orc_ds402_state(co->statusword);
        if (co->tpdo_seen && (st == ORC_DS_FAULT || st == ORC_DS_FAULT_REACTION_ACTIVE)) m |= ORC_J2F_DRIVE;
        if (co->emcy_active) m |= ORC_J2F_EMCY;
        if (co->enable_timeout) m |= ORC_J2F_ENABLE;
    }
    return m;
}

/* EMCY, heartbeat (boot-up -> full setup again) and SDO replies of one node. */
static orc_gw_rx_t co_rx_common(orc_co_t *co, const co_node_t *nd, const orc_frame_t *f, uint32_t now_ms)
{
    uint8_t u8, cmd, sub;
    uint16_t err, idx;
    uint32_t data;
    if (orc_dec_co_emcy(f, nd->node, &err, &u8)) {
        co->emcy_code = err;
        co->emcy_active = err != 0u; /* 0x0000 = error reset / no error */
        co->rx_emcy++;
        return ORC_GW_RX_USED;
    }
    if (orc_dec_co_heartbeat(f, nd->node, &u8)) {
        co->nmt_state = u8;
        if (u8 == ORC_NMT_ST_BOOTUP) {
            /* (re)booted: the drive lost power or was reset -> full setup again */
            uint32_t boots = co->boots + 1u, rx_tpdo = co->rx_tpdo, rx_emcy = co->rx_emcy;
            memset(co, 0, sizeof *co);
            co->boots = boots;
            co->rx_tpdo = rx_tpdo;
            co->rx_emcy = rx_emcy;
            co_phase(co, ORC_CO_SETUP, now_ms);
        } else if (co->phase == ORC_CO_RUN && u8 != ORC_NMT_ST_OPERATIONAL) {
            co_phase(co, ORC_CO_START, now_ms); /* e.g. pre-operational after its consumer timeout */
        }
        return ORC_GW_RX_USED;
    }
    if (orc_dec_co_sdo_reply(f, nd->node, &cmd, &idx, &sub, &data)) {
        if (co->phase == ORC_CO_SETUP && co->sdo_wait && co->sdo_idx < nd->n &&
            idx == nd->setup[co->sdo_idx].index && sub == nd->setup[co->sdo_idx].sub) {
            co->sdo_wait = false;
            if (cmd == 0x60u) {
                co->sdo_idx++;
                co->sdo_tries = 0;
            } else if (cmd == 0x80u) {
                co->sdo_abort = data;
                co_phase(co, ORC_CO_SETUP_FAILED, now_ms);
            }
        }
        return ORC_GW_RX_USED;
    }
    return ORC_GW_RX_NONE;
}

/* ---- J2 (phase 2) ----------------------------------------------------------------------- */
bool orc_gw_j2_frame(orc_gw_t *g, const orc_outputs_t *o, uint32_t now_ms, orc_frame_t *f)
{
    orc_co_t *co = &g->j2;
    if (co->phase != ORC_CO_RUN) {
        return co_bring_up(co, &k_j2_node, now_ms, f);
    }
    bool want = o->arm_power_enable && o->arm_mode != ORC_ARM_OFF; /* DRV_EN also gates the J2 enable input */
    uint16_t cw = co_cw(co, want, now_ms);
    /* rpm x cpr / 60 = counts/s; x ORC_CMD_PERIOD_MS / 1000 = counts per period */
    int64_t vmax = ((int64_t)g->cfg.joint_speed_rpm[ORC_MKS_J2] * o->arm_speed_permille *
                    g->cfg.joint_cpr[ORC_MKS_J2] * ORC_CMD_PERIOD_MS) / (1000LL * 60LL * 1000LL);
    bool move = o->arm_mode == ORC_ARM_TRACK || o->arm_mode == ORC_ARM_RAMP;
    co_setpoint(co, want, move, orc_gw_joint_counts(&g->cfg, ORC_MKS_J2, o->arm_target_cdeg[ORC_MKS_J2]), vmax,
                ORC_CO_J2_ACC_COUNTS);
    co->controlword = cw;
    orc_enc_j2_rpdo1(f, cw, co->sp);
    return true;
}

uint8_t orc_gw_j2_fault(const orc_gw_t *g)
{
    return co_fault(&g->j2);
}

orc_gw_rx_t orc_gw_rx_arm(orc_gw_t *g, const orc_frame_t *f, uint32_t now_ms, int32_t *j2_cdeg)
{
    orc_co_t *co = &g->j2;
    uint16_t sw, err;
    int32_t pos;
    if (orc_dec_j2_tpdo1(f, &sw, &pos, &err)) {
        if (co->phase != ORC_CO_RUN) return ORC_GW_RX_USED; /* PDO from before a reset */
        co->statusword = sw;
        co->pos_actual = pos;
        co->error_code = err;
        co->tpdo_seen = true;
        co->rx_tpdo++;
        *j2_cdeg = orc_gw_joint_cdeg(&g->cfg, ORC_MKS_J2, pos);
        return ORC_GW_RX_J2_POS;
    }
    return co_rx_common(co, &k_j2_node, f, now_ms);
}

/* ---- weeder slide and head (phase 1, tool bus) -------------------------------------------- */
#define SLIDE_MOVING_COUNTS ((int32_t)(ORC_SLIDE_COUNTS_PER_REV / ORC_SLIDE_MM_PER_REV / 5)) /* 0.2 mm / 10 ms */

int32_t orc_gw_slide_counts(const orc_gw_t *g, int32_t mm)
{
    int64_t c = (int64_t)ORC_SLIDE_SIGN * mm * ORC_SLIDE_COUNTS_PER_REV;
    return clamp32(div_round(c, ORC_SLIDE_MM_PER_REV) + g->wd.offset, INT32_MIN + 1, INT32_MAX);
}

int32_t orc_gw_slide_mm(const orc_gw_t *g, int32_t counts)
{
    int64_t d = ((int64_t)counts - g->wd.offset) * ORC_SLIDE_SIGN * ORC_SLIDE_MM_PER_REV;
    return clamp32(div_round(d, ORC_SLIDE_COUNTS_PER_REV), INT32_MIN, INT32_MAX);
}

bool orc_gw_slide_frame(orc_gw_t *g, const orc_outputs_t *o, uint32_t now_ms, orc_frame_t *f)
{
    orc_gw_weeder_t *wd = &g->wd;
    orc_co_t *co = &wd->co;
    if (co->phase != ORC_CO_RUN) {
        return co_bring_up(co, &k_slide_node, now_ms, f);
    }
    bool want = o->slide_enable;
    uint16_t cw = co_cw(co, want, now_ms);
    /* mm/s x counts/mm x period = counts per period; mm/s^2 -> counts per period^2 */
    int64_t vmax = ((int64_t)o->slide_speed_mmps * ORC_SLIDE_COUNTS_PER_REV * ORC_CMD_PERIOD_MS) /
                   ((int64_t)ORC_SLIDE_MM_PER_REV * 1000LL);
    int64_t a = ((int64_t)ORC_SLIDE_ACCEL_MMPS2 * ORC_SLIDE_COUNTS_PER_REV * ORC_CMD_PERIOD_MS * ORC_CMD_PERIOD_MS) /
                ((int64_t)ORC_SLIDE_MM_PER_REV * 1000000LL);
    bool homing = o->slide_mode == ORC_SL_HOMING && !wd->homed;
    int32_t target;
    if (homing) {
        /* creep inward (toward smaller mm) until the home switch: target always a few periods ahead */
        target = clamp32((int64_t)co->sp - (int64_t)ORC_SLIDE_SIGN * (vmax < 1 ? 1 : vmax) * 4, INT32_MIN + 1,
                         INT32_MAX);
    } else {
        target = orc_gw_slide_counts(g, o->slide_target_mm);
    }
    wd->sp_old[1] = wd->sp_old[0];
    wd->sp_old[0] = co->sp;
    co_setpoint(co, want, homing || wd->homed, target, vmax, a);
    co->controlword = cw;
    orc_enc_co_rpdo1(f, ORC_CO_SLIDE_NODE, cw, co->sp);
    return true;
}

uint8_t orc_gw_slide_fault(const orc_gw_t *g)
{
    return (uint8_t)(co_fault(&g->wd.co) | (g->wd.follow_fault ? ORC_J2F_FOLLOW : 0u));
}

static int64_t abs64(int64_t v) { return v < 0 ? -v : v; }

/* SF-16 MCU check on each TPDO1 while the drive is enabled: error against the nearest of the last three set-points
 * (covers the 0..2 period TPDO lag at 0.8 m/s = 8 mm per period), and a homed position past an end. */
static void slide_follow_check(orc_gw_t *g, uint32_t now_ms)
{
    orc_gw_weeder_t *wd = &g->wd;
    const orc_co_t *co = &wd->co;
    if (!co->want_prev || orc_ds402_state(co->statusword) != ORC_DS_OPERATION_ENABLED) {
        wd->follow_on = false;
        return;
    }
    int64_t e = abs64((int64_t)co->pos_actual - co->sp);
    int64_t e1 = abs64((int64_t)co->pos_actual - wd->sp_old[0]);
    int64_t e2 = abs64((int64_t)co->pos_actual - wd->sp_old[1]);
    if (e1 < e) e = e1;
    if (e2 < e) e = e2;
    bool bad = e > (int64_t)SLIDE_FOLLOW_COUNTS;
    if (wd->homed) {
        int32_t mm = orc_gw_slide_mm(g, co->pos_actual);
        bad = bad || mm < ORC_SLIDE_MIN_MM - ORC_SLIDE_END_MARGIN_MM || mm > ORC_SLIDE_MAX_MM + ORC_SLIDE_END_MARGIN_MM;
    }
    if (!bad) {
        wd->follow_on = false;
        return;
    }
    if (!wd->follow_on) {
        wd->follow_on = true;
        wd->follow_ms = now_ms;
    }
    if ((uint32_t)(now_ms - wd->follow_ms) >= ORC_SLIDE_FOLLOW_MS) wd->follow_fault = true;
}

void orc_gw_head_frame(const orc_gw_t *g, const orc_outputs_t *o, orc_frame_t *f)
{
    (void)g;
    if (o->head_brake) {
        orc_enc_vesc_brake_id(f, ORC_VESC_HEAD_ID, ORC_HEAD_BRAKE_MA);
    } else {
        orc_enc_vesc_rpm_id(f, ORC_VESC_HEAD_ID, o->head_erpm_cmd);
    }
}

orc_gw_rx_t orc_gw_rx_tool(orc_gw_t *g, const orc_frame_t *f, uint32_t now_ms)
{
    orc_gw_weeder_t *wd = &g->wd;
    orc_co_t *co = &wd->co;
    uint16_t sw, err;
    int32_t pos, erpm;
    int16_t cur, ta, tb;
    uint32_t di;
    if (orc_dec_co_tpdo1(f, ORC_CO_SLIDE_NODE, &sw, &pos, &err)) {
        if (co->phase != ORC_CO_RUN) return ORC_GW_RX_USED;
        co->statusword = sw;
        co->error_code = err;
        co->tpdo_seen = true;
        co->rx_tpdo++;
        if (wd->tpdo1_seen) {
            int32_t d = pos - wd->prev_pos;
            wd->moving = d > SLIDE_MOVING_COUNTS || d < -SLIDE_MOVING_COUNTS;
        }
        wd->prev_pos = pos;
        co->pos_actual = pos;
        wd->tpdo1_seen = true;
        wd->tpdo1_ms = now_ms;
        slide_follow_check(g, now_ms);
        return ORC_GW_RX_USED;
    }
    if (orc_dec_slide_tpdo2(f, &di)) {
        if (co->phase != ORC_CO_RUN) return ORC_GW_RX_USED;
        wd->di = di;
        wd->tpdo2_seen = true;
        wd->tpdo2_ms = now_ms;
        bool p1 = wd->tpdo1_seen && (uint32_t)(now_ms - wd->tpdo1_ms) < ORC_TO_SLIDE_MS;
        if ((di & ORC_SLIDE_DI_HOME) && p1 && !wd->homed) {
            /* home switch = ORC_SLIDE_STOW_MM: the offset makes the present position read that value */
            wd->homed = true;
            wd->offset = 0;
            wd->offset = co->pos_actual - orc_gw_slide_counts(g, ORC_SLIDE_STOW_MM);
        }
        return p1 ? ORC_GW_RX_SLIDE : ORC_GW_RX_USED;
    }
    if (orc_dec_vesc_status_id(f, ORC_VESC_HEAD_ID, &erpm, &cur)) {
        wd->head_erpm = erpm;
        wd->head_seen = true;
        wd->head_ms = now_ms;
        return ORC_GW_RX_HEAD;
    }
    if (orc_dec_vesc_status4_id(f, ORC_VESC_HEAD_ID, &ta, &tb)) {
        wd->head_temp_fet_dc = ta;
        wd->head_temp_motor_dc = tb;
        return ORC_GW_RX_USED;
    }
    uint32_t boots = co->boots;
    orc_gw_rx_t r = co_rx_common(co, &k_slide_node, f, now_ms);
    if (co->boots != boots) {
        /* drive rebooted (36V_T cycled by KT): position unknown until the home switch again */
        wd->homed = false;
        wd->offset = 0;
        wd->tpdo1_seen = wd->tpdo2_seen = false;
        wd->moving = false;
        wd->follow_on = wd->follow_fault = false; /* SF-16 latch clears only when KT cycled the drive */
    }
    return r;
}

void orc_gw_weeder_inputs(const orc_gw_t *g, uint32_t now_ms, orc_inputs_t *in)
{
    const orc_gw_weeder_t *wd = &g->wd;
    bool p1 = wd->tpdo1_seen && (uint32_t)(now_ms - wd->tpdo1_ms) < ORC_TO_SLIDE_MS;
    bool p2 = wd->tpdo2_seen && (uint32_t)(now_ms - wd->tpdo2_ms) < ORC_TO_SLIDE_MS;
    int32_t mm = orc_gw_slide_mm(g, wd->co.pos_actual);
    in->slide_pos_mm = (int16_t)clamp32(mm, INT16_MIN, INT16_MAX);
    in->slide_homed = wd->homed && p1;
    in->slide_moving = p1 && wd->moving; /* silent = unpowered = motor brake; staleness is a G3 stop */
    in->slide_home_sw = p2 && (wd->di & ORC_SLIDE_DI_HOME) != 0u;
    in->feeler_hit = !p2 || (wd->di & ORC_SLIDE_DI_FEELER) != 0u;   /* fail-safe: unknown = tree ahead */
    in->swing_tripped = !p2 || (wd->di & ORC_SLIDE_DI_SWING) != 0u; /* fail-safe: unknown = tripped */
    in->slide_fault = orc_gw_slide_fault(g) != 0u;
    /* a silent head may still be coasting: keep the last speed for the standstill target, then 0 */
    bool head_recent = wd->head_seen && (uint32_t)(now_ms - wd->head_ms) < ORC_REQ_HEAD_STOP_MS;
    in->head_erpm = head_recent ? wd->head_erpm : 0;
    in->head_temp_fet_dc = wd->head_temp_fet_dc;
    in->head_temp_motor_dc = wd->head_temp_motor_dc;
}

void orc_gw_wheel_frame(const orc_gw_t *g, const orc_outputs_t *o, uint8_t w, orc_frame_t *f)
{
    if (o->vesc_brake) {
        orc_enc_vesc_brake(f, w, g->cfg.vesc_brake_ma);
    } else {
        orc_enc_vesc_rpm(f, w, orc_gw_wheel_motor_erpm(&g->cfg, w, o->wheel_erpm_cmd[w]));
    }
}

/* ---- drivers -> SBC ------------------------------------------------------------------- */
void orc_gw_driver_status(const orc_ctx_t *c, const orc_inputs_t *in, uint32_t now_ms, orc_drv_status_t *d)
{
    memset(d, 0, sizeof *d);
    int16_t hot = INT16_MIN;
    for (uint8_t i = 0; i < 6u; i++) {
        if (!orc_src_fresh(c, (orc_src_t)(ORC_SRC_MKS0 + i), now_ms)) d->joint_stale |= (uint8_t)(1u << i);
        if (!orc_src_fresh(c, (orc_src_t)(ORC_SRC_VESC0 + i), now_ms)) d->wheel_stale |= (uint8_t)(1u << i);
        if (in->vesc_temp_fet_dc[i] > hot) {
            hot = in->vesc_temp_fet_dc[i];
            d->hot_wheel = (uint8_t)(i + 1u);
        }
    }
    d->joint_fault = in->driver_fault_mask & 0x3Fu;
    if (ORC_PHASE1) {
        d->joint_stale = 0; /* no arm in phase 1: weeder health is in MCU_WEEDER */
        d->joint_fault = 0;
    }
    d->wheel_fault = (in->driver_fault_mask & 0x40u) ? 0x3Fu : 0u; /* VESC fault is not per wheel yet */
    int32_t t = hot / 10;
    d->temp_fet_max_c = (int8_t)(t < -128 ? -128 : (t > 127 ? 127 : t));
    d->arm_rejects = (uint8_t)c->arm_cmd_rejects;
}

size_t orc_gw_schedule(orc_gw_t *g, const orc_ctx_t *c, const orc_outputs_t *o, const orc_inputs_t *in,
                       uint32_t now_ms, const orc_log_entry_t *log_e, orc_tx_t out[ORC_GW_TX_MAX])
{
    size_t n = 0;
    uint32_t slot = now_ms % ORC_CMD_PERIOD_MS;
#define PUSH(b) (out[n].bus = (b), &out[n++].f)
    if (slot < 6u) {
        uint8_t i = (uint8_t)slot;
        orc_gw_wheel_frame(g, o, i, PUSH(ORC_BUS_CHASSIS));
        bool arm_tx = false;
        if (ORC_PHASE1) {
            /* tool bus (the arm port): 0 head VESC while its relay KHD is closed, 1 slide CANopen */
            if (i == 0u && o->tool_enable) {
                orc_gw_head_frame(g, o, &out[n].f);
                arm_tx = true;
            } else if (i == 1u) {
                arm_tx = orc_gw_slide_frame(g, o, now_ms, &out[n].f);
            }
        } else {
            arm_tx = (i == ORC_MKS_J2) ? orc_gw_j2_frame(g, o, now_ms, &out[n].f)
                                       : orc_gw_joint_frame(g, o, i, &out[n].f);
        }
        if (arm_tx) {
            out[n++].bus = ORC_BUS_ARM; /* MKS: nothing while arm OFF. J2: NMT / SDO / RPDO1 */
        }
        if (ORC_PHASE1 && slot < 2u) {
            if (slot == 0u && (now_ms % ORC_STATUS_PERIOD_MS) == 0u) {
                int32_t rpm = in->head_erpm / ORC_HEAD_POLE_PAIRS;
                orc_enc_mcu_weeder(PUSH(ORC_BUS_SBC), g->cnt_weeder++, o->weeder_mode, o->slide_mode,
                                   o->weeder_flags, in->slide_pos_mm,
                                   (int16_t)(rpm > INT16_MAX ? INT16_MAX : (rpm < INT16_MIN ? INT16_MIN : rpm)));
            }
        } else if (slot < 4u) {
            int16_t v[3];
            uint8_t half = (uint8_t)(slot & 1u);
            for (int k = 0; k < 3; k++) {
                uint8_t idx = (uint8_t)(3u * half + (uint8_t)k);
                v[k] = slot < 2u ? in->joint_pos_cdeg[idx] : orc_gw_wheel_mradps(&g->cfg, idx, in->wheel_erpm[idx]);
            }
            if (slot < 2u) {
                orc_enc_mcu_joint(PUSH(ORC_BUS_SBC), half, g->cnt_fb[slot]++, v);
            } else {
                orc_enc_mcu_wheel(PUSH(ORC_BUS_SBC), half, g->cnt_fb[slot]++, v);
            }
        } else if (slot == 4u) {
            orc_drv_status_t d;
            orc_gw_driver_status(c, in, now_ms, &d);
            orc_enc_mcu_driver(PUSH(ORC_BUS_SBC), g->cnt_fb[4]++, &d);
        }
    } else if (slot == 6u && (now_ms % ORC_STATUS_PERIOD_MS) == 6u) {
        orc_frame_t hb;
        orc_enc_safety_heartbeat(&hb, g->cnt_hb++, o);
        *PUSH(ORC_BUS_CHASSIS) = hb;
        *PUSH(ORC_BUS_ARM) = hb;
        orc_enc_mcu_status(PUSH(ORC_BUS_SBC), g->cnt_status++, o, c->tilt_cdeg);
    } else if (!ORC_PHASE1 && slot == 7u && (now_ms % ORC_STATUS_PERIOD_MS) == 7u) {
        orc_enc_tool_cmd(PUSH(ORC_BUS_ARM), g->cnt_tool++, o->tool_enable, o->tool_enable, 200);
    } else if (slot == 8u) {
        if ((now_ms % ORC_CO_MCU_HB_MS) == 8u) {
            orc_enc_co_heartbeat(PUSH(ORC_BUS_ARM), ORC_CO_MASTER_NODE, ORC_NMT_ST_OPERATIONAL);
        }
        if ((now_ms % 100u) == 8u) {
            int16_t t = in->t_batt_dc;
            int32_t tc = t / 10;
            orc_enc_mcu_snapshot(PUSH(ORC_BUS_SBC), in->v_pack_cv, in->i_bus_da,
                                 (int8_t)(tc < -128 ? -128 : (tc > 127 ? 127 : tc)), in->v_after_k1_cv);
        }
    } else if (slot == 9u) {
        orc_enc_co_sync(PUSH(ORC_BUS_ARM)); /* J2 latches RPDO1 (sent in slot 1) and answers with TPDO1 */
        if (log_e != NULL) {
            orc_frame_t a, b;
            orc_enc_mcu_log(&a, &b, log_e);
            *PUSH(ORC_BUS_SBC) = a;
            *PUSH(ORC_BUS_SBC) = b;
        }
    }
#undef PUSH
    return n;
}
