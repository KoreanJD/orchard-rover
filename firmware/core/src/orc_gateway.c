/* orc_gateway.c - SBC <-> driver gateway of the MCU (WBS G3, G4, F6). Portable C99. */
#include "orc_gateway.h"

#include <string.h>

static const uint16_t k_ratio[6] = ORC_JOINT_RATIO;
static const int8_t k_jsign[6] = ORC_JOINT_SIGN;
static const int16_t k_joff[6] = ORC_JOINT_OFFSET_CDEG;
static const uint16_t k_speed[6] = ORC_JOINT_SPEED_RPM;
static const int8_t k_wsign[6] = ORC_WHEEL_SIGN;

void orc_gw_init(orc_gw_t *g)
{
    memset(g, 0, sizeof *g);
    memcpy(g->cfg.joint_ratio, k_ratio, sizeof k_ratio);
    memcpy(g->cfg.joint_sign, k_jsign, sizeof k_jsign);
    memcpy(g->cfg.joint_offset_cdeg, k_joff, sizeof k_joff);
    memcpy(g->cfg.joint_speed_rpm, k_speed, sizeof k_speed);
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
                  ORC_MKS_COUNTS_PER_REV;
    return clamp32(div_round(num, 36000), -8388607, 8388607);
}

int32_t orc_gw_joint_cdeg(const orc_gw_cfg_t *cfg, uint8_t j, int64_t counts)
{
    int64_t den = (int64_t)cfg->joint_ratio[j] * ORC_MKS_COUNTS_PER_REV;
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
        if (!orc_gw_joint_frame(g, o, i, &out[n].f)) {
            /* arm OFF: nothing on the arm bus */
        } else {
            out[n++].bus = ORC_BUS_ARM;
        }
        if (slot < 4u) {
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
    } else if (slot == 7u && (now_ms % ORC_STATUS_PERIOD_MS) == 7u) {
        orc_enc_tool_cmd(PUSH(ORC_BUS_ARM), g->cnt_tool++, o->tool_enable, o->tool_enable, 200);
    } else if (slot == 8u && (now_ms % 100u) == 8u) {
        int16_t t = in->t_batt_dc;
        int32_t tc = t / 10;
        orc_enc_mcu_snapshot(PUSH(ORC_BUS_SBC), in->v_pack_cv, in->i_bus_da,
                             (int8_t)(tc < -128 ? -128 : (tc > 127 ? 127 : tc)), in->v_after_k1_cv);
    } else if (slot == 9u && log_e != NULL) {
        orc_frame_t a, b;
        orc_enc_mcu_log(&a, &b, log_e);
        *PUSH(ORC_BUS_SBC) = a;
        *PUSH(ORC_BUS_SBC) = b;
    }
#undef PUSH
    return n;
}
