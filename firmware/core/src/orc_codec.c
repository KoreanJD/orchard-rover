/* orc_codec.c - CAN frame codec for the MCU firmware (WBS F6). Portable C99. */
#include "orc_codec.h"

#include <string.h>

#define CH ORC_BUSM(ORC_BUS_CHASSIS)
#define AR ORC_BUSM(ORC_BUS_ARM)
#define SB ORC_BUSM(ORC_BUS_SBC)
#define VX(pkt, n) (((uint32_t)(pkt) << 8) | (ORC_VESC_ID0 + (n)))
#define VH(pkt) (((uint32_t)(pkt) << 8) | ORC_VESC_HEAD_ID)

const orc_msg_def_t orc_msg_table[] = {
    /* chassis + arm (orchard.dbc) */
    {"SAFETY_HEARTBEAT", ORC_ID_SAFETY_HEARTBEAT, false, 4, CH | AR, true, "orchard.dbc"},
    {"SAFETY_POWER_HB", ORC_ID_SAFETY_POWER_HB, false, 4, CH, false, "orchard.dbc"},
    {"MKS_J1", ORC_ID_MKS_BASE + 1, false, 8, AR, true, "orchard.dbc"},
    {"CANOPEN_NMT", ORC_ID_CO_NMT, false, 2, AR, true, "orchard.dbc"},
    {"CANOPEN_SYNC", ORC_ID_CO_SYNC, false, 0, AR, true, "orchard.dbc"},
    {"J2_EMCY", ORC_ID_J2_EMCY, false, 8, AR, false, "orchard.dbc"},
    {"J2_TPDO1", ORC_ID_J2_TPDO1, false, 8, AR, false, "orchard.dbc"},
    {"J2_RPDO1", ORC_ID_J2_RPDO1, false, 6, AR, true, "orchard.dbc"},
    {"J2_SDO_TX", ORC_ID_J2_SDO_TX, false, 8, AR, false, "orchard.dbc"},
    {"J2_SDO_RX", ORC_ID_J2_SDO_RX, false, 8, AR, true, "orchard.dbc"},
    {"MCU_CO_HEARTBEAT", ORC_ID_MCU_CO_HB, false, 1, AR, true, "orchard.dbc"},
    {"J2_HEARTBEAT", ORC_ID_J2_HB, false, 1, AR, false, "orchard.dbc"},
    {"MKS_J3", ORC_ID_MKS_BASE + 3, false, 8, AR, true, "orchard.dbc"},
    {"MKS_J4", ORC_ID_MKS_BASE + 4, false, 8, AR, true, "orchard.dbc"},
    {"MKS_J5", ORC_ID_MKS_BASE + 5, false, 8, AR, true, "orchard.dbc"},
    {"MKS_J6", ORC_ID_MKS_BASE + 6, false, 8, AR, true, "orchard.dbc"},
    {"VESC_FL_SET_RPM", VX(ORC_VESC_SET_RPM, 0), true, 4, CH, true, "orchard.dbc"},
    {"VESC_ML_SET_RPM", VX(ORC_VESC_SET_RPM, 1), true, 4, CH, true, "orchard.dbc"},
    {"VESC_RL_SET_RPM", VX(ORC_VESC_SET_RPM, 2), true, 4, CH, true, "orchard.dbc"},
    {"VESC_FR_SET_RPM", VX(ORC_VESC_SET_RPM, 3), true, 4, CH, true, "orchard.dbc"},
    {"VESC_MR_SET_RPM", VX(ORC_VESC_SET_RPM, 4), true, 4, CH, true, "orchard.dbc"},
    {"VESC_RR_SET_RPM", VX(ORC_VESC_SET_RPM, 5), true, 4, CH, true, "orchard.dbc"},
    {"VESC_FL_SET_CURRENT_BRAKE", VX(ORC_VESC_SET_CURRENT_BRAKE, 0), true, 4, CH, true, "orchard.dbc"},
    {"VESC_ML_SET_CURRENT_BRAKE", VX(ORC_VESC_SET_CURRENT_BRAKE, 1), true, 4, CH, true, "orchard.dbc"},
    {"VESC_RL_SET_CURRENT_BRAKE", VX(ORC_VESC_SET_CURRENT_BRAKE, 2), true, 4, CH, true, "orchard.dbc"},
    {"VESC_FR_SET_CURRENT_BRAKE", VX(ORC_VESC_SET_CURRENT_BRAKE, 3), true, 4, CH, true, "orchard.dbc"},
    {"VESC_MR_SET_CURRENT_BRAKE", VX(ORC_VESC_SET_CURRENT_BRAKE, 4), true, 4, CH, true, "orchard.dbc"},
    {"VESC_RR_SET_CURRENT_BRAKE", VX(ORC_VESC_SET_CURRENT_BRAKE, 5), true, 4, CH, true, "orchard.dbc"},
    {"VESC_FL_STATUS", VX(ORC_VESC_STATUS, 0), true, 8, CH, false, "orchard.dbc"},
    {"VESC_ML_STATUS", VX(ORC_VESC_STATUS, 1), true, 8, CH, false, "orchard.dbc"},
    {"VESC_RL_STATUS", VX(ORC_VESC_STATUS, 2), true, 8, CH, false, "orchard.dbc"},
    {"VESC_FR_STATUS", VX(ORC_VESC_STATUS, 3), true, 8, CH, false, "orchard.dbc"},
    {"VESC_MR_STATUS", VX(ORC_VESC_STATUS, 4), true, 8, CH, false, "orchard.dbc"},
    {"VESC_RR_STATUS", VX(ORC_VESC_STATUS, 5), true, 8, CH, false, "orchard.dbc"},
    {"VESC_FL_STATUS_4", VX(ORC_VESC_STATUS_4, 0), true, 8, CH, false, "orchard.dbc"},
    {"VESC_ML_STATUS_4", VX(ORC_VESC_STATUS_4, 1), true, 8, CH, false, "orchard.dbc"},
    {"VESC_RL_STATUS_4", VX(ORC_VESC_STATUS_4, 2), true, 8, CH, false, "orchard.dbc"},
    {"VESC_FR_STATUS_4", VX(ORC_VESC_STATUS_4, 3), true, 8, CH, false, "orchard.dbc"},
    {"VESC_MR_STATUS_4", VX(ORC_VESC_STATUS_4, 4), true, 8, CH, false, "orchard.dbc"},
    {"VESC_RR_STATUS_4", VX(ORC_VESC_STATUS_4, 5), true, 8, CH, false, "orchard.dbc"},
    {"VESC_FL_STATUS_5", VX(ORC_VESC_STATUS_5, 0), true, 8, CH, false, "orchard.dbc"},
    {"VESC_ML_STATUS_5", VX(ORC_VESC_STATUS_5, 1), true, 8, CH, false, "orchard.dbc"},
    {"VESC_RL_STATUS_5", VX(ORC_VESC_STATUS_5, 2), true, 8, CH, false, "orchard.dbc"},
    {"VESC_FR_STATUS_5", VX(ORC_VESC_STATUS_5, 3), true, 8, CH, false, "orchard.dbc"},
    {"VESC_MR_STATUS_5", VX(ORC_VESC_STATUS_5, 4), true, 8, CH, false, "orchard.dbc"},
    {"VESC_RR_STATUS_5", VX(ORC_VESC_STATUS_5, 5), true, 8, CH, false, "orchard.dbc"},
    {"TOOL_CMD", ORC_ID_TOOL_CMD, false, 4, AR, true, "orchard.dbc"},
    {"TOOL_STATUS", ORC_ID_TOOL_STATUS, false, 6, AR, false, "orchard.dbc"},
    {"IMU_ACCEL", ORC_ID_IMU_ACCEL, false, 6, CH, false, "orchard.dbc"},
    {"POWER_BUS", ORC_ID_POWER_BUS, false, 8, CH, false, "orchard.dbc"},
    {"POWER_BRANCH", ORC_ID_POWER_BRANCH, false, 8, CH, false, "orchard.dbc"},
    /* phase 1 weeder on the tool bus (the freed arm bus): slide CANopen node 0x23, head VESC id 21 */
    {"SLIDE_EMCY", ORC_ID_SLIDE_EMCY, false, 8, AR, false, "orchard.dbc"},
    {"SLIDE_TPDO1", ORC_ID_SLIDE_TPDO1, false, 8, AR, false, "orchard.dbc"},
    {"SLIDE_TPDO2", ORC_ID_SLIDE_TPDO2, false, 4, AR, false, "orchard.dbc"},
    {"SLIDE_RPDO1", ORC_ID_SLIDE_RPDO1, false, 6, AR, true, "orchard.dbc"},
    {"SLIDE_SDO_TX", ORC_ID_SLIDE_SDO_TX, false, 8, AR, false, "orchard.dbc"},
    {"SLIDE_SDO_RX", ORC_ID_SLIDE_SDO_RX, false, 8, AR, true, "orchard.dbc"},
    {"SLIDE_HEARTBEAT", ORC_ID_SLIDE_HB, false, 1, AR, false, "orchard.dbc"},
    {"VESC_HEAD_SET_RPM", VH(ORC_VESC_SET_RPM), true, 4, AR, true, "orchard.dbc"},
    {"VESC_HEAD_SET_CURRENT_BRAKE", VH(ORC_VESC_SET_CURRENT_BRAKE), true, 4, AR, true, "orchard.dbc"},
    {"VESC_HEAD_STATUS", VH(ORC_VESC_STATUS), true, 8, AR, false, "orchard.dbc"},
    {"VESC_HEAD_STATUS_4", VH(ORC_VESC_STATUS_4), true, 8, AR, false, "orchard.dbc"},
    {"VESC_HEAD_STATUS_5", VH(ORC_VESC_STATUS_5), true, 8, AR, false, "orchard.dbc"},
    /* SBC link (orchard_sbc.dbc) */
    {"SBC_HEARTBEAT", ORC_ID_SBC_HEARTBEAT, false, 4, SB, false, "orchard_sbc.dbc"},
    {"SBC_OP_DRIVE", ORC_ID_SBC_OP_DRIVE, false, 8, SB, false, "orchard_sbc.dbc"},
    {"SBC_OP_ARM_A", ORC_ID_SBC_OP_ARM_A, false, 8, SB, false, "orchard_sbc.dbc"},
    {"SBC_OP_ARM_B", ORC_ID_SBC_OP_ARM_B, false, 8, SB, false, "orchard_sbc.dbc"},
    {"SBC_OP_WEED", ORC_ID_SBC_OP_WEED, false, 8, SB, false, "orchard_sbc.dbc"},
    {"MCU_STATUS", ORC_ID_MCU_STATUS, false, 8, SB, true, "orchard_sbc.dbc"},
    {"MCU_SNAPSHOT", ORC_ID_MCU_SNAPSHOT, false, 8, SB, true, "orchard_sbc.dbc"},
    {"MCU_JOINT_A", ORC_ID_MCU_JOINT_A, false, 8, SB, true, "orchard_sbc.dbc"},
    {"MCU_JOINT_B", ORC_ID_MCU_JOINT_B, false, 8, SB, true, "orchard_sbc.dbc"},
    {"MCU_WHEEL_A", ORC_ID_MCU_WHEEL_A, false, 8, SB, true, "orchard_sbc.dbc"},
    {"MCU_WHEEL_B", ORC_ID_MCU_WHEEL_B, false, 8, SB, true, "orchard_sbc.dbc"},
    {"MCU_DRIVER", ORC_ID_MCU_DRIVER, false, 8, SB, true, "orchard_sbc.dbc"},
    {"MCU_WEEDER", ORC_ID_MCU_WEEDER, false, 8, SB, true, "orchard_sbc.dbc"},
    {"MCU_LOG_A", ORC_ID_MCU_LOG_A, false, 8, SB, true, "orchard_sbc.dbc"},
    {"MCU_LOG_B", ORC_ID_MCU_LOG_B, false, 8, SB, true, "orchard_sbc.dbc"},
    {"SBC_LOG_REQ", ORC_ID_SBC_LOG_REQ, false, 4, SB, false, "orchard_sbc.dbc"},
};
const size_t orc_msg_count = sizeof orc_msg_table / sizeof orc_msg_table[0];

/* ---- byte helpers ---- */
static void put_le16(uint8_t *p, uint16_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }
static void put_le32(uint8_t *p, uint32_t v) { put_le16(p, (uint16_t)v); put_le16(p + 2, (uint16_t)(v >> 16)); }
static void put_be16(uint8_t *p, uint16_t v) { p[0] = (uint8_t)(v >> 8); p[1] = (uint8_t)v; }
static void put_be32(uint8_t *p, uint32_t v) { put_be16(p, (uint16_t)(v >> 16)); put_be16(p + 2, (uint16_t)v); }
static uint16_t le16(const uint8_t *p) { return (uint16_t)(p[0] | (p[1] << 8)); }
static uint32_t le32(const uint8_t *p) { return (uint32_t)le16(p) | ((uint32_t)le16(p + 2) << 16); }
static uint16_t be16(const uint8_t *p) { return (uint16_t)((p[0] << 8) | p[1]); }
static uint32_t be32(const uint8_t *p) { return ((uint32_t)be16(p) << 16) | be16(p + 2); }

static void frame(orc_frame_t *f, uint32_t id, bool ext, uint8_t dlc)
{
    memset(f, 0, sizeof *f);
    f->id = id;
    f->ext = ext;
    f->dlc = dlc;
}

static bool is(const orc_frame_t *f, uint32_t id, bool ext, uint8_t dlc)
{
    return f->id == id && f->ext == ext && f->dlc == dlc;
}

/* ---- E2E ---- */
uint8_t orc_e2e_crc(uint32_t id, const uint8_t *data, uint8_t dlc)
{
    uint8_t idb[2] = {(uint8_t)id, (uint8_t)(id >> 8)};
    uint8_t crc = orc_crc8(idb, 2, 0xFFu);
    crc = orc_crc8(data, (size_t)(dlc - 1u), crc);
    return (uint8_t)(crc ^ 0xFFu);
}

void orc_e2e_seal(orc_frame_t *f)
{
    f->data[f->dlc - 1u] = orc_e2e_crc(f->id, f->data, f->dlc);
}

bool orc_e2e_accept(orc_e2e_t *st, const orc_frame_t *f)
{
    if (f->dlc < 2u || f->data[f->dlc - 1u] != orc_e2e_crc(f->id, f->data, f->dlc)) {
        st->crc_errors++;
        return false;
    }
    if (st->seen && f->data[0] == st->last_counter) {
        st->repeat_errors++; /* frozen sender: not fresh */
        return false;
    }
    st->seen = true;
    st->last_counter = f->data[0];
    return true;
}

/* ---- transmit ---- */
void orc_enc_safety_heartbeat(orc_frame_t *f, uint8_t counter, const orc_outputs_t *o)
{
    frame(f, ORC_ID_SAFETY_HEARTBEAT, false, 4);
    f->data[0] = counter;
    f->data[1] = (uint8_t)o->state;
    f->data[2] = o->fault_flags;
    orc_e2e_seal(f);
}

void orc_enc_vesc_rpm(orc_frame_t *f, uint8_t wheel, int32_t erpm)
{
    frame(f, VX(ORC_VESC_SET_RPM, wheel), true, 4);
    put_be32(f->data, (uint32_t)erpm);
}

void orc_enc_vesc_brake(orc_frame_t *f, uint8_t wheel, int32_t current_ma)
{
    frame(f, VX(ORC_VESC_SET_CURRENT_BRAKE, wheel), true, 4);
    put_be32(f->data, (uint32_t)current_ma);
}

void orc_enc_vesc_rpm_id(orc_frame_t *f, uint8_t controller_id, int32_t erpm)
{
    frame(f, ((uint32_t)ORC_VESC_SET_RPM << 8) | controller_id, true, 4);
    put_be32(f->data, (uint32_t)erpm);
}

void orc_enc_vesc_brake_id(orc_frame_t *f, uint8_t controller_id, int32_t current_ma)
{
    frame(f, ((uint32_t)ORC_VESC_SET_CURRENT_BRAKE << 8) | controller_id, true, 4);
    put_be32(f->data, (uint32_t)current_ma);
}

static void mks_seal(orc_frame_t *f)
{
    uint32_t sum = f->id;
    for (uint8_t i = 0; i + 1u < f->dlc; i++) {
        sum += f->data[i];
    }
    f->data[f->dlc - 1u] = (uint8_t)sum;
}

void orc_enc_mks_f5(orc_frame_t *f, uint8_t joint, uint16_t speed_rpm, uint8_t acc, int32_t abs_axis)
{
    frame(f, ORC_ID_MKS_BASE + 1u + joint, false, 8);
    if (abs_axis > 8388607) abs_axis = 8388607;
    if (abs_axis < -8388607) abs_axis = -8388607;
    uint32_t a = (uint32_t)abs_axis & 0xFFFFFFu;
    f->data[0] = 0xF5;
    put_be16(&f->data[1], speed_rpm > 3000u ? 3000u : speed_rpm);
    f->data[3] = acc;
    f->data[4] = (uint8_t)(a >> 16);
    f->data[5] = (uint8_t)(a >> 8);
    f->data[6] = (uint8_t)a;
    mks_seal(f);
}

void orc_enc_mks_f6(orc_frame_t *f, uint8_t joint, bool ccw, uint16_t speed_rpm, uint8_t acc)
{
    frame(f, ORC_ID_MKS_BASE + 1u + joint, false, 5);
    if (speed_rpm > 3000u) speed_rpm = 3000u;
    f->data[0] = 0xF6;
    f->data[1] = (uint8_t)((ccw ? 0x80u : 0u) | ((speed_rpm >> 8) & 0x0Fu));
    f->data[2] = (uint8_t)speed_rpm;
    f->data[3] = acc;
    mks_seal(f);
}

void orc_enc_mks_f7(orc_frame_t *f, uint8_t joint)
{
    frame(f, ORC_ID_MKS_BASE + 1u + joint, false, 2);
    f->data[0] = 0xF7;
    mks_seal(f);
}

/* ---- CANopen (CiA 301 / 402), little-endian ---- */
void orc_enc_co_nmt(orc_frame_t *f, uint8_t command, uint8_t node)
{
    frame(f, ORC_ID_CO_NMT, false, 2);
    f->data[0] = command;
    f->data[1] = node;
}

void orc_enc_co_sync(orc_frame_t *f)
{
    frame(f, ORC_ID_CO_SYNC, false, 0);
}

void orc_enc_co_heartbeat(orc_frame_t *f, uint8_t node, uint8_t nmt_state)
{
    frame(f, 0x700u + node, false, 1);
    f->data[0] = nmt_state;
}

void orc_enc_j2_rpdo1(orc_frame_t *f, uint16_t controlword, int32_t target_counts)
{
    orc_enc_co_rpdo1(f, ORC_CO_J2_NODE, controlword, target_counts);
}

void orc_enc_co_rpdo1(orc_frame_t *f, uint8_t node, uint16_t controlword, int32_t target_counts)
{
    frame(f, 0x200u + node, false, 6);
    put_le16(&f->data[0], controlword);
    put_le32(&f->data[2], (uint32_t)target_counts);
}

void orc_enc_j2_sdo_write(orc_frame_t *f, uint16_t index, uint8_t subindex, uint32_t value, uint8_t size)
{
    orc_enc_co_sdo_write(f, ORC_CO_J2_NODE, index, subindex, value, size);
}

void orc_enc_co_sdo_write(orc_frame_t *f, uint8_t node, uint16_t index, uint8_t subindex, uint32_t value, uint8_t size)
{
    frame(f, 0x600u + node, false, 8);
    if (size < 1u || size > 4u) size = 4u;
    /* CiA 301 initiate download, expedited, size indicated: 0x23 / 0x27 / 0x2B / 0x2F for 4 / 3 / 2 / 1 bytes */
    f->data[0] = (uint8_t)(0x23u | ((4u - size) << 2));
    put_le16(&f->data[1], index);
    f->data[3] = subindex;
    if (size < 4u) value &= (1u << (8u * size)) - 1u;
    put_le32(&f->data[4], value);
}

void orc_enc_tool_cmd(orc_frame_t *f, uint8_t counter, bool enable, bool trigger, uint8_t speed_half_pct)
{
    frame(f, ORC_ID_TOOL_CMD, false, 4);
    f->data[0] = counter;
    f->data[1] = (uint8_t)((enable ? 1u : 0u) | (trigger ? 2u : 0u));
    f->data[2] = speed_half_pct > 200u ? 200u : speed_half_pct;
    orc_e2e_seal(f);
}

void orc_enc_mcu_status(orc_frame_t *f, uint8_t counter, const orc_outputs_t *o, int32_t tilt_cdeg)
{
    frame(f, ORC_ID_MCU_STATUS, false, 8);
    f->data[0] = counter;
    f->data[1] = (uint8_t)o->state;
    f->data[2] = (uint8_t)o->cause;
    f->data[3] = o->cause_detail;
    f->data[4] = o->status_flags;
    f->data[5] = (uint8_t)((o->lamp & 0x0F) | ((o->status2_flags & 0x0F) << 4));
    f->data[6] = (tilt_cdeg < 0) ? 255u : (uint8_t)(tilt_cdeg >= 2540 ? 254 : tilt_cdeg / 10);
    orc_e2e_seal(f);
}

void orc_enc_mcu_snapshot(orc_frame_t *f, uint16_t v_bus_cv, int16_t i_bus_da, int8_t temp_c, uint16_t v_k1_cv)
{
    frame(f, ORC_ID_MCU_SNAPSHOT, false, 8);
    put_le16(&f->data[0], v_bus_cv);
    put_le16(&f->data[2], (uint16_t)i_bus_da);
    f->data[4] = (uint8_t)temp_c;
    put_le16(&f->data[5], v_k1_cv);
    orc_e2e_seal(f);
}

void orc_enc_mcu_log(orc_frame_t *a, orc_frame_t *b, const orc_log_entry_t *e)
{
    frame(a, ORC_ID_MCU_LOG_A, false, 8);
    put_le16(&a->data[0], e->seq);
    put_le32(&a->data[2], e->t_ms);
    a->data[6] = e->state;
    a->data[7] = e->cause;
    frame(b, ORC_ID_MCU_LOG_B, false, 8);
    put_le16(&b->data[0], e->seq);
    b->data[2] = (uint8_t)((e->kind & 0x0Fu) | ((e->boot & 0x0Fu) << 4));
    b->data[3] = e->detail;
    b->data[4] = (uint8_t)e->temp_c;
    uint32_t v = e->v_bus_cv / 20u; /* 0.2 V */
    b->data[5] = (uint8_t)(v > 255u ? 255u : v);
    put_le16(&b->data[6], (uint16_t)e->i_bus_da);
}

static void three_i16(orc_frame_t *f, uint32_t id, uint8_t counter, const int16_t v[3])
{
    frame(f, id, false, 8);
    f->data[0] = counter;
    for (int i = 0; i < 3; i++) {
        put_le16(&f->data[1 + 2 * i], (uint16_t)v[i]);
    }
    orc_e2e_seal(f);
}

void orc_enc_mcu_joint(orc_frame_t *f, uint8_t half, uint8_t counter, const int16_t pos_cdeg[3])
{
    three_i16(f, half ? ORC_ID_MCU_JOINT_B : ORC_ID_MCU_JOINT_A, counter, pos_cdeg);
}

void orc_enc_mcu_wheel(orc_frame_t *f, uint8_t half, uint8_t counter, const int16_t vel_mradps[3])
{
    three_i16(f, half ? ORC_ID_MCU_WHEEL_B : ORC_ID_MCU_WHEEL_A, counter, vel_mradps);
}

void orc_enc_mcu_weeder(orc_frame_t *f, uint8_t counter, uint8_t mode, uint8_t slide_state, uint8_t flags,
                        int16_t slide_pos_mm, int16_t head_rpm)
{
    frame(f, ORC_ID_MCU_WEEDER, false, 8);
    f->data[0] = counter;
    f->data[1] = (uint8_t)((mode & 0x03u) | ((slide_state & 0x07u) << 2));
    f->data[2] = flags;
    put_le16(&f->data[3], (uint16_t)slide_pos_mm);
    put_le16(&f->data[5], (uint16_t)head_rpm);
    orc_e2e_seal(f);
}

void orc_enc_mcu_driver(orc_frame_t *f, uint8_t counter, const orc_drv_status_t *d)
{
    frame(f, ORC_ID_MCU_DRIVER, false, 8);
    f->data[0] = counter;
    uint32_t bits = (uint32_t)(d->joint_stale & 0x3Fu) | ((uint32_t)(d->wheel_stale & 0x3Fu) << 6) |
                    ((uint32_t)(d->hot_wheel & 0x0Fu) << 12) | ((uint32_t)(d->joint_fault & 0x3Fu) << 16) |
                    ((uint32_t)(d->wheel_fault & 0x3Fu) << 22);
    f->data[1] = (uint8_t)bits;
    f->data[2] = (uint8_t)(bits >> 8);
    f->data[3] = (uint8_t)(bits >> 16);
    f->data[4] = (uint8_t)(bits >> 24);
    f->data[5] = (uint8_t)d->temp_fet_max_c;
    f->data[6] = d->arm_rejects;
    orc_e2e_seal(f);
}

/* ---- receive ---- */
bool orc_dec_sbc_heartbeat(const orc_frame_t *f, uint8_t *sbc_state)
{
    if (!is(f, ORC_ID_SBC_HEARTBEAT, false, 4)) return false;
    *sbc_state = f->data[1];
    return true;
}

bool orc_dec_op_drive(const orc_frame_t *f, orc_op_cmd_t *cmd)
{
    if (!is(f, ORC_ID_SBC_OP_DRIVE, false, 8)) return false;
    cmd->request = (uint8_t)(f->data[1] & 0x0Fu);
    cmd->deadman = (f->data[1] & 0x10u) != 0u;
    cmd->tool_hold = (f->data[1] & 0x20u) != 0u;
    cmd->v_mmps = (int16_t)le16(&f->data[2]);
    cmd->w_mradps = (int16_t)le16(&f->data[4]);
    cmd->age_ms = f->data[6];
    return true;
}

bool orc_dec_op_arm(const orc_frame_t *f, uint8_t *first_joint, int16_t target_cdeg[3])
{
    if (is(f, ORC_ID_SBC_OP_ARM_A, false, 8)) {
        *first_joint = 0;
    } else if (is(f, ORC_ID_SBC_OP_ARM_B, false, 8)) {
        *first_joint = 3;
    } else {
        return false;
    }
    for (int i = 0; i < 3; i++) {
        target_cdeg[i] = (int16_t)le16(&f->data[1 + 2 * i]);
    }
    return true;
}

bool orc_dec_op_weed(const orc_frame_t *f, orc_weed_cmd_t *cmd)
{
    if (!is(f, ORC_ID_SBC_OP_WEED, false, 8)) return false;
    cmd->slide_target_mm = (int16_t)le16(&f->data[1]);
    cmd->head_rpm = le16(&f->data[3]);
    return true;
}

bool orc_dec_log_req(const orc_frame_t *f, uint8_t *ring, uint16_t *from_seq, uint8_t *count)
{
    if (!is(f, ORC_ID_SBC_LOG_REQ, false, 4)) return false;
    *ring = f->data[0];
    *from_seq = le16(&f->data[1]);
    *count = f->data[3];
    return true;
}

static bool vesc(const orc_frame_t *f, uint8_t pkt, uint8_t *wheel)
{
    if (!f->ext || f->dlc != 8u || (f->id >> 8) != pkt) return false;
    uint32_t n = (f->id & 0xFFu) - ORC_VESC_ID0;
    if (n >= 6u) return false;
    *wheel = (uint8_t)n;
    return true;
}

bool orc_dec_vesc_status(const orc_frame_t *f, uint8_t *wheel, int32_t *erpm, int16_t *current_da)
{
    if (!vesc(f, ORC_VESC_STATUS, wheel)) return false;
    *erpm = (int32_t)be32(&f->data[0]);
    *current_da = (int16_t)be16(&f->data[4]);
    return true;
}

bool orc_dec_vesc_status4(const orc_frame_t *f, uint8_t *wheel, int16_t *temp_fet_dc, int16_t *temp_motor_dc)
{
    if (!vesc(f, ORC_VESC_STATUS_4, wheel)) return false;
    *temp_fet_dc = (int16_t)be16(&f->data[0]);
    *temp_motor_dc = (int16_t)be16(&f->data[2]);
    return true;
}

bool orc_dec_vesc_status5(const orc_frame_t *f, uint8_t *wheel, int16_t *v_in_dv)
{
    if (!vesc(f, ORC_VESC_STATUS_5, wheel)) return false;
    *v_in_dv = (int16_t)be16(&f->data[4]);
    return true;
}

static bool vesc_id(const orc_frame_t *f, uint8_t pkt, uint8_t controller_id)
{
    return f->ext && f->dlc == 8u && f->id == (((uint32_t)pkt << 8) | controller_id);
}

bool orc_dec_vesc_status_id(const orc_frame_t *f, uint8_t controller_id, int32_t *erpm, int16_t *current_da)
{
    if (!vesc_id(f, ORC_VESC_STATUS, controller_id)) return false;
    *erpm = (int32_t)be32(&f->data[0]);
    *current_da = (int16_t)be16(&f->data[4]);
    return true;
}

bool orc_dec_vesc_status4_id(const orc_frame_t *f, uint8_t controller_id, int16_t *temp_fet_dc,
                             int16_t *temp_motor_dc)
{
    if (!vesc_id(f, ORC_VESC_STATUS_4, controller_id)) return false;
    *temp_fet_dc = (int16_t)be16(&f->data[0]);
    *temp_motor_dc = (int16_t)be16(&f->data[2]);
    return true;
}

bool orc_dec_power_hb(const orc_frame_t *f, bool *estop_ok, bool *k1_closed, uint8_t *fault_flags)
{
    if (!is(f, ORC_ID_SAFETY_POWER_HB, false, 4)) return false;
    *estop_ok = (f->data[1] & 0x01u) != 0u;
    *k1_closed = (f->data[1] & 0x02u) != 0u;
    *fault_flags = f->data[2];
    return true;
}

bool orc_dec_power_bus(const orc_frame_t *f, uint16_t *v_bus_cv, int16_t *i_bus_da, int16_t *t_batt_dc,
                       uint8_t *fault_flags)
{
    if (!is(f, ORC_ID_POWER_BUS, false, 8)) return false;
    *v_bus_cv = le16(&f->data[0]);
    *i_bus_da = (int16_t)le16(&f->data[2]);
    *t_batt_dc = (int16_t)((int8_t)f->data[5] * 10);
    *fault_flags = f->data[7];
    return true;
}

bool orc_dec_power_branch(const orc_frame_t *f, int16_t *t_box_dc)
{
    if (!is(f, ORC_ID_POWER_BRANCH, false, 8)) return false;
    *t_box_dc = (int16_t)((int8_t)f->data[6] * 10);
    return true;
}

bool orc_dec_imu_accel(const orc_frame_t *f, int32_t acc_mmps2[3])
{
    if (!is(f, ORC_ID_IMU_ACCEL, false, 6)) return false;
    for (int i = 0; i < 3; i++) {
        acc_mmps2[i] = (int16_t)le16(&f->data[2 * i]); /* 0.001 m/s^2 = 1 mm/s^2 */
    }
    return true;
}

bool orc_dec_tool_status(const orc_frame_t *f, uint8_t *state, int16_t *temp_dc, uint8_t *fault_flags)
{
    if (!is(f, ORC_ID_TOOL_STATUS, false, 6)) return false;
    *state = f->data[0];
    *temp_dc = (int16_t)((int8_t)f->data[3] * 10);
    *fault_flags = f->data[4];
    return true;
}

bool orc_dec_mks_31(const orc_frame_t *f, uint8_t *joint, int64_t *counts)
{
    if (f->ext || f->dlc != 8u || f->id < ORC_ID_MKS_BASE + 1u || f->id > ORC_ID_MKS_BASE + 6u ||
        f->id == ORC_ID_MKS_BASE + 1u + ORC_MKS_J2 || f->data[0] != 0x31u) {
        return false;
    }
    uint32_t sum = f->id;
    for (int i = 0; i < 7; i++) sum += f->data[i];
    if ((uint8_t)sum != f->data[7]) return false;
    uint64_t v = 0;
    for (int i = 1; i <= 6; i++) v = (v << 8) | f->data[i];
    if (v & 0x800000000000ull) v |= 0xFFFF000000000000ull; /* sign-extend int48 */
    *joint = (uint8_t)(f->id - ORC_ID_MKS_BASE - 1u);
    *counts = (int64_t)v;
    return true;
}

/* ---- CANopen receive ---- */
bool orc_dec_co_tpdo1(const orc_frame_t *f, uint8_t node, uint16_t *statusword, int32_t *position,
                      uint16_t *error_code)
{
    if (!is(f, 0x180u + node, false, 8)) return false;
    *statusword = le16(&f->data[0]);
    *position = (int32_t)le32(&f->data[2]);
    *error_code = le16(&f->data[6]);
    return true;
}

bool orc_dec_co_emcy(const orc_frame_t *f, uint8_t node, uint16_t *error_code, uint8_t *error_register)
{
    if (!is(f, 0x080u + node, false, 8)) return false;
    *error_code = le16(&f->data[0]);
    *error_register = f->data[2];
    return true;
}

bool orc_dec_co_heartbeat(const orc_frame_t *f, uint8_t node, uint8_t *nmt_state)
{
    if (!is(f, 0x700u + node, false, 1)) return false;
    *nmt_state = (uint8_t)(f->data[0] & 0x7Fu); /* bit 7 is the node-guarding toggle */
    return true;
}

bool orc_dec_co_sdo_reply(const orc_frame_t *f, uint8_t node, uint8_t *cmd, uint16_t *index, uint8_t *subindex,
                          uint32_t *data)
{
    if (!is(f, 0x580u + node, false, 8)) return false;
    *cmd = f->data[0];
    *index = le16(&f->data[1]);
    *subindex = f->data[3];
    *data = le32(&f->data[4]);
    return true;
}

bool orc_dec_slide_tpdo2(const orc_frame_t *f, uint32_t *digital_inputs)
{
    if (!is(f, ORC_ID_SLIDE_TPDO2, false, 4)) return false;
    *digital_inputs = le32(&f->data[0]);
    return true;
}

bool orc_dec_j2_tpdo1(const orc_frame_t *f, uint16_t *statusword, int32_t *position, uint16_t *error_code)
{
    return orc_dec_co_tpdo1(f, ORC_CO_J2_NODE, statusword, position, error_code);
}

bool orc_dec_j2_emcy(const orc_frame_t *f, uint16_t *error_code, uint8_t *error_register)
{
    return orc_dec_co_emcy(f, ORC_CO_J2_NODE, error_code, error_register);
}

bool orc_dec_j2_heartbeat(const orc_frame_t *f, uint8_t *nmt_state)
{
    return orc_dec_co_heartbeat(f, ORC_CO_J2_NODE, nmt_state);
}

bool orc_dec_j2_sdo_reply(const orc_frame_t *f, uint8_t *cmd, uint16_t *index, uint8_t *subindex, uint32_t *data)
{
    return orc_dec_co_sdo_reply(f, ORC_CO_J2_NODE, cmd, index, subindex, data);
}

/* CiA 402 table of statusword bit patterns (bits 0..3, 5, 6) */
orc_ds402_t orc_ds402_state(uint16_t sw)
{
    if ((sw & 0x4Fu) == 0x00u) return ORC_DS_NOT_READY;
    if ((sw & 0x4Fu) == 0x40u) return ORC_DS_SWITCH_ON_DISABLED;
    if ((sw & 0x6Fu) == 0x21u) return ORC_DS_READY_TO_SWITCH_ON;
    if ((sw & 0x6Fu) == 0x23u) return ORC_DS_SWITCHED_ON;
    if ((sw & 0x6Fu) == 0x27u) return ORC_DS_OPERATION_ENABLED;
    if ((sw & 0x6Fu) == 0x07u) return ORC_DS_QUICK_STOP_ACTIVE;
    if ((sw & 0x4Fu) == 0x0Fu) return ORC_DS_FAULT_REACTION_ACTIVE;
    if ((sw & 0x4Fu) == 0x08u) return ORC_DS_FAULT;
    return ORC_DS_NOT_READY; /* undefined pattern: treat as not ready */
}
