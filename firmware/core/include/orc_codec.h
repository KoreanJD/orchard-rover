/*
 * orc_codec.h - CAN frame encode/decode for every message the MCU firmware uses (WBS F6).
 *
 * Layouts follow hardware/can/orchard.dbc (chassis + arm buses) and hardware/can/orchard_sbc.dbc
 * (SBC <-> MCU bus, FDCAN3). tests/test_firmware_core.py checks this table and sample frames
 * against both DBC files with cantools.
 *
 * E2E protection on project-defined safety frames: rolling counter in byte 0 and CRC-8/SAE-J1850
 * (poly 0x1D, init 0xFF, xorout 0xFF) in the last byte, computed over the 11-bit ID (low byte,
 * high byte) followed by data[0 .. dlc-2]. Including the ID detects a frame sent on the wrong ID.
 *
 * Joint drivers: J1, J3..J6 MKS SERVO native frames (ID 0x100 + joint number). J2 is a Leadshine DMA882-CAN
 * (BOM AD-11) and speaks CANopen CiA 301 / CiA 402 on the same arm bus: node ORC_CO_J2_NODE, predefined
 * connection set, little-endian. These frames carry no E2E bytes (CANopen has none); NMT and SDO are events.
 */
#ifndef ORC_CODEC_H
#define ORC_CODEC_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "orc_safety.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    uint32_t id;
    bool ext;
    uint8_t dlc;
    uint8_t data[8];
} orc_frame_t;

typedef enum { ORC_BUS_CHASSIS = 0, ORC_BUS_ARM = 1, ORC_BUS_SBC = 2, ORC_BUS_COUNT = 3 } orc_bus_t;

#define ORC_BUSM(b) (1u << (b))

typedef struct {
    const char *name;   /* DBC message name */
    uint32_t id;        /* without the DBC extended flag bit */
    bool ext;
    uint8_t dlc;        /* DBC DLC (MKS: largest code; CANOPEN_SYNC: 0) */
    uint8_t bus_mask;   /* ORC_BUSM(...) */
    bool mcu_tx;        /* MCU transmits this message */
    const char *dbc;    /* "orchard.dbc" or "orchard_sbc.dbc" */
} orc_msg_def_t;

extern const orc_msg_def_t orc_msg_table[];
extern const size_t orc_msg_count;

/* IDs */
#define ORC_ID_SAFETY_HEARTBEAT 0x010u
#define ORC_ID_SAFETY_POWER_HB  0x011u
#define ORC_ID_MKS_BASE         0x100u /* + joint number 1, 3..6 (J2 is CANopen) */
#define ORC_MKS_J2              1u     /* joint index of J2: no MKS frames for it */
#define ORC_ID_TOOL_CMD         0x210u
#define ORC_ID_TOOL_STATUS      0x211u
#define ORC_ID_IMU_ACCEL        0x300u
#define ORC_ID_POWER_BUS        0x400u
#define ORC_ID_POWER_BRANCH     0x401u
#define ORC_ID_SBC_HEARTBEAT    0x020u
#define ORC_ID_SBC_OP_DRIVE     0x021u
#define ORC_ID_SBC_OP_ARM_A     0x022u
#define ORC_ID_SBC_OP_ARM_B     0x023u
#define ORC_ID_SBC_OP_WEED      0x024u /* phase 1 weeder command */
#define ORC_ID_MCU_STATUS       0x030u
#define ORC_ID_MCU_SNAPSHOT     0x031u
#define ORC_ID_MCU_JOINT_A      0x032u
#define ORC_ID_MCU_JOINT_B      0x033u
#define ORC_ID_MCU_WHEEL_A      0x034u
#define ORC_ID_MCU_WHEEL_B      0x035u
#define ORC_ID_MCU_DRIVER       0x036u
#define ORC_ID_MCU_WEEDER       0x037u /* phase 1 weeder status */
#define ORC_ID_MCU_LOG_A        0x038u
#define ORC_ID_MCU_LOG_B        0x039u
#define ORC_ID_SBC_LOG_REQ      0x03Fu

/* CANopen (CiA 301 predefined connection set). Node ids are this project's choice (잠정): 0x22 keeps every
 * J2 COB-ID clear of the MKS, tool, IMU and power IDs, and no NMT frame [cmd, 0x22] passes the MKS checksum
 * that the MKS drivers apply to ID 0 (their broadcast address). */
#define ORC_CO_J2_NODE          0x22u
#define ORC_CO_MASTER_NODE      0x01u
#define ORC_ID_CO_NMT           0x000u
#define ORC_ID_CO_SYNC          0x080u
#define ORC_ID_J2_EMCY          (0x080u + ORC_CO_J2_NODE)
#define ORC_ID_J2_TPDO1         (0x180u + ORC_CO_J2_NODE)
#define ORC_ID_J2_RPDO1         (0x200u + ORC_CO_J2_NODE)
#define ORC_ID_J2_SDO_TX        (0x580u + ORC_CO_J2_NODE) /* server -> client (J2 -> MCU) */
#define ORC_ID_J2_SDO_RX        (0x600u + ORC_CO_J2_NODE) /* client -> server (MCU -> J2) */
#define ORC_ID_J2_HB            (0x700u + ORC_CO_J2_NODE)
#define ORC_ID_MCU_CO_HB        (0x700u + ORC_CO_MASTER_NODE)
/* phase 1 weeder slide drive, CANopen node ORC_CO_SLIDE_NODE (0x23) on the tool bus (the freed arm bus) */
#define ORC_ID_SLIDE_EMCY       (0x080u + ORC_CO_SLIDE_NODE)
#define ORC_ID_SLIDE_TPDO1      (0x180u + ORC_CO_SLIDE_NODE)
#define ORC_ID_SLIDE_RPDO1      (0x200u + ORC_CO_SLIDE_NODE)
#define ORC_ID_SLIDE_TPDO2      (0x280u + ORC_CO_SLIDE_NODE)
#define ORC_ID_SLIDE_SDO_TX     (0x580u + ORC_CO_SLIDE_NODE)
#define ORC_ID_SLIDE_SDO_RX     (0x600u + ORC_CO_SLIDE_NODE)
#define ORC_ID_SLIDE_HB         (0x700u + ORC_CO_SLIDE_NODE)

#define ORC_NMT_START           0x01u
#define ORC_NMT_STOP            0x02u
#define ORC_NMT_PRE_OP          0x80u
#define ORC_NMT_RESET_NODE      0x81u
#define ORC_NMT_RESET_COMM      0x82u
#define ORC_NMT_ST_BOOTUP       0x00u
#define ORC_NMT_ST_STOPPED      0x04u
#define ORC_NMT_ST_OPERATIONAL  0x05u
#define ORC_NMT_ST_PRE_OP       0x7Fu

/* CiA 402 controlword commands (0x6040) */
#define ORC_CW_DISABLE_VOLTAGE  0x0000u
#define ORC_CW_SHUTDOWN         0x0006u
#define ORC_CW_SWITCH_ON        0x0007u
#define ORC_CW_ENABLE_OP        0x000Fu
#define ORC_CW_FAULT_RESET      0x0080u

/* VESC extended ID = (packet << 8) | controller id. Controller ids 11..16 = FL ML RL FR MR RR. */
#define ORC_VESC_ID0            11u
#define ORC_VESC_SET_CURRENT_BRAKE 2u
#define ORC_VESC_SET_RPM        3u
#define ORC_VESC_STATUS         9u
#define ORC_VESC_STATUS_4       16u
#define ORC_VESC_STATUS_5       27u

uint8_t orc_e2e_crc(uint32_t id, const uint8_t *data, uint8_t dlc);
void orc_e2e_seal(orc_frame_t *f); /* writes CRC into the last byte */

typedef struct {
    uint8_t last_counter;
    bool seen;
    uint32_t crc_errors;
    uint32_t repeat_errors;
} orc_e2e_t;

/* true if CRC is good and the counter differs from the previous accepted one */
bool orc_e2e_accept(orc_e2e_t *st, const orc_frame_t *f);

/* ---- MCU transmit ---- */
void orc_enc_safety_heartbeat(orc_frame_t *f, uint8_t counter, const orc_outputs_t *o);
void orc_enc_vesc_rpm(orc_frame_t *f, uint8_t wheel, int32_t erpm);
void orc_enc_vesc_brake(orc_frame_t *f, uint8_t wheel, int32_t current_ma);
void orc_enc_mks_f5(orc_frame_t *f, uint8_t joint, uint16_t speed_rpm, uint8_t acc, int32_t abs_axis);
void orc_enc_mks_f6(orc_frame_t *f, uint8_t joint, bool ccw, uint16_t speed_rpm, uint8_t acc);
void orc_enc_mks_f7(orc_frame_t *f, uint8_t joint);
/* CANopen, MCU -> J2 */
void orc_enc_co_nmt(orc_frame_t *f, uint8_t command, uint8_t node);
void orc_enc_co_sync(orc_frame_t *f);
void orc_enc_co_heartbeat(orc_frame_t *f, uint8_t node, uint8_t nmt_state);
void orc_enc_j2_rpdo1(orc_frame_t *f, uint16_t controlword, int32_t target_counts);
/* expedited SDO download (write) of 1..4 bytes to the J2 object dictionary */
void orc_enc_j2_sdo_write(orc_frame_t *f, uint16_t index, uint8_t subindex, uint32_t value, uint8_t size);
/* same frames for any CANopen node (J2 0x22, weeder slide 0x23) */
void orc_enc_co_rpdo1(orc_frame_t *f, uint8_t node, uint16_t controlword, int32_t target_counts);
void orc_enc_co_sdo_write(orc_frame_t *f, uint8_t node, uint16_t index, uint8_t subindex, uint32_t value, uint8_t size);
/* VESC frames for any controller id (wheels 11..16 chassis bus, weeder head ORC_VESC_HEAD_ID tool bus) */
void orc_enc_vesc_rpm_id(orc_frame_t *f, uint8_t controller_id, int32_t erpm);
void orc_enc_vesc_brake_id(orc_frame_t *f, uint8_t controller_id, int32_t current_ma);
/* phase 1 SBC feedback: weeder mode, slide sub-state, flags (ORC_WF_*), slide position mm, head rpm */
void orc_enc_mcu_weeder(orc_frame_t *f, uint8_t counter, uint8_t mode, uint8_t slide_state, uint8_t flags,
                        int16_t slide_pos_mm, int16_t head_rpm);
void orc_enc_tool_cmd(orc_frame_t *f, uint8_t counter, bool enable, bool trigger, uint8_t speed_half_pct);
void orc_enc_mcu_status(orc_frame_t *f, uint8_t counter, const orc_outputs_t *o, int32_t tilt_cdeg);
void orc_enc_mcu_snapshot(orc_frame_t *f, uint16_t v_bus_cv, int16_t i_bus_da, int8_t temp_c, uint16_t v_k1_cv);
void orc_enc_mcu_log(orc_frame_t *a, orc_frame_t *b, const orc_log_entry_t *e);
/* SBC feedback (orchard_sbc.dbc). half 0 = J1..J3 / FL ML RL, half 1 = J4..J6 / FR MR RR. */
void orc_enc_mcu_joint(orc_frame_t *f, uint8_t half, uint8_t counter, const int16_t pos_cdeg[3]);
void orc_enc_mcu_wheel(orc_frame_t *f, uint8_t half, uint8_t counter, const int16_t vel_mradps[3]);

typedef struct {
    uint8_t joint_stale;   /* bit i: joint i feedback older than ORC_TO_MKS_MS */
    uint8_t wheel_stale;   /* bit i: wheel i feedback older than ORC_TO_VESC_MS */
    uint8_t hot_wheel;     /* 1 + index of the hottest FET, 0 = none */
    uint8_t joint_fault;   /* bit i: joint i driver error */
    uint8_t wheel_fault;   /* bit i: wheel i fault */
    int8_t temp_fet_max_c;
    uint8_t arm_rejects;   /* rolling count of rejected SBC arm commands (SF-07) */
} orc_drv_status_t;
void orc_enc_mcu_driver(orc_frame_t *f, uint8_t counter, const orc_drv_status_t *d);

/* ---- MCU receive. Return false if the frame is not that message or fails checks. ---- */
bool orc_dec_sbc_heartbeat(const orc_frame_t *f, uint8_t *sbc_state);
bool orc_dec_op_drive(const orc_frame_t *f, orc_op_cmd_t *cmd);
bool orc_dec_op_arm(const orc_frame_t *f, uint8_t *first_joint, int16_t target_cdeg[3]);
bool orc_dec_op_weed(const orc_frame_t *f, orc_weed_cmd_t *cmd);
bool orc_dec_log_req(const orc_frame_t *f, uint8_t *ring, uint16_t *from_seq, uint8_t *count);
bool orc_dec_vesc_status(const orc_frame_t *f, uint8_t *wheel, int32_t *erpm, int16_t *current_da);
bool orc_dec_vesc_status4(const orc_frame_t *f, uint8_t *wheel, int16_t *temp_fet_dc, int16_t *temp_motor_dc);
bool orc_dec_vesc_status5(const orc_frame_t *f, uint8_t *wheel, int16_t *v_in_dv);
/* one VESC by controller id (weeder head) */
bool orc_dec_vesc_status_id(const orc_frame_t *f, uint8_t controller_id, int32_t *erpm, int16_t *current_da);
bool orc_dec_vesc_status4_id(const orc_frame_t *f, uint8_t controller_id, int16_t *temp_fet_dc,
                             int16_t *temp_motor_dc);
bool orc_dec_power_hb(const orc_frame_t *f, bool *estop_ok, bool *k1_closed, uint8_t *fault_flags);
bool orc_dec_power_bus(const orc_frame_t *f, uint16_t *v_bus_cv, int16_t *i_bus_da, int16_t *t_batt_dc,
                       uint8_t *fault_flags);
bool orc_dec_power_branch(const orc_frame_t *f, int16_t *t_box_dc);
bool orc_dec_imu_accel(const orc_frame_t *f, int32_t acc_mmps2[3]);
bool orc_dec_tool_status(const orc_frame_t *f, uint8_t *state, int16_t *temp_dc, uint8_t *fault_flags);
/* MKS 31H encoder reply (int48 counts). joint is 0, 2..5 (J2 is CANopen, ID 0x102 is rejected). */
bool orc_dec_mks_31(const orc_frame_t *f, uint8_t *joint, int64_t *counts);
/* CANopen, J2 -> MCU */
bool orc_dec_j2_tpdo1(const orc_frame_t *f, uint16_t *statusword, int32_t *position, uint16_t *error_code);
bool orc_dec_j2_emcy(const orc_frame_t *f, uint16_t *error_code, uint8_t *error_register);
bool orc_dec_j2_heartbeat(const orc_frame_t *f, uint8_t *nmt_state);
/* SDO reply: cmd 0x60 = download ack, 0x80 = abort (abort code in *data). */
bool orc_dec_j2_sdo_reply(const orc_frame_t *f, uint8_t *cmd, uint16_t *index, uint8_t *subindex, uint32_t *data);
/* same for any node */
bool orc_dec_co_tpdo1(const orc_frame_t *f, uint8_t node, uint16_t *statusword, int32_t *position,
                      uint16_t *error_code);
bool orc_dec_co_emcy(const orc_frame_t *f, uint8_t node, uint16_t *error_code, uint8_t *error_register);
bool orc_dec_co_heartbeat(const orc_frame_t *f, uint8_t node, uint8_t *nmt_state);
bool orc_dec_co_sdo_reply(const orc_frame_t *f, uint8_t node, uint8_t *cmd, uint16_t *index, uint8_t *subindex,
                          uint32_t *data);
/* weeder slide TPDO2: digital inputs 0x60FD (u32) */
bool orc_dec_slide_tpdo2(const orc_frame_t *f, uint32_t *digital_inputs);

/* CiA 402 state from the statusword (0x6041) */
typedef enum {
    ORC_DS_NOT_READY = 0,
    ORC_DS_SWITCH_ON_DISABLED,
    ORC_DS_READY_TO_SWITCH_ON,
    ORC_DS_SWITCHED_ON,
    ORC_DS_OPERATION_ENABLED,
    ORC_DS_QUICK_STOP_ACTIVE,
    ORC_DS_FAULT_REACTION_ACTIVE,
    ORC_DS_FAULT,
} orc_ds402_t;
orc_ds402_t orc_ds402_state(uint16_t statusword);

#ifdef __cplusplus
}
#endif

#endif /* ORC_CODEC_H */
