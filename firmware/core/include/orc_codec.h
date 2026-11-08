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
    uint8_t dlc;        /* DBC DLC (MKS: largest code) */
    uint8_t bus_mask;   /* ORC_BUSM(...) */
    bool mcu_tx;        /* MCU transmits this message */
    const char *dbc;    /* "orchard.dbc" or "orchard_sbc.dbc" */
} orc_msg_def_t;

extern const orc_msg_def_t orc_msg_table[];
extern const size_t orc_msg_count;

/* IDs */
#define ORC_ID_SAFETY_HEARTBEAT 0x010u
#define ORC_ID_SAFETY_POWER_HB  0x011u
#define ORC_ID_MKS_BASE         0x100u /* + joint number 1..6 */
#define ORC_ID_TOOL_CMD         0x210u
#define ORC_ID_TOOL_STATUS      0x211u
#define ORC_ID_IMU_ACCEL        0x300u
#define ORC_ID_POWER_BUS        0x400u
#define ORC_ID_POWER_BRANCH     0x401u
#define ORC_ID_SBC_HEARTBEAT    0x020u
#define ORC_ID_SBC_OP_DRIVE     0x021u
#define ORC_ID_SBC_OP_ARM_A     0x022u
#define ORC_ID_SBC_OP_ARM_B     0x023u
#define ORC_ID_MCU_STATUS       0x030u
#define ORC_ID_MCU_SNAPSHOT     0x031u
#define ORC_ID_MCU_JOINT_A      0x032u
#define ORC_ID_MCU_JOINT_B      0x033u
#define ORC_ID_MCU_WHEEL_A      0x034u
#define ORC_ID_MCU_WHEEL_B      0x035u
#define ORC_ID_MCU_DRIVER       0x036u
#define ORC_ID_MCU_LOG_A        0x038u
#define ORC_ID_MCU_LOG_B        0x039u
#define ORC_ID_SBC_LOG_REQ      0x03Fu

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
bool orc_dec_log_req(const orc_frame_t *f, uint8_t *ring, uint16_t *from_seq, uint8_t *count);
bool orc_dec_vesc_status(const orc_frame_t *f, uint8_t *wheel, int32_t *erpm, int16_t *current_da);
bool orc_dec_vesc_status4(const orc_frame_t *f, uint8_t *wheel, int16_t *temp_fet_dc, int16_t *temp_motor_dc);
bool orc_dec_vesc_status5(const orc_frame_t *f, uint8_t *wheel, int16_t *v_in_dv);
bool orc_dec_power_hb(const orc_frame_t *f, bool *estop_ok, bool *k1_closed, uint8_t *fault_flags);
bool orc_dec_power_bus(const orc_frame_t *f, uint16_t *v_bus_cv, int16_t *i_bus_da, int16_t *t_batt_dc,
                       uint8_t *fault_flags);
bool orc_dec_power_branch(const orc_frame_t *f, int16_t *t_box_dc);
bool orc_dec_imu_accel(const orc_frame_t *f, int32_t acc_mmps2[3]);
bool orc_dec_tool_status(const orc_frame_t *f, uint8_t *state, int16_t *temp_dc, uint8_t *fault_flags);
/* MKS 31H encoder reply (int48 counts). joint is 0..5. */
bool orc_dec_mks_31(const orc_frame_t *f, uint8_t *joint, int64_t *counts);

#ifdef __cplusplus
}
#endif

#endif /* ORC_CODEC_H */
