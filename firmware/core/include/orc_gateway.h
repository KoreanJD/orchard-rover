/*
 * orc_gateway.h - SBC <-> driver gateway of the MCU (WBS G3, G4, F6). Portable C99, no RTOS/HAL.
 *
 * The SBC never talks to joint or wheel drivers. It sends targets on FDCAN3 (orchard_sbc.dbc);
 * the safety core (orc_safety.c) accepts, limits or replaces them; this module turns the core
 * outputs into MKS / VESC frames on the arm and chassis buses and turns driver feedback into the
 * MCU_JOINT_*, MCU_WHEEL_*, MCU_DRIVER frames for the SBC.
 *
 *   SBC frame --orc_gw_rx_sbc--> orc_rx_operator / orc_rx_arm_cmd   (E2E checked, A+B pairing)
 *   orc_step outputs --orc_gw_schedule--> per-ms TX list (one frame per driver bus per ms)
 *
 * Sign convention: the SBC side carries ROS/URDF joint angles (0.01 deg) and ROS wheel speeds
 * (+ = forward on both sides). Motor sign, ratio and zero offset are applied here only
 * (ORC_JOINT_*, ORC_WHEEL_SIGN in orc_config.h).
 */
#ifndef ORC_GATEWAY_H
#define ORC_GATEWAY_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "orc_codec.h"
#include "orc_safety.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    uint16_t joint_ratio[6];
    int8_t joint_sign[6];
    int16_t joint_offset_cdeg[6];
    uint16_t joint_speed_rpm[6];   /* motor rpm at configured joint speed (arm_speed_permille 1000) */
    uint8_t mks_acc;
    int8_t wheel_sign[6];          /* FL ML RL FR MR RR */
    int32_t vesc_brake_ma;
} orc_gw_cfg_t;

typedef struct {
    orc_bus_t bus;
    orc_frame_t f;
} orc_tx_t;

typedef struct {
    orc_gw_cfg_t cfg;
    /* SBC receive */
    orc_e2e_t e2e_hb, e2e_op, e2e_arm_a, e2e_arm_b;
    int16_t arm_target[6];
    bool arm_half_a;               /* A received, waiting for B */
    uint32_t arm_forwarded;        /* complete A+B commands accepted by the core */
    uint32_t arm_rejected;         /* complete commands rejected by the core (SF-07) */
    /* transmit counters (E2E rolling counters) */
    uint8_t cnt_hb, cnt_status, cnt_tool;
    uint8_t cnt_fb[5];             /* MCU_JOINT_A, MCU_JOINT_B, MCU_WHEEL_A, MCU_WHEEL_B, MCU_DRIVER */
} orc_gw_t;

/* Initialise with the configuration from orc_config.h. */
void orc_gw_init(orc_gw_t *g);

/* ---- conversions ---- */
/* joint angle (0.01 deg, ROS sign) -> MKS absolute counts: sign x (cdeg - offset) x ratio x 16384 / 36000 */
int32_t orc_gw_joint_counts(const orc_gw_cfg_t *cfg, uint8_t j, int32_t cdeg);
/* MKS counts -> joint angle (0.01 deg, ROS sign) */
int32_t orc_gw_joint_cdeg(const orc_gw_cfg_t *cfg, uint8_t j, int64_t counts);
/* core wheel erpm (+ = forward) -> VESC motor erpm */
int32_t orc_gw_wheel_motor_erpm(const orc_gw_cfg_t *cfg, uint8_t w, int32_t wheel_erpm);
/* VESC motor erpm -> wheel speed in mrad/s, ROS sign, clamped to int16 */
int16_t orc_gw_wheel_mradps(const orc_gw_cfg_t *cfg, uint8_t w, int32_t motor_erpm);

/* ---- SBC -> core ----
 * Handles SBC_HEARTBEAT, SBC_OP_DRIVE, SBC_OP_ARM_A/B (E2E: CRC + fresh counter). Returns false for
 * any other frame (SBC_LOG_REQ stays with the caller, it owns the log dump state). */
bool orc_gw_rx_sbc(orc_gw_t *g, orc_ctx_t *c, const orc_frame_t *f, uint32_t now_ms);

/* ---- core -> drivers ---- */
/* MKS frame for joint j from the core outputs. false = nothing to send (arm OFF). */
bool orc_gw_joint_frame(const orc_gw_t *g, const orc_outputs_t *o, uint8_t j, orc_frame_t *f);
/* VESC frame for wheel w: SET_CURRENT_BRAKE when braking, else SET_RPM with the motor sign. */
void orc_gw_wheel_frame(const orc_gw_t *g, const orc_outputs_t *o, uint8_t w, orc_frame_t *f);

/* ---- drivers -> SBC ---- */
void orc_gw_driver_status(const orc_ctx_t *c, const orc_inputs_t *in, uint32_t now_ms, orc_drv_status_t *d);

/* One 1 ms slot of the TX schedule (slot = now % 10):
 *   0..5  chassis: VESC wheel <slot>       arm: MKS joint <slot>
 *         SBC: 0 MCU_JOINT_A, 1 MCU_JOINT_B, 2 MCU_WHEEL_A, 3 MCU_WHEEL_B, 4 MCU_DRIVER
 *   6     every 20 ms: SAFETY_HEARTBEAT (chassis, arm), MCU_STATUS (SBC)
 *   7     every 20 ms: TOOL_CMD (arm)
 *   8     every 100 ms: MCU_SNAPSHOT (SBC)
 *   9     log entry: MCU_LOG_A + MCU_LOG_B (SBC) when log_e != NULL
 * Returns the number of frames written to out. */
#define ORC_GW_TX_MAX 4u
size_t orc_gw_schedule(orc_gw_t *g, const orc_ctx_t *c, const orc_outputs_t *o, const orc_inputs_t *in,
                       uint32_t now_ms, const orc_log_entry_t *log_e, orc_tx_t out[ORC_GW_TX_MAX]);

#ifdef __cplusplus
}
#endif

#endif /* ORC_GATEWAY_H */
