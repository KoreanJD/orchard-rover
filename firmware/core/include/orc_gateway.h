/*
 * orc_gateway.h - SBC <-> driver gateway of the MCU (WBS G3, G4, F6). Portable C99, no RTOS/HAL.
 *
 * The SBC never talks to joint or wheel drivers. It sends targets on FDCAN3 (orchard_sbc.dbc);
 * the safety core (orc_safety.c) accepts, limits or replaces them; this module turns the core
 * outputs into MKS (J1, J3..J6), CANopen (J2) and VESC frames on the arm and chassis buses and turns
 * driver feedback into the MCU_JOINT_*, MCU_WHEEL_*, MCU_DRIVER frames for the SBC.
 *
 * J2 (Leadshine DMA882-CAN, CiA 301 / CiA 402), all object indexes CiA standard, drive support 잠정:
 *   boot: NMT reset communication every ORC_CO_BOOT_RETRY_MS until the J2 boot-up heartbeat arrives
 *   setup: expedited SDO writes (heartbeat producer/consumer, 0x6007, 0x605A, 0x6085, 0x6060 = 8 CSP,
 *          0x60C2 = 10 ms, RPDO1 / TPDO1 mapping, sync type 1), one per 10 ms, ack checked
 *   NMT start, then every 10 ms: RPDO1 (controlword 0x6040 + target 0x607A) in slot 1, SYNC in slot 9,
 *   MCU heartbeat 0x701 every 20 ms in slot 8. J2 answers each SYNC with TPDO1 (0x6041, 0x6064, 0x603F).
 *   The set-point moves toward the core target at the joint speed x arm_speed_permille with an
 *   acceleration limit (the drive-side profile MKS F5 has; CSP needs it from the master). HOLD freezes it.
 *   Safety, same as the MKS joints: TPDO1 freshness is joint source 1 (ORC_TO_MKS_MS -> core G3 stop);
 *   statusword fault, EMCY, enable timeout or failed setup -> orc_gw_j2_fault() -> driver_fault_mask bit 1
 *   (core SF-12). The drive itself quick-stops when the MCU heartbeat is gone for 100 ms (0x1016, 0x6007).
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
    uint16_t joint_cpr[6];         /* drive position counts per motor rev (MKS 16384, J2 DMA882-CAN 잠정) */
    uint8_t mks_acc;
    int8_t wheel_sign[6];          /* FL ML RL FR MR RR */
    int32_t vesc_brake_ma;
} orc_gw_cfg_t;

typedef struct {
    orc_bus_t bus;
    orc_frame_t f;
} orc_tx_t;

typedef enum {
    ORC_CO_WAIT_BOOT = 0,   /* NMT reset communication sent, waiting for boot-up */
    ORC_CO_SETUP = 1,       /* SDO setup table */
    ORC_CO_START = 2,       /* send NMT start */
    ORC_CO_RUN = 3,         /* PDOs */
    ORC_CO_SETUP_FAILED = 4 /* SDO abort or no reply: fault until the next boot-up */
} orc_co_phase_t;

/* orc_gw_j2_fault() bits */
#define ORC_J2F_DRIVE        0x01u /* statusword fault / fault reaction while the arm is powered */
#define ORC_J2F_EMCY         0x02u /* EMCY error code != 0 while the arm is powered */
#define ORC_J2F_ENABLE       0x04u /* CiA 402 operation enabled not reached in ORC_CO_ENABLE_TIMEOUT_MS */
#define ORC_J2F_SETUP        0x08u /* SDO setup failed */
#define ORC_J2F_FOLLOW       0x10u /* slide only (SF-16): position error > window or past an end, latched to reboot */

typedef struct {
    orc_co_phase_t phase;
    uint32_t phase_ms;
    bool reset_sent;
    uint8_t sdo_idx, sdo_tries;
    bool sdo_wait;
    uint32_t sdo_sent_ms;
    uint32_t sdo_abort;            /* last SDO abort code (diagnostics) */
    uint8_t nmt_state;             /* last J2 heartbeat state */
    bool tpdo_seen;
    uint16_t statusword, error_code;
    int32_t pos_actual;            /* 0x6064, counts. Open loop drive: the step count, not a measurement */
    bool emcy_active;
    uint16_t emcy_code;
    uint16_t controlword;          /* last sent */
    int32_t sp, sp_v;              /* CSP set-point (counts) and its step per 10 ms */
    bool want_prev, enable_timeout;
    uint32_t want_ms;
    uint32_t rx_tpdo, rx_emcy, boots;
} orc_co_t;

/* phase 1 weeder on the tool bus: slide CANopen node (0x23, CSP like J2 + TPDO2 0x60FD) and head VESC */
typedef struct {
    orc_co_t co;                   /* CANopen node state (same engine as J2) */
    bool homed;                    /* home switch seen since the drive booted */
    int32_t offset;                /* counts at slide position 0 mm (set at the home switch) */
    uint32_t di;                   /* last 0x60FD digital inputs */
    bool tpdo1_seen, tpdo2_seen;
    uint32_t tpdo1_ms, tpdo2_ms;
    int32_t prev_pos;              /* previous TPDO1 position, for "moving" */
    bool moving;
    /* SF-16 MCU following check: actual vs the last three set-points (TPDO1 is up to 2 periods behind) */
    int32_t sp_old[2];
    bool follow_on, follow_fault;
    uint32_t follow_ms;
    /* head VESC */
    bool head_seen;
    uint32_t head_ms;
    int32_t head_erpm;
    int16_t head_temp_fet_dc, head_temp_motor_dc;
} orc_gw_weeder_t;

typedef struct {
    orc_gw_cfg_t cfg;
    orc_co_t j2;                   /* J2 CANopen node state */
    orc_gw_weeder_t wd;            /* phase 1 weeder (slide drive, head VESC) */
    /* SBC receive */
    orc_e2e_t e2e_hb, e2e_op, e2e_arm_a, e2e_arm_b, e2e_weed;
    uint32_t weed_forwarded, weed_rejected;
    int16_t arm_target[6];
    bool arm_half_a;               /* A received, waiting for B */
    uint32_t arm_forwarded;        /* complete A+B commands accepted by the core */
    uint32_t arm_rejected;         /* complete commands rejected by the core (SF-07) */
    /* transmit counters (E2E rolling counters) */
    uint8_t cnt_hb, cnt_status, cnt_tool;
    uint8_t cnt_fb[5];             /* MCU_JOINT_A, MCU_JOINT_B, MCU_WHEEL_A, MCU_WHEEL_B, MCU_DRIVER */
    uint8_t cnt_weeder;            /* MCU_WEEDER (phase 1) */
} orc_gw_t;

/* Initialise with the configuration from orc_config.h. */
void orc_gw_init(orc_gw_t *g);

/* ---- conversions ---- */
/* joint angle (0.01 deg, ROS sign) -> drive counts: sign x (cdeg - offset) x ratio x cpr / 36000.
 * MKS joints clamp to the F5 24-bit range, J2 to int32. */
int32_t orc_gw_joint_counts(const orc_gw_cfg_t *cfg, uint8_t j, int32_t cdeg);
/* drive counts -> joint angle (0.01 deg, ROS sign) */
int32_t orc_gw_joint_cdeg(const orc_gw_cfg_t *cfg, uint8_t j, int64_t counts);
/* core wheel erpm (+ = forward) -> VESC motor erpm */
int32_t orc_gw_wheel_motor_erpm(const orc_gw_cfg_t *cfg, uint8_t w, int32_t wheel_erpm);
/* VESC motor erpm -> wheel speed in mrad/s, ROS sign, clamped to int16 */
int16_t orc_gw_wheel_mradps(const orc_gw_cfg_t *cfg, uint8_t w, int32_t motor_erpm);

/* ---- SBC -> core ----
 * Handles SBC_HEARTBEAT, SBC_OP_DRIVE, SBC_OP_ARM_A/B, SBC_OP_WEED (E2E: CRC + fresh counter). Returns false for
 * any other frame (SBC_LOG_REQ stays with the caller, it owns the log dump state). */
bool orc_gw_rx_sbc(orc_gw_t *g, orc_ctx_t *c, const orc_frame_t *f, uint32_t now_ms);

/* ---- core -> drivers ---- */
/* MKS frame for joint j from the core outputs. false = nothing to send (arm OFF, or j is J2). */
bool orc_gw_joint_frame(const orc_gw_t *g, const orc_outputs_t *o, uint8_t j, orc_frame_t *f);
/* J2 CANopen frame for this 10 ms period (NMT, SDO or RPDO1). false = nothing to send. Call once per 10 ms. */
bool orc_gw_j2_frame(orc_gw_t *g, const orc_outputs_t *o, uint32_t now_ms, orc_frame_t *f);
/* J2 fault reasons (ORC_J2F_*), 0 = none. The caller ORs (fault != 0) into driver_fault_mask bit 1. */
uint8_t orc_gw_j2_fault(const orc_gw_t *g);

/* ---- J2 -> gateway (arm bus). Returns ORC_GW_RX_NONE for frames that are not J2 CANopen. ---- */
typedef enum {
    ORC_GW_RX_NONE = 0, ORC_GW_RX_USED = 1, ORC_GW_RX_J2_POS = 2, ORC_GW_RX_SLIDE = 3, ORC_GW_RX_HEAD = 4
} orc_gw_rx_t;
/* ORC_GW_RX_J2_POS: TPDO1 accepted, *j2_cdeg = J2 angle (ROS sign); the caller feeds joint source 1. */
orc_gw_rx_t orc_gw_rx_arm(orc_gw_t *g, const orc_frame_t *f, uint32_t now_ms, int32_t *j2_cdeg);
/* number of entries in the J2 SDO setup table (for tests) */
size_t orc_gw_j2_setup_len(void);
/* VESC frame for wheel w: SET_CURRENT_BRAKE when braking, else SET_RPM with the motor sign. */
void orc_gw_wheel_frame(const orc_gw_t *g, const orc_outputs_t *o, uint8_t w, orc_frame_t *f);

/* ---- phase 1 weeder (tool bus) ----
 * Slide: same CANopen engine as J2 (boot-up, SDO setup incl. TPDO2 = 0x60FD, NMT start, CiA 402 enable, CSP
 * set-point with speed / acceleration limits from orc_outputs_t). HOMING creeps inward at slide_speed_mmps until the
 * home switch (0x60FD bit 2); the gateway then sets the offset so the switch is ORC_SLIDE_STOW_MM. Head: VESC id
 * ORC_VESC_HEAD_ID, SET_RPM or SET_CURRENT_BRAKE every 10 ms. */
bool orc_gw_slide_frame(orc_gw_t *g, const orc_outputs_t *o, uint32_t now_ms, orc_frame_t *f);
uint8_t orc_gw_slide_fault(const orc_gw_t *g);           /* ORC_J2F_* bits for the slide node */
size_t orc_gw_slide_setup_len(void);
void orc_gw_head_frame(const orc_gw_t *g, const orc_outputs_t *o, orc_frame_t *f);
int32_t orc_gw_slide_counts(const orc_gw_t *g, int32_t mm); /* mm -> drive counts with the home offset */
int32_t orc_gw_slide_mm(const orc_gw_t *g, int32_t counts);
/* Tool bus receive. ORC_GW_RX_SLIDE: TPDO2 arrived with a fresh TPDO1 (caller feeds ORC_SRC_SLIDE);
 * ORC_GW_RX_HEAD: head STATUS (caller feeds ORC_SRC_HEAD). */
orc_gw_rx_t orc_gw_rx_tool(orc_gw_t *g, const orc_frame_t *f, uint32_t now_ms);
/* Copy the weeder feedback into the core inputs. Stale sensors read tripped (feeler hit, swing tripped, home switch
 * unknown). A silent head counts as turning for ORC_REQ_HEAD_STOP_MS after its last report (it may be coasting). */
void orc_gw_weeder_inputs(const orc_gw_t *g, uint32_t now_ms, orc_inputs_t *in);

/* ---- drivers -> SBC ---- */
void orc_gw_driver_status(const orc_ctx_t *c, const orc_inputs_t *in, uint32_t now_ms, orc_drv_status_t *d);

/* One 1 ms slot of the TX schedule (slot = now % 10):
 *   0..5  chassis: VESC wheel <slot>       arm: MKS joint <slot>; slot 1 = J2 CANopen (NMT / SDO / RPDO1)
 *         SBC: 0 MCU_JOINT_A, 1 MCU_JOINT_B, 2 MCU_WHEEL_A, 3 MCU_WHEEL_B, 4 MCU_DRIVER
 *         phase 1 (tool bus = arm port): 0 head VESC, 1 slide CANopen; SBC 0 MCU_WEEDER every 20 ms, no MCU_JOINT
 *   6     every 20 ms: SAFETY_HEARTBEAT (chassis, arm), MCU_STATUS (SBC)
 *   7     every 20 ms: TOOL_CMD (arm, phase 2 only)
 *   8     every 100 ms: MCU_SNAPSHOT (SBC); every 20 ms: MCU_CO_HEARTBEAT (arm)
 *   9     every 10 ms: CANOPEN_SYNC (arm); log entry: MCU_LOG_A + MCU_LOG_B (SBC) when log_e != NULL
 * Returns the number of frames written to out. */
#define ORC_GW_TX_MAX 4u
size_t orc_gw_schedule(orc_gw_t *g, const orc_ctx_t *c, const orc_outputs_t *o, const orc_inputs_t *in,
                       uint32_t now_ms, const orc_log_entry_t *log_e, orc_tx_t out[ORC_GW_TX_MAX]);

#ifdef __cplusplus
}
#endif

#endif /* ORC_GATEWAY_H */
