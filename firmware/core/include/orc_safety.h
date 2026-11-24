/*
 * orc_safety.h - portable safety state machine and control loop core (WBS G3, G11, G12).
 *
 * No RTOS or HAL dependency. The caller (Zephyr app or host test) owns time:
 *   - orc_rx_*()  report received frames with their receive time,
 *   - orc_step()  runs one control tick with the latest inputs and returns outputs.
 *
 * This core is a software supervisor. Emergency stop, link-loss stop by the radio receiver and the
 * KW watchdog relay cut power in hardware (docs/safety-circuit.md). The core can only cut more.
 */
#ifndef ORC_SAFETY_H
#define ORC_SAFETY_H

#include <stdbool.h>
#include <stdint.h>

#include "orc_config.h"
#include "orc_log.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Robot state. Value is sent in SAFETY_HEARTBEAT.robot_state and MCU_STATUS.state. */
typedef enum {
    ORC_ST_INOPERABLE = 0,    /* power-on default, no actuator power (SF-11) */
    ORC_ST_READY = 1,         /* main power on, brakes engaged, no motion */
    ORC_ST_DRIVE = 2,         /* teleop drive, arm stowed (S9) */
    ORC_ST_ARM = 3,           /* teleop arm, wheels braked */
    ORC_ST_TOOL = 4,          /* ARM + tool power, hold-to-run */
    ORC_ST_SAFE_STOP_CAT0 = 5,/* all axes stop now, arm brakes now */
    ORC_ST_SAFE_STOP_CAT1 = 6,/* drive/tool stop now, arm controlled ramp then brakes */
    ORC_ST_FAULT = 7,         /* latched, K1 off, KW pulse stopped */
#if ORC_PHASE1
    ORC_ST_WEED = 8,          /* phase 1: teleop drive <= 0.25 m/s + side weeder (slide, head), SF-15 */
    ORC_ST_COUNT = 9
#else
    ORC_ST_COUNT = 8
#endif
} orc_state_t;

/* Operator request carried in SBC_OP_DRIVE.request. Acted on only on a NONE -> X edge. */
typedef enum {
    ORC_REQ_NONE = 0,
    ORC_REQ_ENABLE = 1,   /* INOPERABLE -> READY */
    ORC_REQ_DISABLE = 2,  /* READY -> INOPERABLE */
    ORC_REQ_DRIVE = 3,    /* READY -> DRIVE */
    ORC_REQ_ARM = 4,      /* READY -> ARM */
    ORC_REQ_TOOL = 5,     /* ARM -> TOOL */
    ORC_REQ_IDLE = 6,     /* DRIVE/ARM/TOOL -> READY (TOOL -> ARM) */
    ORC_REQ_RESUME = 7,   /* SAFE_STOP_* -> READY */
    ORC_REQ_RESET = 8,    /* FAULT -> INOPERABLE */
    ORC_REQ_STOP = 9,     /* operator soft stop: -> SAFE_STOP_CAT1 */
    ORC_REQ_WEED = 10,    /* phase 1: READY -> WEED (rejected in phase 2) */
    ORC_REQ_COUNT = 11
} orc_request_t;

/* Cause codes: why the current state was entered, or why a request was rejected. Logged (G12). */
typedef enum {
    ORC_C_NONE = 0,
    ORC_C_POWER_ON = 1,
    ORC_C_REQUEST = 2,          /* operator request accepted */
    ORC_C_ESTOP_CHAIN = 3,      /* SF-01 hard-wired chain open (read-only) */
    ORC_C_OP_LINK_LOSS = 4,     /* SF-02 / G11 */
    ORC_C_SBC_TIMEOUT = 5,      /* SF-03 / G3 */
    ORC_C_POWER_HB_TIMEOUT = 6,
    ORC_C_IMU_TIMEOUT = 7,
    ORC_C_VESC_TIMEOUT = 8,     /* detail = wheel index */
    ORC_C_MKS_TIMEOUT = 9,      /* detail = joint index */
    ORC_C_TOOL_TIMEOUT = 10,
    ORC_C_UNDERVOLTAGE = 11,    /* SF-04 */
    ORC_C_OVERVOLTAGE = 12,     /* SF-12 */
    ORC_C_OVERCURRENT = 13,
    ORC_C_OVERTEMP = 14,        /* detail = sensor index */
    ORC_C_DRIVER_FAULT = 15,    /* detail = node */
    ORC_C_TILT_ARM = 16,        /* SF-05 */
    ORC_C_TILT_DRIVE = 17,
    ORC_C_CHARGER = 18,         /* SF-06 */
    ORC_C_ARM_NOT_STOWED = 19,  /* SF-08 */
    ORC_C_POSITION_TRUST = 20,  /* SF-10 */
    ORC_C_TOOL_HOLD_RELEASED = 21, /* SF-09 */
    ORC_C_INDICATOR_FAULT = 22, /* SF-11 */
    ORC_C_SELF_TEST_TIMEOUT = 23,
    ORC_C_SAFE_STOP_TIMEOUT = 24,
    ORC_C_RESIDUAL_VOLTAGE = 25,/* detail = rail index */
    ORC_C_K1_STUCK = 26,
    ORC_C_PRECHARGE_TIMEOUT = 27,
    ORC_C_WATCHDOG = 28,        /* detail = task index */
    ORC_C_LOOP_OVERRUN = 29,
    ORC_C_BAD_TIME = 30,
    ORC_C_FORBIDDEN_TRANSITION = 31,
    ORC_C_CMD_LIMIT = 32,       /* SF-07 joint target rejected */
    ORC_C_GUARD = 33,           /* request rejected by a guard; detail = failed guard */
    ORC_C_IMU_FAULT = 34,
    ORC_C_ARM_RAIL_COLLAPSE = 35, /* 24V_A lost while it should be up; detail = 24V_A pre-diode ADC volts */
    ORC_C_SLIDE_TIMEOUT = 36,   /* phase 1: weeder slide drive TPDO stale (G3) */
    ORC_C_HEAD_TIMEOUT = 37,    /* phase 1: head VESC STATUS stale (G3) */
    ORC_C_SWING_TRIP = 38,      /* phase 1 SF-15: swing-away arm angle switch open while weeding */
    ORC_C_WEEDER_FAULT = 39,    /* phase 1 SF-12: detail 1 slide drive fault, 2 head fault, 3 homing timeout */
    ORC_C_COUNT = 40
} orc_cause_t;

/* Receive sources with a freshness timeout. */
typedef enum {
    ORC_SRC_SBC_HB = 0,
    ORC_SRC_POWER_HB,
    ORC_SRC_IMU,
    ORC_SRC_TOOL,
    ORC_SRC_POWER_BUS,
    ORC_SRC_VESC0, ORC_SRC_VESC1, ORC_SRC_VESC2, ORC_SRC_VESC3, ORC_SRC_VESC4, ORC_SRC_VESC5,
    ORC_SRC_MKS0, ORC_SRC_MKS1, ORC_SRC_MKS2, ORC_SRC_MKS3, ORC_SRC_MKS4, ORC_SRC_MKS5,
#if ORC_PHASE1
    ORC_SRC_SLIDE,   /* weeder slide drive TPDO1 + TPDO2 (both fresh) */
    ORC_SRC_HEAD,    /* head VESC STATUS */
#endif
    ORC_SRC_COUNT
} orc_src_t;

/* Watchdog checkpoints. A task missing its deadline stops KW pulses and IWDG feeding. */
typedef enum {
    ORC_TASK_CTRL = 0,   /* orc_step itself (checked in by the core) */
    ORC_TASK_CAN_RX = 1,
    ORC_TASK_CAN_TX = 2,
    ORC_TASK_ADC = 3
} orc_task_t;

/* Rails checked for residual voltage after a cut. */
typedef enum {
    ORC_RAIL_WHEEL_BRAKE = 0, ORC_RAIL_ARM_BRAKE, ORC_RAIL_24VA_PRE, ORC_RAIL_24VA_BANK,
    ORC_RAIL_J2_PRE, ORC_RAIL_J2_BANK, ORC_RAIL_COUNT
} orc_rail_t;

/* Status lamp pattern (SF-11). Body lamp + operator display show the same code. */
typedef enum {
    ORC_LAMP_OFF = 0,          /* INOPERABLE: steady off, green ready lamp off */
    ORC_LAMP_READY = 1,        /* steady green */
    ORC_LAMP_ACTIVE = 2,       /* flashing amber + beeper (drive/arm) */
    ORC_LAMP_TOOL = 3,         /* fast flashing amber + beeper */
    ORC_LAMP_STOP = 4,         /* steady red */
    ORC_LAMP_FAULT = 5         /* flashing red */
} orc_lamp_t;

typedef enum { ORC_ARM_OFF = 0, ORC_ARM_HOLD = 1, ORC_ARM_TRACK = 2, ORC_ARM_RAMP = 3 } orc_arm_mode_t;

/* Weeder mode (phase 1), MCU_WEEDER.mode. OFF = no motion state, PATROL = DRIVE, WEED = WEED. */
typedef enum { ORC_WM_OFF = 0, ORC_WM_PATROL = 1, ORC_WM_WEED = 2 } orc_weeder_mode_t;

/* Slide sub-state (phase 1), MCU_WEEDER.slide_state */
typedef enum {
    ORC_SL_OFF = 0,      /* drive disabled, motor brake holds */
    ORC_SL_HOMING = 1,   /* creep inward to the home switch (gateway sets the offset) */
    ORC_SL_PARK = 2,     /* to the stow position (home switch), head not running */
    ORC_SL_TRACK = 3,    /* head on the operator target (row line 900 mm or band 550 mm) */
    ORC_SL_DODGE = 4     /* feeler hit: target - 305 mm until the trunk is behind the head */
} orc_slide_mode_t;

typedef enum { ORC_PC_OFF = 0, ORC_PC_PRECHARGE = 1, ORC_PC_ON = 2 } orc_precharge_t;

/* Latest values from CAN and local I/O. Filled by the wrapper; read by orc_step. */
typedef struct {
    /* hard-wired safety chain read-back (MCU GPIO, read only) */
    bool sr_drive_closed;      /* SR undelayed outputs (K1, DRIVE_EN, KT, KB3/KB4) closed */
    bool sr_arm_closed;        /* SR delayed outputs (KJ2, DC-DC EN, KB1/KB2) closed */
    bool k1_closed;            /* K1 mirror contact */
    bool chg_node_closed[2];   /* T1_CH, T2_CH (E6): chain channel 1 / 2 closed through the charge-port cover.
                                  Diagnostics only (cause_detail ORC_CHAIN_D_*); the cover acts in hardware */
    /* MCU ADC rails, 0.01 V */
    uint16_t rail_cv[ORC_RAIL_COUNT];
    uint16_t v_after_k1_cv;
    /* POWER_BUS */
    uint16_t v_pack_cv;
    int16_t i_bus_da;
    int16_t t_batt_dc;
    int16_t t_box_dc;
    uint8_t power_fault_flags;
    bool charger_connected;    /* SF-06: CHG_DET high (cover open, aux NC open or line broken = connected) */
    /* VESC */
    int32_t wheel_erpm[6];
    int16_t vesc_temp_fet_dc[6];
    int16_t vesc_temp_motor_dc[6];
    /* MKS / arm */
    bool joint_moving[6];
    int16_t joint_pos_cdeg[6]; /* output-side joint position, 0.01 deg */
    bool position_trust_ok;    /* SF-10: |motor - output encoder| <= 1 deg and homed */
    bool arm_stowed;           /* SF-08: output encoder inside transport pose window */
    uint8_t driver_fault_mask; /* bit i: joint i driver error, bit 6: any VESC fault */
    /* IMU, mm/s^2 */
    int32_t acc_mmps2[3];
    /* tool */
    bool tool_latched;
    bool tool_power_sensed;
    int16_t tool_temp_dc;
    uint8_t tool_fault_flags;
    /* 24V_A sense (PSB U25 optocoupler on A_IN -> MCU PB4, low = present, docs/safety-circuit.md 2):
     * true = arm DC-DC output above about 18 V. Open line / PSB unpowered reads false (not present). */
    bool arm_rail_ok;
    /* phase 1 weeder (filled by the gateway from the tool bus; zeros = nothing known):
     * slide drive TPDO1 (position) + TPDO2 (0x60FD digital inputs), head VESC STATUS / STATUS_4 */
    int16_t slide_pos_mm;      /* head centre from the body side, valid when slide_homed */
    bool slide_homed;          /* home switch found since the drive booted */
    bool slide_home_sw;        /* home switch active = slide at the stow end (valid without homing) */
    bool slide_moving;
    bool slide_fault;          /* drive fault, EMCY, enable timeout, SDO setup failure */
    bool feeler_hit;           /* feeler NC switch open: tree, or broken wire (fail-safe = dodge) */
    bool swing_tripped;        /* swing-away arm angle NC switch open: contact, or broken wire */
    int32_t head_erpm;         /* VESC STATUS erpm (motor electrical) */
    int16_t head_temp_fet_dc;
    int16_t head_temp_motor_dc;
    /* local */
    bool indicator_ok;         /* SF-11 lamp/beeper current feedback */
    bool self_test_ok;
} orc_inputs_t;

/* Operator command as forwarded by the SBC. */
typedef struct {
    uint8_t request;           /* orc_request_t */
    bool deadman;              /* drive enable switch held */
    bool tool_hold;            /* SF-09 hold-to-run */
    int16_t v_mmps;
    int16_t w_mradps;
    uint8_t age_ms;            /* age of operator data at SBC when sent (radio -> CAN) */
} orc_op_cmd_t;

typedef struct {
    int16_t target_cdeg[6];
} orc_arm_cmd_t;

/* Phase 1 weeder command (SBC_OP_WEED, 50 Hz). */
typedef struct {
    int16_t slide_target_mm;   /* head centre target 450..950 (row line 900, outer band 550) */
    uint16_t head_rpm;         /* 0 = ORC_HEAD_RPM_DEFAULT, else <= ORC_HEAD_RPM_MAX */
} orc_weed_cmd_t;

typedef struct {
    orc_state_t state;
    orc_cause_t cause;
    uint8_t cause_detail;
    /* functional switches (series with SR contacts: can only cut more) */
    bool k2_precharge;
    bool k1_coil;
    bool wheel_brake_release;
    bool arm_brake_release;
    bool arm_power_enable;     /* DRV_EN */
    bool arm_dcdc_enable;      /* DCDC_EN_F: MCU leg of the arm DC-DC remote on/off (PSB Q17, AND with SR channel B) */
    bool tool_enable;          /* TOOL_EN */
    bool vesc_brake;           /* send VESC SET_CURRENT_BRAKE instead of SET_RPM */
    int32_t wheel_erpm_cmd[6]; /* FL ML RL FR MR RR */
    orc_arm_mode_t arm_mode;
    uint16_t arm_speed_permille;/* 1000 = configured joint speed, ramps to 0 in CAT1 */
    int16_t arm_target_cdeg[6];
    /* watchdog */
    bool kw_pulse;             /* KW dynamic pulse output level */
    bool iwdg_feed;            /* feed the internal watchdog this tick */
    /* status (SF-11) */
    orc_lamp_t lamp;
    uint8_t status_flags;      /* ORC_SF_* */
    uint8_t fault_flags;       /* ORC_FF_* for SAFETY_HEARTBEAT */
    uint8_t status2_flags;     /* ORC_SF2_*, MCU_STATUS byte 5 high nibble */
    bool stop_complete;
    /* phase 1 weeder. tool_enable above = TOOL_EN = head relay KHD (head VESC power, series with SR channel B) */
    uint8_t weeder_mode;       /* orc_weeder_mode_t */
    uint8_t slide_mode;        /* orc_slide_mode_t */
    bool slide_enable;         /* CiA 402 operation enabled (off = motor brake) */
    int16_t slide_target_mm;
    uint16_t slide_speed_mmps; /* set-point speed limit for the gateway */
    bool head_brake;           /* VESC SET_CURRENT_BRAKE instead of SET_RPM */
    int32_t head_erpm_cmd;
    uint8_t weeder_flags;      /* ORC_WF_*, MCU_WEEDER */
} orc_outputs_t;

/* MCU_WEEDER.flags */
#define ORC_WF_HOMED        0x01u
#define ORC_WF_HOME_SW      0x02u
#define ORC_WF_FEELER       0x04u
#define ORC_WF_SWING        0x08u
#define ORC_WF_HEAD_RUN     0x10u /* head commanded to run */
#define ORC_WF_HEAD_TURNING 0x20u /* |head rpm| > ORC_HEAD_TURNING_RPM */
#define ORC_WF_SLIDE_STALE  0x40u
#define ORC_WF_HEAD_STALE   0x80u

/* MCU_STATUS.flags */
#define ORC_SF_OP_LINK_OK      0x01u
#define ORC_SF_COMM_OK         0x02u
#define ORC_SF_ESTOP_CHAIN_OK  0x04u

/* cause_detail of ORC_C_ESTOP_CHAIN and ORC_C_CHARGER: which charge-port cover node reads open.
 * ESTOP_CHAIN with 0 = chain open before the cover (button, receiver, KW) or after it with the cover closed.
 * CHARGER with 0 = CHG_DET says open but both cover nodes say closed: aux contact or CHG_DET line fault. */
#define ORC_CHAIN_D_COVER1     0x01u /* T1_CH low */
#define ORC_CHAIN_D_COVER2     0x02u /* T2_CH low */
#define ORC_SF_TILT_WARN       0x08u
#define ORC_SF_DEPLOY_FORBID   0x10u
#define ORC_SF_MAIN_POWER_ON   0x20u
#define ORC_SF_STOP_COMPLETE   0x40u
#define ORC_SF_LOG_OVERFLOW    0x80u

/* MCU_STATUS second flag nibble (bits 44..47) */
#define ORC_SF2_ARM_RAIL_OK    0x01u /* 24V_A sense reads present (raw input) */
#define ORC_SF2_ARM_DCDC_EN    0x02u /* MCU leg of the arm DC-DC enable is on */

/* SAFETY_HEARTBEAT.fault_flags */
#define ORC_FF_OP_LINK     0x01u
#define ORC_FF_COMM        0x02u
#define ORC_FF_ESTOP       0x04u
#define ORC_FF_ELECTRICAL  0x08u
#define ORC_FF_TILT        0x10u
#define ORC_FF_WATCHDOG    0x20u
#define ORC_FF_RESIDUAL    0x40u
#define ORC_FF_OTHER       0x80u

typedef struct {
    uint32_t last_ms;
    bool seen;
} orc_rx_slot_t;

typedef struct {
    uint32_t max_gap_ms;
    uint32_t last_ms;
    bool registered;
} orc_wd_task_t;

typedef struct {
    /* state */
    orc_state_t state;
    orc_cause_t cause;
    uint8_t cause_detail;
    uint32_t entered_ms;
    uint32_t boot_ms;
    bool started;
    uint32_t last_step_ms;
    /* receive bookkeeping */
    orc_rx_slot_t rx[ORC_SRC_COUNT];
    /* operator link */
    bool op_seen;
    uint32_t op_origin_ms;     /* receive time - age at SBC */
    orc_op_cmd_t op;
    uint8_t last_req;          /* 0xFF: unknown -> needs NONE before next request */
    uint8_t pending_req;
    /* arm command */
    orc_arm_cmd_t arm_cmd;
    bool arm_cmd_valid;
    uint32_t arm_cmd_rejects;
    bool stow_only;            /* SF-05: ARM entered while deploy forbidden -> fold-only targets */
    int16_t joint_pos_cdeg[6]; /* copy of last inputs, for stow-only command checks */
    bool arm_active_at_stop;   /* arm was powered when the current stop began */
    /* drive slew state, mm/s */
    int32_t v_left_mmps;
    int32_t v_right_mmps;
    /* stop handling */
    uint32_t arm_brake_at_ms;  /* last time arm brake release went true -> false */
    uint32_t arm_power_on_ms;  /* last time DRV_EN went false -> true */
    bool arm_brake_cmd_engaged;
    bool pc_timeout;
    orc_cause_t trip_cause;    /* latched fault trigger awaiting FAULT entry */
    uint8_t trip_detail;
    /* persistence timers: start time of condition, 0 flag in *_active */
    uint32_t uv_since, ov_since, oc_since, temp_since, tilt_arm_since, tilt_drive_since;
    bool uv_active, ov_active, oc_active, temp_active, tilt_arm_active, tilt_drive_active;
    bool tilt_arm_judged, tilt_drive_judged, tilt_warn;
    int32_t tilt_cdeg;
    /* residual voltage monitors: time the rail should have started to fall */
    uint32_t rail_off_since[ORC_RAIL_COUNT];
    bool rail_off_active[ORC_RAIL_COUNT];
    uint32_t k1_open_since;
    bool k1_open_active;
    /* 24V_A collapse monitor: time 24V_A has been expected up, time it has read low */
    uint32_t a24_exp_since, a24_low_since;
    bool a24_exp_active, a24_low_active;
    bool prev_wheel_brake_release, prev_arm_brake_release;
    /* precharge */
    orc_precharge_t pc;
    uint32_t pc_since;
    /* watchdog */
    orc_wd_task_t wd[ORC_WD_TASK_MAX];
    bool kw_level;
    uint32_t kw_toggled_ms;
    bool wd_tripped;
    /* logging */
    orc_log_t *log;
    const orc_inputs_t *cur_in; /* inputs of the tick in progress, log context only */
    uint32_t last_snapshot_ms;
    /* phase 1 weeder */
    struct {
        orc_weed_cmd_t cmd;
        bool cmd_valid;
        uint32_t cmd_rejects;
        orc_slide_mode_t slide;
        int16_t dodge_target_mm;
        bool feeler_released;      /* feeler let go during DODGE: count travel */
        int32_t return_travel_um;  /* travel since release, micrometres */
        uint32_t homing_since;
        bool homing_active;
        uint32_t head_power_on_ms; /* TOOL_EN (KHD) went on */
        uint32_t head_stop_since;  /* head run request went away while KHD still on */
        bool head_stopping;
    } weed;
    /* outputs of last step */
    orc_outputs_t out;
} orc_ctx_t;

/* Initialise. log may be NULL. now_ms = time of power-on. */
void orc_init(orc_ctx_t *c, orc_log_t *log, uint32_t now_ms);

/* Receive hooks. Call from the CAN RX path with the receive time. */
void orc_rx(orc_ctx_t *c, orc_src_t src, uint32_t now_ms);
void orc_rx_operator(orc_ctx_t *c, const orc_op_cmd_t *cmd, uint32_t now_ms);
/* Returns false and logs ORC_C_CMD_LIMIT if any target is outside the joint limits (SF-07). */
bool orc_rx_arm_cmd(orc_ctx_t *c, const orc_arm_cmd_t *cmd, uint32_t now_ms);
/* Phase 1 weeder command. Returns false (kept the last one) if the target is outside the slide range or the
 * speed above the limit. */
bool orc_rx_weed_cmd(orc_ctx_t *c, const orc_weed_cmd_t *cmd, uint32_t now_ms);
/* head speed in motor erpm for a mechanical rpm */
int32_t orc_head_rpm_to_erpm(int32_t rpm);

/* Watchdog checkpoints. */
void orc_wd_register(orc_ctx_t *c, orc_task_t task, uint32_t max_gap_ms, uint32_t now_ms);
void orc_wd_checkin(orc_ctx_t *c, orc_task_t task, uint32_t now_ms);

/* One control tick. Returns pointer to the outputs stored in the context. */
const orc_outputs_t *orc_step(orc_ctx_t *c, const orc_inputs_t *in, uint32_t now_ms);

/* Queries. */
bool orc_op_link_ok(const orc_ctx_t *c, uint32_t now_ms);
bool orc_src_fresh(const orc_ctx_t *c, orc_src_t src, uint32_t now_ms);
uint32_t orc_src_timeout_ms(orc_src_t src);
bool orc_transition_allowed(orc_state_t from, orc_state_t to);
const char *orc_state_name(orc_state_t s);
const char *orc_cause_name(orc_cause_t c);
int32_t orc_tilt_cdeg(const int32_t acc_mmps2[3]);
bool orc_joint_target_ok(uint8_t joint, int16_t target_cdeg);

/* Safe defaults for an inputs struct: everything in the state that blocks motion. */
void orc_inputs_safe_default(orc_inputs_t *in);

#ifdef __cplusplus
}
#endif

#endif /* ORC_SAFETY_H */
