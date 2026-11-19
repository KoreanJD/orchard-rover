/*
 * orc_config.h - timing and threshold constants for the MCU safety core.
 *
 * Every value has a source tag:
 *   [REQ]  requirement from docs/design-targets-qa.md or docs/safety-functions.md (do not relax)
 *   [CIR]  docs/safety-circuit.md budget value
 *   [FW]   firmware choice made in docs/firmware-design.md (provisional, stricter than REQ)
 *
 * Units: time in ms, voltage in 0.01 V (cV), current in 0.1 A (dA), temperature in 0.1 degC (dC),
 * acceleration in mm/s^2, angles in 0.01 deg (cdeg), speed in mm/s.
 */
#ifndef ORC_CONFIG_H
#define ORC_CONFIG_H

/* ---- requirements (never lower) ---------------------------------------------------- */
#define ORC_REQ_LINK_LOSS_TO_BRAKE_MS      200u  /* [REQ] G11 / SF-02: link loss -> braking start  */
#define ORC_REQ_COMM_LOSS_TO_SAFESTOP_MS   100u  /* [REQ] G3 / SF-03: internal comm loss -> safe stop entry */
#define ORC_REQ_ESTOP_TO_POWER_OFF_MS      500u  /* [REQ] S19: estop -> power off and brakes engaged */
#define ORC_REQ_ESTOP_TO_BRAKE_START_MS    200u  /* [REQ] S19 decision 2026-11-06 */
#define ORC_REQ_SF05_RESPONSE_MS           100u  /* [REQ] SF-05 judgement -> limit command (proposal) */
#define ORC_REQ_SF06_RESPONSE_MS           100u  /* [REQ] SF-06 */
#define ORC_REQ_SF08_RESPONSE_MS           100u  /* [REQ] SF-08 */
#define ORC_REQ_SF09_RESPONSE_MS           200u  /* [REQ] SF-09 tool power off */
#define ORC_REQ_SF10_RESPONSE_MS           100u  /* [REQ] SF-10 */
#define ORC_REQ_SF11_DISPLAY_MS            500u  /* [REQ] SF-11 */
#define ORC_REQ_SF12_RESPONSE_MS           100u  /* [REQ] SF-12 software judgement -> stop entry */
#define ORC_REQ_SF04_BRAKE_MS              500u  /* [REQ] SF-04 power loss -> brake engaged */

/* ---- hardware budget items used only to check end-to-end budgets in tests ---------- */
#define ORC_CIR_BRAKE_SWITCH_MS             15u  /* [CIR] KB relay / functional switch opening */
#define ORC_CIR_WHEEL_BRAKE_ENGAGE_MS       80u  /* [CIR] wheel spring brake, varistor quench */
#define ORC_CIR_ARM_BRAKE_ENGAGE_MS         50u  /* [CIR] arm brake */
#define ORC_CIR_KW_EXPIRY_MS                20u  /* [CIR] watchdog relay KW expiry */
#define ORC_CIR_SR_RESPONSE_MS              30u  /* [CIR] safety relay response */
#define ORC_CIR_SR_ARM_DELAY_MS            250u  /* [CIR] stop category 1 delay for arm (2026-11-07) */
#define ORC_CIR_CAN_FRAME_MS                 1u  /* [FW] one 8-byte frame + queueing at 1 Mbit/s, rounded up */

/* ---- control loop ------------------------------------------------------------------- */
#define ORC_TICK_MS                          1u  /* [FW] safety core step period */
#define ORC_LOOP_OVERRUN_MS                  5u  /* [FW] step gap above this => FAULT LOOP_OVERRUN */
#define ORC_CMD_PERIOD_MS                   10u  /* [FW] 100 Hz actuator commands (G4) */
#define ORC_STATUS_PERIOD_MS                20u  /* [FW] 50 Hz SAFETY_HEARTBEAT / MCU_STATUS */

/* ---- operator link (G11, SF-02) ----------------------------------------------------- */
#define ORC_OP_LINK_TIMEOUT_MS              60u  /* [FW] = receiver requirement 60 ms (safety-circuit 9.2) */
#define ORC_OP_FRAME_PERIOD_MS              20u  /* [FW] SBC_OP_DRIVE 50 Hz */

/* ---- internal communication timeouts (G3, SF-03); each must be < 100 ms - tick ---- */
#define ORC_TO_SBC_HB_MS                    60u  /* SBC_HEARTBEAT 20 ms period, 3 frames */
#define ORC_TO_POWER_HB_MS                  60u  /* PSB I2C read freshness, 20 ms period. POWER is an MCU role: not an independent heartbeat (firmware-design 5) */
#define ORC_TO_IMU_MS                       60u  /* IMU SPI sample freshness, 20 ms period. IMU is an MCU role too */
#define ORC_TO_VESC_MS                      50u  /* VESC STATUS 10 ms period, 5 frames */
#define ORC_TO_MKS_MS                       50u  /* MKS 31H auto report / J2 CANopen TPDO1 10 ms period (joint sources) */
#define ORC_TO_TOOL_MS                      90u  /* TOOL_STATUS 50 ms period: 1 period + 40 ms jitter */
#define ORC_TO_POWER_BUS_MS                250u  /* POWER_BUS 100 ms period: data freshness only, not G3 */

/* ---- stop behaviour (stop category C) ------------------------------------------------ */
#define ORC_CAT1_RAMP_MS                   190u  /* [FW] arm controlled ramp; + arm brake 50 = 240 < 250 SR delay */
#define ORC_ARM_POWER_OFF_AFTER_BRAKE_MS    60u  /* [FW] keep DRV_EN until brakes grip (D9), >= 50 ms */
#define ORC_SAFE_STOP_TIMEOUT_MS          3000u  /* [FW] same as state_machine.Timing.safe_stop_timeout_s */
#define ORC_SELF_TEST_TIMEOUT_MS         30000u  /* [FW] same as boot_timeout_s */

/* ---- MCU residual voltage judgements (safety-circuit 2, 2026-11-07) ----------------- */
#define ORC_RESIDUAL_LIMIT_CV              500u  /* [CIR] "remaining" means > 5 V */
#define ORC_RESIDUAL_BRAKE_MS               50u  /* [CIR] 24V_BRK, 24V_WBRK */
#define ORC_RESIDUAL_PRE_DIODE_MS           50u  /* [CIR] 24V_A, J2 bus before ideal diode */
#define ORC_RESIDUAL_BANK_MS              1000u  /* [CIR] hold-up banks */
#define ORC_K1_OPEN_CHECK_MS                60u  /* [FW] K1 opening 50 ms [CIR] + 10 ms */

/* ---- 24V_A arm rail collapse (docs/safety-circuit.md 2, 2026-11-18). Fire prevention, not a safety function:
 * a second 0V_A ground fault can sit below the 30 A trunk fuse at the DC-DC current limit (grounding-shielding 4). */
#define ORC_A24_STARTUP_MS                1500u  /* [FW] provisional: DC-DC start + 141 mF bank charge at current limit
                                                    (0.141 F x 24 V / 22 A = 0.15 s) before a low sense counts. J7-01 */
#define ORC_A24_COLLAPSE_MS                 10u  /* [FW] debounce. + DRV_EN power-hold 60 ms = 70 ms < hold-up */
#define ORC_CIR_HOLDUP_24VA_MS             114u  /* [CIR] arm_check.holdup_design()["24V_A"]["hold_s"], tests only */

/* ---- power (SF-04, SF-12) ------------------------------------------------------------ */
#define ORC_UNDERVOLT_CV                  3000u  /* [REQ] SF-04 proposal: < 30 V */
#define ORC_UNDERVOLT_MS                   100u  /* [REQ] SF-04 proposal: for 100 ms */
#define ORC_OVERVOLT_CV                   4800u  /* [REQ] SF-12: 80 % of 60 V part rating */
#define ORC_OVERVOLT_MS                     20u  /* [FW] debounce */
#define ORC_OVERCURRENT_DA                1500   /* [FW] 150 A = K1 continuous rating, provisional */
#define ORC_OVERCURRENT_MS                  50u  /* [FW] */
#define ORC_PRECHARGE_RATIO_PERMILLE       900u  /* [FW] close K1 at 90 % of pack voltage */
#define ORC_PRECHARGE_TIMEOUT_MS          2000u  /* [FW] */

/* ---- temperatures (SF-12), provisional ---------------------------------------------- */
#define ORC_TEMP_FET_MAX_DC                850   /* 85 degC VESC FET */
#define ORC_TEMP_MOTOR_MAX_DC             1000   /* 100 degC motor */
#define ORC_TEMP_BATT_MAX_DC               550   /* 55 degC Li-ion discharge */
#define ORC_TEMP_BOX_MAX_DC                600   /* 60 degC control box */
#define ORC_TEMP_TOOL_MAX_DC               700   /* 70 degC pruner */
#define ORC_TEMP_MS                         50u  /* debounce; judgement inside SF-12 100 ms */

/* ---- tilt (SF-05) -------------------------------------------------------------------- */
#define ORC_TILT_WARN_CDEG                1300   /* 13 deg warning */
#define ORC_TILT_ARM_CDEG                 1500   /* 15 deg: arm deploy forbidden */
#define ORC_TILT_DRIVE_CDEG               1800   /* 18 deg in transport pose: drive stop */
#define ORC_TILT_PERSIST_MS                200u  /* 200 ms persistence (SF-05) */

/* ---- drive kinematics (C3 decision, rocker_bogie_params), provisional --------------- */
#define ORC_WHEEL_RADIUS_MM                125
#define ORC_TRACK_WIDTH_MM                1058
#define ORC_DRIVE_RATIO                     32
#define ORC_MOTOR_POLE_PAIRS                 4   /* unknown until F5/C3 motor chosen */
#define ORC_MAX_SPEED_MMPS                1000   /* 1 m/s used in braking calc (safety-functions 2) */
#define ORC_MAX_ACCEL_MMPS2               1000   /* [FW] slew limit 1 m/s^2 */

/* ---- arm (SF-07, SF-08), from orchard_rover/motion_check.LIMITS and robot-arm-spec T3 ------ */
#define ORC_JOINT_LIMITS_CDEG { {-18000, 18000}, {-2000, 9000}, {-12000, 12000}, \
                                {-18000, 18000}, {-11000, 11000}, {-18000, 18000} }
#define ORC_STOW_POSE_CDEG { 18000, 6000, -12000, 0, 6000, 0 } /* T3 default transport pose (robot-arm-spec,
                                                                  plan_arm.TRANSPORT, SRDF transport) */
#define ORC_STOW_TOL_CDEG                  100   /* [FW] 1 deg: stow-only target may not move away */
#define ORC_ARM_BRAKE_RELEASE_DELAY_MS     100u  /* [FW] DRV_EN holds position before brakes release */
#define ORC_WHEEL_STOPPED_ERPM              50   /* [FW] |erpm| below this counts as stopped */

/* ---- gateway: SBC targets -> driver frames, driver feedback -> SBC (orc_gateway.c) ---------
 * Sign convention (docs/software-architecture.md 6): the SBC sends and receives ROS/URDF joint angles
 * and ROS wheel speeds (+ = forward on both sides). Motor sign, ratio and zero offset live here only.
 * Same values as ros/orchard_bringup/config/hardware.toml (checked by tests/test_ros_bringup.py).
 * All provisional until F4/F5 and the J tests after assembly. */
#define ORC_JOINT_RATIO        { 45, 250, 45, 45, 45, 20 }      /* arm_check.JOINT_DRIVES */
#define ORC_JOINT_SIGN         { 1, 1, 1, 1, 1, 1 }             /* motor counts = sign x joint */
#define ORC_JOINT_OFFSET_CDEG  { 0, 0, 0, 0, 0, 0 }             /* joint angle at encoder 0 */
#define ORC_JOINT_SPEED_RPM    { 337, 1125, 225, 337, 337, 200 }/* motor rpm at spec joint speed */
#define ORC_MKS_COUNTS_PER_REV 16384
#define ORC_MKS_ACC                          2
#define ORC_J2_COUNTS_PER_REV  10000      /* [FW] DMA882-CAN position unit per motor rev. Provisional (잠정): set by
                                             the drive's microstep setting; value and object not checked in the
                                             DMA882-CAN manual yet */
#define ORC_JOINT_COUNTS_PER_REV { ORC_MKS_COUNTS_PER_REV, ORC_J2_COUNTS_PER_REV, ORC_MKS_COUNTS_PER_REV,                                    ORC_MKS_COUNTS_PER_REV, ORC_MKS_COUNTS_PER_REV, ORC_MKS_COUNTS_PER_REV }
#define ORC_WHEEL_SIGN         { 1, 1, 1, -1, -1, -1 }          /* FL ML RL FR MR RR, right side mirrored */
#define ORC_VESC_BRAKE_MA                20000                  /* provisional brake current */
#define ORC_FB_PERIOD_MS                    10u  /* [FW] MCU_JOINT_*, MCU_WHEEL_*, MCU_DRIVER 100 Hz */

/* ---- J2 CANopen node (Leadshine DMA882-CAN, CiA 301 / CiA 402), orc_gateway.c ----------------
 * Mode: cyclic synchronous position (0x6060 = 8), RPDO1 controlword + target, TPDO1 statusword + position
 * actual + error code, both sync type 1 on the MCU's 100 Hz SYNC. Object indexes are CiA 301/402 standard;
 * that DMA882-CAN supports CSP, the PDO mapping and these option codes is NOT checked (잠정, rfq-stage1 7). */
#define ORC_CO_MCU_HB_MS                    20u  /* [FW] MCU heartbeat producer (0x701), 50 Hz like SAFETY_HEARTBEAT */
#define ORC_CO_J2_HB_CONSUMER_MS           100u  /* [FW] J2 0x1016: MCU heartbeat lost 100 ms -> 0x6007 action;
                                                    same 100 ms as MKS 98H heartbeat protection */
#define ORC_CO_J2_HB_MS                    100u  /* [FW] J2 0x1017 producer; NMT state only, G3 uses TPDO1 */
#define ORC_CO_ABORT_OPTION                  3   /* [FW] 0x6007: quick stop on communication loss (잠정) */
#define ORC_CO_QUICKSTOP_OPTION              6   /* [FW] 0x605A: quick stop ramp, stay in quick stop active (잠정) */
#define ORC_CO_J2_QS_DECEL            1875000u   /* [FW] 0x6085 counts/s^2: full speed to 0 in 0.1 s (잠정, unit) */
#define ORC_CO_SDO_TIMEOUT_MS               50u  /* [FW] per SDO request */
#define ORC_CO_SDO_TRIES                     3u  /* [FW] tries per entry before setup counts as failed */
#define ORC_CO_BOOT_RETRY_MS               500u  /* [FW] NMT reset communication until a boot-up is seen */
#define ORC_CO_ENABLE_TIMEOUT_MS            80u  /* [FW] CiA 402 enable must finish < ORC_ARM_BRAKE_RELEASE_DELAY_MS */
#define ORC_CO_J2_ACC_COUNTS               188   /* [FW] set-point acceleration, counts per 10 ms per 10 ms:
                                                    0 -> 1125 rpm (1875 counts / 10 ms) in 100 ms (잠정) */

/* ---- watchdog (SF-03) ---------------------------------------------------------------- */
#define ORC_KW_HALF_PERIOD_MS                5u  /* 10 ms pulse period, KW expiry 20 ms [CIR] */
#define ORC_WD_TASK_MAX                      4u

/* ---- fault log (G12) ----------------------------------------------------------------- */
#define ORC_LOG_EVENTS                     128u
#define ORC_LOG_SNAPSHOTS                   64u
#define ORC_LOG_SNAPSHOT_PERIOD_MS        1000u

#endif /* ORC_CONFIG_H */
