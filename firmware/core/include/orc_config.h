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

/* ---- build phase (2026-11-19 scope change, docs/requirements-review.md 6.2) ------------------
 *   1 = weeding + transport + teleop patrol: side weeder (slide CANopen drive + head VESC on the freed arm bus,
 *       now the "tool bus"), no arm. Arm nodes, J2 CANopen, 24V_A collapse monitor and arm DC-DC leg are off.
 *   2 = arm J1..J6 + shears (kept for phase 2, docs and code not deleted).
 * Zephyr: CONFIG_ORC_PHASE (firmware/app/Kconfig) -> -DORC_PHASE. Host tests build both (firmware/tests/Makefile). */
#ifndef ORC_PHASE
#define ORC_PHASE 1
#endif
#if ORC_PHASE != 1 && ORC_PHASE != 2
#error "ORC_PHASE must be 1 (weeder) or 2 (arm)"
#endif
#define ORC_PHASE1 (ORC_PHASE == 1)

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

/* ---- phase 1 side weeder (docs/weeder-design.md, orchard_rover/weeder.py, docs/safety-functions.md SF-15) -----
 * Geometry: head centre measured from the body side, slide range 450..950 mm, row line 900 mm, feeler 550 mm ahead
 * of the head. Everything 잠정 until the parts are chosen (WD-01..03) and measured. */
#define ORC_WEED_MAX_SPEED_MMPS            250   /* [REQ] S22 weeding speed limit (weeder.P.weed_speed) */
#define ORC_WEED_DODGE_SPEED_MAX_MMPS      350   /* [CIR] weeder.dodge_check: dodge still fits up to 0.35 m/s */
#define ORC_SLIDE_MIN_MM                   450
#define ORC_SLIDE_MAX_MM                   950
#define ORC_SLIDE_STOW_MM                  450   /* home switch at the inner end = transport (patrol) position */
#define ORC_SLIDE_POS_TOL_MM                 5   /* [FW] "arrived" window */
#define ORC_SLIDE_SPEED_MMPS               800   /* weeder.P.slide_speed 0.8 m/s */
#define ORC_SLIDE_ACCEL_MMPS2             3000   /* weeder.P.slide_accel 3 m/s^2 */
#define ORC_SLIDE_HOME_SPEED_MMPS           50   /* [FW] creep toward the home switch */
#define ORC_SLIDE_HOME_TIMEOUT_MS        15000u  /* [FW] 500 mm stroke at 50 mm/s = 10 s + margin -> weeder fault */
#define ORC_WEED_TRUNK_R_MM                 80   /* weeder.TRUNK_R (assumed) */
#define ORC_WEED_HEAD_R_MM                 175   /* weeder.P.head_d / 2 */
#define ORC_WEED_TRUNK_MARGIN_MM            50   /* weeder.P.trunk_margin */
#define ORC_WEED_RETRACT_MM  (ORC_WEED_TRUNK_R_MM + ORC_WEED_HEAD_R_MM + ORC_WEED_TRUNK_MARGIN_MM) /* 305 dodge */
#define ORC_WEED_FEELER_LEAD_MM            550   /* weeder.P.feeler_lead */
#define ORC_WEED_DETECT_MS                  50u  /* [CIR] feeler switch + TPDO2 + tick, weeder.dodge_check detect_s */
/* travel after the feeler lets go before the head may return: the trunk centre is lead - trunk r ahead of the head
 * centre, and must end up retract distance behind it (775 mm) */
#define ORC_WEED_RETURN_MM   (ORC_WEED_FEELER_LEAD_MM - ORC_WEED_TRUNK_R_MM + ORC_WEED_RETRACT_MM)
#define ORC_HEAD_RPM_MAX                  5000   /* [FW] line head speed limit (tip of the 350 mm circle 92 m/s), 잠정 */
#define ORC_HEAD_RPM_DEFAULT              4000   /* [FW] used when the SBC sends 0 */
#define ORC_HEAD_POLE_PAIRS                  7   /* outrunner BLDC (WD-01 not chosen), 잠정 */
#define ORC_HEAD_TURNING_RPM               300   /* [FW] |rpm| above this counts as turning */
#define ORC_HEAD_BRAKE_MA                10000   /* [FW] VESC brake current on stop, 잠정 */
#define ORC_HEAD_BOOT_MS                  1500u  /* [FW] head VESC boot after TOOL_EN closes the head relay KHD, 잠정 */
#define ORC_HEAD_BRAKE_WINDOW_MS          2000u  /* [FW] keep KHD closed while braking; then TOOL_EN off anyway */
#define ORC_REQ_HEAD_BRAKE_CMD_MS          200u  /* [REQ] SF-15 (SF-09 200 ms): release / link loss -> head brake cmd */
#define ORC_REQ_HEAD_STOP_MS              3000u  /* [REQ] SF-15 proposal: head standstill (lawn-mower practice 3 s) */
#define ORC_REQ_SWING_TO_STOP_MS           100u  /* [REQ] SF-15 proposal: swing trip -> slide hold + head brake */
#define ORC_TO_SLIDE_MS                     50u  /* slide TPDO1 + TPDO2 10 ms (SYNC), 5 frames */
#define ORC_TO_HEAD_MS                      50u  /* head VESC STATUS 10 ms, 5 frames */
/* slide drive: CiA 402 closed-loop stepper on 36V_T, CSP like J2. 2026-11-24 candidates: Nanotec CL4-E-2-12 (WD-07)
 * + Leadshine CS-M22323B (5 A, 2.3 N.m, 24 V brake) on igus ZLW-1040 (70 mm/rev), 잠정 until the parts arrive */
#define ORC_CO_SLIDE_NODE                 0x23u  /* COB-IDs 0x0A3 0x1A3 0x223 0x2A3 0x5A3 0x623 0x723: clear of all */
#define ORC_SLIDE_COUNTS_PER_REV         10000   /* drive position unit per motor rev, 잠정 */
#define ORC_SLIDE_MM_PER_REV                70   /* igus ZLW-1040 belt axis 70 mm/rev (2026-11-24, was HTD 3M 20T 60) */
#define ORC_SLIDE_SIGN                       1   /* counts = sign x mm x cpr / mm_per_rev + home offset */
#define ORC_SLIDE_DI_HOME          0x00000004u   /* 0x60FD bit 2 home switch (inner end, NO: 1 = at home; broken wire = not home) */
#define ORC_SLIDE_DI_FEELER        0x00010000u   /* 0x60FD bit 16 (drive DI1): feeler NC, open = 1 = tree or wire */
#define ORC_SLIDE_DI_SWING         0x00020000u   /* 0x60FD bit 17 (drive DI2): swing angle switch NC, open = 1 */
/* SF-16 slide force limit and power cut (2026-11-24).
 * Drive current limit (SDO 0x6075 / 0x6073): 45 % of 5 A rated = 2.25 A -> 0.45 x 2.3 N.m = 1.035 N.m
 * -> thrust <= 1.035 x 2 pi / 0.070 m = 92.9 N at 100 % belt efficiency (requirement 100 N; weeder.slide_force).
 * Following error: the drive faults itself (0x6065 / 0x6066) and the MCU checks independently below; both end in
 * slide_fault -> ORC_C_WEEDER_FAULT -> SR -> KT opens 36V_T (motor brake engages unpowered). */
#define ORC_SLIDE_MOTOR_RATED_MA          5000u  /* CS-M22323B phase current (leadshine.com) -> 0x6075 */
#define ORC_SLIDE_CURRENT_PERMILLE         450u  /* [REQ] SF-16 -> 0x6073, per mille of 0x6075 */
#define ORC_SLIDE_FOLLOW_MM                 20   /* [REQ] SF-16 position error window */
#define ORC_SLIDE_FOLLOW_DRIVE_MS           20u  /* [FW] drive 0x6066 following error time-out */
#define ORC_SLIDE_FOLLOW_MS                 50u  /* [FW] MCU check: error > window this long -> fault (SF-16 0.2 s) */
#define ORC_SLIDE_END_MARGIN_MM             10   /* [FW] homed position outside MIN..MAX by more -> fault */
/* head VESC (WD-02) controller id on the tool bus. Wheels use 11..16 on the chassis bus */
#define ORC_VESC_HEAD_ID                    21u

/* ---- watchdog (SF-03) ---------------------------------------------------------------- */
#define ORC_KW_HALF_PERIOD_MS                5u  /* 10 ms pulse period, KW expiry 20 ms [CIR] */
#define ORC_WD_TASK_MAX                      4u

/* ---- fault log (G12) ----------------------------------------------------------------- */
#define ORC_LOG_EVENTS                     128u
#define ORC_LOG_SNAPSHOTS                   64u
#define ORC_LOG_SNAPSHOT_PERIOD_MS        1000u

#endif /* ORC_CONFIG_H */
