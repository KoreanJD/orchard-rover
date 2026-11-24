/*
 * main.c - Zephyr wrapper for the orchard rover MCU safety core (STM32G474, FDCAN x3).
 *
 * Threads
 *   ctrl  (prio -2, cooperative): 1 ms tick from a k_timer. Reads GPIO + ADC, runs orc_step(),
 *         drives functional switches, KW pulse, IWDG, and the TX schedule (one frame per bus per ms).
 *   rx    (prio 1): drains the CAN RX queue filled by the three FDCAN callbacks, decodes frames,
 *         updates shared inputs and calls orc_rx*(). Checks in to the software watchdog.
 * All core access is under g_lock. Everything safety-relevant is decided in the portable core
 * (firmware/core); this file only moves data. The SBC gateway (SBC frames -> core, core outputs ->
 * MKS / J2 CANopen / VESC frames, driver feedback -> SBC) is firmware/core/src/orc_gateway.c, host-tested.
 *
 * Pin maps (zephyr,user node):
 *   boards/nucleo_g474re.overlay  1st stage bench: rails on the internal ADC, chain read-back on GPIO.
 *   boards/orchard_mcb.overlay    real MCB (firmware/boards/orchard/orchard_mcb): chain read-back, rails and pack
 *                                 current come from the PSB over I2C3 (TCA9535, ADS1115 x3, INA228). Marked by the
 *                                 psb-i2c property; a separate psb thread reads them, the 1 ms tick never waits on I2C.
 */
#include <string.h>

#include <zephyr/device.h>
#include <zephyr/drivers/adc.h>
#include <zephyr/drivers/can.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/pwm.h>
#include <zephyr/drivers/sensor.h>
#include <zephyr/drivers/watchdog.h>
#include <zephyr/kernel.h>
#include <zephyr/linker/section_tags.h>
#include <zephyr/logging/log.h>

#include "orc_codec.h"
#include "orc_gateway.h"
#include "orc_indicator.h"
#include "orc_log.h"
#include "orc_safety.h"

LOG_MODULE_REGISTER(orc, LOG_LEVEL_INF);

#define USER DT_PATH(zephyr_user)
#define HAS(prop) DT_NODE_HAS_PROP(USER, prop)
/* PSB read over I2C in its own thread (real MCB). Without it every input is read in the 1 ms tick (bench). */
#define ORC_PSB_I2C HAS(psb_i2c)

/* ---- hardware ------------------------------------------------------------------------ */
/* CAN controller per bus. The MCB puts the arm bus on FDCAN1 (docs/mcu-board.md 2); the bench overlay uses
 * FDCAN1 chassis, FDCAN2 arm, FDCAN3 SBC when no can-* phandle is given. */
#if HAS(can_chassis)
#define CAN_CHASSIS_NODE DT_PHANDLE(USER, can_chassis)
#define CAN_ARM_NODE DT_PHANDLE(USER, can_arm)
#define CAN_SBC_NODE DT_PHANDLE(USER, can_sbc)
#else
#define CAN_CHASSIS_NODE DT_NODELABEL(fdcan1)
#define CAN_ARM_NODE DT_NODELABEL(fdcan2)
#define CAN_SBC_NODE DT_NODELABEL(fdcan3)
#endif
static const struct device *const g_can[ORC_BUS_COUNT] = {
    DEVICE_DT_GET(CAN_CHASSIS_NODE), /* chassis */
    DEVICE_DT_GET(CAN_ARM_NODE),     /* arm */
    DEVICE_DT_GET(CAN_SBC_NODE),     /* SBC */
};
static const struct device *const g_wdt = DEVICE_DT_GET(DT_ALIAS(watchdog0));

static const struct gpio_dt_spec g_kw = GPIO_DT_SPEC_GET(USER, kw_gpios);
static const struct gpio_dt_spec g_k1 = GPIO_DT_SPEC_GET(USER, k1_gpios);
static const struct gpio_dt_spec g_k2 = GPIO_DT_SPEC_GET(USER, k2_gpios);
static const struct gpio_dt_spec g_wbrk = GPIO_DT_SPEC_GET(USER, wheel_brake_gpios);
static const struct gpio_dt_spec g_abrk = GPIO_DT_SPEC_GET(USER, arm_brake_gpios);
static const struct gpio_dt_spec g_drven = GPIO_DT_SPEC_GET(USER, drv_en_gpios);
static const struct gpio_dt_spec g_toolen = GPIO_DT_SPEC_GET(USER, tool_en_gpios);
/* MCU leg of the arm DC-DC remote on/off (PSB Q17 in series with SR channel B: can only cut) */
static const struct gpio_dt_spec g_dcdc_en = GPIO_DT_SPEC_GET(USER, dcdc_en_gpios);
/* 24V_A sense (PSB U25, open collector, low = present; flags make "1" = present). Read every tick. */
static const struct gpio_dt_spec g_a24_ok = GPIO_DT_SPEC_GET(USER, a24_ok_gpios);
static const struct gpio_dt_spec g_sr_drive = GPIO_DT_SPEC_GET(USER, sr_drive_gpios);
static const struct gpio_dt_spec g_sr_arm = GPIO_DT_SPEC_GET(USER, sr_arm_gpios);
/* optional second SR contact per group (MCB: SR_A/SR_B and SR_AD/SR_BD on the PSB TCA9535): both must be closed */
#if HAS(sr_drive2_gpios)
static const struct gpio_dt_spec g_sr_drive2 = GPIO_DT_SPEC_GET(USER, sr_drive2_gpios);
#endif
#if HAS(sr_arm2_gpios)
static const struct gpio_dt_spec g_sr_arm2 = GPIO_DT_SPEC_GET(USER, sr_arm2_gpios);
#endif
static const struct gpio_dt_spec g_k1aux = GPIO_DT_SPEC_GET(USER, k1_aux_gpios);
static const struct gpio_dt_spec g_charger = GPIO_DT_SPEC_GET(USER, charger_gpios);
static const struct gpio_dt_spec g_t1_ch = GPIO_DT_SPEC_GET(USER, t1_ch_gpios); /* E6 cover node, ch 1 */
static const struct gpio_dt_spec g_t2_ch = GPIO_DT_SPEC_GET(USER, t2_ch_gpios); /* E6 cover node, ch 2 */
/* SF-11 lamp/beeper feedback. The MCB has no such input yet (docs/mcu-board.md 2): without it indicator_ok stays
 * false and ENABLE is refused (fail-safe) until the board gets one. */
#if HAS(indicator_ok_gpios)
static const struct gpio_dt_spec g_ind_ok = GPIO_DT_SPEC_GET(USER, indicator_ok_gpios);
#endif
/* MCB (2026-11-23): the app drives beacon + beeper and judges their drain read-back (orc_indicator.h). */
#define ORC_IND_DIAG (HAS(lamp_gpios) && HAS(lamp_sense_gpios))
#if ORC_IND_DIAG
static const struct gpio_dt_spec g_lamp = GPIO_DT_SPEC_GET(USER, lamp_gpios);
static const struct gpio_dt_spec g_buzzer = GPIO_DT_SPEC_GET(USER, buzzer_gpios);
static const struct gpio_dt_spec g_lamp_sns = GPIO_DT_SPEC_GET(USER, lamp_sense_gpios);
static const struct gpio_dt_spec g_buzzer_sns = GPIO_DT_SPEC_GET(USER, buzzer_sense_gpios);
static orc_ind_diag_t g_ind; /* under g_lock */
#endif
#if HAS(kw_mon_gpios)
static const struct gpio_dt_spec g_kw_mon = GPIO_DT_SPEC_GET(USER, kw_mon_gpios);
#endif
#if HAS(led_run_gpios)
static const struct gpio_dt_spec g_led_run = GPIO_DT_SPEC_GET(USER, led_run_gpios);
static const struct gpio_dt_spec g_led_fault = GPIO_DT_SPEC_GET(USER, led_fault_gpios);
#endif
#if HAS(imu_sensor)
static const struct device *const g_imu = DEVICE_DT_GET(DT_PHANDLE(USER, imu_sensor));
#endif
#if HAS(v24_sensor)
static const struct device *const g_v24 = DEVICE_DT_GET(DT_PHANDLE(USER, v24_sensor));
static const struct device *const g_v5 = DEVICE_DT_GET(DT_PHANDLE(USER, v5_sensor));
#endif
/* KW charge pump (MCB: TIM3 CH1 PC6, 1 kHz) runs only while the core keeps toggling kw_pulse (WDI) */
#if HAS(pwms)
static const struct pwm_dt_spec g_kw_pump = PWM_DT_SPEC_GET(USER);
#endif
/* bus current (MCB: PSB INA228 over the isolated I2C) */
#if HAS(pack_sensor)
static const struct device *const g_pack = DEVICE_DT_GET(DT_PHANDLE(USER, pack_sensor));
#endif

#define ADC_SPEC(node, prop, idx) ADC_DT_SPEC_GET_BY_IDX(node, idx)
static const struct adc_dt_spec g_adc[] = {DT_FOREACH_PROP_ELEM_SEP(USER, io_channels, ADC_SPEC, (, ))};
#define ADC_N ARRAY_SIZE(g_adc)
#define ADC_PACK (ORC_RAIL_COUNT + 1) /* optional 8th channel: pack voltage (MCB: ADS1115 0x49 AIN3) */
BUILD_ASSERT(ADC_N == ORC_RAIL_COUNT + 1 || ADC_N == ORC_RAIL_COUNT + 2, "6 rails + bus after K1 (+ pack)");
/* divider ratio x10 per channel. Bench default: rails 1:11, bus 1:16. MCB: rail-div-x10 from the PSB schematic */
#if HAS(rail_div_x10)
static const uint16_t g_div_x10[] = DT_PROP(USER, rail_div_x10);
BUILD_ASSERT(ARRAY_SIZE(g_div_x10) == ADC_N, "one divider per io-channel");
#else
static const uint16_t g_div_x10[ADC_N] = {110, 110, 110, 110, 110, 110, 160};
#endif

/* ---- shared state -------------------------------------------------------------------- */
static struct k_spinlock g_lock;
static orc_ctx_t g_ctx;
static orc_log_t g_log __noinit; /* survives a watchdog reset; CRC-checked at restore */
static orc_inputs_t g_in;
static orc_gw_t g_gw; /* joint ratio/sign/offset, wheel sign: orc_config.h */
#if !ORC_PHASE1
static uint32_t g_joint_seen_ms[6];
static int32_t g_joint_prev_cdeg[6];
#endif
static orc_e2e_t g_e2e_power_hb;
static uint32_t g_rx_dropped, g_tx_errors;
static struct {
    bool active;
    uint8_t ring;
    uint16_t idx;
    uint16_t left;
} g_dump;
static uint32_t g_log_sent_total;

struct rx_item {
    uint8_t bus;
    uint32_t t_ms;
    struct can_frame f;
};
K_MSGQ_DEFINE(g_rxq, sizeof(struct rx_item), 128, 4);
K_SEM_DEFINE(g_tick_sem, 0, 1);

static void rx_cb(const struct device *dev, struct can_frame *frame, void *user)
{
    ARG_UNUSED(dev);
    struct rx_item it = {.bus = (uint8_t)(uintptr_t)user, .t_ms = k_uptime_get_32(), .f = *frame};
    if (k_msgq_put(&g_rxq, &it, K_NO_WAIT) != 0) {
        g_rx_dropped++;
    }
}

static void tx_done(const struct device *dev, int error, void *user)
{
    ARG_UNUSED(dev);
    ARG_UNUSED(user);
    if (error != 0) {
        g_tx_errors++;
    }
}

static void tx(orc_bus_t bus, const orc_frame_t *f)
{
    struct can_frame cf = {.id = f->id, .dlc = f->dlc, .flags = f->ext ? CAN_FRAME_IDE : 0};
    memcpy(cf.data, f->data, f->dlc);
    if (can_send(g_can[bus], &cf, K_NO_WAIT, tx_done, NULL) != 0) {
        g_tx_errors++;
    }
}

/* ---- receive ------------------------------------------------------------------------- */
#if !ORC_PHASE1
static bool crc_only_ok(const orc_frame_t *f)
{
    return f->data[f->dlc - 1] == orc_e2e_crc(f->id, f->data, f->dlc);
}
#endif

static void handle_sbc(const orc_frame_t *f, uint32_t t)
{
    uint8_t ring, count;
    uint16_t from;
    if (orc_gw_rx_sbc(&g_gw, &g_ctx, f, t)) {
        return; /* heartbeat, operator, arm targets: E2E + core checks in the gateway */
    }
    if (orc_dec_log_req(f, &ring, &from, &count)) {
        const orc_ring_t *r = ring ? &g_log.snaps : &g_log.events;
        orc_log_entry_t e;
        uint16_t idx = 0;
        while (idx < r->count && orc_log_get(r, idx, &e) && (int16_t)(e.seq - from) < 0) {
            idx++;
        }
        g_dump.active = true;
        g_dump.ring = ring;
        g_dump.idx = idx;
        g_dump.left = count;
    }
}

/* POWER and IMU are MCU roles (docs/firmware-design.md 5). On the MCB the freshness sources come from the read
 * paths: ORC_SRC_POWER_HB / POWER_BUS from the psb thread (I2C), ORC_SRC_IMU from the imu thread (SPI1, 2026-11-23).
 * The CAN branches below stay for the bench (NUCLEO) and loopback only. */
static void handle_chassis(const orc_frame_t *f, uint32_t t)
{
    uint8_t w, ff;
    int32_t erpm;
    int16_t a, b;
    bool es, k1;
    if (orc_dec_vesc_status(f, &w, &erpm, &a)) {
        g_in.wheel_erpm[w] = orc_gw_wheel_motor_erpm(&g_gw.cfg, w, erpm); /* core convention: + = forward */
        orc_rx(&g_ctx, (orc_src_t)(ORC_SRC_VESC0 + w), t);
    } else if (orc_dec_vesc_status4(f, &w, &a, &b)) {
        g_in.vesc_temp_fet_dc[w] = a;
        g_in.vesc_temp_motor_dc[w] = b;
    } else if (orc_dec_power_hb(f, &es, &k1, &ff)) {
        if (orc_e2e_accept(&g_e2e_power_hb, f)) {
            g_in.power_fault_flags = ff;
            orc_rx(&g_ctx, ORC_SRC_POWER_HB, t);
        }
    } else if (orc_dec_power_bus(f, &g_in.v_pack_cv, &g_in.i_bus_da, &g_in.t_batt_dc, &ff)) {
        orc_rx(&g_ctx, ORC_SRC_POWER_BUS, t);
    } else if (orc_dec_power_branch(f, &g_in.t_box_dc)) {
        /* data only */
    } else if (orc_dec_imu_accel(f, g_in.acc_mmps2)) {
        orc_rx(&g_ctx, ORC_SRC_IMU, t);
    }
}

#if !ORC_PHASE1
/* One joint position report (MKS 31H, or J2 TPDO1): ROS sign, offset removed. Same freshness source per
 * joint (ORC_SRC_MKS0 + j, ORC_TO_MKS_MS) so a silent J2 stops the arm exactly like a silent MKS. */
static void joint_report(uint8_t j, int32_t cdeg, uint32_t t)
{
    /* moving: more than 0.05 deg between 10 ms reports (= 5 deg/s) */
    int32_t d = cdeg - g_joint_prev_cdeg[j];
    g_in.joint_moving[j] = (d > 5 || d < -5);
    g_joint_prev_cdeg[j] = cdeg;
    g_in.joint_pos_cdeg[j] = (int16_t)CLAMP(cdeg, INT16_MIN, INT16_MAX);
    g_joint_seen_ms[j] = t;
    orc_rx(&g_ctx, (orc_src_t)(ORC_SRC_MKS0 + j), t);
}
#endif

#if ORC_PHASE1
/* Phase 1: the arm port is the tool bus (weeder slide CANopen node 0x23, head VESC 21). The gateway keeps the state;
 * orc_gw_weeder_inputs() copies it into the core inputs every tick. */
static void handle_arm(const orc_frame_t *f, uint32_t t)
{
    orc_gw_rx_t r = orc_gw_rx_tool(&g_gw, f, t);
    if (r == ORC_GW_RX_SLIDE) {
        orc_rx(&g_ctx, ORC_SRC_SLIDE, t);
    } else if (r == ORC_GW_RX_HEAD) {
        orc_rx(&g_ctx, ORC_SRC_HEAD, t);
    }
}
#else
static void handle_arm(const orc_frame_t *f, uint32_t t)
{
    uint8_t j, st, ff;
    int64_t counts;
    int16_t temp;
    int32_t j2_cdeg;
    orc_gw_rx_t co = orc_gw_rx_arm(&g_gw, f, t, &j2_cdeg); /* J2 CANopen: TPDO1, EMCY, heartbeat, SDO */
    if (co == ORC_GW_RX_J2_POS) {
        joint_report(ORC_MKS_J2, j2_cdeg, t);
    } else if (co == ORC_GW_RX_USED) {
        /* J2 state kept in the gateway; faults reach the core through driver_fault_mask bit 1 */
    } else if (orc_dec_mks_31(f, &j, &counts)) {
        joint_report(j, orc_gw_joint_cdeg(&g_gw.cfg, j, counts), t);
    } else if (orc_dec_tool_status(f, &st, &temp, &ff) && crc_only_ok(f)) {
        g_in.tool_temp_dc = temp;
        g_in.tool_fault_flags = ff;
        orc_rx(&g_ctx, ORC_SRC_TOOL, t);
    }
}
#endif

static void rx_thread(void *p1, void *p2, void *p3)
{
    ARG_UNUSED(p1);
    ARG_UNUSED(p2);
    ARG_UNUSED(p3);
    struct rx_item it;
    for (;;) {
        int rc = k_msgq_get(&g_rxq, &it, K_MSEC(5));
        k_spinlock_key_t key = k_spin_lock(&g_lock);
        orc_wd_checkin(&g_ctx, ORC_TASK_CAN_RX, k_uptime_get_32());
        if (rc == 0 && !(it.f.flags & CAN_FRAME_RTR)) {
            orc_frame_t f = {.id = it.f.id, .ext = (it.f.flags & CAN_FRAME_IDE) != 0,
                             .dlc = (uint8_t)MIN(can_dlc_to_bytes(it.f.dlc), 8)};
            memcpy(f.data, it.f.data, f.dlc);
            if (f.dlc > 0) {
                if (it.bus == ORC_BUS_SBC) {
                    handle_sbc(&f, it.t_ms);
                } else if (it.bus == ORC_BUS_CHASSIS) {
                    handle_chassis(&f, it.t_ms);
                } else {
                    handle_arm(&f, it.t_ms);
                }
            }
        }
        k_spin_unlock(&g_lock, key);
    }
}

K_THREAD_DEFINE(g_rx_tid, 2048, rx_thread, NULL, NULL, NULL, 1, 0, 0);

/* ---- local inputs -------------------------------------------------------------------- */
static bool read_adc_one(size_t i, uint16_t *out_cv)
{
    int16_t raw;
    struct adc_sequence seq = {.buffer = &raw, .buffer_size = sizeof raw};
    if (adc_sequence_init_dt(&g_adc[i], &seq) != 0 || adc_read_dt(&g_adc[i], &seq) != 0) {
        return false;
    }
    int32_t mv = raw;
    if (adc_raw_to_millivolts_dt(&g_adc[i], &mv) != 0) {
        return false;
    }
    int32_t cv = (mv * g_div_x10[i]) / 100; /* mV * ratio / 10 -> cV */
    *out_cv = (uint16_t)CLAMP(cv, 0, UINT16_MAX);
    return true;
}

static void put_rails(orc_inputs_t *in, const uint16_t cv[ADC_N])
{
    memcpy(in->rail_cv, cv, sizeof in->rail_cv);
    in->v_after_k1_cv = cv[ORC_RAIL_COUNT];
    if (ADC_N > ADC_PACK) {
        in->v_pack_cv = cv[ADC_N - 1]; /* only when the pack channel exists (MCB) */
    }
}

/* SR and K1 read-back. Returns false on a read error (I2C expander on the MCB); values then read open. */
struct chain_in {
    bool sr_drive, sr_arm, k1;
};

static bool read_chain(struct chain_in *ch)
{
    int a = gpio_pin_get_dt(&g_sr_drive), b = gpio_pin_get_dt(&g_sr_arm), k = gpio_pin_get_dt(&g_k1aux);
    bool ok = a >= 0 && b >= 0 && k >= 0;
    ch->sr_drive = a == 1;
    ch->sr_arm = b == 1;
    ch->k1 = k == 1;
#if HAS(sr_drive2_gpios)
    int a2 = gpio_pin_get_dt(&g_sr_drive2);
    ok &= a2 >= 0;
    ch->sr_drive &= a2 == 1;
#endif
#if HAS(sr_arm2_gpios)
    int b2 = gpio_pin_get_dt(&g_sr_arm2);
    ok &= b2 >= 0;
    ch->sr_arm &= b2 == 1;
#endif
    return ok;
}

struct local_in {
    bool adc_ok;
    uint16_t cv[ADC_N];
    struct chain_in chain;
    bool charger, ind_ok, ch_node[2], a24_ok;
};

/* Runs outside g_lock: ADC reads block on an interrupt. On the MCB only direct MCU pins are read here. */
static void read_local(struct local_in *l)
{
#if ORC_PSB_I2C
    l->adc_ok = false; /* rails and chain come from the psb thread */
#else
    l->adc_ok = true;
    for (size_t i = 0; i < ADC_N; i++) {
        l->adc_ok &= read_adc_one(i, &l->cv[i]);
    }
    (void)read_chain(&l->chain);
#endif
    l->charger = gpio_pin_get_dt(&g_charger) != 0; /* read error counts as connected */
#if HAS(indicator_ok_gpios)
    l->ind_ok = gpio_pin_get_dt(&g_ind_ok) == 1;
#else
    l->ind_ok = false; /* MCB: replaced by orc_indicator_ok() in merge_local */
#endif
    l->ch_node[0] = gpio_pin_get_dt(&g_t1_ch) == 1; /* read error counts as open */
    l->ch_node[1] = gpio_pin_get_dt(&g_t2_ch) == 1;
    l->a24_ok = gpio_pin_get_dt(&g_a24_ok) == 1; /* read error counts as collapsed */
}

static void merge_local(orc_inputs_t *in, const struct local_in *l, uint32_t now)
{
#if !ORC_PSB_I2C
    if (l->adc_ok) {
        put_rails(in, l->cv);
        orc_wd_checkin(&g_ctx, ORC_TASK_ADC, now);
    }
    in->sr_drive_closed = l->chain.sr_drive;
    in->sr_arm_closed = l->chain.sr_arm;
    in->k1_closed = l->chain.k1;
#else
    ARG_UNUSED(now);
#endif
    in->charger_connected = l->charger;
    in->chg_node_closed[0] = l->ch_node[0];
    in->chg_node_closed[1] = l->ch_node[1];
#if ORC_IND_DIAG
    in->indicator_ok = orc_indicator_ok(&g_ind, now);
#else
    in->indicator_ok = l->ind_ok;
#endif
    in->arm_rail_ok = l->a24_ok;
}

#if ORC_PSB_I2C
/* ---- PSB over I2C (MCB) ----------------------------------------------------------------
 * One ADS1115 conversion (860 SPS) between two reads of the SR / K1 bits on the TCA9535, so the chain read-back
 * is at most a few ms old and a full rail scan takes about 15 ms (residual judgements are 50 ms and 1.0 s).
 * A complete read is the PSB freshness source ORC_SRC_POWER_HB (POWER is an MCU role, orc_config.h); a pack
 * voltage read is ORC_SRC_POWER_BUS. On a read error the last values stay and freshness stops: G3 then stops. */
K_SEM_DEFINE(g_psb_go, 0, 1);

#if HAS(pack_sensor)
static bool read_pack_current(int16_t *da)
{
    struct sensor_value v;
    if (sensor_sample_fetch(g_pack) != 0 || sensor_channel_get(g_pack, SENSOR_CHAN_CURRENT, &v) != 0) {
        return false;
    }
    int64_t ma = sensor_value_to_milli(&v);
    *da = (int16_t)CLAMP(ma / 100, INT16_MIN, INT16_MAX);
    return true;
}
#endif

static void psb_thread(void *p1, void *p2, void *p3)
{
    ARG_UNUSED(p1);
    ARG_UNUSED(p2);
    ARG_UNUSED(p3);
    k_sem_take(&g_psb_go, K_FOREVER);
    uint16_t cv[ADC_N] = {0};
    for (;;) {
        bool adc_ok = true;
        for (size_t i = 0; i < ADC_N; i++) {
            adc_ok &= read_adc_one(i, &cv[i]);
            struct chain_in ch;
            bool ch_ok = read_chain(&ch);
            uint32_t now = k_uptime_get_32();
            k_spinlock_key_t key = k_spin_lock(&g_lock);
            if (ch_ok) {
                g_in.sr_drive_closed = ch.sr_drive;
                g_in.sr_arm_closed = ch.sr_arm;
                g_in.k1_closed = ch.k1;
                orc_rx(&g_ctx, ORC_SRC_POWER_HB, now);
            }
            k_spin_unlock(&g_lock, key);
        }
        int16_t i_da = 0;
        bool i_ok = true;
#if HAS(pack_sensor)
        i_ok = read_pack_current(&i_da);
#endif
        uint32_t now = k_uptime_get_32();
        k_spinlock_key_t key = k_spin_lock(&g_lock);
        if (adc_ok) {
            put_rails(&g_in, cv);
            orc_wd_checkin(&g_ctx, ORC_TASK_ADC, now);
        }
        if (i_ok) {
            g_in.i_bus_da = i_da;
        }
        if (adc_ok && i_ok && ADC_N > ADC_PACK) {
            orc_rx(&g_ctx, ORC_SRC_POWER_BUS, now);
        }
        k_spin_unlock(&g_lock, key);
#if ORC_IND_DIAG
        /* SF-11 read-back on the MCB TCA9538 (same I2C bus). Sample time = after the read. */
        int ls = gpio_pin_get_dt(&g_lamp_sns), bs = gpio_pin_get_dt(&g_buzzer_sns);
        if (ls >= 0 && bs >= 0) {
            bool hi[ORC_IND_CH_COUNT] = {ls == 1, bs == 1};
            uint32_t t = k_uptime_get_32();
            key = k_spin_lock(&g_lock);
            orc_indicator_diag_sample(&g_ind, hi, t);
            k_spin_unlock(&g_lock, key);
        }
#endif
        k_sleep(K_MSEC(1));
    }
}

K_THREAD_DEFINE(g_psb_tid, 2048, psb_thread, NULL, NULL, NULL, 3, 0, 0);
#endif

#if HAS(imu_sensor)
/* ---- IMU over SPI1 (MCB, SF-05) -----------------------------------------------------------
 * 50 Hz poll (IMU_ACCEL period 20 ms, docs/firmware-design.md). Only a successful read refreshes ORC_SRC_IMU, so a
 * dead IMU or bus stops motion through the 60 ms freshness check like a lost CAN IMU frame did.
 * Axis map: sensor X = body +X, Y = body +Y, Z = up (잠정, board orientation in the box not fixed). */
K_SEM_DEFINE(g_imu_go, 0, 1);

static void imu_thread(void *p1, void *p2, void *p3)
{
    ARG_UNUSED(p1);
    ARG_UNUSED(p2);
    ARG_UNUSED(p3);
    k_sem_take(&g_imu_go, K_FOREVER);
    for (;;) {
        struct sensor_value v[3];
        if (sensor_sample_fetch_chan(g_imu, SENSOR_CHAN_ACCEL_XYZ) == 0 &&
            sensor_channel_get(g_imu, SENSOR_CHAN_ACCEL_XYZ, v) == 0) {
            int32_t a[3];
            for (int i = 0; i < 3; i++) {
                a[i] = (int32_t)CLAMP(sensor_value_to_milli(&v[i]), INT32_MIN, INT32_MAX); /* m/s^2 -> mm/s^2 */
            }
            uint32_t now = k_uptime_get_32();
            k_spinlock_key_t key = k_spin_lock(&g_lock);
            for (int i = 0; i < 3; i++) {
                g_in.acc_mmps2[i] = a[i];
            }
            orc_rx(&g_ctx, ORC_SRC_IMU, now);
            k_spin_unlock(&g_lock, key);
        }
        k_sleep(K_MSEC(20));
    }
}

K_THREAD_DEFINE(g_imu_tid, 1536, imu_thread, NULL, NULL, NULL, 4, 0, 0);
#endif

#if HAS(v24_sensor)
/* MCB supplies (voltage-divider sensors on ADC1). Window: 24 V 20..28 V, 5 V 4.6..5.4 V (잠정). */
static bool read_supply_mv(const struct device *dev, int32_t *mv)
{
    struct sensor_value v;
    if (sensor_sample_fetch(dev) != 0 || sensor_channel_get(dev, SENSOR_CHAN_VOLTAGE, &v) != 0) {
        return false;
    }
    *mv = (int32_t)sensor_value_to_milli(&v);
    return true;
}

static bool supplies_ok(void)
{
    int32_t v24 = 0, v5 = 0;
    bool ok = read_supply_mv(g_v24, &v24) && read_supply_mv(g_v5, &v5);
    ok = ok && v24 >= 20000 && v24 <= 28000 && v5 >= 4600 && v5 <= 5400;
    if (!ok) {
        LOG_ERR("MCB supply out of window: 24 V %d mV, 5 V %d mV", (int)v24, (int)v5);
    }
    return ok;
}
#endif

/* Derived arm inputs. D10 output encoders are not wired yet: trust = all joints reporting, and
 * stowed = motor-side position inside 2 deg of the T3 transport pose (ORC_STOW_POSE_CDEG). Both need D10
 * to be real; J2 (DMA882-CAN, open loop) reports its step count, not a measured angle. */
#if !ORC_PHASE1
static void derive_arm(orc_inputs_t *in, uint32_t now)
{
    static const int16_t stow[6] = ORC_STOW_POSE_CDEG;
    bool trust = true, stowed = true;
    for (int j = 0; j < 6; j++) {
        if (now - g_joint_seen_ms[j] > ORC_TO_MKS_MS) {
            trust = false;
        }
        int32_t d = in->joint_pos_cdeg[j] - stow[j];
        if (d > 200 || d < -200) {
            stowed = false;
        }
    }
    in->position_trust_ok = trust;
    in->arm_stowed = stowed && trust;
}
#endif

/* ---- outputs ------------------------------------------------------------------------- */
#if HAS(pwms)
static bool g_kw_prev, g_pump_on;
static uint32_t g_kw_toggle_ms, g_pump_edge_ms;
#endif
#if HAS(kw_mon_gpios)
#define KW_MON_SETTLE_MS 50u /* KW coil pick-up / drop-out after the pump edge (잠정, J7 bench) */
static bool g_kw_mon_bad;
#endif

static void apply_switches(const orc_outputs_t *o, uint32_t now)
{
    gpio_pin_set_dt(&g_k1, o->k1_coil);
    gpio_pin_set_dt(&g_k2, o->k2_precharge);
    gpio_pin_set_dt(&g_wbrk, o->wheel_brake_release);
    gpio_pin_set_dt(&g_abrk, o->arm_brake_release);
    gpio_pin_set_dt(&g_drven, o->arm_power_enable);
    gpio_pin_set_dt(&g_dcdc_en, o->arm_dcdc_enable);
    gpio_pin_set_dt(&g_toolen, o->tool_enable);
    gpio_pin_set_dt(&g_kw, o->kw_pulse);
#if HAS(led_run_gpios)
    gpio_pin_set_dt(&g_led_run, (now % 1000u) < 500u);
    gpio_pin_set_dt(&g_led_fault, o->lamp == ORC_LAMP_FAULT || o->lamp == ORC_LAMP_STOP
#if ORC_IND_DIAG
                                      || g_ind.fault
#endif
    );
#endif
#if ORC_IND_DIAG
    orc_ind_drive_t drv = orc_indicator_drive(o->lamp, now);
    gpio_pin_set_dt(&g_lamp, drv.on[ORC_IND_CH_LAMP]);
    gpio_pin_set_dt(&g_buzzer, drv.on[ORC_IND_CH_BEEP]);
    k_spinlock_key_t key = k_spin_lock(&g_lock);
    orc_indicator_diag_command(&g_ind, &drv, now);
    k_spin_unlock(&g_lock, key);
#endif
#if HAS(pwms)
    /* pump only while the pulse keeps toggling: a stopped core stops both KW conditions (docs/mcu-board.md 3) */
    if (o->kw_pulse != g_kw_prev) {
        g_kw_prev = o->kw_pulse;
        g_kw_toggle_ms = now;
    }
    bool alive = (now - g_kw_toggle_ms) <= 2u * ORC_KW_HALF_PERIOD_MS;
    if (alive != g_pump_on) {
        g_pump_on = alive;
        g_pump_edge_ms = now;
        (void)pwm_set_pulse_dt(&g_kw_pump, alive ? g_kw_pump.period / 2u : 0u);
    }
#if HAS(kw_mon_gpios)
    /* KW coil must follow the pump within KW_MON_SETTLE_MS. A coil still energised with the pump stopped means the
     * watchdog path cannot open: block a new ENABLE (self_test_ok false) and log. Pump on but coil off is the safe
     * direction (SR chain opens by itself) and is only logged. */
    if (now - g_pump_edge_ms > KW_MON_SETTLE_MS) {
        int kw = gpio_pin_get_dt(&g_kw_mon);
        bool mismatch = kw < 0 || (kw == 1) != g_pump_on;
        if (mismatch && !g_kw_mon_bad) {
            g_kw_mon_bad = true;
            LOG_ERR("KW_MON %d with pump %s", kw, g_pump_on ? "on" : "off");
            if (!g_pump_on || kw < 0) {
                k_spinlock_key_t k2 = k_spin_lock(&g_lock);
                g_in.self_test_ok = false;
                k_spin_unlock(&g_lock, k2);
            }
        }
    }
#endif
#else
    ARG_UNUSED(now);
#endif
}

/* Called under g_lock: pick the next log entry to send (dump request first, else new events). */
static bool next_log_entry(orc_log_entry_t *e)
{
    if (g_dump.active) {
        const orc_ring_t *r = g_dump.ring ? &g_log.snaps : &g_log.events;
        if (g_dump.left == 0 || !orc_log_get(r, g_dump.idx, e)) {
            g_dump.active = false;
            return false;
        }
        g_dump.idx++;
        g_dump.left--;
        return true;
    }
    uint32_t total = g_log.events.count + g_log.events.overwritten;
    uint32_t fresh = total - g_log_sent_total;
    if (fresh == 0) {
        return false;
    }
    if (fresh > g_log.events.count) {
        fresh = g_log.events.count;
    }
    (void)orc_log_get(&g_log.events, (uint16_t)(g_log.events.count - fresh), e);
    g_log_sent_total = total - fresh + 1;
    return true;
}

/* ---- control thread ------------------------------------------------------------------ */
static void tick_fn(struct k_timer *t)
{
    ARG_UNUSED(t);
    k_sem_give(&g_tick_sem);
}
K_TIMER_DEFINE(g_tick, tick_fn, NULL);

static int g_wdt_channel = -1;

static bool self_test(void)
{
    bool ok = true;
    for (int b = 0; b < ORC_BUS_COUNT; b++) {
        ok &= device_is_ready(g_can[b]);
    }
    const struct gpio_dt_spec *outs[] = {&g_kw, &g_k1, &g_k2, &g_wbrk, &g_abrk, &g_drven, &g_dcdc_en, &g_toolen,
#if ORC_IND_DIAG
                                         &g_lamp, &g_buzzer,
#endif
#if HAS(led_run_gpios)
                                         &g_led_run, &g_led_fault,
#endif
    };
    const struct gpio_dt_spec *ins[] = {
        &g_sr_drive, &g_sr_arm, &g_k1aux, &g_charger, &g_t1_ch, &g_t2_ch, &g_a24_ok,
#if HAS(indicator_ok_gpios)
        &g_ind_ok,
#endif
#if ORC_IND_DIAG
        &g_lamp_sns, &g_buzzer_sns,
#endif
#if HAS(kw_mon_gpios)
        &g_kw_mon,
#endif
#if HAS(sr_drive2_gpios)
        &g_sr_drive2,
#endif
#if HAS(sr_arm2_gpios)
        &g_sr_arm2,
#endif
    };
    for (size_t i = 0; i < ARRAY_SIZE(outs); i++) {
        ok &= gpio_is_ready_dt(outs[i]) && gpio_pin_configure_dt(outs[i], GPIO_OUTPUT_INACTIVE) == 0;
    }
    for (size_t i = 0; i < ARRAY_SIZE(ins); i++) {
        ok &= gpio_is_ready_dt(ins[i]) && gpio_pin_configure_dt(ins[i], GPIO_INPUT) == 0;
    }
    for (size_t i = 0; i < ADC_N; i++) {
        ok &= adc_is_ready_dt(&g_adc[i]) && adc_channel_setup_dt(&g_adc[i]) == 0;
    }
#if HAS(pwms)
    ok &= pwm_is_ready_dt(&g_kw_pump) && pwm_set_pulse_dt(&g_kw_pump, 0) == 0;
#endif
#if HAS(pack_sensor)
    ok &= device_is_ready(g_pack);
#endif
#if HAS(imu_sensor)
    ok &= device_is_ready(g_imu);
#endif
#if HAS(v24_sensor)
    ok &= device_is_ready(g_v24) && device_is_ready(g_v5) && supplies_ok();
#endif
#if HAS(kw_mon_gpios)
    /* before the pump runs the KW coil must be off (KW_MON "0"): a stuck-on coil path fails the self test */
    ok &= gpio_pin_get_dt(&g_kw_mon) == 0;
#endif
    return ok;
}

static bool start_can(void)
{
    const struct can_filter std_all = {.id = 0, .mask = 0, .flags = 0};
    const struct can_filter ext_all = {.id = 0, .mask = 0, .flags = CAN_FILTER_IDE};
    bool ok = true;
    for (int b = 0; b < ORC_BUS_COUNT; b++) {
        ok &= can_set_mode(g_can[b], CAN_MODE_NORMAL) == 0;
        ok &= can_add_rx_filter(g_can[b], rx_cb, (void *)(uintptr_t)b, &std_all) >= 0;
        if (b == ORC_BUS_CHASSIS) {
            ok &= can_add_rx_filter(g_can[b], rx_cb, (void *)(uintptr_t)b, &ext_all) >= 0; /* VESC */
        }
        ok &= can_start(g_can[b]) == 0;
    }
    return ok;
}

static bool start_wdt(void)
{
    if (!device_is_ready(g_wdt)) {
        return false;
    }
    struct wdt_timeout_cfg cfg = {
        .window = {.min = 0, .max = 50}, /* ms; IWDG resets the MCU if not fed */
        .callback = NULL,
        .flags = WDT_FLAG_RESET_SOC,
    };
    g_wdt_channel = wdt_install_timeout(g_wdt, &cfg);
    return g_wdt_channel >= 0 && wdt_setup(g_wdt, WDT_OPT_PAUSE_HALTED_BY_DBG) == 0;
}

int main(void)
{
    orc_log_init(&g_log, true);
    uint32_t now = k_uptime_get_32();
    k_spinlock_key_t key = k_spin_lock(&g_lock);
    orc_init(&g_ctx, &g_log, now);
    orc_gw_init(&g_gw);
    orc_inputs_safe_default(&g_in);
#if ORC_IND_DIAG
    orc_indicator_diag_init(&g_ind, now);
#endif
    k_spin_unlock(&g_lock, key);

    bool ok = self_test();
    ok &= start_can();
    ok &= start_wdt();
    LOG_INF("orchard MCU core up, self test %s, log boot %u", ok ? "ok" : "FAILED", g_log.boot_count);

    key = k_spin_lock(&g_lock);
    g_in.self_test_ok = ok;
    orc_wd_register(&g_ctx, ORC_TASK_CAN_RX, 20, now);
    /* rails: every tick on the bench ADC; one I2C scan (about 15 ms) on the MCB */
    orc_wd_register(&g_ctx, ORC_TASK_ADC, ORC_PSB_I2C ? 50u : 5u, now);
    k_spin_unlock(&g_lock, key);
#if ORC_PSB_I2C
    k_sem_give(&g_psb_go);
#endif
#if HAS(imu_sensor)
    k_sem_give(&g_imu_go);
#endif

    k_thread_priority_set(k_current_get(), K_PRIO_COOP(2));
    k_timer_start(&g_tick, K_MSEC(ORC_TICK_MS), K_MSEC(ORC_TICK_MS));
    for (;;) {
        k_sem_take(&g_tick_sem, K_FOREVER);
        now = k_uptime_get_32();
        struct local_in local;
        read_local(&local);
        orc_outputs_t out;
        orc_log_entry_t log_e;
        bool have_log = false;
        orc_tx_t txl[ORC_GW_TX_MAX];
        size_t ntx;
        key = k_spin_lock(&g_lock);
        merge_local(&g_in, &local, now);
#if ORC_PHASE1
        /* weeder slide (position, home / feeler / swing switches, drive faults) and head VESC (speed, temps) */
        orc_gw_weeder_inputs(&g_gw, now, &g_in);
#else
        derive_arm(&g_in, now);
        /* J2 CANopen faults (statusword, EMCY, enable timeout, SDO setup) -> joint 1 driver fault (SF-12) */
        g_in.driver_fault_mask = (uint8_t)((g_in.driver_fault_mask & ~(1u << ORC_MKS_J2)) |
                                           (orc_gw_j2_fault(&g_gw) ? (1u << ORC_MKS_J2) : 0u));
#endif
        out = *orc_step(&g_ctx, &g_in, now);
        if (now % ORC_CMD_PERIOD_MS == 9) {
            have_log = next_log_entry(&log_e);
        }
        /* one frame per driver bus per ms so the 3 FDCAN TX buffers never overflow */
        ntx = orc_gw_schedule(&g_gw, &g_ctx, &out, &g_in, now, have_log ? &log_e : NULL, txl);
        k_spin_unlock(&g_lock, key);

        apply_switches(&out, now);
        if (out.iwdg_feed && g_wdt_channel >= 0) {
            (void)wdt_feed(g_wdt, g_wdt_channel);
        }
        for (size_t i = 0; i < ntx; i++) {
            tx(txl[i].bus, &txl[i].f);
        }
    }
    return 0;
}
