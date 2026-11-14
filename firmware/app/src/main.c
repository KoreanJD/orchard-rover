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
 * MKS / J2 CANopen / VESC frames, driver feedback -> SBC) is firmware/core/src/orc_gateway.c, host-tested. Provisional pin map: boards/nucleo_g474re.overlay.
 */
#include <string.h>

#include <zephyr/device.h>
#include <zephyr/drivers/adc.h>
#include <zephyr/drivers/can.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/watchdog.h>
#include <zephyr/kernel.h>
#include <zephyr/linker/section_tags.h>
#include <zephyr/logging/log.h>

#include "orc_codec.h"
#include "orc_gateway.h"
#include "orc_log.h"
#include "orc_safety.h"

LOG_MODULE_REGISTER(orc, LOG_LEVEL_INF);

#define USER DT_PATH(zephyr_user)

/* ---- hardware ------------------------------------------------------------------------ */
static const struct device *const g_can[ORC_BUS_COUNT] = {
    DEVICE_DT_GET(DT_NODELABEL(fdcan1)), /* chassis */
    DEVICE_DT_GET(DT_NODELABEL(fdcan2)), /* arm */
    DEVICE_DT_GET(DT_NODELABEL(fdcan3)), /* SBC */
};
static const struct device *const g_wdt = DEVICE_DT_GET(DT_ALIAS(watchdog0));

static const struct gpio_dt_spec g_kw = GPIO_DT_SPEC_GET(USER, kw_gpios);
static const struct gpio_dt_spec g_k1 = GPIO_DT_SPEC_GET(USER, k1_gpios);
static const struct gpio_dt_spec g_k2 = GPIO_DT_SPEC_GET(USER, k2_gpios);
static const struct gpio_dt_spec g_wbrk = GPIO_DT_SPEC_GET(USER, wheel_brake_gpios);
static const struct gpio_dt_spec g_abrk = GPIO_DT_SPEC_GET(USER, arm_brake_gpios);
static const struct gpio_dt_spec g_drven = GPIO_DT_SPEC_GET(USER, drv_en_gpios);
static const struct gpio_dt_spec g_toolen = GPIO_DT_SPEC_GET(USER, tool_en_gpios);
static const struct gpio_dt_spec g_sr_drive = GPIO_DT_SPEC_GET(USER, sr_drive_gpios);
static const struct gpio_dt_spec g_sr_arm = GPIO_DT_SPEC_GET(USER, sr_arm_gpios);
static const struct gpio_dt_spec g_k1aux = GPIO_DT_SPEC_GET(USER, k1_aux_gpios);
static const struct gpio_dt_spec g_charger = GPIO_DT_SPEC_GET(USER, charger_gpios);
static const struct gpio_dt_spec g_t1_ch = GPIO_DT_SPEC_GET(USER, t1_ch_gpios); /* E6 cover node, ch 1 */
static const struct gpio_dt_spec g_t2_ch = GPIO_DT_SPEC_GET(USER, t2_ch_gpios); /* E6 cover node, ch 2 */
static const struct gpio_dt_spec g_ind_ok = GPIO_DT_SPEC_GET(USER, indicator_ok_gpios);

#define ADC_SPEC(node, prop, idx) ADC_DT_SPEC_GET_BY_IDX(node, idx)
static const struct adc_dt_spec g_adc[] = {DT_FOREACH_PROP_ELEM_SEP(USER, io_channels, ADC_SPEC, (, ))};
#define ADC_N ARRAY_SIZE(g_adc)
BUILD_ASSERT(ADC_N == ORC_RAIL_COUNT + 1, "6 rails + bus after K1");
/* divider ratio x10 per channel (rails 1:11, bus 1:16), provisional until the F7 schematic */
static const uint16_t g_div_x10[ADC_N] = {110, 110, 110, 110, 110, 110, 160};

/* ---- shared state -------------------------------------------------------------------- */
static struct k_spinlock g_lock;
static orc_ctx_t g_ctx;
static orc_log_t g_log __noinit; /* survives a watchdog reset; CRC-checked at restore */
static orc_inputs_t g_in;
static orc_gw_t g_gw; /* joint ratio/sign/offset, wheel sign: orc_config.h */
static uint32_t g_joint_seen_ms[6];
static int32_t g_joint_prev_cdeg[6];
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
static bool crc_only_ok(const orc_frame_t *f)
{
    return f->data[f->dlc - 1] == orc_e2e_crc(f->id, f->data, f->dlc);
}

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

/* TODO(board): POWER and IMU are MCU roles (docs/firmware-design.md 5), so these frames are not on the bus.
 * Move the ORC_SRC_POWER_HB / POWER_BUS / IMU orc_rx() calls to the I2C (PSB) and SPI1 (IMU) read paths,
 * called only on a successful read. The CAN branches below stay for bench loopback only. */
static void handle_chassis(const orc_frame_t *f, uint32_t t)
{
    uint8_t w, ff;
    int32_t erpm;
    int16_t a, b;
    bool es, k1;
    if (orc_dec_vesc_status(f, &w, &erpm, &a)) {
        g_in.wheel_erpm[w] = erpm;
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
static int16_t g_adc_buf;

static bool read_adc(uint16_t out_cv[ADC_N])
{
    for (size_t i = 0; i < ADC_N; i++) {
        struct adc_sequence seq = {.buffer = &g_adc_buf, .buffer_size = sizeof g_adc_buf};
        if (adc_sequence_init_dt(&g_adc[i], &seq) != 0 || adc_read_dt(&g_adc[i], &seq) != 0) {
            return false;
        }
        int32_t mv = g_adc_buf;
        if (adc_raw_to_millivolts_dt(&g_adc[i], &mv) != 0) {
            return false;
        }
        int32_t cv = (mv * g_div_x10[i]) / 100; /* mV * ratio / 10 -> cV */
        out_cv[i] = (uint16_t)CLAMP(cv, 0, UINT16_MAX);
    }
    return true;
}

struct local_in {
    bool adc_ok;
    uint16_t cv[ADC_N];
    bool sr_drive, sr_arm, k1, charger, ind_ok, ch_node[2];
};

/* Runs outside g_lock: ADC reads block on an interrupt. */
static void read_local(struct local_in *l)
{
    l->adc_ok = read_adc(l->cv);
    l->sr_drive = gpio_pin_get_dt(&g_sr_drive) == 1;
    l->sr_arm = gpio_pin_get_dt(&g_sr_arm) == 1;
    l->k1 = gpio_pin_get_dt(&g_k1aux) == 1;
    l->charger = gpio_pin_get_dt(&g_charger) != 0; /* read error counts as connected */
    l->ind_ok = gpio_pin_get_dt(&g_ind_ok) == 1;
    l->ch_node[0] = gpio_pin_get_dt(&g_t1_ch) == 1; /* read error counts as open */
    l->ch_node[1] = gpio_pin_get_dt(&g_t2_ch) == 1;
}

static void merge_local(orc_inputs_t *in, const struct local_in *l, uint32_t now)
{
    if (l->adc_ok) {
        memcpy(in->rail_cv, l->cv, sizeof in->rail_cv);
        in->v_after_k1_cv = l->cv[ORC_RAIL_COUNT];
        orc_wd_checkin(&g_ctx, ORC_TASK_ADC, now);
    }
    in->sr_drive_closed = l->sr_drive;
    in->sr_arm_closed = l->sr_arm;
    in->k1_closed = l->k1;
    in->charger_connected = l->charger;
    in->chg_node_closed[0] = l->ch_node[0];
    in->chg_node_closed[1] = l->ch_node[1];
    in->indicator_ok = l->ind_ok;
}

/* Derived arm inputs. D10 output encoders are not wired yet: trust = all joints reporting, and
 * stowed = motor-side position inside 2 deg of the T3 transport pose (ORC_STOW_POSE_CDEG). Both need D10
 * to be real; J2 (DMA882-CAN, open loop) reports its step count, not a measured angle. */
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

/* ---- outputs ------------------------------------------------------------------------- */
static void apply_switches(const orc_outputs_t *o)
{
    gpio_pin_set_dt(&g_k1, o->k1_coil);
    gpio_pin_set_dt(&g_k2, o->k2_precharge);
    gpio_pin_set_dt(&g_wbrk, o->wheel_brake_release);
    gpio_pin_set_dt(&g_abrk, o->arm_brake_release);
    gpio_pin_set_dt(&g_drven, o->arm_power_enable);
    gpio_pin_set_dt(&g_toolen, o->tool_enable);
    gpio_pin_set_dt(&g_kw, o->kw_pulse);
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
    const struct gpio_dt_spec *outs[] = {&g_kw, &g_k1, &g_k2, &g_wbrk, &g_abrk, &g_drven, &g_toolen};
    const struct gpio_dt_spec *ins[] = {&g_sr_drive, &g_sr_arm, &g_k1aux, &g_charger, &g_ind_ok, &g_t1_ch, &g_t2_ch};
    for (size_t i = 0; i < ARRAY_SIZE(outs); i++) {
        ok &= gpio_is_ready_dt(outs[i]) && gpio_pin_configure_dt(outs[i], GPIO_OUTPUT_INACTIVE) == 0;
    }
    for (size_t i = 0; i < ARRAY_SIZE(ins); i++) {
        ok &= gpio_is_ready_dt(ins[i]) && gpio_pin_configure_dt(ins[i], GPIO_INPUT) == 0;
    }
    for (size_t i = 0; i < ADC_N; i++) {
        ok &= adc_is_ready_dt(&g_adc[i]) && adc_channel_setup_dt(&g_adc[i]) == 0;
    }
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
    k_spin_unlock(&g_lock, key);

    bool ok = self_test();
    ok &= start_can();
    ok &= start_wdt();
    LOG_INF("orchard MCU core up, self test %s, log boot %u", ok ? "ok" : "FAILED", g_log.boot_count);

    key = k_spin_lock(&g_lock);
    g_in.self_test_ok = ok;
    orc_wd_register(&g_ctx, ORC_TASK_CAN_RX, 20, now);
    orc_wd_register(&g_ctx, ORC_TASK_ADC, 5, now);
    k_spin_unlock(&g_lock, key);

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
        derive_arm(&g_in, now);
        /* J2 CANopen faults (statusword, EMCY, enable timeout, SDO setup) -> joint 1 driver fault (SF-12) */
        g_in.driver_fault_mask = (uint8_t)((g_in.driver_fault_mask & ~(1u << ORC_MKS_J2)) |
                                           (orc_gw_j2_fault(&g_gw) ? (1u << ORC_MKS_J2) : 0u));
        out = *orc_step(&g_ctx, &g_in, now);
        if (now % ORC_CMD_PERIOD_MS == 9) {
            have_log = next_log_entry(&log_e);
        }
        /* one frame per driver bus per ms so the 3 FDCAN TX buffers never overflow */
        ntx = orc_gw_schedule(&g_gw, &g_ctx, &out, &g_in, now, have_log ? &log_e : NULL, txl);
        k_spin_unlock(&g_lock, key);

        apply_switches(&out);
        if (out.iwdg_feed && g_wdt_channel >= 0) {
            (void)wdt_feed(g_wdt, g_wdt_channel);
        }
        for (size_t i = 0; i < ntx; i++) {
            tx(txl[i].bus, &txl[i].f);
        }
    }
    return 0;
}
