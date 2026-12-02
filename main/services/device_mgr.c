/**
 * @file device_mgr.c
 * @brief Device Manager — F1 ID assignment, F2 Auto-Terminator, State,
 *        L1 Discovery (DISCOVER/ANNOUNCE/ASSIGN_ID/UNASSIGN) + Power Gating 透传
 */

#include "device_mgr.h"
#include "local_wav.h"
#include "hal/h500_i2s_hal.h"
#include "h5xx_config.h"
#include "h500_config.h"
#include "h500_log.h"
#include "h500_error.h"
#include "hal/h500_gpio_hal.h"
#include "rs422_service.h"
#include "preroll_ring.h"    /* [PREROLL-T0-0911] EVENT.BUTTON 触发冻结 3s 证据环 */
#include "eco_mgr.h"         /* [ECO-E1-0915] 状态迁移 → power_mode 派生/门控退出 */
#include "h500_app.h"       /* h500_app_schedule() 延时调度 (main_loop task) */
#include "esp_app_desc.h"   /* esp_app_get_description() 取 FW_VERSION */
#include "esp_mac.h"        /* esp_efuse_mac_get_default() 取 ESP32-S3 eFuse MAC 作 64-bit UID */
#include "esp_system.h"     /* esp_restart() / esp_reset_reason() */
#include "esp_timer.h"      /* [GRANT-EVENT] slot 触发 µs 级 one-shot 定时器 */

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/timers.h"

#include <stdbool.h>
#include <string.h>


#define UID_VAL(x)  (uint32_t)((x) >> 32), (uint32_t)((x) & 0xFFFFFFFFu)
#define UID_FMT     "%08x%08x"

static h500_device_info_t g_dev;

/* [ECO-TMO-0910] ECO_PENDING 超时回退 (v1.5.4 S08: 每个状态必须有
 * entry/exit/timeout/fail-safe)。主机在窗内未发起 AUDIO.OPEN → 回 IDLE,
 * Pending state timeout does not discard persisted events.
 * Red LED is steady when eligible; original call/event blinking takes precedence. */
#define H500_ECO_PENDING_TIMEOUT_MS  15000u
static uint32_t g_eco_enter_ms = 0;
static TimerHandle_t     g_term_timer = NULL;
// Steady when assigned + RS422 ON; original call/event blinking temporarily overrides steady ON.
static TimerHandle_t g_led_blink_timer=NULL;
static volatile bool s_event_led_blink=false;
static volatile bool s_event_led_phase=true;
static volatile uint32_t s_restored_led_deadline_ms=0;
static volatile bool s_rs422_mode_enabled=false;
static void refresh_status_led(void)
{
    h500_led3_set(s_rs422_mode_enabled && g_dev.node_id>=1 && g_dev.node_id<=16 &&
                  (!s_event_led_blink || s_event_led_phase));
}
static void led_blink_timer_cb(TimerHandle_t timer)
{
    (void)timer;
    uint32_t now=(uint32_t)(esp_timer_get_time()/1000);
    if(s_restored_led_deadline_ms &&
       (int32_t)(now-s_restored_led_deadline_ms)>=0) {
        s_restored_led_deadline_ms=0;
        s_event_led_blink=false;
        s_event_led_phase=true;
        xTimerStop(timer,0);
        H500_LOGI(LOG_APP, "Restored event LED blink expired after 5 minutes; event retries retained" );
    }
    if(s_event_led_blink)s_event_led_phase=!s_event_led_phase;
    refresh_status_led();
}
void h500_device_set_rs422_mode(bool enabled)
{
    s_rs422_mode_enabled=enabled;
    refresh_status_led();
}
static volatile bool     g_downstream_hb_recent = false;
static volatile uint32_t s_last_discover_ms = 0;   /* [S05 §4] 最近总线 DISCOVERY 帧时刻(ms) */

/* 防御: sdkconfig 未再生时兜底 (正常由 Kconfig H500_DISCOVERY_QUIET_MS 提供) */
#ifndef CONFIG_H500_DISCOVERY_QUIET_MS
#define CONFIG_H500_DISCOVERY_QUIET_MS 5000
#endif
static volatile bool     g_id_triggered = false;
static uint64_t          g_uid64 = 0;
static volatile bool s_modify_active = false;
static uint32_t s_modify_epoch = 0, s_modify_deadline = 0;
static bool s_modify_reset = false, s_modify_ready = false;
static bool s_modify_isolated = false;
bool h500_device_modify_active(void) { return s_modify_active; }
static volatile bool     g_disc_slot_pending = false;
static uint32_t          g_pending_nonce = 0;


static void load_uid(void)
{
    uint8_t mac[6] = {0};
    esp_err_t r = esp_efuse_mac_get_default(mac);
    if (r != ESP_OK) {
        H500_LOGE(LOG_INIT, "esp_efuse_mac_get_default failed: %s", esp_err_to_name(r));
        g_uid64 = 0;
        return;
    }

    g_uid64 = ((uint64_t)mac[0] << 40) |
              ((uint64_t)mac[1] << 32) |
              ((uint64_t)mac[2] << 24) |
              ((uint64_t)mac[3] << 16) |
              ((uint64_t)mac[4] << 8)  |
              ((uint64_t)mac[5]);
    H500_LOGI(LOG_INIT, "UID = 0x" UID_FMT " (MAC %02x:%02x:%02x:%02x:%02x:%02x)",
              UID_VAL(g_uid64),
              mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
}

uint64_t h500_device_get_uid(void)
{
    return g_uid64;
}

static void nvs_load(void)
{
    g_dev.node_id    = h500_config_get_node_id();
    g_dev.location_id = h500_config_get_location_id();
    g_dev.volume     = h500_config_get_volume();
    g_dev.aec_enabled = h500_config_get_aec();
    g_dev.ai_enabled  = h500_config_get_ai();
    g_dev.call_count = h500_config_get_call_count();
    g_dev.err_count  = h500_config_get_err_count();
    if (g_dev.volume == 0) g_dev.volume = H500_DEFAULT_VOLUME;
}

static void nvs_save(void)
{
    h500_config_set_node_id(g_dev.node_id);
    h500_config_set_location_id(g_dev.location_id);
    h500_config_set_volume(g_dev.volume);
    h500_config_set_aec(g_dev.aec_enabled);
    h500_config_set_ai(g_dev.ai_enabled);
    h500_config_set_call_count(g_dev.call_count);
    h500_config_set_err_count(g_dev.err_count);
}

/* [S05 §4] TERM_EN 应用 + 回读校验 (防"软件标志与硬件脱钩")。
 *   ESP32 输出脚 gpio_get_level 反映实际引脚电平, 可作回读;
 *   回读不符 → LOGE (B1 类笔误的运行时防线)。 */
static void term_apply(bool on)
{
    h500_terminator_set(on);
    bool rd = h500_terminator_get();
    if (rd != on) {
        H500_LOGE(LOG_APP, "TERM_EN readback mismatch (want=%d got=%d)", on, rd);
    }
}

static void term_timer_cb(TimerHandle_t x)
{
    (void)x;
    if (s_modify_active || g_dev.node_id == H500_NODE_ID_INVALID) return;

    if (g_downstream_hb_recent) {
        g_downstream_hb_recent = false;   /* 3s 内见过下游帧 → 维持撤终端 */
        return;
    }

    /* [S05 §4 要素② "downstream discovery timeout"] Commissioning 会话
     *   进行中 (最近见过总线 DISCOVERY 帧) 链尾未定 → 不得合终端。
     *   注: 要素① "highest contiguous commissioned" 的节点侧信息来源
     *   文档未定义, 待客户澄清; 当前以静默启发式近似。 */
    uint32_t now_ms = (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);
    if ((uint32_t)(now_ms - s_last_discover_ms) < CONFIG_H500_DISCOVERY_QUIET_MS) {
        return;
    }

    if (!g_dev.terminator_on) {
        term_apply(true);
        g_dev.terminator_on = true;
        H500_LOGI(LOG_APP, "Terminator ON (last active node id=0x%02x)", g_dev.node_id);
    }
}

static void IRAM_ATTR idin_rising_cb(void *arg)
{
    (void)arg;
    if (g_dev.node_id != H500_NODE_ID_INVALID) return;
    if (g_id_triggered) return;
    g_id_triggered = true;
}

static void btn_cb(bool long_press, bool released, void *arg)
{
    (void)arg;
    if (released) {
        H500_LOGI(LOG_APP, "Button released → EVENT.BUTTON clear");
        h500_device_button_released();
    } else {
        H500_LOGI(LOG_APP, "Button pressed (long=%d) → emergency request", long_press);
        h500_device_request_emergency_call(false);
    }
}

static void id_out_set_pended(void *arg, uint32_t val)
{
    (void)arg;
    (void)val;
    h500_id_out_set(true);

    if (g_dev.state == H500_STATE_ID_READY) {
        g_dev.state = H500_STATE_IDLE;
        H500_LOGI(LOG_APP, "ID propagated → ID_OUT raised, state → IDLE");
    }
}

static void pwr_24v_out_pended(void *arg);

/* ---- [ZERLOSS-0910] 事件队列持久化 + 全局事件序号 (定义见 pend 区之后) ---- */
static void evtq_restore(void);   /* boot 恢复持久化事件队列 */
static void evtq_persist(void);   /* critical 入队/确认后落盘 */
static void evtq_clear_all(void); /* UNASSIGN 清空队列(RAM+持久化) */
static uint16_t s_evt_seq = 0;    /* 全局事件序号: 重启不回卷, 主机按 eid 去重 */
static uint16_t evt_next_id(void) { return ++s_evt_seq; }

esp_err_t h500_device_init(void)
{
    H500_LOGI(LOG_INIT, "MODIFY protocol build=1022-modify-power");
    memset(&g_dev, 0, sizeof(g_dev));
    g_dev.state    = H500_STATE_INIT;
    g_dev.node_id  = H500_NODE_ID_INVALID;

    load_uid();

    nvs_load();

    h500_id_register_rising_cb(idin_rising_cb, NULL);
    h500_button_register(btn_cb, NULL);

    g_term_timer = xTimerCreate("term", pdMS_TO_TICKS(CONFIG_H500_TERMINAL_DETECT_TIMEOUT_MS),
                                pdTRUE, NULL, term_timer_cb);
    xTimerStart(g_term_timer, 0);
    g_led_blink_timer=xTimerCreate("led_blink",pdMS_TO_TICKS(500),pdTRUE,NULL,led_blink_timer_cb);



    if (g_dev.node_id != H500_NODE_ID_INVALID) {
        g_dev.state = H500_STATE_ID_READY;
        h500_app_schedule(pwr_24v_out_pended, (void *)1, 100);
    } else {
        g_dev.state = H500_STATE_ID_WAIT;
    }

    /* [ZERLOSS-0910] 恢复持久化事件队列 (v1.5.4 §7.1 重启恢复):
     * 有未确认 critical 事件时会把状态覆盖为 ECO_PENDING 并点亮 LED */
    evtq_restore();

    h500_led_blink_set(true);
    refresh_status_led();
    H500_LOGI(LOG_INIT, "device_mgr init: id=0x%02x state=%d", g_dev.node_id, g_dev.state);
    return ESP_OK;
}

uint8_t h500_device_get_id(void)            { return g_dev.node_id; }
bool    h500_device_is_id_assigned(void)    {
    return g_dev.node_id >= H500_NODE_ID_MIN && g_dev.node_id <= H500_NODE_ID_MAX;
}
bool    h500_device_is_id_triggered(void)   { return g_id_triggered; }


void h500_device_set_id(uint8_t id)
{
    if (id < H500_NODE_ID_MIN || id > H500_NODE_ID_MAX) {
        H500_LOGW(LOG_APP, "ID_ASSIGN 0x%02x out of range", id);
        return;
    }
    if (g_dev.node_id != H500_NODE_ID_INVALID) {
        H500_LOGW(LOG_APP, "ID already assigned (0x%02x), ignore 0x%02x",
                  g_dev.node_id, id);
        return;
    }
    if (!g_id_triggered) {
        H500_LOGW(LOG_APP, "ID_ASSIGN 0x%02x rejected: no ID_IN trigger yet", id);
        return;
    }
    g_dev.node_id = id;
    g_id_triggered = false;
    if (g_dev.state == H500_STATE_ID_WAIT) {
        g_dev.state = H500_STATE_ID_READY;
    }
    /* Propagate: raise ID_OUT after 100ms (debounce + RS-422 packet time) */
    xTimerPendFunctionCall(id_out_set_pended, NULL, 0, pdMS_TO_TICKS(100));
    nvs_save();
    H500_LOGI(LOG_APP, "ID assigned: 0x%02x (daisy-chain)", id);
    h500_led_set(H500_LED_1, true);refresh_status_led();
}


void h500_device_set_id_forced(uint8_t id)
{
    if (id < H500_NODE_ID_MIN || id > H500_NODE_ID_MAX) {
        H500_LOGW(LOG_APP, "ID_FORCE 0x%02x out of range", id);
        return;
    }
    g_dev.node_id = id;
    g_id_triggered = false;
    if (g_dev.state == H500_STATE_ID_WAIT) {
        g_dev.state = H500_STATE_ID_READY;
    }

    xTimerPendFunctionCall(id_out_set_pended, NULL, 0, pdMS_TO_TICKS(100));
    nvs_save();
    H500_LOGI(LOG_APP, "ID assigned: 0x%02x (forced)", id);
    h500_led_set(H500_LED_1, true);refresh_status_led();
}

void h500_device_on_heartbeat_from_downstream(void)
{
    /* Downstream exists → we're not the tail → remove 120Ω terminator
     * [S05 §4] 判定信号 = 总线上 SRC>本机 的 commissioned 节点帧
     *   (Phase 2 将升级为主机拓扑 bitmap 的 "highest contiguous
     *    commissioned" 精确判定)。 */
    g_downstream_hb_recent = true;
    if (g_dev.terminator_on) {
        term_apply(false);
        g_dev.terminator_on = false;
    }
}

void h500_device_note_discovery(void)
{
    /* [S05 §4] RX 任务在 DST 过滤前调用: 任何 DISCOVERY 帧
     *   (DISCOVER/ANNOUNCE/ASSIGN_ID/UNASSIGN) 都表示 commissioning
     *   会话活动, term_timer 在会话静默 CONFIG_H500_DISCOVERY_QUIET_MS
     *   之前不得合终端。 */
    s_last_discover_ms = (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);
}

bool h500_device_get_terminator_state(void) { return g_dev.terminator_on; }

h500_state_t h500_device_get_state(void)   { return g_dev.state; }

void h500_device_set_state(h500_state_t s)
{
    if (s != g_dev.state) {
        H500_LOGI(LOG_APP, "state %d → %d", g_dev.state, s);
        g_dev.state = s;
        /* [ECO-TMO-0910] 记录 ECO_PENDING 进入时刻 (超时回退用, v1.5.4 S08
         * "每个状态都要有 entry/exit/timeout/fail-safe") */
        if (s == H500_STATE_ECO_PENDING) {
            g_eco_enter_ms = (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);
        }
        /* [ECO-E1-0915] 状态迁移即活动: 迁入 ACTIVE 态时立即退出外设门控 */
        h500_eco_on_state_change();
    }
}

const char* h500_device_state_str(void)
{
    switch (g_dev.state) {
        case H500_STATE_INIT:      return "INIT";
        case H500_STATE_ID_WAIT:   return "ID_WAIT";
        case H500_STATE_ID_READY:  return "ID_READY";
        case H500_STATE_IDLE:      return "IDLE";
        case H500_STATE_ECO_PENDING:  return "ECO_PENDING";
        case H500_STATE_ACTIVE_CALL: return "ACTIVE_CALL";
        case H500_STATE_OTA:       return "OTA";
        case H500_STATE_DIAG:      return "DIAG";
        case H500_STATE_ERROR:     return "ERROR";
        case H500_STATE_FAULT:     return "FAULT";   /* [SUPV-S3-0920] */
    }
    return "?";
}


int h500_device_build_caps_rsp(uint8_t *out, size_t cap,
                               uint8_t status, uint8_t detail)
{
    if (cap < 18) return -1;

    /* PROTO_MAJOR.MINOR = 1.0 (v0.1 阶段) */
    uint8_t proto_major = 1;
    uint8_t proto_minor = 0;

    /* [CAPS-ICD-0910] capability bitmap 按 ICD S04:172 位义 (旧自创位图废除):
     * bit0 BUTTON(紧急按钮) bit1 SCREAM_AI bit2 AUDIO_FDX bit3 OTA
     * bit4 TAMPER(未实装=0) bit5 REMOTE_RESET bit6 LOOPBACK bit7 SERVICE_BAUD */
    uint32_t cap_bitmap = 0;
    cap_bitmap |= (1u << 0);  /* BUTTON: 主紧急按钮 (EVENT.BUTTON) */
#if defined(CONFIG_H500_ENABLE_WAKEWORD) || defined(CONFIG_H500_ENABLE_AI)
    /* bit1 SCREAM_AI=1 [WW-BRIDGE-0922]: AI 触发源在位 (唤醒桥/TFLM 编译期使能),
     * 节点具备尖叫事件上报能力 (EVENT.SCREAM + pre-roll 证据)。 */
    cap_bitmap |= (1u << 1);
#else
    /* bit1 SCREAM_AI=0 [CAPS-HONEST-0920]: 无 AI 触发源时如实清零, 防主机按
     * v1.5.4 ECO 态尖叫承诺误判本节点具备该能力 (台账 [CAPS-HONEST-0920])。 */
#endif
    cap_bitmap |= (1u << 2);  /* AUDIO_FDX: 全双工 IMA 会话 */
    cap_bitmap |= (1u << 3);  /* OTA: 双区签名升级 */
    cap_bitmap |= (1u << 5);  /* REMOTE_RESET: CONTROL.RESET_NODE */
    cap_bitmap |= (1u << 6);  /* LOOPBACK: 环回命令 */
    cap_bitmap |= (1u << 7);  /* SERVICE_BAUD: 115200 切换 */
    /* bit4 TAMPER=0: 防拆输入未实装 */

    uint16_t max_payload = H500_MAX_PAYLOAD;

    uint32_t fw_version = 0;
    const esp_app_desc_t *desc = esp_app_get_description();
    if (desc) {
        size_t i = 0;
        const char *v = desc->version;
        while (i < 4 && v[i] != '\0') {
            ((uint8_t *)&fw_version)[i] = (uint8_t)v[i];
            i++;
        }
    }

    uint16_t hw_rev = 0;
    out[0] = status;
    out[1] = detail;
    out[2] = proto_major;
    out[3] = proto_minor;

    out[4] = (uint8_t)(cap_bitmap & 0xff);
    out[5] = (uint8_t)((cap_bitmap >> 8) & 0xff);
    out[6] = (uint8_t)((cap_bitmap >> 16) & 0xff);
    out[7] = (uint8_t)((cap_bitmap >> 24) & 0xff);

    out[8]  = (uint8_t)(max_payload & 0xff);
    out[9]  = (uint8_t)((max_payload >> 8) & 0xff);

    out[10] = (uint8_t)(fw_version & 0xff);
    out[11] = (uint8_t)((fw_version >> 8) & 0xff);
    out[12] = (uint8_t)((fw_version >> 16) & 0xff);
    out[13] = (uint8_t)((fw_version >> 24) & 0xff);

    out[14] = (uint8_t)(hw_rev & 0xff);
    out[15] = (uint8_t)((hw_rev >> 8) & 0xff);

    out[16] = 0;
    out[17] = 0;

    return 18;
}

void h500_device_get_info(h500_device_info_t *out)
{
    if (!out) return;
    g_dev.err_count = h500_error_count();
    memcpy(out, &g_dev, sizeof(g_dev));
}


static int build_announce_payload(uint8_t *out, size_t cap)
{
    if (cap < 19) return -1;
    if (g_uid64 == 0) {
        H500_LOGE(LOG_APP, "ANNOUNCE aborted: UID not loaded");
        return -1;
    }

    /* off0 uid64 (8B LE) */
    out[0] = (uint8_t)(g_uid64 & 0xFF);
    out[1] = (uint8_t)((g_uid64 >> 8) & 0xFF);
    out[2] = (uint8_t)((g_uid64 >> 16) & 0xFF);
    out[3] = (uint8_t)((g_uid64 >> 24) & 0xFF);
    out[4] = (uint8_t)((g_uid64 >> 32) & 0xFF);
    out[5] = (uint8_t)((g_uid64 >> 40) & 0xFF);
    out[6] = (uint8_t)((g_uid64 >> 48) & 0xFF);
    out[7] = (uint8_t)((g_uid64 >> 56) & 0xFF);


    out[8]  = 0;
    out[9]  = 0;

    uint32_t fw_v = 0;
    const esp_app_desc_t *desc = esp_app_get_description();
    if (desc) {
        const char *v = desc->version;
        for (int i = 0; i < 4 && v[i] != '\0'; i++) {
            ((uint8_t *)&fw_v)[i] = (uint8_t)v[i];
        }
    }
    out[10] = (uint8_t)(fw_v & 0xFF);
    out[11] = (uint8_t)((fw_v >> 8) & 0xFF);
    out[12] = (uint8_t)((fw_v >> 16) & 0xFF);
    out[13] = (uint8_t)((fw_v >> 24) & 0xFF);

    /* [CAPS-ICD-0910] 与 build_caps_rsp 同一套 ICD 位义 (S04:172):
     * bit0 BUTTON / bit1 SCREAM_AI [WW-BRIDGE-0922 触发源在位=1] /
     * bit2 AUDIO_FDX / bit3 OTA / bit4 TAMPER=0 / bit5 REMOTE_RESET /
     * bit6 LOOPBACK / bit7 SERVICE_BAUD */
    uint32_t cap_bm = (1u << 0)  /* BUTTON */
#if defined(CONFIG_H500_ENABLE_WAKEWORD) || defined(CONFIG_H500_ENABLE_AI)
                    | (1u << 1)  /* SCREAM_AI */
#endif
                    | (1u << 2)  /* AUDIO_FDX */
                    | (1u << 3)  /* OTA */
                    | (1u << 5)  /* REMOTE_RESET */
                    | (1u << 6)  /* LOOPBACK */
                    | (1u << 7); /* SERVICE_BAUD */
    out[14] = (uint8_t)(cap_bm & 0xFF);
    out[15] = (uint8_t)((cap_bm >> 8) & 0xFF);
    out[16] = (uint8_t)((cap_bm >> 16) & 0xFF);
    out[17] = (uint8_t)((cap_bm >> 24) & 0xFF);

    uint8_t rr = 0xFF;
    esp_reset_reason_t er = esp_reset_reason();
    switch (er) {
        case ESP_RST_POWERON:        rr = 0; break;
        case ESP_RST_WDT:            rr = 1; break;
        case ESP_RST_SW:             rr = 2; break;
        case ESP_RST_PANIC:          rr = 3; break;
        /* [RST-REASON-0910] S05 v1.4.4: "brownout reset reason을 다음 boot에서
         * report"——掉电/欠压复位单独上报 (枚举值实现自由, 取 4), 不再塌缩 0xFF */
        case ESP_RST_BROWNOUT:       rr = 4; break;
        default:                     rr = 0xFF; break;
    }
    out[18] = rr;
    return 19;
}

static void send_announce_pended(void *arg)
{
    (void)arg;
    if (!g_disc_slot_pending) return;
    g_disc_slot_pending = false;

    if (g_dev.node_id != H500_NODE_ID_INVALID) {
        H500_LOGW(LOG_APP, "ANNOUNCE skipped: node already assigned (0x%02x)",
                  g_dev.node_id);
        return;
    }

    uint8_t payload[19];
    int n = build_announce_payload(payload, sizeof(payload));
    if (n <= 0) return;

    esp_err_t r = h500_rs422_send(H500_ADDR_MAIN, 0,
                                   H500_TYPE_DISCOVERY, H500_SUB_ANNOUNCE,
                                   h500_rs422_allocate_seq(),
                                   payload, (uint16_t)n);
    H500_LOGI(LOG_APP, "ANNOUNCE sent (uid=0x" UID_FMT " r=%s)",
              UID_VAL(g_uid64), esp_err_to_name(r));
}

static void pwr_24v_out_pended(void *arg)
{
    h500_pwr_24v_out(arg != NULL);
}

static void restart_pended(void *arg)
{
    (void)arg;
    H500_LOGI(LOG_APP, "Rebooting now (Discovery transaction complete)");
    esp_restart();
}

/* Nonlinear mixing changes collision groups between MODIFY census rounds.
 * Plain CRC(uid || nonce) modulo 128 keeps colliding UID pairs together. */
static uint16_t modify_discovery_slot(uint64_t uid,uint32_t nonce,uint8_t count) {
    uint32_t hash=(uint32_t)uid ^ (uint32_t)(uid>>32) ^ nonce;
    hash^=hash>>16;hash*=0x7feb352du;hash^=hash>>15;
    hash*=0x846ca68bu;hash^=hash>>16;
    return (uint16_t)(hash%count);
}

void h500_device_handle_discover(const uint8_t *payload, uint16_t len)
{
    if (g_dev.node_id != H500_NODE_ID_INVALID) {
        H500_LOGD(LOG_APP, "DISCOVER ignored: node already assigned (0x%02x)",
                  g_dev.node_id);
        return;
    }
    if (g_uid64 == 0) {
        H500_LOGW(LOG_APP, "DISCOVER ignored: UID not loaded");
        return;
    }

    if (len < 7 || !payload) {
        H500_LOGW(LOG_APP, "DISCOVER bad len=%u (expect >=7)", (unsigned)len);
        return;
    }

    uint8_t slot_count = payload[4];
    if (slot_count == 0) {
        H500_LOGW(LOG_APP, "DISCOVER bad slot_count=0");
        return;
    }

    uint32_t nonce = (uint32_t)payload[0]
                   | ((uint32_t)payload[1] << 8)
                   | ((uint32_t)payload[2] << 16)
                   | ((uint32_t)payload[3] << 24);
    uint16_t slot_us = (uint16_t)payload[5]
                     | ((uint16_t)payload[6] << 8);
    g_pending_nonce = nonce;

    uint8_t buf[12];
    for (int i = 0; i < 8; i++) {
        buf[i] = (uint8_t)((g_uid64 >> (i * 8)) & 0xFF);
    }
    for (int i = 0; i < 4; i++) {
        buf[8 + i] = (uint8_t)((nonce >> (i * 8)) & 0xFF);
    }
    uint16_t crc = h500_crc16_ccitt_false(buf, sizeof(buf));
    /* [SLOT-32-0915b] 回滚 %32 → % slot_count。S04:230 公式确为 %32 (32
     * slot 固定枚举), 但主机 DISCOVER 实发的 slot_count 即"本次枚举窗":
     * 守护 h500_master 自 [ENUM-MULTI-1007] 起发 8 (多板同窗防撞,
     * 见 docs/07 台账), h500_host 单节点台架发 1 (h500_host.c:734) /
     * 旧版 4 —— %32 会让 ANNOUNCE 落到主机监听窗外, 枚举必失败 (0915
     * 上机实测: 上层访问不到节点)。
     * discover 载荷本意就是"宣告本次枚举窗", 节点在窗内散布才是互操作
     * 语义; 与 S04:230 的偏差走 CCB (同 codec_state 四端教训: 单端按
     * ICD 对齐会打断现网, 见 docs/07 0915b 条目)。 */
    uint16_t slot = s_modify_active ? modify_discovery_slot(g_uid64,nonce,slot_count)
                                      : (uint16_t)(crc % slot_count);

    uint32_t delay_ms = (uint32_t)slot * slot_us / 1000 + 1;

    g_disc_slot_pending = true;
    esp_err_t r = h500_app_schedule(send_announce_pended, NULL, delay_ms);
    H500_LOGI(LOG_APP, "DISCOVER slot=%u/%u delay=%lums nonce=0x%08lx (uid=0x" UID_FMT ") r=%s",
              (unsigned)slot, (unsigned)slot_count, (unsigned long)delay_ms,
              (unsigned long)nonce, UID_VAL(g_uid64),
              esp_err_to_name(r));
}


bool h500_device_handle_assign_id(const uint8_t *payload, uint16_t len)
{
    if (!payload || len < 13) {
        H500_LOGW(LOG_APP, "ASSIGN_ID bad len=%u (expect 13)", (unsigned)len);
        return false;
    }

    uint64_t uid = 0;
    for (int i = 0; i < 8; i++) {
        uid |= ((uint64_t)payload[i]) << (i * 8);
    }

    if (uid != g_uid64) {
        /* [ENUM-DIAG-1008] D→W: 多板枚举时非目标板也会收到 ASSIGN_ID(dst=0xFE),
         * 打出 rcv/local 两个 uid = 远程断案关键(收到谁的分配令/是否损坏) */
        H500_LOGW(LOG_APP, "ASSIGN_ID uid mismatch (rcv=0x" UID_FMT " local=0x" UID_FMT ")",
                  UID_VAL(uid), UID_VAL(g_uid64));
        return false;
    }

    uint8_t new_addr = payload[8];
    if (new_addr < H500_NODE_ID_MIN || new_addr > H500_NODE_ID_MAX) {
        H500_LOGW(LOG_APP, "ASSIGN_ID bad addr=0x%02x (range 0x01..0x10)",
                  new_addr);
        return false;
    }

    uint16_t location_id = (uint16_t)payload[9] | ((uint16_t)payload[10] << 8);
    /* [LOC-ID-0915] S04:164: 持久化节点位置 (主机对账/维护定位用),
     * 随 nvs_save() 落盘, 不再丢弃。 */
    g_dev.location_id = location_id;

    uint16_t reply_slot_us = (uint16_t)payload[11] | ((uint16_t)payload[12] << 8);
    (void)reply_slot_us;

    H500_LOGI(LOG_APP, "ASSIGN_ID accepted: uid=0x" UID_FMT " addr=0x%02x loc=%u slot=%uus",
              UID_VAL(uid), new_addr, (unsigned)location_id,
              (unsigned)reply_slot_us);


    g_dev.node_id = new_addr;
    nvs_save();
    h500_led_set(H500_LED_1, true);refresh_status_led();

    h500_app_schedule(restart_pended, NULL, 200);
    return true;
}


bool h500_device_handle_unassign(const uint8_t *payload, uint16_t len)
{
    if (!payload || len < 10) {
        H500_LOGW(LOG_APP, "UNASSIGN bad len=%u (expect 10)", (unsigned)len);
        return false;
    }

    uint64_t uid = 0;
    for (int i = 0; i < 8; i++) {
        uid |= ((uint64_t)payload[2 + i]) << (i * 8);
    }
    if (uid != g_uid64) {
        /* [ENUM-DIAG-1008] D→W: 幽灵板(持旧址)收到发给别人的 UNASSIGN 会在此
         * 明说"不是叫我、我保留原 id"——同址死锁时节点侧唯一可见证据 */
        H500_LOGW(LOG_APP, "UNASSIGN uid mismatch (rcv=0x" UID_FMT " local=0x" UID_FMT ") - not mine, keep node=0x%02x",
                  UID_VAL(uid), UID_VAL(g_uid64), g_dev.node_id);
        return false;
    }

    H500_LOGI(LOG_APP, "UNASSIGN accepted: uid=0x" UID_FMT " (current node=0x%02x)",
              UID_VAL(uid), g_dev.node_id);

    h500_config_set_node_id(H500_NODE_ID_INVALID);
    // Keep old runtime ID until the UNASSIGN ACK is sent, but extinguish
    // the assigned-ID indicator immediately; reboot loads the cleared ID.
    h500_led_set(H500_LED_1, false);refresh_status_led();

    /* [ZERLOSS-0910] 解除分配: 清空事件队列 (RAM+持久化), 避免旧身份事件残留 */
    evtq_clear_all();

    h500_pwr_24v_out(false);
    if (g_dev.terminator_on) {
        term_apply(false);
        g_dev.terminator_on = false;
    }

    h500_app_schedule(restart_pended, NULL, 200);
    return true;
}


static void event_send(uint8_t subtype, const uint8_t *pl, uint8_t len,
                       bool critical);

static volatile uint32_t s_call_busy_until_ms=0;
void h500_device_call_busy_lease(uint16_t lease_ms) {
    uint32_t now=(uint32_t)(esp_timer_get_time()/1000);
    s_call_busy_until_ms=lease_ms?now+lease_ms:0;
}

void h500_device_request_emergency_call(bool from_ai)
{
    H500_LOGI(LOG_APP,"BUTTON request id=0x%02x state=%u ai=%u modify=%u",g_dev.node_id,(unsigned)g_dev.state,(unsigned)from_ai,(unsigned)s_modify_active);
    if (s_modify_active) return;
    uint32_t now=(uint32_t)(esp_timer_get_time()/1000);
    if(s_call_busy_until_ms && (int32_t)(now-s_call_busy_until_ms)<0) {
        H500_LOGI(LOG_APP,"BUTTON ignored: another call/dial is active; no queued request");
        return;
    }
    if(!from_ai && g_dev.node_id!=H500_NODE_ID_INVALID && g_dev.state!=H500_STATE_ACTIVE_CALL)
        h500_audio_button_sound_request();

    if (g_dev.state == H500_STATE_ACTIVE_CALL) {
        H500_LOGW(LOG_APP,
                  "BUTTON during ACTIVE_CALL (glitch?) → incident only, state kept");
    } else {
        g_dev.call_count++;
        nvs_save();
        h500_device_set_state(H500_STATE_ECO_PENDING);
        h500_device_start_led_blink();
    }

    uint8_t btn[10] = {0};
    uint16_t s_event_id = evt_next_id();   /* [ZERLOSS-0910] 全局序号(持久化) */
    btn[0] = (uint8_t)(s_event_id & 0xFF);          /* EVENT_ID16 LE */
    btn[1] = (uint8_t)((s_event_id >> 8) & 0xFF);
    btn[2] = 0x01;                                   /* STATE: 1=assert */
    btn[3] = 0x03;                                   /* SEVERITY: 3=emergency */
    uint32_t now_ms = (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);
    btn[4] = (uint8_t)(now_ms & 0xFF);               /* NODE_TIME_MS32 LE */
    btn[5] = (uint8_t)((now_ms >> 8) & 0xFF);
    btn[6] = (uint8_t)((now_ms >> 16) & 0xFF);
    btn[7] = (uint8_t)((now_ms >> 24) & 0xFF);
    btn[8] = from_ai ? 0xFF : 0x00;                  /* BUTTON_ID: 0=primary, 0xFF=AI */
    btn[9] = 0x01;                                   /* PRESSED: 1=pressed */
    /* [PREROLL-T0-0911] AAI-006 §10 T0: 触发即冻结 3s 证据环 (150 帧描述符)。
     *   P 会话绑定中 → 复用现快照 (新触发不破坏在使用快照);
     *   否则新鲜冻结 (顺序事件各自独立证据)。
     *   PSRAM 降级返回 false → 事件照发 (audio_evidence=unavailable 语义);
     *   后续主机 AUDIO.OPEN PRE_ROLL_MS=3000 (会话 P) 由此快照供 48 帧优先片。
     *   按钮事件自身直接开会话 L (D11: Button immediate) — 冻结纯为证据留证。 */
    (void)h500_preroll_ring_snapshot(s_event_id);
    event_send(H500_SUB_EVENT_BUTTON, btn, sizeof(btn), true);  /* critical: 等 CONFIRM */
    H500_LOGI(LOG_APP, "EVENT.BUTTON sent (event_id=%u node=0x%02x button=%s)",
              s_event_id, g_dev.node_id, from_ai ? "AI" : "BTN");
}

void h500_device_button_released(void)
{
    if (s_modify_active) return;

    uint8_t btn[10] = {0};
    uint16_t s_release_event_id = evt_next_id();   /* [ZERLOSS-0910] 全局序号(持久化) */
    btn[0] = (uint8_t)(s_release_event_id & 0xFF);   /* EVENT_ID16 LE */
    btn[1] = (uint8_t)((s_release_event_id >> 8) & 0xFF);
    btn[2] = 0x00;                                    /* STATE: 0=clear (释放) */
    btn[3] = 0x03;                                    /* SEVERITY: 3=emergency */
    uint32_t now_ms = (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);
    btn[4] = (uint8_t)(now_ms & 0xFF);                /* NODE_TIME_MS32 LE */
    btn[5] = (uint8_t)((now_ms >> 8) & 0xFF);
    btn[6] = (uint8_t)((now_ms >> 16) & 0xFF);
    btn[7] = (uint8_t)((now_ms >> 24) & 0xFF);
    btn[8] = 0x00;                                    /* BUTTON_ID: 0=primary */
    btn[9] = 0x00;                                    /* PRESSED: 0=released */
    /* STATE=0(clear) 非紧急: fire-and-forget, 不进 pending 表 */
    event_send(H500_SUB_EVENT_BUTTON, btn, sizeof(btn), false);
    H500_LOGI(LOG_APP, "EVENT.BUTTON clear sent (event_id=%u node=0x%02x button=BTN released)",
              s_release_event_id, g_dev.node_id);
}


static int build_event_common(uint8_t *buf)
{
    uint16_t s_event_id = evt_next_id();   /* [ZERLOSS-0910] 全局序号(持久化) */
    buf[0] = (uint8_t)(s_event_id & 0xFF);
    buf[1] = (uint8_t)((s_event_id >> 8) & 0xFF);
    buf[2] = 0x01;  /* STATE: 1=assert */
    buf[3] = 0x03;  /* SEVERITY: 3=emergency */
    uint32_t now_ms = (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);
    buf[4] = (uint8_t)(now_ms & 0xFF);
    buf[5] = (uint8_t)((now_ms >> 8) & 0xFF);
    buf[6] = (uint8_t)((now_ms >> 16) & 0xFF);
    buf[7] = (uint8_t)((now_ms >> 24) & 0xFF);
    return (int)s_event_id;
}


#define H500_EVT_PEND_MAX      16   /* [ZERLOSS-0910] pending 槽位 8→16, 降低满表概率 */
#define H500_EVT_RETRY_MAX     20   /* critical 快速重试上限（slot 模式 20×80ms≈1.6s）;
                                       * [ZERLOSS-0910] 耗尽后不再丢弃, 转降频挂起重试 */
#define H500_EVT_SUSPEND_RETRY_MS 5000 /* [ZERLOSS-0910] 重试耗尽后的降频重试间隔(防总线洪流) */
#define H500_EVT_SUSPEND_MAX   12   /* [EVT-BOUND-0924] 挂起段次数上限 (12×5s≈60s/轮):
                                       * 快速+挂起双段耗尽转 dormant——停发但保留
                                       * pending+持久化, 待 CONFIRM/链路恢复/boot 重挂;
                                       * 对齐 v1.4.4 S04 PROHIBITED "unbounded retry"
                                       * (at-least-once 由持久挂起+重挂保障, CCB DEV-005) */
#define H500_EVT_SCAN_MS       40   /* fallback 扫描周期（重试粒度一半） */
#define H500_EVT_FB_RETRY_MS   80   /* fallback 模式重发间隔（§12.1） */
#define H500_EVT_SWEEP_LOST_MS 1000 /* sweep 失联判定 → 降级直发 */
#define H500_EVT_MAX_PAYLOAD   13   /* 最大事件 payload（POWER/SCREAM 13B） */
#define H500_EVT_FRAME_WIRE_US 1100 /* 25B COBS 帧 @230400 ≈1.09ms wire */

typedef struct {
    bool       used;
    bool       critical;                      /* true: 发后保留等 CONFIRM */
    uint16_t   event_id;
    uint8_t    subtype;                       /* H500_SUB_EVENT_* */
    uint8_t    payload[H500_EVT_MAX_PAYLOAD];
    uint8_t    len;
    uint32_t   last_send_ms;
    uint8_t    retries;                      /* 快速段尝试计数 (≤RETRY_MAX; NVS 恢复保留) */
    uint8_t    rounds;                       /* [EVT-BOUND-0924] 挂起段计数 (≤SUSPEND_MAX;
                                               * 不持久化: boot 恢复=重挂, 归零开新挂起期) */
} pend_evt_t;

static pend_evt_t    s_pend[H500_EVT_PEND_MAX];
static TimerHandle_t s_pend_timer = NULL;       /* fallback 扫描（周期） */
static esp_timer_handle_t s_slot_timer = NULL;  /* slot 触发（one-shot µs） */
static portMUX_TYPE  s_pend_lock = portMUX_INITIALIZER_UNLOCKED;
static int64_t       s_last_grant_us = 0;       /* 最近 grant_event 到达时刻 */
static int64_t       s_slot_deadline_us = 0;    /* 当前 slot 截止（esp_timer arg 不可变, 用共享变量） */
static uint32_t      s_evt_overflow = 0;        /* [ZERLOSS-0910] 队列溢出(拒绝)计数 */
static uint32_t      s_evt_dormant  = 0;        /* [EVT-BOUND-0924] 转 dormant 事件累计(诊断) */


/* [EVT-BOUND-0924] 到期判定单点 (pop 选择与 timer 扫描共用, 延续
 * [EVT-THROTTLE-0920] 同口径原则)。三段语义:
 *   快速段  retries<RETRY_MAX                     → 每 FB_RETRY_MS 重试
 *   挂起段  retries≥RETRY_MAX 且 rounds<SUSPEND_MAX → 每 SUSPEND_RETRY_MS 重试
 *   dormant 两段均耗尽                             → 永不到期 (保留 pending+持久化,
 *          等 CONFIRM/链路恢复/boot 重挂, CCB DEV-005) */
static bool pend_due(const pend_evt_t *e, uint32_t now_ms)
{
    if (e->critical && e->retries >= H500_EVT_RETRY_MAX &&
        e->rounds >= H500_EVT_SUSPEND_MAX) {
        return false;   /* dormant: 不再上总线 */
    }
    uint32_t iv = (e->critical && e->retries >= H500_EVT_RETRY_MAX)
                      ? H500_EVT_SUSPEND_RETRY_MS
                      : H500_EVT_FB_RETRY_MS;
    return (now_ms - e->last_send_ms) >= iv;
}

/* [EVT-BOUND-0924] 链路恢复重挂: 失联后首个 GRANT 到达时调用, 挂起段/dormant
 * 事件 rounds 归零 → 获得全新挂起期 (12×5s)。须任务上下文 (grant fast path)。 */
static int pend_rearm_suspend(void)
{
    int n = 0;
    portENTER_CRITICAL(&s_pend_lock);
    for (int i = 0; i < H500_EVT_PEND_MAX; i++) {
        if (s_pend[i].used && s_pend[i].critical && s_pend[i].rounds > 0) {
            s_pend[i].rounds = 0;
            n++;
        }
    }
    portEXIT_CRITICAL(&s_pend_lock);
    return n;
}

static void pend_pop_and_send(void)
{
    pend_evt_t e;
    int pick = -1;
    uint32_t now_ms = (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);
    bool became_dormant = false;

    portENTER_CRITICAL(&s_pend_lock);
    for (int i = 0; i < H500_EVT_PEND_MAX; i++) {
        if (!s_pend[i].used) continue;
        /* [EVT-THROTTLE-0920] 到期判定与 pend_timer_cb 同口径 (已收敛为 pend_due
         * 单点: 历史"只挑最高 retries 不看到期"曾致 40ms 刷屏 + u8 回绕 + 饿死
         * 三症同根); [EVT-BOUND-0924] dormant 事件不参选。 */
        if (!pend_due(&s_pend[i], now_ms)) continue;  /* dormant/未到期: 不参选 */
        if (pick < 0) { pick = i; continue; }
        if (s_pend[i].critical != s_pend[pick].critical) {
            if (s_pend[i].critical) pick = i;         /* critical 优先 */
        } else if (s_pend[i].retries != s_pend[pick].retries) {
            if (s_pend[i].retries > s_pend[pick].retries) pick = i;
        } else if (s_pend[i].event_id < s_pend[pick].event_id) {
            pick = i;
        }
    }
    if (pick >= 0) {
        e = s_pend[pick];
        s_pend[pick].last_send_ms = now_ms;
        if (e.retries < H500_EVT_RETRY_MAX) {
            s_pend[pick].retries++;                  /* 快速段计次 (封顶后不再递增, 防 u8 回绕) */
        } else {
            s_pend[pick].rounds++;                   /* 挂起段计次 */
        }
        became_dormant = (e.critical && e.retries >= H500_EVT_RETRY_MAX &&
                          s_pend[pick].rounds >= H500_EVT_SUSPEND_MAX);
        if (!e.critical) s_pend[pick].used = false;  /* 一次性 */
    }
    portEXIT_CRITICAL(&s_pend_lock);

    if (pick < 0) return;  /* 表空: 本 slot 静默 (§8.4 silence) */

    /* [EVT-PRIORITY-0910] S04 FLAGS b3 PRIORITY = 安全事件/紧急控制:
     * critical 事件 (BUTTON/SCREAM/LINK_FAULT/POWER) 置 PRIORITY 位 */
    h500_rs422_send(H500_ADDR_MAIN, e.critical ? H500_FLAG_PRIORITY : 0,
                    H500_TYPE_EVENT, e.subtype,
                    h500_rs422_allocate_seq(), e.payload, e.len);
    if (e.retries > 0) {
        if (e.retries < H500_EVT_RETRY_MAX) {
            H500_LOGI(LOG_APP, "EVENT retry eid=%u sub=0x%02x n=%u/%u",
                      e.event_id, e.subtype, e.retries + 1, H500_EVT_RETRY_MAX);
        } else {
            H500_LOGI(LOG_APP, "EVENT retry eid=%u sub=0x%02x suspend n=%u/%u",
                      e.event_id, e.subtype, e.rounds + 1, H500_EVT_SUSPEND_MAX);
        }
    }
    if (became_dormant) {
        s_evt_dormant++;
        H500_LOGW(LOG_APP, "EVENT eid=%u DORMANT (retries %u+%u exhausted: kept "
                  "pending+persisted; re-arm on CONFIRM / link recovery / boot)",
                  e.event_id, H500_EVT_RETRY_MAX, H500_EVT_SUSPEND_MAX);
    }
}


static TaskHandle_t s_evt_tx_th = NULL;

static void evt_tx_task(void *arg)
{
    (void)arg;
    while (1) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        pend_pop_and_send();
    }
}

static void evt_tx_kick(void)
{
    if (s_evt_tx_th) xTaskNotifyGive(s_evt_tx_th);
}


static void slot_timer_cb(void *arg)
{
    (void)arg;
    portENTER_CRITICAL(&s_pend_lock);
    int64_t deadline = s_slot_deadline_us;
    portEXIT_CRITICAL(&s_pend_lock);
    if (esp_timer_get_time() >= deadline) return;  /* 已过期: 静默 */
    evt_tx_kick();
}


static void pend_timer_cb(TimerHandle_t t)
{
    (void)t;
    uint32_t now_ms = (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);
    portENTER_CRITICAL(&s_pend_lock);
    int64_t last_grant = s_last_grant_us;   /* int64: 32 位平台需防撕裂 */
    portEXIT_CRITICAL(&s_pend_lock);
    bool sweep_ok = last_grant != 0
        && (esp_timer_get_time() - last_grant)
               < (int64_t)H500_EVT_SWEEP_LOST_MS * 1000;

    bool empty = true;
    bool due  = false;

    portENTER_CRITICAL(&s_pend_lock);
    for (int i = 0; i < H500_EVT_PEND_MAX; i++) {
        if (!s_pend[i].used) continue;
        empty = false;
        /* [ZERLOSS-0910] 重试耗尽不再丢弃: 转降频挂起重试 (§3 Zero-loss);
         * [EVT-BOUND-0924] 挂起期封顶, 两段耗尽转 dormant (口径见 pend_due) */
        if (pend_due(&s_pend[i], now_ms)) { due = true; break; }
    }
    portEXIT_CRITICAL(&s_pend_lock);

    /* 表空 → 停扫描定时器（下次有事件再启动, 空闲零开销） */
    if (empty) { xTimerStop(s_pend_timer, 0); return; }

    /* sweep 正常 → 发送权交给 slot_timer (master 节奏, 耗尽事件随每次 grant 重发) */
    if (sweep_ok) return;

    /* sweep 失联 → fallback 直发; 仅当有到期的挂起事件才 kick
     * (耗尽项按 H500_EVT_SUSPEND_RETRY_MS 节流, 防主机长期离线时总线洪流)
     * [EVT-TX-TASK] 仅 kick 专职任务, 不在 Tmr Svc 上下文发送 */
    if (due) {
        evt_tx_kick();
    }
}

/* ============================================================
 *  [ZERLOSS-0910] 事件队列 NVS 双区持久化
 *  (v1.5.4 §3 "Zero-loss Pending Queue" + §7.1 重启恢复)
 *
 *  blob 显式 LE 序列化 (禁止 struct 直接落盘):
 *    off0  magic16 = 0xE571      off2  ver8   = 1
 *    off3  count8 (0..PEND_MAX)  off4  seq16  (事件序号检查点)
 *    off6  gen32  (双区轮换代数)
 *    off10 rec[count] × 21B:
 *            +0 eid16  +2 sub8   +3 flags8(bit0=critical)
 *            +4 len8   +5 retries8  +6 rsv[2]  +8 payload[13]
 *    tail  crc32 u32 (覆盖 tail 之前全部字节, CRC-32/IEEE 反射)
 *
 *  双区轮换: 每次写换区 (evtq_a/evtq_b), gen 单调递增;
 *  读取取 CRC 有效且 gen 最大者。写时机: critical 事件入队 /
 *  CONFIRM 出队 / 队列清空 (均在锁外 task 上下文, 避开按键快路径
 *  的发送——发送本身由 evt_tx_task/grant 异步执行)。
 * ============================================================ */
#define EVTQ_MAGIC_LO   0x71u
#define EVTQ_MAGIC_HI   0xE5u
#define EVTQ_VER        1u
#define EVTQ_HDR_LEN    10u
#define EVTQ_REC_LEN    21u
#define EVTQ_BLOB_LEN   (EVTQ_HDR_LEN + H500_EVT_PEND_MAX * EVTQ_REC_LEN + 4u)

static uint8_t  s_evtq_zone = 0;     /* 当前有效区: 0=evtq_a, 1=evtq_b */
static uint32_t s_evtq_gen  = 0;     /* 双区轮换代数 (单调递增) */

static uint32_t evtq_crc32(const uint8_t *p, size_t n)
{
    uint32_t crc = 0xFFFFFFFFu;
    for (size_t i = 0; i < n; i++) {
        crc ^= p[i];
        for (int j = 0; j < 8; j++)
            crc = (crc >> 1) ^ (0xEDB88320u & (0u - (crc & 1u)));
    }
    return crc ^ 0xFFFFFFFFu;
}

/* 打包当前 pending 表 → blob (out 由调用方提供); 返回实际长度 */
static size_t evtq_pack(uint8_t out[EVTQ_BLOB_LEN], uint32_t gen)
{
    memset(out, 0, EVTQ_BLOB_LEN);
    int count = 0;

    portENTER_CRITICAL(&s_pend_lock);
    out[0] = EVTQ_MAGIC_LO;
    out[1] = EVTQ_MAGIC_HI;
    out[2] = (uint8_t)EVTQ_VER;
    out[4] = (uint8_t)(s_evt_seq & 0xFF);
    out[5] = (uint8_t)(s_evt_seq >> 8);
    for (int i = 0; i < H500_EVT_PEND_MAX && count < H500_EVT_PEND_MAX; i++) {
        if (!s_pend[i].used) continue;
        uint8_t *r = &out[EVTQ_HDR_LEN + (size_t)count * EVTQ_REC_LEN];
        r[0] = (uint8_t)(s_pend[i].event_id & 0xFF);
        r[1] = (uint8_t)(s_pend[i].event_id >> 8);
        r[2] = s_pend[i].subtype;
        r[3] = s_pend[i].critical ? 0x01 : 0x00;
        r[4] = s_pend[i].len;
        r[5] = s_pend[i].retries;
        memcpy(&r[8], s_pend[i].payload, H500_EVT_MAX_PAYLOAD);
        count++;
    }
    out[3] = (uint8_t)count;
    portEXIT_CRITICAL(&s_pend_lock);

    out[6] = (uint8_t)(gen & 0xFF);
    out[7] = (uint8_t)((gen >> 8) & 0xFF);
    out[8] = (uint8_t)((gen >> 16) & 0xFF);
    out[9] = (uint8_t)((gen >> 24) & 0xFF);

    size_t body = EVTQ_HDR_LEN + (size_t)count * EVTQ_REC_LEN;
    uint32_t crc = evtq_crc32(out, body);
    out[body]     = (uint8_t)(crc & 0xFF);
    out[body + 1] = (uint8_t)((crc >> 8) & 0xFF);
    out[body + 2] = (uint8_t)((crc >> 16) & 0xFF);
    out[body + 3] = (uint8_t)((crc >> 24) & 0xFF);
    return body + 4;
}

/* 当前队列落盘 (双区轮换, task 上下文调用, 不可在临界区/ISR 内) */
static void evtq_persist(void)
{
    uint8_t blob[EVTQ_BLOB_LEN];
    uint32_t gen = s_evtq_gen + 1;
    size_t n = evtq_pack(blob, gen);

    s_evtq_zone ^= 1;   /* 轮换: 写非活动区, 活动区始终保留上一份好数据 */
    const char *key = s_evtq_zone ? H500_NVS_KEY_EVTQ_B : H500_NVS_KEY_EVTQ_A;
    esp_err_t r = h500_config_set_blob(key, blob, n);
    if (r == ESP_OK) {
        s_evtq_gen = gen;
    } else {
        s_evtq_zone ^= 1;   /* 写失败回滚区指针 */
        H500_LOGE(LOG_APP, "evtq persist failed: %s", esp_err_to_name(r));
    }
}

/* 清空队列 (RAM + 持久化): UNASSIGN 换身份时调用 */
static void evtq_clear_all(void)
{
    portENTER_CRITICAL(&s_pend_lock);
    memset(s_pend, 0, sizeof(s_pend));
    portEXIT_CRITICAL(&s_pend_lock);
    evtq_persist();     /* 空队列落盘 (gen++, 旧区自动作废) */
}

/* 扫描定时器/slot 定时器/evt_tx 任务延迟创建 (event_send 与 boot 恢复共用) */
static void evt_pend_timers_ensure(void)
{
    if (!s_pend_timer) {
        s_pend_timer = xTimerCreate("evt_pend",
                                    pdMS_TO_TICKS(H500_EVT_SCAN_MS),
                                    pdTRUE, NULL, pend_timer_cb);
    }
    if (!s_slot_timer) {
        const esp_timer_create_args_t a = {
            .callback = slot_timer_cb,
            .name = "evt_slot",
            .arg = NULL,
        };
        esp_timer_create(&a, &s_slot_timer);
    }
    if (!s_evt_tx_th) {
        if (xTaskCreatePinnedToCore(evt_tx_task, "evt_tx", 4096, NULL,
                                    H500_TASK_PRIO_EVT_TX, &s_evt_tx_th, 0)
                != pdPASS) {
            H500_LOGE(LOG_APP, "evt_tx task create failed, events will not send");
        }
    }
}

/* boot 恢复: 取双区中 CRC 有效且 gen 最大的一份, 灌回 pending 表 */
static void evtq_restore(void)
{
    static uint8_t scan[EVTQ_BLOB_LEN];   /* 静态缓冲: 省主任务栈 */
    static uint8_t best[EVTQ_BLOB_LEN];
    int best_zone = -1;
    uint32_t best_gen = 0;

    for (int z = 0; z < 2; z++) {
        size_t len = sizeof(scan);
        const char *key = z ? H500_NVS_KEY_EVTQ_B : H500_NVS_KEY_EVTQ_A;
        if (h500_config_get_blob(key, scan, &len) != ESP_OK) continue;
        if (len < EVTQ_HDR_LEN + 4) continue;
        if (scan[0] != EVTQ_MAGIC_LO || scan[1] != EVTQ_MAGIC_HI) continue;
        if (scan[2] != (uint8_t)EVTQ_VER) continue;
        uint8_t count = scan[3];
        if (count > H500_EVT_PEND_MAX) continue;
        size_t body = EVTQ_HDR_LEN + (size_t)count * EVTQ_REC_LEN;
        if (len != body + 4) continue;
        uint32_t crc = (uint32_t)scan[body]
                     | ((uint32_t)scan[body + 1] << 8)
                     | ((uint32_t)scan[body + 2] << 16)
                     | ((uint32_t)scan[body + 3] << 24);
        if (evtq_crc32(scan, body) != crc) {
            H500_LOGW(LOG_APP, "evtq zone %c crc bad (skip)", 'A' + z);
            continue;
        }
        uint32_t gen = (uint32_t)scan[6]
                     | ((uint32_t)scan[7] << 8)
                     | ((uint32_t)scan[8] << 16)
                     | ((uint32_t)scan[9] << 24);
        if (best_zone < 0 || gen >= best_gen) {
            best_zone = z; best_gen = gen;
            memcpy(best, scan, len);
        }
    }

    if (best_zone < 0) {
        H500_LOGI(LOG_APP, "evtq: no persisted queue (fresh start)");
        return;
    }

    uint8_t count = best[3];
    uint16_t seq  = (uint16_t)(best[4] | ((uint16_t)best[5] << 8));
    bool has_critical = false;

    portENTER_CRITICAL(&s_pend_lock);
    s_evt_seq = seq;                  /* 序号续接, 重启不回卷 (主机去重依据) */
    memset(s_pend, 0, sizeof(s_pend));
    for (int k = 0; k < count; k++) {
        const uint8_t *r = &best[EVTQ_HDR_LEN + (size_t)k * EVTQ_REC_LEN];
        pend_evt_t *e = &s_pend[k];
        e->used      = true;
        e->critical  = (r[3] & 0x01) != 0;
        e->event_id  = (uint16_t)(r[0] | ((uint16_t)r[1] << 8));
        e->subtype   = r[2];
        e->len       = r[4] > H500_EVT_MAX_PAYLOAD ? H500_EVT_MAX_PAYLOAD : r[4];
        e->retries   = r[5];          /* 快速段计数保留: 已入挂起段者恢复后按 5s 续发 */
        e->rounds    = 0;             /* [EVT-BOUND-0924] boot=重挂: 归零开全新挂起期 */
        e->last_send_ms = 0;          /* 重启后按现有节奏立即重发 (at-least-once) */
        memcpy(e->payload, &r[8], e->len);
        if (e->critical) has_critical = true;
    }
    portEXIT_CRITICAL(&s_pend_lock);

    s_evtq_zone = (uint8_t)best_zone;
    s_evtq_gen  = best_gen;

    H500_LOGW(LOG_APP, "evtq restored: %u event(s) gen=%lu zone=%c seq=%u",
              (unsigned)count, (unsigned long)best_gen, 'A' + best_zone,
              (unsigned)seq);

    /* Restore pending events and their original blinking; mode/ID eligibility still applies. */
    if (has_critical && g_dev.node_id != H500_NODE_ID_INVALID
        && (g_dev.state == H500_STATE_IDLE
            || g_dev.state == H500_STATE_ID_READY)) {
        h500_device_set_state(H500_STATE_ECO_PENDING);
        h500_device_start_led_blink();
        s_restored_led_deadline_ms=(uint32_t)(esp_timer_get_time()/1000)+300000u;
        H500_LOGW(LOG_APP, "unconfirmed critical event → ECO_PENDING + LED blink (5 minutes)");
    }

    evt_pend_timers_ensure();
    if (s_pend_timer) xTimerStart(s_pend_timer, 0);   /* 无新事件也要跑重试 */
}

static void event_send(uint8_t subtype, const uint8_t *pl, uint8_t len,
                       bool critical)
{
    if (s_modify_active) return;
    uint16_t eid = (uint16_t)(pl[0] | ((uint16_t)pl[1] << 8));
    bool overflow = false;
    bool preempt = false;
    uint16_t victim_eid = 0;
    int slot = -1;

    portENTER_CRITICAL(&s_pend_lock);
    /* 1) 已有同 eid 槽位 → 刷新（幂等） */
    for (int i = 0; i < H500_EVT_PEND_MAX; i++) {
        if (s_pend[i].used && s_pend[i].event_id == eid) { slot = i; break; }
    }
    /* 2) 空槽 */
    if (slot < 0) {
        for (int i = 0; i < H500_EVT_PEND_MAX; i++) {
            if (!s_pend[i].used) { slot = i; break; }
        }
    }
    /* 3) [ZERLOSS-0910] 满: 顶掉普通事件槽腾位 (普通事件=低 severity 状态清零类,
     *    丢失可接受); [EVT-EVICT-0924] 按 v1.4.4 S05 队列策略
     *    "oldest normal drop; emergency keep" 选**最老**普通事件
     *    (eid 全局单调递增 → 最小 eid 即最老), 入队类别不限;
     *    禁止驱逐 critical (§3 零丢失) → 全 critical 满则告警拒绝 (CCB DEV-006)。 */
    if (slot < 0) {
        int victim = -1;
        for (int i = 0; i < H500_EVT_PEND_MAX; i++) {
            if (s_pend[i].used && !s_pend[i].critical &&
                (victim < 0 || s_pend[i].event_id < s_pend[victim].event_id)) {
                victim = i;
            }
        }
        if (victim >= 0) {
            slot = victim;
            preempt = true;
            victim_eid = s_pend[victim].event_id;
        }
    }
    if (slot < 0) {
        s_evt_overflow++;
        overflow = true;
    }

    if (!overflow) {
        s_pend[slot].used        = true;
        s_pend[slot].critical    = critical;
        s_pend[slot].event_id    = eid;
        s_pend[slot].subtype     = subtype;
        s_pend[slot].len         = len > H500_EVT_MAX_PAYLOAD ? H500_EVT_MAX_PAYLOAD : len;
        memcpy(s_pend[slot].payload, pl, s_pend[slot].len);
        s_pend[slot].last_send_ms = 0;   /* 尚未发送过 */
        s_pend[slot].retries     = 0;
        s_pend[slot].rounds      = 0;    /* [EVT-BOUND-0924] 新入队从快速段起步 */
    }
    portEXIT_CRITICAL(&s_pend_lock);

    if (overflow) {
        /* [ZERLOSS-0910] 不再静默覆盖: 告警 + 溢出计数 (可经 STATUS 上报诊断) */
        H500_LOGE(LOG_APP, "EVENT queue FULL (ovf=%lu): eid=%u sub=0x%02x REJECTED",
                  (unsigned long)s_evt_overflow, eid, subtype);
        return;
    }
    if (preempt) {
        H500_LOGW(LOG_APP, "EVENT slot evict oldest-normal: eid=%u → new eid=%u sub=0x%02x",
                  victim_eid, eid, subtype);
    }

    evt_pend_timers_ensure();
    if (s_pend_timer) xTimerStart(s_pend_timer, 0);

    /* [ZERLOSS-0910] critical 入队即落盘 (锁外 task 上下文; 发送本身异步) */
    if (critical) evtq_persist();
}

void h500_device_event_grant(uint16_t node_bitmap, uint8_t slot_count,
                             uint16_t slot_us, uint16_t base_offset_us)
{
    int64_t now_us = esp_timer_get_time();
    int64_t prev_grant_us;
    portENTER_CRITICAL(&s_pend_lock);
    prev_grant_us = s_last_grant_us;
    s_last_grant_us = now_us;   /* sweep 心跳（RX 任务写 / timer task 读） */
    portEXIT_CRITICAL(&s_pend_lock);

    /* [EVT-BOUND-0924] 链路恢复 (失联 ≥ SWEEP_LOST_MS 后首帧 grant):
     * dormant/挂起段事件重挂 → 全新挂起期; CONFIRM 随恢复应快速清栈 */
    if (prev_grant_us != 0 &&
        (now_us - prev_grant_us) >= (int64_t)H500_EVT_SWEEP_LOST_MS * 1000) {
        int n = pend_rearm_suspend();
        if (n > 0) {
            H500_LOGW(LOG_APP, "sweep recovered (gap %lld ms) → re-armed %d pended event(s)",
                      (long long)((now_us - prev_grant_us) / 1000), n);
        }
    }

    uint8_t my_id = h500_device_get_id();
    if (my_id < H500_NODE_ID_MIN || my_id > 16) return;
    if (slot_count == 0 || slot_us == 0) return;
    if (!((node_bitmap >> (my_id - 1)) & 1u)) return;  /* 未分到 slot */


    uint16_t lower = node_bitmap & (uint16_t)((1u << (my_id - 1)) - 1u);
    uint8_t idx = 0;
    for (uint8_t b = 0; b < 16; b++)
        if ((lower >> b) & 1u) idx++;
    if (idx >= slot_count) return;  /* bitmap 置位数 > slot_count: 越界丢弃 */

    portENTER_CRITICAL(&s_pend_lock);
    bool empty = true;
    for (int i = 0; i < H500_EVT_PEND_MAX; i++)
        if (s_pend[i].used) { empty = false; break; }
    portEXIT_CRITICAL(&s_pend_lock);
    if (empty || !s_slot_timer) return;

    /* delay = base_offset + idx×slot_us; deadline = 本 slot 尾 − wire 时间 */
    int64_t delay_us = (int64_t)base_offset_us + (int64_t)idx * slot_us;
    int64_t deadline = now_us + delay_us + (int64_t)slot_us
                       - H500_EVT_FRAME_WIRE_US;
    if (delay_us < 0 || deadline <= now_us) return;

    portENTER_CRITICAL(&s_pend_lock);
    s_slot_deadline_us = deadline;
    portEXIT_CRITICAL(&s_pend_lock);
    esp_timer_stop(s_slot_timer);      /* 覆盖式: 旧 pending one-shot 作废 */
    esp_timer_start_once(s_slot_timer, (uint64_t)delay_us);
}

void h500_device_event_confirm(uint16_t event_id)
{
    bool was_critical = false;
    portENTER_CRITICAL(&s_pend_lock);
    for (int i = 0; i < H500_EVT_PEND_MAX; i++) {
        if (s_pend[i].used && s_pend[i].event_id == event_id) {
            uint8_t n = s_pend[i].retries;
            was_critical = s_pend[i].critical;
            s_pend[i].used = false;
            portEXIT_CRITICAL(&s_pend_lock);
            H500_LOGI(LOG_APP, "EVENT eid=%u confirmed after %u retries",
                      event_id, n);
            /* [ZERLOSS-0910] critical 出队即落盘 (锁外 task 上下文) */
            if (was_critical) evtq_persist();
            return;
        }
    }
    portEXIT_CRITICAL(&s_pend_lock);
}

/* [ZERLOSS-0910] 事件队列溢出计数 (表满拒绝事件累计, 供诊断/STATUS 上报) */
uint32_t h500_device_evt_overflow_count(void)
{
    return s_evt_overflow;
}

/* [EVT-BOUND-0924] 快速+挂起重试均耗尽转 dormant (停发保留 pending) 事件累计 */
uint32_t h500_device_evt_dormant_count(void)
{
    return s_evt_dormant;
}

/* [ECO-TMO-0910] 1s 周期调用 (h500_app 主循环): ECO_PENDING 超时回退。
 * 主机在窗内未发起 AUDIO.OPEN (离线/队列满/拒绝) → 状态回 IDLE。
 * Pending timeout retains event blinking; mode/ID eligibility still applies;
 * AUDIO.OPEN 到达时 h500_app 直接置 ACTIVE_CALL, 不受本回退影响。 */
void h500_device_periodic_1s(void)
{
    refresh_status_led(); // Includes MODIFY reset/assignment and invalid/FE IDs.
    if(s_modify_active) {
        uint32_t now=(uint32_t)(esp_timer_get_time()/1000);
        if((int32_t)(now-s_modify_deadline)<0) return;
        s_modify_active=false;
        if(!s_modify_reset) g_dev.node_id=h500_config_get_node_id();
        g_dev.state=g_dev.node_id==H500_NODE_ID_INVALID ? H500_STATE_ID_WAIT : H500_STATE_IDLE;
        H500_LOGW(LOG_APP,"MODIFY lease expired, power retained id=%u",g_dev.node_id);
    }
    if (g_dev.state != H500_STATE_ECO_PENDING) return;
    uint32_t now = (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);
    if (g_eco_enter_ms != 0 && now - g_eco_enter_ms < H500_ECO_PENDING_TIMEOUT_MS) {
        return;
    }
    H500_LOGW(LOG_APP, "ECO_PENDING timeout (%ums, no AUDIO.OPEN) -> IDLE "
              "(pending events keep retrying)",
              (unsigned)(now - g_eco_enter_ms));
    g_dev.state = H500_STATE_IDLE;   /* 直接改: 不重置 g_eco_enter_ms */
}

/* [SCREAM-ABI-0929] AR-02 根修: 回到规格 ABI (v1.5.4 S04 §7.1 event_scream):
 *   common(8B) + CONFIDENCE_PERMILLE u16 LE @+8 (0..1000, score×1000 饱和)
 *   + CLASS_ID u8 @+10 + MODEL_REV u8 @+11 + RESERVED u8 @+12 (=0)。
 *   原实现 MIC_ID8+SCORE_FLOAT32 为私改 ABI, 双侧同步废除。
 *   ⚠ 规格歧义: 字段表 offset 止于 +11 (合计 12B), 但命令表/结构表/长度
 *   声明均为 13B — 按 13B 权威口径补 RESERVED 对齐 (否则主机 len>=13 门槛
 *   丢帧), 已记台账勘误待规格 owner 裁定。 */
void h500_device_event_scream(float score, uint16_t duration_ms,
                              uint8_t class_id, uint8_t model_rev)
{
    uint8_t pl[13];
    int eid = build_event_common(pl);
    uint32_t pm = (uint32_t)(score * 1000.0f + 0.5f);
    if (pm > 1000u) pm = 1000u;                 /* 规格 0..1000 饱和 */
    pl[8]  = (uint8_t)(pm & 0xFF);              /* CONFIDENCE_PERMILLE lo */
    pl[9]  = (uint8_t)((pm >> 8) & 0xFF);       /* CONFIDENCE_PERMILLE hi */
    pl[10] = class_id;                          /* CLASS_ID (0=unknown, 见 ai_detector.h) */
    pl[11] = model_rev;                         /* MODEL_REV (0=桥接占位) */
    pl[12] = 0;                                 /* RESERVED (13B 对齐) */

    /* [WW-SPEC-0922] AAI-006 §10 T0: AI 触发即冻结 3s 证据环 (事件 id 绑定,
     *   P 会话复用语义同按钮路径)。PSRAM 降级返回 false → 事件照发
     *   (audio_evidence=unavailable 语义)。主机 AUDIO.OPEN PRE_ROLL_MS=3000
     *   开会话 P 由此快照供 48 帧优先片。 */
    (void)h500_preroll_ring_snapshot((uint16_t)eid);

    (void)duration_ms;                          /* 规格无时长字段, 仅诊断日志 */
    event_send(H500_SUB_EVENT_SCREAM, pl, sizeof(pl), true);  /* critical: 等 CONFIRM */
    H500_LOGI(LOG_APP, "EVENT.SCREAM sent (eid=%u node=0x%02x conf=%u/1000 class=%u rev=%u dur=%ums)",
              (unsigned)eid, g_dev.node_id, (unsigned)pm, class_id, model_rev,
              (unsigned)duration_ms);
}

void h500_device_event_tamper(uint8_t tamper_id, uint8_t state)
{
    uint8_t pl[10];
    int eid = build_event_common(pl);
    pl[8] = tamper_id;   /* TAMPER_ID8 */
    pl[9] = state;        /* STATE8: 1=open, 0=closed */

    event_send(H500_SUB_EVENT_TAMPER, pl, sizeof(pl), state != 0);
    H500_LOGW(LOG_APP, "EVENT.TAMPER sent (eid=%u node=0x%02x id=%u state=%u)",
              (unsigned)eid, g_dev.node_id, tamper_id, state);
}

void h500_device_event_power(uint8_t rail_id, uint16_t voltage_mv, uint8_t fault_type)
{
    uint8_t pl[13];
    int eid = build_event_common(pl);
    pl[8]  = rail_id;                               /* RAIL_ID8 */
    pl[9]  = (uint8_t)(voltage_mv & 0xFF);           /* VOLTAGE_MV16 LE */
    pl[10] = (uint8_t)((voltage_mv >> 8) & 0xFF);
    pl[11] = fault_type;                             /* FAULT_TYPE8 */
    pl[12] = 0;                                      /* RESERVED8 */
    event_send(H500_SUB_EVENT_POWER, pl, sizeof(pl), true);  /* critical: 等 CONFIRM */
    H500_LOGW(LOG_APP, "EVENT.POWER_FAULT sent (eid=%u node=0x%02x rail=%u mv=%u type=%u)",
              (unsigned)eid, g_dev.node_id, rail_id, voltage_mv, fault_type);
}

void h500_device_event_link(uint8_t error_kind, uint8_t state_assert, uint32_t error_count)
{
    uint8_t pl[12];
    int eid = build_event_common(pl);
    /* [LINK-ABI-0920] 规格字面 payload (v1.4.4 S04, DEV-003):
     * common(8B) + ERROR_KIND(off8,1B) + COUNT24(off9-11,3B LE,24-bit 饱和)。
     * common.STATE(off2): 1=assert/0=clear (degraded=assert, recovered=clear);
     * SEVERITY(off3): assert=3 emergency / clear=0 info。
     * ERROR_KIND 值表(项目定义, 待客户确认): 1=RS422 帧错误率 2=audio session loss (S04 §9) */
    pl[2] = state_assert ? 0x01 : 0x00;
    pl[3] = state_assert ? 0x03 : 0x00;
    pl[8]  = error_kind;
    uint32_t cnt = (error_count > 0xFFFFFFu) ? 0xFFFFFFu : error_count;
    pl[9]  = (uint8_t)(cnt & 0xFF);
    pl[10] = (uint8_t)((cnt >> 8) & 0xFF);
    pl[11] = (uint8_t)((cnt >> 16) & 0xFF);

    event_send(H500_SUB_EVENT_LINK, pl, sizeof(pl), state_assert != 0);
    H500_LOGW(LOG_APP, "EVENT.LINK_FAULT sent (eid=%u node=0x%02x kind=%u %s count=%lu)",
              (unsigned)eid, g_dev.node_id, error_kind,
              state_assert ? "assert" : "clear", (unsigned long)cnt);
}

// Original button/AUDIO.OPEN/restored-event entry point; preserve 0.5s blinking.
void h500_device_start_led_blink(void)
{
    s_restored_led_deadline_ms=0; // New button/audio activity uses the normal call lifetime.
    s_event_led_blink=true;s_event_led_phase=true;
    if(g_led_blink_timer)xTimerStart(g_led_blink_timer,0);
    refresh_status_led();
}

void h500_device_end_call(void)
{
    s_restored_led_deadline_ms=0;
    s_event_led_blink=false;s_event_led_phase=true;
    if(g_led_blink_timer)xTimerStop(g_led_blink_timer,0);
    h500_device_set_state(H500_STATE_IDLE);
    refresh_status_led();
}


bool h500_device_force_identity(uint8_t id)
{
    if (h500_config_force_identity(id, id) != ESP_OK) return false;
    g_dev.node_id = id;
    g_dev.location_id = id;
    h500_led_set(H500_LED_1, true);refresh_status_led();
    // No reboot and no UNASSIGN: preserve downstream power, even for FE nodes.
    h500_pwr_24v_out(true);
    h500_id_out_set(true);
    if (g_dev.state == H500_STATE_ID_WAIT || g_dev.state == H500_STATE_ID_READY)
        h500_device_set_state(H500_STATE_IDLE);
    H500_LOGI(LOG_APP, "UID_FORCE_ID persisted uid=0x" UID_FMT " id=0x%02x",
              UID_VAL(g_uid64), id);
    return true;
}


/* MODIFY power walk: 0 POWER-ALL, 5 FINISH, 6 CENSUS, 7 UID-RESET,
 * 8 CUT-ALL, 9 UID-PROBE, 10 UID-ASSIGN, 11 POWER-NEXT, 12 JOIN-HOLD,
 * 15 UID-local-clip, 16 UID-audio-stop, 17 UID-scale-note (note index 1..16 on ID1).
 * UID reset ACKs precede CUT-ALL. ID_IN is deliberately NOT used.
 */
bool h500_device_modify(const uint8_t *pl,uint16_t len,uint8_t *rsp) {
    if(!pl || (len!=14 && len!=15) || !rsp)return false;
    if(len==15 && ((pl[0]!=15 && pl[0]!=17) || pl[14]>100))return false;
    uint8_t phase=pl[0],id=pl[13];uint32_t epoch=0;uint64_t uid=0;
    for(int i=0;i<4;++i)epoch|=(uint32_t)pl[1+i]<<(8*i);
    for(int i=0;i<8;++i)uid|=(uint64_t)pl[5+i]<<(8*i);
    if(!epoch || (phase!=0 && phase!=5 && phase!=6 && (phase<7 || phase>17)))return false;
    if(phase==13) {
        s_modify_epoch=epoch;s_modify_active=true;s_modify_deadline=(uint32_t)(esp_timer_get_time()/1000)+120000;
        s_modify_reset=false;s_modify_ready=false;s_modify_isolated=false;
        g_dev.node_id=H500_NODE_ID_INVALID;g_disc_slot_pending=false;
        h500_pwr_24v_out(false);h500_id_out_set(false);
        return false;
    }
    if(phase==14 && s_modify_active && epoch==s_modify_epoch) {
        s_modify_isolated=false;h500_pwr_24v_out(true);return false;
    }
    if((phase==15 || phase==16 || phase==17) && epoch==s_modify_epoch && uid==g_uid64) {
        if(phase==16)h500_local_wav_stop();
        else if(phase==17 && id>=1 && id<=16 && g_dev.node_id==1) {
            h500_eco_notify_activity();
            h500_i2s_output_start();
            esp_err_t rc=h500_local_wav_assignment_note(id,len==15?pl[14]:7);
            H500_LOGI(LOG_APP,"MODIFY scale node=1 note=%u result=%d",id,(int)rc);
            if(rc!=ESP_OK)h500_local_wav_stop();
        }
        else if(phase==15 && (id==5 || (id>=9 && id<=11))) {
            h500_eco_notify_activity();
            h500_i2s_output_start();h500_local_wav_hold();
            esp_err_t rc=h500_local_wav_command(id,len==15?pl[14]:7,0);
            H500_LOGI(LOG_APP,"MODIFY announcement asset=%u result=%d",id,(int)rc);
            if(rc!=ESP_OK)h500_local_wav_stop();
        }
        return false;
    }
    uint32_t now=(uint32_t)(esp_timer_get_time()/1000);
    if(phase==0 || phase==12) {
        if(epoch!=s_modify_epoch) {
            s_modify_epoch=epoch;s_modify_isolated=(phase==12);
            s_modify_reset=false;s_modify_ready=false;g_disc_slot_pending=false;
            if(phase==0){g_dev.node_id=H500_NODE_ID_INVALID;refresh_status_led();} /* census includes old IDs */
            else {
                // Re-powered boards were persistently reset before the power cut.
                g_dev.node_id=h500_config_get_node_id();
                s_modify_reset=true;s_modify_ready=g_dev.node_id==H500_NODE_ID_INVALID;
                h500_pwr_24v_out(false);h500_id_out_set(false);
            }
            H500_LOGI(LOG_APP,"MODIFY enter epoch=%lu mode=%s storedID=%u ready=%d",
                (unsigned long)epoch,phase==0?"POWER-ALL":"JOIN-HOLD",h500_config_get_node_id(),s_modify_ready);
        }
        s_modify_active=true;s_modify_deadline=now+120000;
        if(phase==0 && !s_modify_isolated)h500_pwr_24v_out(true);
        if(phase==12 && !s_modify_isolated) {
            s_modify_isolated=true;
            if(g_dev.node_id==H500_NODE_ID_INVALID){h500_pwr_24v_out(false);h500_id_out_set(false);}
        }
        return false;
    }
    if(!s_modify_active || epoch!=s_modify_epoch)return false;
    s_modify_deadline=now+120000;
    if(phase==5) {
        s_modify_active=false;
        if(!s_modify_reset)g_dev.node_id=h500_config_get_node_id();
        g_dev.state=g_dev.node_id==H500_NODE_ID_INVALID?H500_STATE_ID_WAIT:H500_STATE_IDLE;
        h500_led_set(H500_LED_1,g_dev.node_id!=H500_NODE_ID_INVALID);refresh_status_led();
        H500_LOGI(LOG_APP,"MODIFY finish id=%u",g_dev.node_id);return false;
    }
    if(phase==6) {
        H500_LOGI(LOG_APP,"MODIFY CENSUS uid=0x" UID_FMT " id=%u isolated=%d ready=%d",
            UID_VAL(g_uid64),g_dev.node_id,s_modify_isolated,s_modify_ready);
        uint8_t discovery[7];memcpy(discovery,pl+5,4);
        discovery[4]=128;discovery[5]=0xE8;discovery[6]=0x03;
        h500_device_handle_discover(discovery,sizeof(discovery));return false;
    }
    if(phase==8) {
        if(!s_modify_ready || g_dev.node_id!=H500_NODE_ID_INVALID)return false;
        s_modify_isolated=true;h500_id_out_set(false);h500_pwr_24v_out(false);
        H500_LOGI(LOG_APP,"MODIFY CUT downstream OFF uid=0x" UID_FMT,UID_VAL(g_uid64));
        return false;
    }
    if(!uid || uid!=g_uid64)return false; /* Non-target boards never respond. */
    if(phase==7) {
        if(s_modify_isolated)return false;
        if(!s_modify_ready) {
            h500_id_out_set(false);g_id_triggered=false;g_disc_slot_pending=false;
            s_modify_ready=h500_config_modify_clear_identity()==ESP_OK;
            s_modify_reset=true;
            if(s_modify_ready) {
                g_dev.node_id=H500_NODE_ID_INVALID;g_dev.location_id=0;g_dev.state=H500_STATE_ID_WAIT;
                h500_led_set(H500_LED_1,false);refresh_status_led();evtq_clear_all();
            }
        }
        H500_LOGI(LOG_APP,"MODIFY UID-RESET uid=0x" UID_FMT " ready=%d downstream power retained",UID_VAL(g_uid64),s_modify_ready);
        if(!s_modify_ready)return false;
    } else {
        if(!s_modify_ready || !s_modify_isolated)return false;
        if(phase==9) {
            if(g_dev.node_id!=H500_NODE_ID_INVALID)return false;
            H500_LOGI(LOG_APP,"MODIFY POWER-PROBE uid=0x" UID_FMT,UID_VAL(g_uid64));
        } else if(phase==10) {
            if(id<1 || id>16)return false;
            if(g_dev.node_id!=id) {
                if(g_dev.node_id!=H500_NODE_ID_INVALID || h500_config_force_identity(id,id)!=ESP_OK)return false;
                g_dev.node_id=id;g_dev.location_id=id;h500_led_set(H500_LED_1,true);refresh_status_led();
            }
            H500_LOGI(LOG_APP,"MODIFY assigned id=%u uid=0x" UID_FMT " downstream remains OFF",id,UID_VAL(g_uid64));
        } else if(phase==11) {
            if(id<1 || id>16 || g_dev.node_id!=id)return false;
            h500_id_out_set(true);h500_pwr_24v_out(true);
            H500_LOGI(LOG_APP,"MODIFY POWER-NEXT id=%u downstream ON",id);
        } else return false;
    }
    memset(rsp,0,21);rsp[1]=phase;memcpy(rsp+2,pl+1,4);
    for(int i=0;i<8;++i)rsp[6+i]=(uint8_t)(g_uid64>>(8*i));
    rsp[14]=g_dev.node_id;
    const esp_app_desc_t *desc=esp_app_get_description();memcpy(rsp+17,desc->version,4);
    return true;
}
