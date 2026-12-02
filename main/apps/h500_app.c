/**
 * @file h500_app.c
 * @brief H-500 Application Orchestrator — phases + main_loop + L1 TYPE dispatch
 *
 * main_loop 按 L1 TYPE 路由（H500-PTI-004 v0.1 S04 第 5 节命令注册表）:
 *   TYPE_STATUS (0x04)    心跳/诊断/能力查询
 *   TYPE_CONTROL (0x01)   复位/音量/环回
 *   TYPE_AUDIO (0x03)     音频流控制 OPEN/CLOSE（DATA 在 on_rs422_cmd fast path）
 *   TYPE_OTA (0x06)       Dual-Bank OTA 升级
 *   TYPE_DISCOVERY (0x08) 零配置 ID 分配
 *
 * Audio DATA frames (TYPE_AUDIO/SUB_AUDIO_DATA) 短路到 audio_service 低延迟播放。
 */

/* [BUILD-ID 2026-09-05] 节点固件版本纪律(与主机 kSvcBuild / App APP_BUILD 对齐):
 * 每次固件修改必须 bump, AUDIO.OPEN ok 日志输出 build= 判读新旧。 */
#define H500_APP_BUILD "HJ-20261104-SELFTEST-SNR7"

#include "h500_app.h"
#include "esp_app_desc.h"
#include "h5xx_config.h"
#include "h500_log.h"
#include "h500_error.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "h500_config.h"
#include "h500_watchdog.h"

#include "hal/h500_gpio_hal.h"
#include "hal/h500_adc_hal.h"
#include "hal/h500_uart_hal.h"
#include "hal/h500_i2s_hal.h"

#include "device_mgr.h"
#include "rs422_service.h"
#include "audio_service.h"
#include "local_wav.h"
#include "aec_processor.h"   /* [AEC-TIME-0904] FDX-STATS aec 耗时字段 */
#include "config_mgr.h"
#include "wifi_service.h"
#include "diag_mgr.h"
#include "ota_mgr.h"
#include "wifi_ota_mgr.h"
#include "ai_detector.h"
#include "eco_mgr.h"         /* [ECO-E1-0915] ECO-LISTEN E1 外设门控 */

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/event_groups.h"
#include "freertos/timers.h"

#include "esp_event.h"
#include "nvs_flash.h"
#include "esp_app_desc.h"
#include "esp_system.h"
#include "esp_heap_caps.h"

#include <string.h>

/* ============================================================
 *  Main Event Group Bits
 * ============================================================ */
#define MAIN_EVENT_SCHEDULE    (1 << 0)
#define MAIN_EVENT_SEND_AUDIO  (1 << 1)
#define MAIN_EVENT_WAKE        (1 << 2)
#define MAIN_EVENT_CLOCK_TICK  (1 << 3)

/* ----- schedule entry ----- */
typedef struct {
    h500_schedule_fn_t fn;
    void              *arg;
    uint32_t           delay_ms;
} sched_entry_t;

/* ----- globals ----- */
static volatile h500_init_phase_t g_phase = H500_INIT_BOOT;
static EventGroupHandle_t         g_evt   = NULL;
static QueueHandle_t              g_sched_q = NULL;

/* [RESET-5B-0924] reset_req.DELAY_MS 延时复位用 esp_timer one-shot,
 * 不走 h500_app_schedule —— 后者在 main_loop 内 vTaskDelay 阻塞执行,
 * 5s 上限会冻结 1Hz tick/OTA 超时检查/STATUS 应答。 */
static void reset_restart_cb(void *arg) { (void)arg; esp_restart(); }
static esp_timer_handle_t s_reset_timer = NULL;
static TaskHandle_t               g_main_task = NULL;
static TimerHandle_t              g_clock = NULL;
/* HJ-20261103-CMD-QUEUE-WAV-RETRY: a handler owns its slot until it returns.
 * Queue pointers only; payload pool prefers PSRAM, preserving internal audio RAM.
 * Audio DATA and both GRANT paths continue to bypass this slow-command queue. */
#define H500_CMD_QUEUE_DEPTH 8
typedef struct {
    h500_cmd_t cmd;
    uint8_t payload[H500_MAX_PAYLOAD];
} queued_cmd_t;
static queued_cmd_t *g_cmd_pool;
static QueueHandle_t g_cmd_q, g_cmd_free_q;
static h500_voltage_t             g_last_volt;   /* latest voltage snapshot */

/* Last validated H500 settings. Unknown values remain -1 until received.
 * RX and main_loop share this small snapshot; never log while holding the lock. */
typedef struct {
    int mode,button,button_level;
    bool ai_seen;
    uint16_t ai_lease;
    uint32_t mode_ms,button_ms,ai_ms,last_rx_ms,rx_count;
} master_settings_t;
static master_settings_t s_master_settings={.mode=-1,.button=-1,.button_level=-1};
static portMUX_TYPE s_master_settings_lock=portMUX_INITIALIZER_UNLOCKED;

static uint32_t master_settings_now_ms(void) {
    return (uint32_t)(esp_timer_get_time()/1000);
}
static void log_master_settings_periodic(void) {
    static bool logged;
    static uint32_t last_log_ms;
    const uint32_t now=master_settings_now_ms();
    if(logged && (uint32_t)(now-last_log_ms)<30000u)return;
    logged=true;last_log_ms=now;
    portENTER_CRITICAL(&s_master_settings_lock);
    master_settings_t settings=s_master_settings;
    portEXIT_CRITICAL(&s_master_settings_lock);
    H500_LOGI(LOG_APP,"[MASTER-SETTINGS] id=0x%02x rs422=%d button_sound=%d call_level=%d node_volume=%u%% session=0x%04x queue=%u/%u rx_count=%lu last_rx_age_ms=%lu",
              h500_device_get_id(),settings.mode,settings.button,settings.button_level,
              h500_audio_get_volume(),h500_audio_get_session(),
              (unsigned)uxQueueMessagesWaiting(g_cmd_q),H500_CMD_QUEUE_DEPTH,
              (unsigned long)settings.rx_count,
              (unsigned long)(settings.rx_count?now-settings.last_rx_ms:0));
    const bool ai_paused=settings.ai_seen && settings.ai_lease && (uint32_t)(now-settings.ai_ms)<settings.ai_lease;
    H500_LOGI(LOG_APP,"[MASTER-SETTINGS] mode_rx=%u age_ms=%lu button_rx=%u age_ms=%lu ai_rx=%u age_ms=%lu ai_lease_ms=%u ai_call_pause=%u (-1=not-received)",
              settings.mode>=0,(unsigned long)(settings.mode>=0?now-settings.mode_ms:0),
              settings.button>=0,(unsigned long)(settings.button>=0?now-settings.button_ms:0),
              settings.ai_seen,(unsigned long)(settings.ai_seen?now-settings.ai_ms:0),settings.ai_lease,ai_paused);
}

/* -------- Clock tick (1s) -------- */
/* [L1 v1.5.4 S04] AI 尖叫检测回调 → 发送 EVENT.SCREAM (02/02) 给 Master。
 *   [WW-BRIDGE-0922] 触发源 = ai_wake 任务 (唤醒桥) / ai_infer 任务 (TFLM),
 *   回调来自任务上下文 — device 状态机写归 main_loop 独占, 经调度队列投递
 *   (与 BUTTON 路径同上下文执行)。 */
static uint32_t g_ai_evt_gate_revision;
static float    g_ai_evt_score;
static uint32_t g_ai_evt_dur_ms;
static uint8_t  g_ai_evt_class;   /* [SCREAM-ABI-0929] CLASS_ID */
static uint8_t  g_ai_evt_rev;     /* [SCREAM-ABI-0929] MODEL_REV */

static void on_ai_scream_fire(void *arg)
{
    (void)arg;
    if (!h500_ai_detection_allowed() ||
        g_ai_evt_gate_revision != h500_ai_gate_revision()) return;
    /* [WW-SPEC-0922] 规格收敛: AI 触发只发 EVENT.SCREAM (v1.4.4 S06 AAI-006 §10/§14
     * + S08 E2E-008 §5 dial 列为空 + E2E-D05 Node=provisional)。不发 EVENT.BUTTON、
     * 不进 ECO_PENDING/LED — 呼叫决策归主机 final (现无 Main-AI: 主机对 SCREAM
     * 开会话 P 拉证据后 DEGRADED, 不拨号)。T0 证据冻结在 device_mgr event_scream 内。 */
    h500_device_event_scream(g_ai_evt_score, (uint16_t)(g_ai_evt_dur_ms & 0xFFFF),
                             g_ai_evt_class, g_ai_evt_rev);
}

static void on_ai_scream(float score, uint32_t duration_ms,
                         uint8_t class_id, uint8_t model_rev, void *user)
{
    (void)user;
    if (!h500_ai_detection_allowed()) return;
    g_ai_evt_gate_revision = h500_ai_gate_revision();
    g_ai_evt_score = score;
    g_ai_evt_dur_ms = duration_ms;
    g_ai_evt_class = class_id;
    g_ai_evt_rev   = model_rev;
    h500_app_schedule(on_ai_scream_fire, NULL, 0);
}

static void clock_cb(TimerHandle_t t)
{
    (void)t;
    if (g_evt) xEventGroupSetBits(g_evt, MAIN_EVENT_CLOCK_TICK);
}

/* CMD-QUEUE helpers: RX never waits behind a slow diagnostic/OTA handler. */
static void enqueue_slow_command(const h500_cmd_t *cmd) {
    queued_cmd_t *entry=NULL;
    if(cmd->len>H500_MAX_PAYLOAD || (cmd->len && !cmd->payload))return;
    if(!g_cmd_free_q || xQueueReceive(g_cmd_free_q,&entry,0)!=pdPASS) {
        H500_LOGW(LOG_RS422,"CMD queue full src=0x%02x seq=%u type=0x%02x sub=0x%02x",cmd->src,cmd->seq,cmd->type,cmd->subtype);
        // A full queue is explicit, never a silent overwrite. Broadcast requests stay silent.
        if(cmd->dst!=H500_ADDR_BROADCAST && cmd->src==H500_ADDR_MAIN && (cmd->flags&H500_FLAG_ACK_REQ)) {
            uint8_t rsp[2]={H500_STATUS_ERR_BUSY,0};
            h500_rs422_send(cmd->src,H500_FLAG_RESPONSE|H500_FLAG_ERROR,cmd->type,cmd->subtype,cmd->seq,rsp,sizeof(rsp));
        }
        return;
    }
    entry->cmd=*cmd;
    if(cmd->len)memcpy(entry->payload,cmd->payload,cmd->len);
    entry->cmd.payload=entry->payload;
    if(xQueueSend(g_cmd_q,&entry,0)!=pdPASS) {
        // Every queue entry is backed by one reserved pool slot, so this is invariant failure.
        H500_ASSERT(xQueueSend(g_cmd_free_q,&entry,0)==pdPASS);
        H500_ASSERT(false);
    }
    xEventGroupSetBits(g_evt,MAIN_EVENT_WAKE);
}

/* -------- Dispatch from RS-422 service onto main_loop --------
 * Audio DATA frames are handled here directly (not via main_loop)
 * to minimize downlink latency. All other commands are forwarded. */
static void on_rs422_cmd(const h500_cmd_t *cmd, void *user)
{
    (void)user;

    /* Auto-terminator (COMMENT-007): detect downstream node activity.
     *   If SRC is a valid node ID higher than ours → downstream exists →
     *   clear terminator. term_timer (3s) will re-enable 120Ω if downstream
     *   goes silent — making us the "highest contiguous commissioned node".
     *   NOTE: 在 DST 过滤之前执行 — RS-422 共享总线, 所有节点都看到
     *   所有帧的 SRC, 即使帧不是发给本机也要检测下游活动。 */
    if (cmd->src >= H500_NODE_ID_MIN && cmd->src <= H500_NODE_ID_MAX) {
        uint8_t our_id = h500_device_get_id();
        if (our_id != H500_NODE_ID_INVALID && cmd->src > our_id) {
            h500_device_on_heartbeat_from_downstream();
        }
    }

    /* [S05 §4] Discovery 会话观察 (DST 过滤前): 任何 DISCOVERY 帧
     *   (DISCOVER/ANNOUNCE/ASSIGN_ID/UNASSIGN, 无论 dst) 都意味着
     *   commissioning 进行中, term_timer 在会话静默
     *   CONFIG_H500_DISCOVERY_QUIET_MS 前不得合终端。 */
    if (cmd->type == H500_TYPE_DISCOVERY) {
        h500_device_note_discovery();
    }

    /* ---- DST 地址过滤 (REQ-006 §4.1 寻址规则) ----
     *   广播 0xFF: 所有节点处理
     *   未分配 0xFE: 仅未分配节点 (node_id=INVALID) 处理 (DISCOVER/ASSIGN_ID)
     *   单播 =my_id: 仅本节点处理 (PING/GRANT/AUDIO/UNASSIGN/CONTROL)
     *   其他: silent drop (其他节点的单播帧不响应)
     *
     *   未分配节点 (my_id=0xFE) 收到 DST=0xFE 的帧 → for_me=true (匹配自身)
     *   已分配节点收到 DST=0xFE → for_me=false (忽略给未分配节点的帧) */
    uint8_t my_id = h500_device_get_id();
    bool for_me = (cmd->dst == H500_ADDR_BROADCAST)              /* 广播 */
               || (cmd->dst == my_id)                            /* 单播给我 */
               || (cmd->dst == H500_ADDR_UNASSIGNED
                   && my_id == H500_NODE_ID_INVALID);            /* 给未分配节点, 且我未分配 */
    if (!for_me) {
        /* silent drop: 不是给我的帧 (其他节点单播 / 我已分配但帧给未分配节点) */
        return;
    }

    /* [BCAST-NOACK-0910] S04 合并阻断清单: 禁止对广播请求回 ACK/RESPONSE。
     * 广播帧仅允许两类无响应处理: ①TYPE_GRANT (EVENT.GRANT/AUDIO_UL.GRANT
     * 调度, 本身无响应) ②TYPE_DISCOVERY (零配置枚举, 已有独立路径)。
     * 其余 TYPE 的广播 (STATUS/CONTROL/AUDIO/...) 不在注册表 M→ALL 条目中
     * → 整帧忽略: 16 节点同时应答会在 UL pair 上物理碰撞。 */
    if (cmd->dst == H500_ADDR_BROADCAST &&
        cmd->type != H500_TYPE_GRANT &&
        cmd->type != H500_TYPE_DISCOVERY &&
        !(cmd->src == H500_ADDR_MAIN && cmd->type == H500_TYPE_AUDIO &&
          cmd->subtype == H500_SUB_AUDIO_DATA && my_id >= 1 && my_id <= 16) &&
        !(cmd->src == H500_ADDR_MAIN && cmd->type == H500_TYPE_CONTROL &&
          ((cmd->subtype == H500_SUB_RS422_MODE && cmd->len == 1) ||
           (cmd->subtype == H500_SUB_AI_CALL_PAUSE && cmd->len == 2) ||
           (cmd->subtype == H500_SUB_BUTTON_SOUND && (cmd->len == 1 || cmd->len == 2))))) {
        return;
    }

    if(cmd->src==H500_ADDR_MAIN) {
        portENTER_CRITICAL(&s_master_settings_lock);
        s_master_settings.last_rx_ms=master_settings_now_ms();
        ++s_master_settings.rx_count;
        portEXIT_CRITICAL(&s_master_settings_lock);
    }

    // Mode is a separate no-ACK broadcast, handled even during MODIFY and ECO.
    if(cmd->src==H500_ADDR_MAIN && cmd->type==H500_TYPE_CONTROL && cmd->subtype==H500_SUB_RS422_MODE) {
        if(cmd->len==1 && cmd->payload[0]<=1) {
            h500_device_set_rs422_mode(cmd->payload[0]!=0);
            portENTER_CRITICAL(&s_master_settings_lock);
            s_master_settings.mode=cmd->payload[0];
            s_master_settings.mode_ms=master_settings_now_ms();
            portEXIT_CRITICAL(&s_master_settings_lock);
        }
        return;
    }

    // Apply feedback policy immediately; audio/grant traffic never waits for the slow queue.
    if(cmd->src==H500_ADDR_MAIN && cmd->type==H500_TYPE_CONTROL && cmd->subtype==H500_SUB_BUTTON_SOUND) {
        if((cmd->len==1 || cmd->len==2) && cmd->payload[0]<=1 &&
           (cmd->len==1 || cmd->payload[1]<=5)) {
            h500_audio_button_sound_level(cmd->len==2?cmd->payload[1]:3);
            h500_audio_button_sound_enable(cmd->payload[0]!=0);
            portENTER_CRITICAL(&s_master_settings_lock);
            s_master_settings.button=cmd->payload[0];
            s_master_settings.button_level=cmd->len==2?cmd->payload[1]:3;
            s_master_settings.button_ms=master_settings_now_ms();
            portEXIT_CRITICAL(&s_master_settings_lock);
        }
        return;
    }

    /* [ECO-E1-0915c] v1.5.4 §6.1: ECO_LISTEN 是非活动节点的**默认状态**,
     * 且 must_remain_available 明列 "address/heartbeat state" —— 心跳在
     * ECO 态必须照常应答。STATUS 类只读探活 (PING/HEALTH/CAPABILITIES/
     * COUNTERS/SELFTEST) 不需要任何被门控的外设, **不得刷新 ECO 空闲窗**;
     * 否则主机 4s 周期 PING 会让 ECO 永远进不去 (0915 上机实测: RK 主机
     * ping gap=4092ms 续命, 100s 无 enter)。会话/资源类 (CONTROL/AUDIO/
     * OTA/CONFIG) 仍刷新。E1 门控不动 RS422/I2S0, 门控态应答 STATUS 与
     * 自诊断测量均不受影响; 广播帧 (EVENT.GRANT sweep/DISCOVER 风暴)
     * 依旧不刷新 (设计方案 §4.5)。 */
    if (cmd->dst != H500_ADDR_BROADCAST && cmd->type != H500_TYPE_STATUS) {
        h500_eco_notify_activity();
    }

    /* Fast path: audio downlink data → speaker queue
     * L1: TYPE_AUDIO / SUB_AUDIO_DATA (0x03/0x03) */
    if (cmd->type == H500_TYPE_AUDIO && cmd->subtype == H500_SUB_AUDIO_DATA) {
        h500_audio_feed_downlink_adpcm(cmd->payload, cmd->len);
        return;
    }
    /* Fast path: GRANT.AUDIO_UL (0x09/0x02, M→N, 9B grant_audio)
     * [L1-GRANT] 每个 grant 仅对应 1 个 UL DATA, 不得 carryover (REQ-010)。
     *   grant_audio ABI: off0 session_id16, off2 superframe_id16,
     *   off4 start_offset_us16, off6 window_us16, off8 flags8
     *   [GRANT-FIX-0823] tx_task grant-gated: h500_audio_on_grant_ul 记录
     *   arrival_us + window_us, h500_audio_grant_consume 检查 window 超时,
     *   单 slot 覆盖式 (1 grant → 1 frame, 不累积, 过期丢弃不 carryover)。 */
    if (cmd->type == H500_TYPE_GRANT && cmd->subtype == H500_SUB_GRANT_AUDIO_UL) {
        if (cmd->len >= 9) {
            uint16_t session_id    = (uint16_t)cmd->payload[0] | ((uint16_t)cmd->payload[1] << 8);
            uint16_t sf_id         = (uint16_t)cmd->payload[2] | ((uint16_t)cmd->payload[3] << 8);
            uint16_t start_offset  = (uint16_t)cmd->payload[4] | ((uint16_t)cmd->payload[5] << 8);
            uint16_t window_us     = (uint16_t)cmd->payload[6] | ((uint16_t)cmd->payload[7] << 8);
            uint8_t  flags         = cmd->payload[8];
            h500_audio_on_grant_ul(session_id, sf_id, start_offset, window_us, flags);
        }
        return;
    }
    /* Fast path: GRANT.EVENT (0x09/0x01, M→ALL, 9B grant_event)
     * [GRANT-EVENT] §8.1/§8.4 事件 slot 分配: bitmap bit(id-1) 置位节点
     *   按 ID 升序分入 slot0..3; 节点在 base_offset+idx×slot_us 时刻
     *   发送 pending 队首事件 (µs 级 esp_timer)。事件不再直发。
     *   grant_event ABI: off0 superframe_id16, off2 node_bitmap16,
     *   off4 slot_count8(=4), off5 slot_us16(=2100), off7 base_offset_us16(≥250) */
    if (cmd->type == H500_TYPE_GRANT && cmd->subtype == H500_SUB_GRANT_EVENT) {
        if (cmd->len >= 9) {
            uint16_t node_bitmap   = (uint16_t)cmd->payload[2] | ((uint16_t)cmd->payload[3] << 8);
            uint8_t  slot_count    = cmd->payload[4];
            uint16_t slot_us       = (uint16_t)cmd->payload[5] | ((uint16_t)cmd->payload[6] << 8);
            uint16_t base_offset   = (uint16_t)cmd->payload[7] | ((uint16_t)cmd->payload[8] << 8);
            /* [GRANT-EVT-DBG] 调试日志(已验证: 空闲 20.0ms±0.15ms / 录音 ~30ms,
             * 2026-08-31 上机确认)。降为 LOGD 防刷屏; 需复测时开 verbose。
             * NOTE: newlib nano printf 不支持 %lld → 参数槽错位会崩, 必须用 32 位。 */
            {
                static int64_t s_last_grant_dbg_us = 0;
                int64_t now_us = esp_timer_get_time();
                uint32_t dt_us = s_last_grant_dbg_us
                    ? (uint32_t)(now_us - s_last_grant_dbg_us) : 0;
                H500_LOGD(LOG_APP, "[GRANT-EVT] bitmap=0x%04x dt=%u us%s",
                          node_bitmap, dt_us,
                          s_last_grant_dbg_us ? "" : " (first)");
                s_last_grant_dbg_us = now_us;
            }
            h500_device_event_grant(node_bitmap, slot_count, slot_us, base_offset);
        }
        return;
    }
    /* Slow path: copy request and payload into an owned FIFO slot. */
    enqueue_slow_command(cmd);
}

/* -------- Audio → encoded callback (from audio task) --------
 * 录音触发流程 (L1 v1.4.4, S04 §7.1/§9.2/§11):
 *   1. 按按钮/AI → device_mgr 发 EVENT.BUTTON(10B, N→M) 上报紧急呼叫
 *   2. 主机建通话 → AUDIO.OPEN(03/01) → set_session + 进 CALLING(IN_CALL)
 *   3. 每 20ms SF: 主机发 GRANT.AUDIO_UL(09/02) → on_grant_ul 置 pending
 *   4. audio_input_task 持续编码 → 本回调 → grant 门控 → 入队 → rs422_tx_task 发送
 *   5. 主机发 AUDIO.CLOSE(03/02) → clear_session + 回 IDLE
 *
 * grant-only uplink 绝对规则 (S04 §7.1, REQ-010):
 *   - UL driver 仅在 grant window 内 enable (无 grant 不入队 → tx_task 不发)
 *   - 每个 grant 仅对应 1 个 UL DATA, 不得 carryover
 *   - grant 丢失 → 该 SF UL 为 silence(静默, 不上行但编码器状态仍连续)
 *   - IN_CALL grant gap 500ms → 关闭 UL (§9.2)
 *
 * 注: 丢帧只不上行, ADPCM 编码器状态在 audio_input_task 中持续更新,
 *     下次有 grant 时状态连续, 接收端解码器状态也连续(只解收到的帧)。 */
static uint32_t s_uplink_drop = 0;
/* [POST-CNT-0911c] 发布侧计数: g_enc_cb(50/s 已证) 与 slot post 之间还有
 * 两道门 + post 本身, FDX-STATS 的 no_frame 只能看到 tx 侧。三开计数闭环。 */
static uint32_t s_post_ok = 0, s_post_gate_state = 0, s_post_gate_ota = 0;
static void on_audio_encoded(const h500_adpcm_frame_t *f, void *user)
{
    (void)user;
    /* [GRANT-MODEL-0823] 翻转触发模型: audio_input_task 持续采集编码,
     *   无条件存最新帧到 g_latest_frame(覆盖式, 不入队不阻塞)。
     *   grant 到达时由 audio_service on_grant_ul 唤醒 tx_task 取帧发送。
     *   grant 门控在 tx_task(grant_consume), 不在编码路径。 */

    /* 双保险1: 仅 ACTIVE_CALL(通话中) 才上行; ECO_PENDING(等待接听)/IDLE/OTA/DIAG 不上行
     *   §3.1: ECO_PENDING 是等待 AUDIO.OPEN 的中间态, 会话未建立不应上行;
     *         AUDIO.OPEN 后转 ACTIVE_CALL, 上行门控放开 */
    h500_device_info_t info;
    h500_device_get_info(&info);
    if (info.state != H500_STATE_ACTIVE_CALL) { s_post_gate_state++; return; }

    /* 双保险2: OTA 进行中让出总线 */
    if (h500_ota_in_progress()) { s_post_gate_ota++; return; }

    /* [POST-DT 0911c] post 间隔分布: 直接测量发布是否"结巴"(突发)
     * >21.5ms 的间隔 = 该 grant 窗口必然空取的元凶 */
    {
        static int64_t s_last_us = 0;
        static int32_t s_min = -1, s_max = -1;
        static uint32_t s_over = 0, s_cnt = 0;
        int64_t now_us = (int64_t)esp_timer_get_time();
        if (s_last_us != 0) {
            int64_t dt = now_us - s_last_us;
            if (s_min < 0 || dt < s_min) s_min = dt;
            if (s_max < 0 || dt > s_max) s_max = dt;
            if (dt > 21500) s_over++;
        }
        s_last_us = now_us;
        if (++s_cnt % 100 == 0) {
#ifdef CONFIG_H500_LOG_PROBES   /* [QUIET-0915] 探针总开关, 默认关 */
            H500_LOGI(LOG_APP, "[POST-DT] n=%u dt_min=%ldus dt_max=%ldus over21.5ms=%u",
                      s_cnt, (long)s_min, (long)s_max, s_over);
#endif
            s_min = -1; s_max = -1; s_over = 0;
        }
    }

    /* 存最新帧到单 slot(覆盖式), grant 到达时 tx_task 取走发送 */
    if (h500_rs422_post_audio(f) != ESP_OK) {
        s_uplink_drop++;
        return;
    }
    s_post_ok++;
}

/* [FDX-SNAP-0927] FDX-STATS 会话收发统计快照 — 原为 AUDIO.CLOSE 处理器内联块,
 * 抽为独立函数供两条会话收尾路径共用:
 *   ① 主机下发 AUDIO.CLOSE (本文件 dispatch)
 *   ② 节点自拆 [LOSS-CLOSE] (audio_service.c §9 看门狗) —— 丢帧最严重的会话
 *      恰以本路径收场, 旧实现无快照且计数器在下次 OPEN 被静默清零 = 证据灭失。
 * 幂等 (只读计数器); 调用时机须在 h500_audio_clear_session 之前 (之后 session
 * 变 0xFFFF)。计数器只在下次 OPEN (set_session) 清零, clear_session 不清零。 */
void h500_app_dump_fdx_stats(void)
{
    h500_audio_stats_t st;
    uint32_t drop_no_frame = 0, drop_reject = 0;
    uint32_t drop_sess = 0, drop_tight = 0;   /* [FDXSTATS2 2026-09-08] */
    uint32_t grant_rx = 0;                    /* [GRANT-RX 2026-09-08] */
    h500_audio_get_stats(&st);
    h500_rs422_get_uplink_drops(&drop_no_frame, &drop_reject);
    /* [FDXSTATS2] E1(session 失配)/B3(窗口过紧) 消费拒绝分类:
     * no_frame 大而 reject 小 → 产帧侧停滞; reject 内再分 —
     * tight 涨 = 唤醒→消费超 200µs 预算(调度/中断抖动);
     * sess 涨 = grant session 与本机会话不符(路由污染)。
     * [GRANT-RX] grant 到达数 vs master 发送数对账:
     *   ≈ master_sent → 丢在节点内 slot/notify 消费;
     *   ≈ master_sent/2 → 途中静默消失(重扫/rearm 竞态)。
     * [FDX-SNAP-0927] fifo = 产帧侧 FIFO 满丢最旧 (grant 停发恢复后清积压 /
     * 产帧快于消费; no_frame 不涨 — FIFO 里有新帧, 主机端表现为 counter 跳变)。 */
    uint32_t txl_iters = 0, txl_sync = 0;
    int32_t txl_dmin = -1, txl_dmax = -1;
    h500_rs422_txloop_stats(&txl_iters, &txl_sync, &txl_dmin, &txl_dmax);
    drop_sess  = h500_audio_grant_drop_session_count();
    drop_tight = h500_audio_grant_drop_too_tight_count();
    grant_rx   = h500_audio_grant_rx_count();
    /* [RX-BYTES-0903] RX 字节总量: 与主机发送量对账
     * (差值 ≈ 损坏次数×1B → 字节在主机/线上/DMA 丢;
     *  差值=0 → 从机软件丢, 已被审计排除)。
     * [RX-LINE-ERR/UNDERRUN 0903] 线路错误计数 + 播放 underrun:
     * "声音忽大忽小"判读—— fr_err 涨 → 物理层干扰(查 WiFi EMI/终端);
     * underrun 涨 → 播放断续; 两者不动而听感波动 → ADPCM 解码器
     * 丢帧后失步(无 STATE_SYNC 重收敛), 波动应与 PLC 日志时刻相关。 */
    uint32_t fr_err = 0, par = 0, gli = 0;
    h500_uart_rx_line_err_count(&fr_err, &par, &gli);
    /* [AEC-TIME-0904] aec_process 耗时(avg/max per chunk): 量化 AEC
     * CPU 成本——HIGH_PERF 实测致 UL 帧生产饥饿(no_frame=371/742)。 */
#ifdef CONFIG_H500_ENABLE_AEC
    int32_t aec_avg = 0, aec_max = 0; uint32_t aec_n = 0;
    h500_aec_get_timing(&aec_avg, &aec_max, &aec_n);
#endif
    H500_LOGI(LOG_AUDIO,
              "[FDX-STATS] session=0x%04x DL-RX=%u DL-LOST=%u(PLC=%u) "
              "UL-TX=%u UL-DROP(no_frame=%u reject=%u fifo=%u gdrop(sess=%u tight=%u)) "
              "grant_rx=%u jitter_peak=%ums "
              "rx_bytes=%lu rearm=%lu fr_err=%lu par=%lu gli=%lu underrun=%d"
#ifdef CONFIG_H500_ENABLE_AEC
              " aec=%ldus/%ldus(n=%lu)"
#endif
              " txloop(iters=%u sync=%u dt=%ld..%ldus)"
              ,
              st.session_id, st.rx_frames, st.lost_frames,
              st.plc_frames, st.tx_frames,
              drop_no_frame, drop_reject, h500_rs422_get_ul_fifo_drops(),
              drop_sess, drop_tight,
              grant_rx, st.jitter_peak_ms,
              (unsigned long)h500_uart_rx_bytes_total(),
              (unsigned long)h500_uart_rearm_count(),
              (unsigned long)fr_err, (unsigned long)par,
              (unsigned long)gli, h500_audio_get_underrun_count()
#ifdef CONFIG_H500_ENABLE_AEC
              , (long)aec_avg, (long)aec_max, (unsigned long)aec_n
#endif
              , txl_iters, txl_sync, (long)txl_dmin, (long)txl_dmax
              );
    /* [UL-BEAT-DIAG 0912] 会话收尾必定输出一次节拍汇总:
     * 即使本次会话 no_frame 未凑满 50 次也能看到。
     * no_frame gap 呈 16ms 整数倍簇 + 产帧直方图呈 16/32ms 两簇
     *   → 16ms(AEC chunk) vs 20ms(UL帧) 不整除 + 单 slot 无缓冲。 */
    h500_rs422_ul_beat_dump();
    h500_audio_enc_beat_dump();
}

/* ============================================================
 *  Command Handlers
 * ============================================================ */

/* L1 TYPE_STATUS (0x04): 主机查询终端状态/心跳/诊断/能力/自检/计数器。
 *   SUB_STATUS_PING            (0x00): M→N, none → ACK (2B STATUS+DETAIL)
 *   SUB_STATUS_HEALTH          (0x01): M→N, none → 22B health_rsp
 *   SUB_STATUS_CAPABILITIES    (0x02): M→N, none → 18B caps_rsp
 *   SUB_STATUS_SELFTEST_START  (0x10): M→N, 3B TXN_ID+mode → ACK
 *   SUB_STATUS_SELFTEST_RESULT (0x11): M→N, none → 10B result
 *   SUB_STATUS_COUNTERS        (0x12): M→N, 1B page → ≤64B counters
 *
 * 路由分发：PING 直接回 ACK，CAPS 调 device_mgr，其余调 diag_mgr。
 * 响应帧 FLAGS=RESPONSE, SEQ echo 请求方, SUBTYPE echo 请求方。 */
static void handle_status(const h500_cmd_t *cmd)
{
    uint8_t payload[64];   /* 最大 counters 64B */
    int plen = 0;

    switch (cmd->subtype) {
        case H500_SUB_STATUS_PING: {
            /* PING: 2B ACK (STATUS_OK + DETAIL=0) */
            payload[0] = H500_STATUS_OK;
            payload[1] = 0;
            plen = 2;
            break;
        }
        case H500_SUB_STATUS_HEALTH: {
            /* HEALTH: 22B health_rsp (diag_mgr 构建) */
            plen = h500_diag_build_health_rsp(payload, sizeof(payload),
                                               H500_STATUS_OK, 0);
            if (plen < 0) {
                payload[0] = H500_STATUS_ERR_INTERNAL;
                payload[1] = 0;
                plen = 2;
            }
            break;
        }
        case H500_SUB_STATUS_CAPABILITIES: {
            /* CAPABILITIES: 18B caps_rsp (device_mgr 构建) */
            plen = h500_device_build_caps_rsp(payload, sizeof(payload),
                                               H500_STATUS_OK, 0);
            if (plen < 0) {
                payload[0] = H500_STATUS_ERR_INTERNAL;
                payload[1] = 0;
                plen = 2;
            }
            break;
        }
        case H500_SUB_STATUS_SELFTEST_START: {
            /* SELFTEST_START: payload 3B (TXN_ID16 + MODE8)
             * 状态约束: IDLE 才允许 (L1 第 7 节状态机) */
            h500_state_t st = h500_device_get_state();
            if (st != H500_STATE_IDLE && st != H500_STATE_INIT) {
                payload[0] = H500_STATUS_ERR_STATE;
                payload[1] = (uint8_t)st;
                plen = 2;
                break;
            }
            if (cmd->len < 3) {
                payload[0] = H500_STATUS_ERR_LENGTH;
                payload[1] = 0;
                plen = 2;
                break;
            }
            uint16_t txn_id = (uint16_t)cmd->payload[0] |
                              ((uint16_t)cmd->payload[1] << 8);
            uint8_t mode = cmd->payload[2];
            esp_err_t r = h500_diag_selftest_start(txn_id, mode);
            payload[0] = (r == ESP_OK) ? H500_STATUS_OK : H500_STATUS_ERR_INTERNAL;
            payload[1] = (uint8_t)((r != ESP_OK) ? r : 0);
            plen = 2;
            break;
        }
        case H500_SUB_STATUS_SELFTEST_RESULT: {
            /* SELFTEST_RESULT: 10B result (diag_mgr 构建) */
            plen = h500_diag_build_selftest_result(payload, sizeof(payload),
                                                    H500_STATUS_OK, 0);
            if (plen < 0) {
                payload[0] = H500_STATUS_ERR_INTERNAL;
                payload[1] = 0;
                plen = 2;
            }
            break;
        }
        case H500_SUB_STATUS_COUNTERS: {
            /* COUNTERS: 1B page → ≤64B counters (diag_mgr 构建) */
            uint8_t page = (cmd->len >= 1) ? cmd->payload[0] : 0;
            plen = h500_diag_build_counters(payload, sizeof(payload),
                                             H500_STATUS_OK, 0, page);
            if (plen < 0) {
                payload[0] = H500_STATUS_ERR_INTERNAL;
                payload[1] = 0;
                plen = 2;
            }
            break;
        }
        default: {
            /* 未知子命令: ERR_COMMAND */
            payload[0] = H500_STATUS_ERR_COMMAND;
            payload[1] = cmd->subtype;
            plen = 2;
            break;
        }
    }

    /* [FLAGS-ERROR-0910] S04: "失敗は FLAGS=RESPONSE|ERROR, STATUS≠0" */
    h500_rs422_send(cmd->src,
                    H500_FLAG_RESPONSE |
                        (payload[0] != H500_STATUS_OK ? H500_FLAG_ERROR : 0),
                    H500_TYPE_STATUS, cmd->subtype,
                    cmd->seq, payload, (uint16_t)plen);
}

/* L1 TYPE_CONTROL (0x01): 输出/音量/复位/环回。
 *   SUB_SET_OUTPUT (0x01): M→N, 6B output_req
 *   SUB_SET_VOLUME (0x02): M→N, 5B volume_req
 *   SUB_RESET_NODE (0x03): M→N, 5B reset_req, ACK 后复位
 *   SUB_LOOPBACK_START (0x04): M→N, 5B loop_req
 *   SUB_LOOPBACK_STOP  (0x05): M→N, 2B TXN_ID
 * 合并 legacy reset / volume / mute / loopback。
 * legacy CALL_ACK/END/NACK / DEVICE.TERMINAL/LED 在 L1 无直接对应,
 * T0 暂不处理（main_loop 不路由）, TODO T1 设计 L1 通话/设备控制 ABI。 */

/* ---- [SET-OUTPUT-0910] S04 01/01 CONTROL.SET_OUTPUT (6B output_req) ----
 * ABI: off0-1 TXN_ID16, off2 OUTPUT_ID8(1=lamp,2=buzzer,3=amp-enable),
 *      off3 VALUE8(0=off,1=on), off4-5 DURATION_MS16 LE (0=latch)。
 * 响应: 2B {STATUS,DETAIL} (S04:228 duplicate-suppression 示例 {00,00})。
 * 执行器映射 (Rev.A 台架, 正式 lamp/buzzer 驱动待 EVT):
 *   1=lamp → LED1(GPIO47); 2=buzzer → 未实装(ERR_RANGE); 3=amp-enable → GPIO21。
 * DURATION≠0 到期自动恢复默认态 (lamp/buzzer=off, amp=on 音频常态)。 */
#define H500_SET_OUTPUT_MAX  4   /* OUTPUT_ID 1..3, 下标 0 未用 */
static esp_timer_handle_t s_out_timer[H500_SET_OUTPUT_MAX];

static void output_apply(uint8_t id, uint8_t value)
{
    switch (id) {
        // GPIO47 is now a latched assigned-ID indicator, not a temporary lamp.
        // SET_OUTPUT duration expiry must not extinguish an assigned node.
        case 1: {
            uint8_t node_id = h500_config_get_node_id();
            h500_led_set(H500_LED_1,
                node_id >= H500_NODE_ID_MIN && node_id <= H500_NODE_ID_MAX);
            break;
        }
        case 3: h500_amp_enable(value != 0);          break;
        default: break;                               /* 2=buzzer 未实装 */
    }
}

static void output_timer_cb(void *arg)
{
    uint8_t id = (uint8_t)(uintptr_t)arg;
    output_apply(id, (id == 3) ? 1u : 0u);   /* 到期恢复默认: lamp/buzzer=off, amp=on */
}

static void output_arm_timer(uint8_t id, uint32_t dur_ms)
{
    if (id >= H500_SET_OUTPUT_MAX) return;
    if (dur_ms == 0) {                        /* latch: 撤销已有恢复定时器 */
        if (s_out_timer[id]) esp_timer_stop(s_out_timer[id]);
        return;
    }
    const esp_timer_create_args_t ta = {
        .callback = &output_timer_cb,
        .name = "set_output",
        .arg = (void *)(uintptr_t)id,
    };
    if (!s_out_timer[id]) {
        if (esp_timer_create(&ta, &s_out_timer[id]) != ESP_OK) return;
    } else {
        esp_timer_stop(s_out_timer[id]);
    }
    esp_timer_start_once(s_out_timer[id], (uint64_t)dur_ms * 1000ULL);
}

/* ---- [TXN-CACHE-0910] 应用事务缓存 (S04 §4: SRC+TXN_ID 32 条/10min) ----
 * 同 TXN 同 body → 回缓存结果 (不重执行); 同 TXN 异 body → ERR_DUP_TXN。
 * SET_OUTPUT 旗舰接入 (S09 Mandatory); OTA/RESET 重发窗由传输级缓存覆盖。 */
#define H500_TXN_MAX      32
#define H500_TXN_TTL_MS   600000u
#define H500_TXN_BODY_MAX 8u
typedef struct {
    bool     used;
    uint32_t ms;
    uint16_t txn;
    uint8_t  body_len;
    uint8_t  body[H500_TXN_BODY_MAX];
    uint8_t  rsp[2];
} txn_ent_t;
static txn_ent_t s_txn[H500_TXN_MAX];
static int       s_txn_next = 0;

typedef enum { TXN_MISS = 0, TXN_SAME, TXN_DIFF } txn_hit_t;

static txn_hit_t txn_cache_lookup(uint16_t txn, const uint8_t *body,
                                  uint8_t blen, uint8_t *out_rsp)
{
    uint32_t now = (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);
    for (int i = 0; i < H500_TXN_MAX; i++) {
        if (!s_txn[i].used || s_txn[i].txn != txn) continue;
        if ((uint32_t)(now - s_txn[i].ms) >= H500_TXN_TTL_MS) return TXN_MISS;
        if (s_txn[i].body_len == blen &&
            memcmp(s_txn[i].body, body, blen) == 0) {
            memcpy(out_rsp, s_txn[i].rsp, 2);
            return TXN_SAME;
        }
        return TXN_DIFF;
    }
    return TXN_MISS;
}

static void txn_cache_store(uint16_t txn, const uint8_t *body, uint8_t blen,
                            const uint8_t *rsp)
{
    if (blen > H500_TXN_BODY_MAX) blen = H500_TXN_BODY_MAX;
    int slot = -1;
    for (int i = 0; i < H500_TXN_MAX; i++) {
        if (s_txn[i].used && s_txn[i].txn == txn) { slot = i; break; }
        if (slot < 0 && !s_txn[i].used) slot = i;
    }
    if (slot < 0) slot = s_txn_next++ % H500_TXN_MAX;
    s_txn[slot].used     = true;
    s_txn[slot].ms       = (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);
    s_txn[slot].txn      = txn;
    s_txn[slot].body_len = blen;
    memcpy(s_txn[slot].body, body, blen);
    memcpy(s_txn[slot].rsp, rsp, 2);
}

static void handle_control(const h500_cmd_t *cmd)
{
    if(cmd->subtype == H500_SUB_BUTTON_SOUND) {
        if(cmd->src==H500_ADDR_MAIN && (cmd->len==1 || cmd->len==2) && cmd->payload[0]<=1 &&
                (cmd->len==1 || cmd->payload[1]<=5)) {
            h500_audio_button_sound_level(cmd->len==2?cmd->payload[1]:3);
            h500_audio_button_sound_enable(cmd->payload[0]!=0);
        }
        return;
    }
    if (cmd->subtype == H500_SUB_AI_CALL_PAUSE) {
        // This explicit broadcast exception never responds: avoid 16-node ACK collision.
        if (cmd->src == H500_ADDR_MAIN && cmd->dst == H500_ADDR_BROADCAST && cmd->len == 2) {
            uint16_t lease = (uint16_t)cmd->payload[0] | ((uint16_t)cmd->payload[1] << 8);
            if (lease <= 10000u) {
                h500_ai_call_pause(lease); h500_device_call_busy_lease(lease);
                portENTER_CRITICAL(&s_master_settings_lock);
                s_master_settings.ai_seen=true;s_master_settings.ai_lease=lease;
                s_master_settings.ai_ms=master_settings_now_ms();
                portEXIT_CRITICAL(&s_master_settings_lock);
            }
        }
        return;
    }
    switch (cmd->subtype) {
        case H500_SUB_SET_OUTPUT: {
            if (cmd->len < 6) {
                uint8_t nack[2] = { H500_STATUS_ERR_LENGTH, 0x01 };
                h500_rs422_send(cmd->src,
                                H500_FLAG_RESPONSE | H500_FLAG_ERROR,
                                H500_TYPE_CONTROL, H500_SUB_SET_OUTPUT,
                                cmd->seq, nack, sizeof(nack));
                break;
            }
            uint16_t txn_id = (uint16_t)(cmd->payload[0] |
                                         (cmd->payload[1] << 8));
            uint8_t output_id = cmd->payload[2];
            uint8_t value     = cmd->payload[3];
            uint16_t dur_ms   = (uint16_t)(cmd->payload[4] |
                                           (cmd->payload[5] << 8));

            /* [TXN-CACHE-0910] 同 TXN 同 body → 重放缓存结果 (不重执行);
             * 同 TXN 异 body → ERR_DUP_TXN (S04 §4 应用事务抑制) */
            uint8_t rsp[2];
            uint8_t rsp_flags;
            txn_hit_t hit = txn_cache_lookup(txn_id, cmd->payload, 6, rsp);
            if (hit == TXN_SAME) {
                rsp_flags = H500_FLAG_RESPONSE |
                            (rsp[0] != H500_STATUS_OK ? H500_FLAG_ERROR : 0);
                H500_LOGI(LOG_APP, "SET_OUTPUT txn=0x%04x cache -> replay %02x%02x",
                          txn_id, rsp[0], rsp[1]);
            } else {
                if (hit == TXN_DIFF) {
                    H500_LOGW(LOG_APP, "SET_OUTPUT txn=0x%04x body conflict -> ERR_DUP_TXN",
                              txn_id);
                    rsp[0] = H500_STATUS_ERR_DUP_TXN;
                    rsp[1] = output_id;
                } else {
                    /* 状态门: IDLE/ECO_PENDING/ACTIVE_CALL 允许 (注册表字面
                     * IDLE,CALL; ECO_PENDING 按 S08 lamp-latch 流程扩展, 记 CCB)。 */
                    h500_state_t st = h500_device_get_state();
                    if (st != H500_STATE_IDLE && st != H500_STATE_ACTIVE_CALL &&
                        st != H500_STATE_ECO_PENDING) {
                        rsp[0] = H500_STATUS_ERR_STATE;
                        rsp[1] = 0x01;
                    } else if (output_id == 0 ||
                               output_id >= H500_SET_OUTPUT_MAX || value > 1) {
                        rsp[0] = H500_STATUS_ERR_RANGE;
                        rsp[1] = output_id;
                    } else if (output_id == 2) {
                        /* buzzer 未实装 (Rev.A) → ERR_RANGE, DETAIL 带 OUTPUT_ID */
                        H500_LOGW(LOG_APP, "SET_OUTPUT buzzer not fitted");
                        rsp[0] = H500_STATUS_ERR_RANGE;
                        rsp[1] = output_id;
                    } else {
                        output_apply(output_id, value);
                        output_arm_timer(output_id, dur_ms);
                        H500_LOGI(LOG_APP, "SET_OUTPUT out=%u val=%u dur=%ums txn=0x%04x",
                                  output_id, value, dur_ms, txn_id);
                        rsp[0] = H500_STATUS_OK;
                        rsp[1] = 0;
                    }
                }
                rsp_flags = H500_FLAG_RESPONSE |
                            (rsp[0] != H500_STATUS_OK ? H500_FLAG_ERROR : 0);
                txn_cache_store(txn_id, cmd->payload, 6, rsp);
            }
            h500_rs422_send(cmd->src, rsp_flags,
                            H500_TYPE_CONTROL, H500_SUB_SET_OUTPUT,
                            cmd->seq, rsp, sizeof(rsp));
            break;
        }
        case H500_SUB_RESET_NODE: {
            /* [RESET-5B-0924] 对齐 v1.4.4 S04 命令表 01/03 + §6 reset_req 5B:
             *   TXN_ID(2B LE) + REASON(1B) + DELAY_MS(2B LE, 100..5000ms)。
             *   ACK(2B STATUS+DETAIL, echo seq) 后按 DELAY_MS 延时复位;
             *   DELAY_MS 出范围 → ERR_RANGE 拒绝不复位。
             *   len<5 兼容旧调试工具: 原 T0 行为 (ACK 后 100ms 复位)。
             * [IN_CALL-GATE-0903] 规约 §9.2 命令矩阵: IN_CALL 禁 reset。
             *   通话中收到 RESET → ERR_STATE 拒绝(不复位), 防误发当场断话。 */
            if (h500_device_get_state() == H500_STATE_ACTIVE_CALL) {
                H500_LOGW(LOG_APP, "RESET_NODE rejected: audio call active");
                uint8_t st[2] = { H500_STATUS_ERR_STATE, 0 };
                h500_rs422_send(cmd->src,
                                H500_FLAG_RESPONSE | H500_FLAG_ERROR,
                                H500_TYPE_CONTROL, H500_SUB_RESET_NODE,
                                cmd->seq, st, sizeof(st));
                break;
            }
            uint8_t st[2] = { H500_STATUS_OK, 0 };
            uint32_t delay_ms = 100;   /* 旧载荷兼容默认 = 原 T0 行为 */
            if (cmd->len >= 5) {
                uint16_t txn = (uint16_t)(cmd->payload[0] |
                                          ((uint16_t)cmd->payload[1] << 8));
                /* payload[2]=REASON (主机侧语义, 节点仅记录) */
                uint16_t req_ms = (uint16_t)(cmd->payload[3] |
                                             ((uint16_t)cmd->payload[4] << 8));
                if (req_ms < 100 || req_ms > 5000) {
                    H500_LOGW(LOG_APP, "RESET_NODE rejected: DELAY_MS=%u "
                              "out of 100..5000", req_ms);
                    st[0] = H500_STATUS_ERR_RANGE;
                    st[1] = 1;   /* detail 1: DELAY_MS 范围错 */
                    h500_rs422_send(cmd->src,
                                    H500_FLAG_RESPONSE | H500_FLAG_ERROR,
                                    H500_TYPE_CONTROL, H500_SUB_RESET_NODE,
                                    cmd->seq, st, sizeof(st));
                    break;
                }
                delay_ms = req_ms;
                H500_LOGW(LOG_APP, "Remote reset (RESET_NODE) txn=0x%04x "
                          "reason=%u delay=%ums, seq=%u",
                          txn, cmd->payload[2], delay_ms, cmd->seq);
            } else {
                H500_LOGW(LOG_APP, "Remote reset (RESET_NODE legacy len=%u), "
                          "seq=%u", cmd->len, cmd->seq);
            }
            h500_rs422_send(cmd->src, H500_FLAG_RESPONSE,
                            H500_TYPE_CONTROL, H500_SUB_RESET_NODE,
                            cmd->seq, st, sizeof(st));
            /* ACK flush 窗口 ≥100ms (delay_ms 下限) → esp_timer one-shot
             * 复位; stop+start 使重复 RESET 幂等 (窗口顺延不双触发)。 */
            if (s_reset_timer == NULL) {
                const esp_timer_create_args_t targs = {
                    .callback = reset_restart_cb,
                    .name = "reset_rst",
                };
                if (esp_timer_create(&targs, &s_reset_timer) != ESP_OK) {
                    s_reset_timer = NULL;
                }
            }
            if (s_reset_timer != NULL) {
                esp_timer_stop(s_reset_timer);   /* 未启动时返回错, 无害 */
                esp_timer_start_once(s_reset_timer,
                                     (uint64_t)delay_ms * 1000ULL);
            } else {
                /* esp_timer 创建失败 (罕见): 退回旧阻塞路径 */
                vTaskDelay(pdMS_TO_TICKS(delay_ms));
                esp_restart();
            }
            break;
        }
        case H500_SUB_SET_VOLUME: {
            /* [VOL-5B 2026-08-31] 对齐 v1.4.4 S04 命令注册表 5B volume_req:
             *   TXN_ID(2B LE) + VOLUME_PCT(1B 0..100) + RAMP_MS(2B LE 0..5000)
             *   响应: ACK(STATUS_OK, echo seq); 允许状态 IDLE/CALL。
             *   [VOL-RAMP-0903] RAMP_MS 已实现: audio_service Q8 定点按 20ms
             *   帧节拍线性渐变(feed_dl_pcm 步进), 不再瞬时跳变。
             *   兼容旧 1B payload(h500_host 调试工具), 不回 ACK。 */
            if (cmd->len >= 5) {
                uint16_t txn    = (uint16_t)(cmd->payload[0] |
                                             ((uint16_t)cmd->payload[1] << 8));
                uint8_t  pct    = cmd->payload[2];
                uint16_t ramp   = (uint16_t)(cmd->payload[3] |
                                             ((uint16_t)cmd->payload[4] << 8));
                if (ramp > 5000) ramp = 5000;   /* 规约上限钳位 */
                h500_audio_set_volume_ramp(pct, ramp);
                H500_LOGI(LOG_AUDIO, "SET_VOLUME txn=%u vol=%u%% ramp=%ums",
                          txn, pct, ramp);
                uint8_t st = H500_STATUS_OK;
                h500_rs422_send(cmd->src, H500_FLAG_RESPONSE,
                                H500_TYPE_CONTROL, H500_SUB_SET_VOLUME,
                                cmd->seq, &st, 1);
            } else if (cmd->len >= 1) {
                h500_audio_set_volume(cmd->payload[0]);
                H500_LOGI(LOG_AUDIO, "Volume=%d%% (legacy 1B)", cmd->payload[0]);
            }
            break;
        }
        case H500_SUB_LOOPBACK_START: {
            /* [LB-0915] S04:91 01/04 5B loop_req, ACK。T0 语义: 立即单次
             * 环回测量 (diag); 响应 2B {STATUS,DETAIL} (DETAIL=0 pass/1
             * fail), RMS 明细保留日志; loop_req 字段解析(TXN/codec/rate)与
             * 持续环回模式留 T1。 */
            if (cmd->len < 5) {
                uint8_t er[2] = { H500_STATUS_ERR_LENGTH, 0 };
                h500_rs422_send(cmd->src,
                                H500_FLAG_RESPONSE | H500_FLAG_ERROR,
                                H500_TYPE_CONTROL, cmd->subtype,
                                cmd->seq, er, sizeof(er));
                break;
            }
            /* [DIAG-SPEC-0916] 状态门禁: S04:91 IDLE-only + S06:322
             * DIA-03 "no call/event" — 会话中自诊断会污染音频通路。 */
            {
                h500_state_t st = h500_device_get_state();
                if (st != H500_STATE_IDLE && st != H500_STATE_INIT) {
                    uint8_t er[2] = { H500_STATUS_ERR_STATE, (uint8_t)st };
                    h500_rs422_send(cmd->src,
                                    H500_FLAG_RESPONSE | H500_FLAG_ERROR,
                                    H500_TYPE_CONTROL, cmd->subtype,
                                    cmd->seq, er, sizeof(er));
                    H500_LOGW(LOG_APP, "[DIAG] LOOPBACK rejected: state=%d", (int)st);
                    break;
                }
            }
            h500_audio_loopback_t lb;
            h500_diag_audio_loopback(&lb);
            uint8_t resp[2] = { H500_STATUS_OK, lb.pass ? 0 : 1 };
            h500_rs422_send(cmd->src, H500_FLAG_RESPONSE,
                            H500_TYPE_CONTROL, H500_SUB_LOOPBACK_START,
                            cmd->seq, resp, sizeof(resp));
            H500_LOGI(LOG_APP, "[DIAG] audio LB: pass=%d L=%ddBFS R=%ddBFS",
                      lb.pass ? 1 : 0, lb.mic_rms_l_dbfs, lb.mic_rms_r_dbfs);
            break;
        }
        case H500_SUB_LOOPBACK_STOP: {
            /* [LB-0915] S04:92 01/05 2B TXN_ID, ACK。T0 环回为单次测量型
             * (无持续状态) → 幂等 ACK; 持续环回 (T1) 实装后在此撤销。 */
            if (cmd->len < 2) {
                uint8_t er[2] = { H500_STATUS_ERR_LENGTH, 0 };
                h500_rs422_send(cmd->src,
                                H500_FLAG_RESPONSE | H500_FLAG_ERROR,
                                H500_TYPE_CONTROL, cmd->subtype,
                                cmd->seq, er, sizeof(er));
                break;
            }
            uint8_t resp[2] = { H500_STATUS_OK, 0 };
            h500_rs422_send(cmd->src, H500_FLAG_RESPONSE,
                            H500_TYPE_CONTROL, H500_SUB_LOOPBACK_STOP,
                            cmd->seq, resp, sizeof(resp));
            break;
        }
        default:
            /* [NACK-0910] S04 §3/§12: 未知 valid request 必须 NACK, 禁止静默。
             * legacy CALL_ACK/END/NACK / DEVICE.TERMINAL/LED / AUDIO.MUTE
             * 在 L1 无直接对应, 同样回 ERR_COMMAND (主机按 capability 不发)。 */
            H500_LOGW(LOG_APP, "CONTROL subtype=0x%02x unhandled -> ERR_COMMAND",
                      cmd->subtype);
            {
                uint8_t nack[2] = { H500_STATUS_ERR_COMMAND, cmd->subtype };
                h500_rs422_send(cmd->src,
                                H500_FLAG_RESPONSE | H500_FLAG_ERROR,
                                H500_TYPE_CONTROL, cmd->subtype,
                                cmd->seq, nack, sizeof(nack));
            }
            break;
    }
}

/* L1 TYPE_AUDIO (0x03): 音频流控制（DATA 在 fast path 已处理）。
 *   SUB_AUDIO_OPEN  (0x01): M→N, 10B audio_open（session/codec/sample_rate/...）
 *   SUB_AUDIO_CLOSE (0x02): M→N, 3B session+reason
 *   SUB_AUDIO_DATA  (0x03): BI-DIR, 170B（已在 on_rs422_cmd fast path 处理）
 *   SUB_AUDIO_STATE_SYNC (0x04): BI-DIR, 10B codec_state
 *   SUB_AUDIO_STATS (0x05): N→M, 12B audio_stats
 * legacy AUDIO.MUTE/VOLUME 迁到 TYPE_CONTROL.SET_VOLUME, AUDIO.START/STOP
 * 在 L1 对应 AUDIO.OPEN/CLOSE。T0: OPEN/CLOSE 仅记日志, 播放由 ringbuf 自管理。 */
static void handle_audio_ctrl(const h500_cmd_t *cmd)
{
    switch (cmd->subtype) {
        case H500_SUB_AUDIO_LOCAL_WAV: {
            esp_err_t result=ESP_ERR_INVALID_ARG;
            uint16_t requested=cmd->len>=2?((uint16_t)cmd->payload[0]|((uint16_t)cmd->payload[1]<<8)):0;
            uint16_t current=h500_audio_get_session();
            if(cmd->len==5 && requested==current)
                result=h500_local_wav_command(cmd->payload[2],cmd->payload[3],cmd->payload[4]);
            if(result!=ESP_OK)
                H500_LOGW(LOG_AUDIO,"LOCAL WAV response error src=0x%02x seq=%u len=%u requested_session=0x%04x current_session=0x%04x err=%s(0x%x)",
                          cmd->src,cmd->seq,cmd->len,requested,current,esp_err_to_name(result),(unsigned)result);
            uint8_t reply[2]={result==ESP_OK?H500_STATUS_OK:H500_STATUS_ERR_COMMAND,0};
            esp_err_t tx=h500_rs422_send(cmd->src,H500_FLAG_RESPONSE,H500_TYPE_AUDIO,H500_SUB_AUDIO_LOCAL_WAV,cmd->seq,reply,sizeof(reply));
            if(tx!=ESP_OK) H500_LOGW(LOG_AUDIO,"LOCAL WAV response TX failed src=0x%02x seq=%u err=%s",cmd->src,cmd->seq,esp_err_to_name(tx));
            break;
        }
        case H500_SUB_AUDIO_OPEN: {
            /* L1 audio_open (10B): off0 SESSION_ID16, off2 DIRECTION_MASK8,
             *   off3 CODEC8, off4 SAMPLE_RATE_HZ16, off6 FRAME_MS8,
             *   off7 JITTER_FRAMES8, off8 PRE_ROLL_MS16
             * [L1-FIX] 完整字段校验 + DIRECTION_MASK 解析 (§6.4) */
            if (cmd->len < 10) {
                H500_LOGW(LOG_AUDIO, "AUDIO.OPEN too short: len=%u", cmd->len);
                /* audio_open_rsp (6B): STATUS=ERR_LENGTH, DETAIL=0x06 */
                uint8_t rsp[6] = { H500_STATUS_ERR_LENGTH, 0x06, 0, 0, 0, 0 };
                h500_rs422_send(cmd->src,
                                H500_FLAG_RESPONSE | H500_FLAG_ERROR,
                                H500_TYPE_AUDIO, H500_SUB_AUDIO_OPEN,
                                cmd->seq, rsp, sizeof(rsp));
                break;
            }
            uint16_t session_id = (uint16_t)cmd->payload[0] |
                                  ((uint16_t)cmd->payload[1] << 8);
            uint8_t  direction_mask = cmd->payload[2];
            uint8_t  codec          = cmd->payload[3];
            uint16_t sample_rate    = (uint16_t)cmd->payload[4] |
                                      ((uint16_t)cmd->payload[5] << 8);
            uint8_t  frame_ms       = cmd->payload[6];
            uint8_t  jitter_frames  = cmd->payload[7];
            uint16_t pre_roll_ms    = (uint16_t)cmd->payload[8] |
                                      ((uint16_t)cmd->payload[9] << 8);

            /* [L1-VALIDATE] 严格校验 (§6.4 audio_open 字段约束):
             *   session≠0; direction bit0 DL/bit1 UL (mask 0x03 内, 至少一位置位);
             *   codec=1 (IMA-ADPCM4); sample_rate=16000; frame_ms=20。
             *   校验失败返回 audio_open_rsp (STATUS=ERR_RANGE), 不进 CALLING, 不 set_session。 */
            uint8_t status = H500_STATUS_OK;
            uint8_t detail = 0;
            if (h500_config_mgr_service_baud()) {
                /* [CONFIG §6.8] service 波特率 (115200) 禁音频会话 */
                status = H500_STATUS_ERR_STATE; detail = 0x07;
            } else if (session_id == 0) {
                status = H500_STATUS_ERR_RANGE; detail = 0x01;  /* SESSION_ID 为 0 */
            } else if (direction_mask == 0 || (direction_mask & ~0x03) != 0) {
                status = H500_STATUS_ERR_RANGE; detail = 0x02;  /* DIRECTION_MASK 非法 */
            } else if (codec != 0x01) {
                status = H500_STATUS_ERR_RANGE; detail = 0x03;  /* CODEC 不支持 (仅 IMA-ADPCM4=1) */
            } else if (sample_rate != 16000) {
                status = H500_STATUS_ERR_RANGE; detail = 0x04;  /* SAMPLE_RATE 不支持 (仅 16000) */
            } else if (frame_ms != 20) {
                status = H500_STATUS_ERR_RANGE; detail = 0x05;  /* FRAME_MS 不支持 (仅 20) */
            } else if (h500_ota_in_progress()) {
                /* [IN_CALL-GATE-0903] 规约 merge 阻断清单: "audio 进行中 OTA"。
                 *   OTA RX/VERIFY/READY 期间拒绝新音频会话 (与 OTA BEGIN 拒通话对称)。 */
                status = H500_STATUS_ERR_STATE; detail = 0x08;  /* OTA 进行中 */
            } else if (pre_roll_ms != 0 && pre_roll_ms != 3000) {
                /* [PTI-CR-001-0911] AAI-006 §10: PRE_ROLL_MS 严格二值 {0,3000} —
                 *   0 = live-from-now (会话 L), 3000 = 历史缓冲可用 (会话 P)。
                 *   旧"<3000 告警放行"废除 (0905 联调期上游发 60, 主机已对齐 0)。 */
                status = H500_STATUS_ERR_RANGE; detail = 0x09;  /* PRE_ROLL_MS 非法 */
            } else if (pre_roll_ms == 3000 && direction_mask != 0x02) {
                /* 会话 P 必须 UL 单工 (AAI-006 §10 T1: dir=UL, 无 DL)。 */
                status = H500_STATUS_ERR_RANGE; detail = 0x0A;  /* PRE_ROLL=3000 要求 dir=UL */
            }

            /* [L1-WARN] 软校验: 仅 warning 不拒绝。
             *   [PRE-ROLL-0911] PRE_ROLL_MS 已改 PTI-CR-001 严格校验 (见上),
             *   旧 [PRE-ROLL-REVERT 2026-08-28] 的 backlog 同流回放方案废弃,
             *   新方案 = 两段式会话 (设计稿 09-v1.4/Pre-roll两段式会话设计方案.md)。 */
            if (status == H500_STATUS_OK && jitter_frames != 3) {
                H500_LOGW(LOG_AUDIO, "AUDIO.OPEN JITTER_FRAMES=%u != 3 (protocol), accepted with warning",
                          jitter_frames);
            }

            if (status != H500_STATUS_OK) {
                H500_LOGW(LOG_AUDIO, "AUDIO.OPEN rejected: status=0x%02x detail=0x%02x "
                          "(session=%u dir=0x%02x codec=%u rate=%u frame=%u)",
                          status, detail, session_id, direction_mask,
                          codec, sample_rate, frame_ms);
                /* audio_open_rsp (6B): STATUS+DETAIL+SESSION_ID16(0)+ACCEPTED_DIR8(0)+CODEC8(0) */
                uint8_t rsp[6] = { status, detail, 0, 0, 0, 0 };
                h500_rs422_send(cmd->src,
                                H500_FLAG_RESPONSE | H500_FLAG_ERROR,
                                H500_TYPE_AUDIO, H500_SUB_AUDIO_OPEN,
                                cmd->seq, rsp, sizeof(rsp));
                break;
            }

            /* audio_open_rsp (6B): STATUS+DETAIL+SESSION_ID16+ACCEPTED_DIR8+CODEC8
             * [L1-FIX] ACCEPTED_DIR 按 DIRECTION_MASK 回显 (§6.4: accepted values 必须 equal request)
             * 不再固定 0x03, 避免 DL-only 请求时声称支持 UL。
             * [OPEN-ACK-FIRST 0905h] ACK 移到 set_session（AEC/AGC/重采样/codec 重初始化）
             * 之前：实测开讲后 ~1.5s 上电瞬态会扰乱自身 RS422 接收，ACK 落在瞬态窗内
             * 丢失/被扰 → 主机判失败重试（曾留幽灵会话、载荷被扰成乱码 NACK）。 */
            uint8_t rsp[6] = {
                H500_STATUS_OK, 0,
                (uint8_t)(session_id & 0xFF),
                (uint8_t)((session_id >> 8) & 0xFF),
                direction_mask,  /* ACCEPTED_DIR: 回显请求方向 (0x01 DL / 0x02 UL / 0x03 FDX) */
                codec,           /* CODEC: 回显请求 codec */
            };
            // RX can replace the slow-command mailbox during audio preparation.
            const uint8_t open_src=cmd->src;
            const uint16_t open_seq=cmd->seq;
            const uint8_t open_options=cmd->len==11?cmd->payload[10]:0;
            h500_audio_set_session(session_id, direction_mask);
            if(direction_mask==0x03 && (open_options&1))
                h500_audio_set_wav_diagnostic(true);
            if(open_options&2)h500_local_wav_hold();
            /* [PREROLL-0911] 会话 P: 绑定优先片泵 (AAI-006 §10 T1/T2)。
             *   后续时序: 主机 SYNC_ONLY grant → 节点 STATE_SYNC×2 (片首帧
             *   predictor/index/counter 锚点) → 48 帧优先片 (PRE_ROLL flag,
             *   grant 驱动逐帧) → 主机 CLOSE (T4, 1.92s 硬限) → 会话 L
             *   (T5, PRE_ROLL_MS=0, live 从当前点起步)。 */
            if (pre_roll_ms == 3000) {
                h500_audio_preroll_session_begin(session_id);
            }
            /* [STATE-FLOW] AUDIO.OPEN 触发 ECO_PENDING → ACTIVE_CALL (§3.1/§9.2)。
             *   按钮按下时设 ECO_PENDING (等待 OPEN 中间态, 不上行);
             *   主机 AUDIO.OPEN 到达后正式进入通话态, 上行门控放开 (双保险1 L193)。 */
            h500_device_set_state(H500_STATE_ACTIVE_CALL);
            /* [HJ-20261027-RS422-LED-EVENTS] Start original call-event blinking
             *   LED2 (GPIO48) 是下游供电指示, 不在此处切换 */
            h500_device_start_led_blink();

            H500_LOGI(LOG_AUDIO, "AUDIO.OPEN ok: session=0x%04x dir=0x%02x(%s%s) codec=%u rate=%u frame=%u pre_roll=%u%s build=" H500_APP_BUILD,
                      session_id, direction_mask,
                      (direction_mask & 0x01) ? "DL" : "",
                      (direction_mask & 0x02) ? "+UL" : "",
                      codec, sample_rate, frame_ms, pre_roll_ms,
                      (pre_roll_ms == 3000) ? " (session P: 48-frame priority slice)" : "");
            /* [DEDUP-RESET-0916] 新会话 = SEQ 域重开, 清 RX-DEDUP 水位
             * (跨主机进程 SEQ 回退 <512 重同步阈值时单调门会拦整个会话 DL)。 */
            h500_rs422_dedup_reset();
            // ACK means the session and local-WAV ownership are ready.
            h500_rs422_send(open_src,H500_FLAG_RESPONSE,H500_TYPE_AUDIO,
                            H500_SUB_AUDIO_OPEN,open_seq,rsp,sizeof(rsp));
            break;
        }
        case H500_SUB_AUDIO_CLOSE: {
            /* L1 audio_close (3B): off0 SESSION_ID16, off2 REASON8 */
            uint16_t close_sess = (cmd->len >= 2)
                ? (uint16_t)(cmd->payload[0] | ((uint16_t)cmd->payload[1] << 8))
                : 0xFFFF;
            H500_LOGI(LOG_AUDIO, "AUDIO.CLOSE: session=%04x reason=%d",
                      close_sess, (cmd->len >= 3) ? cmd->payload[2] : -1);
            /* [FDX-STATS 2026-09-02] 会话收发统计快照, 用于与主机端
             * [FDX-SUMMARY] 对照判定双向丢帧:
             *   DL 丢帧 = 主机 sent - 本机 rx_frames
             *   UL 丢帧 = 本机 tx_frames - 主机 UL-RX
             * [FDX-SNAP-0927] 块体抽为 h500_app_dump_fdx_stats() 共享——
             * LOSS-CLOSE (节点自拆会话) 路径同样要在 clear 前留档。 */
            h500_app_dump_fdx_stats();
            H500_LOGI(LOG_AUDIO, "[UL-POST] ok=%u gate_state=%u gate_ota=%u qfail=%u "
                      "(节点编码侧 fps 探针见 [UL-FPS])",
                      s_post_ok, s_post_gate_state, s_post_gate_ota, s_uplink_drop);
            s_post_ok = 0; s_post_gate_state = 0; s_post_gate_ota = 0; s_uplink_drop = 0;
            h500_audio_clear_session();
            /* [IDEM-CLOSE-FLUSH-0911c] 会话结束即清 AUDIO 幂等条目:
             * 60s 内同 SEQ 的新 OPEN 不再被缓存 ACK 回放 (详见 rs422_service.c) */
            h500_rs422_idem_flush_audio();
            /* [L1-STATE] AUDIO.CLOSE 回 IDLE 状态 (§9.2):
             *   ACK 后 amp/capture 整理, 终端回到 ONLINE_IDLE。
             * [HJ-20261027-RS422-LED-EVENTS] Call end stops blinking and restores the steady status LED */
            h500_device_end_call();
            /* ACK (2B STATUS+DETAIL) */
            uint8_t rsp[2] = { H500_STATUS_OK, 0 };
            h500_rs422_send(cmd->src, H500_FLAG_RESPONSE,
                            H500_TYPE_AUDIO, H500_SUB_AUDIO_CLOSE,
                            cmd->seq, rsp, sizeof(rsp));
            H500_LOGI(LOG_AUDIO, "AUDIO.CLOSE ack sent: dst=0x%02x seq=%d",
                      cmd->src, cmd->seq);
            /* [STACK-STATS-0916] 会话场景水位 (CLOSE 后 = 会话峰值留痕)。
             * [STACK-QUIET-0920] 基线 (三场景) 0916 已采完 (评估 §2.11 引用即该批);
             * 高频挂点收进 CONFIG_H500_LOG_PROBES (默认关, 与 UL-FPS/DL-PROBE 同
             * 开关 [QUIET-0915]), boot60s 保留 (每 boot 一次 = 长期抽样点) */
#ifdef CONFIG_H500_LOG_PROBES
            h500_stack_stats_dump("close");
#endif
            break;
        }
        case H500_SUB_AUDIO_STATE_SYNC: {
            /* [L1-STATE_SYNC] §7.3 SYNC_ONLY 超帧专用, 10B codec_state
             *   主机在会话开始/gap recovery 时发 STATE_SYNC×2, 显式同步 ADPCM
             *   解码器状态(predictor + step_index), 避免长时间丢帧后
             *   predictor drift → "中途波音"。该超帧禁止发 DATA。
             *   无 ACK (BI-DIR 单向同步, 非 REQ/ACK 模式) */
            H500_LOGI(LOG_AUDIO, "AUDIO.STATE_SYNC: len=%u", cmd->len);
            h500_audio_set_decoder_sync(cmd->payload, cmd->len);
            break;
        }
        default:
            /* [NACK-0910] 未知 AUDIO 子命令回 ERR_COMMAND (§3/§12 禁静默) */
            H500_LOGW(LOG_AUDIO, "AUDIO subtype=0x%02x unhandled -> ERR_COMMAND",
                      cmd->subtype);
            {
                uint8_t nack[2] = { H500_STATUS_ERR_COMMAND, cmd->subtype };
                h500_rs422_send(cmd->src,
                                H500_FLAG_RESPONSE | H500_FLAG_ERROR,
                                H500_TYPE_AUDIO, cmd->subtype,
                                cmd->seq, nack, sizeof(nack));
            }
            break;
    }
}

/* L1 TYPE_OTA (0x06): Dual-Bank OTA 升级（H500-PTI-004 v0.1 S04 第 5/6.4 节）.
 *   SUB_OTA_BEGIN     (0x01): M→N, 44B manifest        → ota_begin_rsp (6B)
 *   SUB_OTA_DATA      (0x02): M→N, 10+N, N≤256          → ota_status (12B)
 *   SUB_OTA_END       (0x03): M→N, 36B txn+sha256       → ota_status (12B, pending→verify)
 *   SUB_OTA_ACTIVATE  (0x04): M→N, 4B txn+delay_s      → ota_status (12B, →restart)
 *   SUB_OTA_ABORT     (0x05): M→N, 3B txn+reason       → ota_status (12B)
 *   SUB_OTA_STATUS    (0x06): M→N, 0B query            → ota_status (12B)
 * 各 handle_* 内部完成 LE 反序列化 + 响应发送（FLAGS=RESPONSE, SEQ echo）。 */
static void handle_ota(const h500_cmd_t *cmd)
{
    /* 不在此处做 busy 拦截: busy 期间 DATA/END 正常到达, 拦截会误判。
     * 各子命令合法性由 h500_ota_handle_* 内部 state 检查保证。 */
    /* [OTA-QUIET-0922] DATA 每块一条 2251 帧/次刷屏, 跳过;
     * BEGIN/END/ACTIVATE/ABORT 低频里程碑保留 */
    if (cmd->subtype != H500_SUB_OTA_DATA) {
        H500_LOGI(LOG_APP, "[DIAG-OTA] recv sub=0x%02x len=%u state=%d",
                  cmd->subtype, cmd->len, (int)h500_ota_get_state());
    }

    switch (cmd->subtype) {
        case H500_SUB_OTA_BEGIN:
            h500_ota_handle_begin(cmd);
            break;
        case H500_SUB_OTA_DATA:
            h500_ota_handle_data(cmd);
            break;
        case H500_SUB_OTA_END:
            h500_ota_handle_end(cmd);
            break;
        case H500_SUB_OTA_ACTIVATE:
            h500_ota_handle_activate(cmd);
            break;
        case H500_SUB_OTA_ABORT:
            h500_ota_handle_abort(cmd);
            break;
        case H500_SUB_OTA_STATUS:
            h500_ota_handle_status_query(cmd);
            break;
        default:
            /* [NACK-0910] 未知 OTA 子命令回 ERR_COMMAND (§3/§12 禁静默) */
            H500_LOGW(LOG_APP, "[DIAG-OTA] unknown subtype=0x%02x -> ERR_COMMAND",
                      cmd->subtype);
            {
                uint8_t nack[2] = { H500_STATUS_ERR_COMMAND, cmd->subtype };
                h500_rs422_send(cmd->src,
                                H500_FLAG_RESPONSE | H500_FLAG_ERROR,
                                H500_TYPE_OTA, cmd->subtype,
                                cmd->seq, nack, sizeof(nack));
            }
            break;
    }
}

/* L1 TYPE_DISCOVERY (0x08): 零配置 ID 分配 + Power Gating 透传
 *   SUB_DISCOVER   (0x01): M→ALL, 7B nonce+slots+slot_us → 终端 UNASSIGNED 时响应
 *   SUB_ANNOUNCE   (0x02): U→M, 19B identity, SRC=0xFE (终端发, 不收)
 *   SUB_ASSIGN_ID  (0x03): M→U, 13B uid+addr+slot → UID 匹配则接受
 *   SUB_UNASSIGN   (0x04): M→N, 10B txn+uid → ACK then reboot
 *
 * 实现委托到 device_mgr: Discovery 处理逻辑 (slot 计算、ANNOUNCE 构造发送、
 * UID 校验、NVS 保存、24V_OUT 透传、reboot) 都封装在 h500_device_handle_* 中。
 * h500_app 仅负责 NACK 响应 (REQ-006: valid request 失败时回 RESPONSE|ERROR)。 */
static void handle_discovery(const h500_cmd_t *cmd)
{
    if(h500_device_modify_active() && cmd->subtype!=H500_SUB_MODIFY) return;

    switch (cmd->subtype) {
        case H500_SUB_MODIFY: {
            if(cmd->src!=H500_ADDR_MAIN || cmd->dst!=H500_ADDR_BROADCAST) break;
            uint8_t rsp[21];
            if(h500_device_modify(cmd->payload,cmd->len,rsp))
                h500_rs422_send(H500_ADDR_MAIN,H500_FLAG_RESPONSE,H500_TYPE_DISCOVERY,
                    H500_SUB_MODIFY,cmd->seq,rsp,sizeof(rsp));
            break;
        }
        case H500_SUB_UID_FIRMWARE: {
            // Read-only, UID-targeted broadcast. Never reply for another UID.
            if (cmd->src != H500_ADDR_MAIN || cmd->dst != H500_ADDR_BROADCAST ||
                cmd->len != 8) break;
            uint64_t uid = 0;
            for (int i = 0; i < 8; ++i) uid |= (uint64_t)cmd->payload[i] << (8*i);
            if (uid == 0 || uid != h500_device_get_uid()) break;
            // 64B schema v1 + 3B optional chip temperature extension.
            uint8_t rsp[67] = {0};
            rsp[0] = H500_STATUS_OK;
            rsp[1] = h500_device_get_id();
            memcpy(rsp + 2, cmd->payload, 8);
            const esp_app_desc_t *desc = esp_app_get_description();
            memcpy(rsp + 10, desc->version, sizeof(desc->version));
            // Descriptor date/time fields reserve 16B each; wire fields are
            // bounded to "Oct 14 2026" / "17:30:00" plus their NUL terminators.
            memcpy(rsp + 42, desc->date, 12);
            memcpy(rsp + 54, desc->time, 9);
            rsp[63] = 1;
            // Optional extension: signed LE Q8.8 temperature + validity byte.
            int16_t temperature = 0;
            if (h500_diag_get_temperature_q8_8(&temperature)) {
                rsp[64] = (uint16_t)temperature & 0xff;
                rsp[65] = (uint16_t)temperature >> 8;
                rsp[66] = 1;
            }
            h500_rs422_send(H500_ADDR_MAIN, H500_FLAG_RESPONSE,
                H500_TYPE_DISCOVERY, H500_SUB_UID_FIRMWARE,
                cmd->seq, rsp, sizeof(rsp));
            break;
        }
        case H500_SUB_UID_FORCE_ID:
        case H500_SUB_UID_QUERY: {
            // UID-targeted broadcast: exactly one responder, non-targets silent.
            const bool force = cmd->subtype == H500_SUB_UID_FORCE_ID;
            if (cmd->src != H500_ADDR_MAIN || cmd->dst != H500_ADDR_BROADCAST ||
                cmd->len != (force ? 9 : 8)) break;
            uint64_t uid = 0;
            for (int i = 0; i < 8; ++i) uid |= (uint64_t)cmd->payload[i] << (8*i);
            if (uid == 0 || uid != h500_device_get_uid()) break;
            uint8_t rsp[16] = {0}; // status,id,uid64,hw16,fw32 (little endian)
            if (force && !h500_device_force_identity(cmd->payload[8]))
                rsp[0] = H500_STATUS_ERR_COMMAND;
            rsp[1] = h500_device_get_id();
            memcpy(rsp + 2, cmd->payload, 8);
            const esp_app_desc_t *desc = esp_app_get_description();
            memcpy(rsp + 12, desc->version, 4);
            h500_rs422_send(H500_ADDR_MAIN,
                H500_FLAG_RESPONSE | (rsp[0] ? H500_FLAG_ERROR : 0),
                H500_TYPE_DISCOVERY, cmd->subtype, cmd->seq, rsp, sizeof(rsp));
            break;
        }
        case H500_SUB_DISCOVER:
            /* M→ALL 广播, 终端 UNASSIGNED 时计算 slot 延时发 ANNOUNCE。
             *   已分配节点静默忽略 (device_mgr 内部检查)。 */
            h500_device_handle_discover(cmd->payload, cmd->len);
            break;

        case H500_SUB_ASSIGN_ID:
            /* M→U (DST=0xFE), ACK_REQ=1: 终端需回 RESPONSE。
             *   UID 匹配 → device_mgr 保存 node_id (g_dev.node_id=new_addr) +
             *     排程 reboot. h500_app 在此立即回 ACK, SRC=new_addr
             *     (协议 §12.4 "response from new addr")
             *   UID 不匹配 → 回 NACK (ERR_COMMAND) */
            if (h500_device_handle_assign_id(cmd->payload, cmd->len)) {
                /* 成功: ACK = RESPONSE flag, STATUS=OK, echo cmd->seq
                 *   h500_rs422_send 内部用 h500_device_get_id() 作 SRC = new_addr */
                uint8_t ack[2] = { H500_STATUS_OK, 0 };
                h500_rs422_send(H500_ADDR_MAIN,
                                H500_FLAG_RESPONSE,
                                H500_TYPE_DISCOVERY, H500_SUB_ASSIGN_ID,
                                cmd->seq, ack, sizeof(ack));
                H500_LOGI(LOG_APP, "ASSIGN_ID ACK sent (addr=0x%02x seq=%u)",
                          h500_device_get_id(), cmd->seq);
            } else {
                /* REQ-006: 失败 = FLAGS=RESPONSE|ERROR, STATUS=ERR_COMMAND(0x03) */
                uint8_t nack[2] = { H500_STATUS_ERR_COMMAND, 0 };
                h500_rs422_send(H500_ADDR_MAIN,
                                H500_FLAG_RESPONSE | H500_FLAG_ERROR,
                                H500_TYPE_DISCOVERY, H500_SUB_ASSIGN_ID,
                                cmd->seq, nack, sizeof(nack));
                H500_LOGW(LOG_APP, "ASSIGN_ID NACK (uid mismatch / bad payload)");
            }
            break;

        case H500_SUB_UNASSIGN:
            /* M→N (DST=node_id), ACK_REQ=1: 终端需回 RESPONSE。
             *   UID 匹配 → device_mgr 清 NVS + 关 24V/终端 + 排程 reboot,
             *     但保留 g_dev.node_id 内存值供此处 ACK SRC=old_id
             *     (协议 §12.4 "response from addr")。
             *   UID 不匹配 → 回 NACK (ERR_COMMAND) */
            if (h500_device_handle_unassign(cmd->payload, cmd->len)) {
                uint8_t ack[2] = { H500_STATUS_OK, 0 };
                h500_rs422_send(H500_ADDR_MAIN,
                                H500_FLAG_RESPONSE,
                                H500_TYPE_DISCOVERY, H500_SUB_UNASSIGN,
                                cmd->seq, ack, sizeof(ack));
                H500_LOGI(LOG_APP, "UNASSIGN ACK sent (addr=0x%02x seq=%u)",
                          h500_device_get_id(), cmd->seq);
            } else {
                uint8_t nack[2] = { H500_STATUS_ERR_COMMAND, 0 };
                h500_rs422_send(H500_ADDR_MAIN,
                                H500_FLAG_RESPONSE | H500_FLAG_ERROR,
                                H500_TYPE_DISCOVERY, H500_SUB_UNASSIGN,
                                cmd->seq, nack, sizeof(nack));
                H500_LOGW(LOG_APP, "UNASSIGN NACK (uid mismatch / bad payload)");
            }
            break;

        case H500_SUB_ANNOUNCE:
            /* U→M (终端发, 不应收到): 主机误发或回环, 静默忽略 */
            H500_LOGW(LOG_APP, "ANNOUNCE received (unexpected, we are not Master)");
            break;

        default:
            H500_LOGW(LOG_APP, "DISCOVERY unknown subtype=0x%02x", cmd->subtype);
            break;
    }
}

/* ============================================================
 *  Main Loop — event dispatch
 * ============================================================ */
static void main_loop_task(void *arg)
{
    (void)arg;

    /* Mark device IDLE if ID is assigned */
    if (h500_device_is_id_assigned()) {
        h500_device_set_state(H500_STATE_IDLE);
    }

    g_phase = H500_INIT_DONE;
    h500_led_set(H500_LED_1, h500_device_is_id_assigned());
    H500_LOGI(LOG_INIT, "main_loop running, state=%s", h500_device_state_str());

    /* Register this long-lived task with the task WDT (feeds itself below).
     * [SUPV-S2-0920] supervisor 接管后 main_loop 退订 TWDT, 改由 heartbeat
     * 检查 (更严: 自喂只证明自己在跑, heartbeat+唯一喂狗模型覆盖全链)。
     * 回退路径: CONFIG_H500_ENABLE_SUPERVISOR=n 时保持自喂 (行为与 S1 前逐位一致)。 */
#ifndef CONFIG_H500_ENABLE_SUPERVISOR
    h500_watchdog_add_current_task("main_loop", 0);
#endif

    while (1) {
        EventBits_t bits = xEventGroupWaitBits(g_evt,
                        MAIN_EVENT_SCHEDULE | MAIN_EVENT_SEND_AUDIO |
                        MAIN_EVENT_WAKE | MAIN_EVENT_CLOCK_TICK,
                        pdTRUE, pdFALSE, pdMS_TO_TICKS(500));

        /* Feed task watchdog on every wakeup (independent of the 1Hz clock
         * timer, which is only used for housekeeping below). This guarantees
         * the WDT fires if main_loop ever blocks/stalls. */
#ifndef CONFIG_H500_ENABLE_SUPERVISOR
        h500_watchdog_feed();
#endif
        h500_hb_touch(H500_HB_MAIN_LOOP);   /* [SUPV-S1-0916] supervisor 检查点 */

        /* [STACK-STATS-0916] boot+60s 空闲场景基线 (一次性; 60s 让全部
         * 任务跑过初始化路径, 含 AEC-WARMUP/pre-roll 环启动)。 */
        static bool s_stack_dumped_boot = false;
        if (!s_stack_dumped_boot && esp_timer_get_time() > 60 * 1000 * 1000LL) {
            s_stack_dumped_boot = true;
            h500_stack_stats_dump("boot60s");
        }

        /* OTA 会话看门狗: 主机异常退出导致 RECEIVING 卡死时, 超时自动复位,
         * 允许主机重新发起 START(见 ota_mgr.c h500_ota_check_timeout)。 */
        h500_ota_check_timeout();

        /* [ECO-HOLD] OTA 会话期间 (RX/VERIFY/READY) 抑制 ECO 门控 —
         * OTA 态无人进入 device 状态机, 若仅靠单播活动刷新, 传输间歇
         * >30s (如 WiFi 下载期无总线流量) 会被门控掐断; 状态谓词驱动,
         * 会话结束自动释放并重起空闲窗 (设计方案 §7.3)。 */
        h500_eco_hold(h500_ota_in_progress());

        /* [ECO-TMO-0910] ECO_PENDING 超时回退 (500ms 唤醒粒度, 宏 15s):
         * 主机未在窗内 OPEN → 回 IDLE, 防状态+LED 永久悬挂。 */
        h500_device_periodic_1s();

        /* [ECO-E1-0915] ECO 门控判定 (进入仅在 main_loop 上下文,
         * WiFi stop 等阻塞调用安全; 退出由 set_state 回调即时执行)。 */
        h500_eco_periodic();

        if (bits & MAIN_EVENT_SCHEDULE) {
            sched_entry_t e;
            while (xQueueReceive(g_sched_q, &e, 0) == pdPASS) {
                if (e.delay_ms) vTaskDelay(pdMS_TO_TICKS(e.delay_ms));
                if (e.fn) e.fn(e.arg);
            }
        }

        if (bits & MAIN_EVENT_WAKE) {
            /* Bound each batch so clock/watchdog/scheduled work still gets service. */
            queued_cmd_t *entry=NULL;
            for(unsigned processed=0; processed<H500_CMD_QUEUE_DEPTH &&
                xQueueReceive(g_cmd_q,&entry,0)==pdPASS; ++processed) {
            const h500_cmd_t *c = &entry->cmd;
            if(!h500_device_modify_active() ||
               (c->type==H500_TYPE_DISCOVERY && c->subtype==H500_SUB_MODIFY))
            switch (c->type) {
                case H500_TYPE_STATUS:    handle_status(c);     break;  /* 心跳/诊断/能力 */
                case H500_TYPE_CONTROL:   handle_control(c);    break;  /* 复位/音量/环回 */
                case H500_TYPE_AUDIO:      handle_audio_ctrl(c);break;  /* OPEN/CLOSE（DATA 在 fast path）*/
                case H500_TYPE_OTA:        handle_ota(c);        break;  /* Dual-Bank OTA */
                case H500_TYPE_DISCOVERY:  handle_discovery(c);  break;  /* 零配置 ID 分配 */
                case H500_TYPE_CONFIG:     h500_config_mgr_handle(c); break; /* GET/SET/COMMIT/TIME/BAUD */
                /* [EVENT-CONFIRM 2026-08-31] EVENT.CONFIRM (02/7F, M→N, 2B EVENT_ID):
                 * 主机已受理紧急事件 → 清除 pending 重发槽位 (§12.1 at-least-once)。
                 * 其余 EVENT 子命令终端只发不收。 */
                case H500_TYPE_EVENT:
                    if (c->subtype == H500_SUB_EVENT_CONFIRM && c->len >= 2) {
                        h500_device_event_confirm((uint16_t)(c->payload[0]
                                                | ((uint16_t)c->payload[1] << 8)));
                    }
                    break;
                /* [L1-GRANT] GRANT.AUDIO_UL 已在 on_rs422_cmd fast path 处理 (不经 main_loop)。 */
                default:
                    /* [NACK-0910] 未知 TYPE 回 ERR_COMMAND (§3/§12 禁静默成功) */
                    H500_LOGW(LOG_RS422, "Unknown TYPE 0x%02x -> ERR_COMMAND", c->type);
                    {
                        uint8_t nack[2] = { H500_STATUS_ERR_COMMAND, c->type };
                        h500_rs422_send(c->src,
                                        H500_FLAG_RESPONSE | H500_FLAG_ERROR,
                                        c->type, c->subtype,
                                        c->seq, nack, sizeof(nack));
                    }
                    break;
            }
            H500_ASSERT(xQueueSend(g_cmd_free_q,&entry,0)==pdPASS);
            }
            if(uxQueueMessagesWaiting(g_cmd_q))xEventGroupSetBits(g_evt,MAIN_EVENT_WAKE);
        }

        if (bits & MAIN_EVENT_CLOCK_TICK) {
            log_master_settings_periodic();
            /* 1Hz housekeeping: voltage monitor (F3).
             * App owns the single ADC sampling source; feed the live snapshot to
             * the diag query layer so RS-422 DIAG commands report real values. */
            h500_adc_update(&g_last_volt);
            h500_diag_periodic(&g_last_volt);
            /* [L1 v1.5.4 S04] EVENT.POWER_FAULT (02/04): 电源轨异常 → 发帧给 Master。
             *   [PWR-24V-0920] 24V 母线 ADC 已实装(GPIO4/ADC1_CH3, REQ-019), 放开 24V
             *   轨上报; 边沿触发(仅迟滞锁存翻转瞬间发一次), 防 1Hz tick 重复刷关键
             *   事件挤爆 16 槽事件队列(队列 critical 优先+20 次重试, 刷屏会挤掉
             *   BUTTON 等事件)。rail_id 口径: 0=5V 1=12V 2=24V(同 h500_rail_t 序)。
             *   5V/12V 轨上报仍屏蔽: 两轨在 ECO 门控/上电时序下的有效电平未经台架
             *   确认, 放开会误报, 待实测后按同样边沿触发式放开。 */
            {
                static bool s_p24_uv_prev = false;
                static bool s_p24_ov_prev = false;
                const h500_rail_volt_t *v24 = &g_last_volt.rail[H500_RAIL_24V];
                if (v24->under_voltage != s_p24_uv_prev) {
                    s_p24_uv_prev = v24->under_voltage;
                    if (v24->under_voltage) h500_device_event_power(2, v24->mv, 0);
                }
                if (v24->over_voltage != s_p24_ov_prev) {
                    s_p24_ov_prev = v24->over_voltage;
                    if (v24->over_voltage) h500_device_event_power(2, v24->mv, 1);
                }
#if 0  /* 5V/12V: 待台架确认 ECO/上电时序下恒在标称域后, 按上式边沿触发放开 */
                {
                    const h500_rail_volt_t *v5  = &g_last_volt.rail[H500_RAIL_5V];
                    const h500_rail_volt_t *v12 = &g_last_volt.rail[H500_RAIL_12V];
                    static bool s_p5_uv_prev = false, s_p5_ov_prev = false;
                    static bool s_p12_uv_prev = false, s_p12_ov_prev = false;
                    if (v5->under_voltage != s_p5_uv_prev) {
                        s_p5_uv_prev = v5->under_voltage;
                        if (v5->under_voltage) h500_device_event_power(0, v5->mv, 0);
                    }
                    if (v5->over_voltage != s_p5_ov_prev) {
                        s_p5_ov_prev = v5->over_voltage;
                        if (v5->over_voltage) h500_device_event_power(0, v5->mv, 1);
                    }
                    if (v12->under_voltage != s_p12_uv_prev) {
                        s_p12_uv_prev = v12->under_voltage;
                        if (v12->under_voltage) h500_device_event_power(1, v12->mv, 0);
                    }
                    if (v12->over_voltage != s_p12_ov_prev) {
                        s_p12_ov_prev = v12->over_voltage;
                        if (v12->over_voltage) h500_device_event_power(1, v12->mv, 1);
                    }
                }
#endif
            }

            /* [LINK-FAULT 2026-08-31] EVENT.LINK_FAULT (02/05): RS-422 帧错误率监测。
             *   每秒对比 rs422 RX 分类统计快照:
             *   - 1s 内新增错误 ≥3 → degraded(1) 事件（饱和计数 + 最近错误类）
             *   - degraded 后连续 60s 无新错误 → recovered(2) 事件（一次性）
             *   last_error 码: 1=CRC 2=length 3=short 4=version */
            {
                h500_rs422_stats_t st;
                h500_rs422_get_stats(&st);
                uint32_t total = st.crc + st.length + st.short_ + st.version;
                static uint32_t s_link_last_err   = 0;
                static bool     s_link_degraded   = false;
                static uint32_t s_link_clean_secs = 0;
                uint32_t delta = total - s_link_last_err;
                s_link_last_err = total;

                if (!s_link_degraded && delta >= 3) {
                    s_link_degraded = true;
                    /* [LINK-ABI-0920] ERROR_KIND=1(RS422 帧错误率), STATE=assert;
                     * COUNT24 饱和钳位在 device_mgr 内 */
                    h500_device_event_link(1, 1 /* assert degraded */, total);
                } else if (s_link_degraded) {
                    if (delta == 0) {
                        if (++s_link_clean_secs >= 60) {
                            s_link_degraded = false;
                            s_link_clean_secs = 0;
                            h500_device_event_link(1 /* RS422 帧错误率 */,
                                                   0 /* clear recovered */, 0);
                        }
                    } else {
                        s_link_clean_secs = 0;
                    }
                }
            }
        }
    }
}

/* ========== Public ========== */

h500_init_phase_t h500_app_init_phase(void) { return g_phase; }

esp_err_t h500_app_schedule(h500_schedule_fn_t fn, void *arg, uint32_t delay_ms)
{
    sched_entry_t e = { .fn = fn, .arg = arg, .delay_ms = delay_ms };
    BaseType_t r = xQueueSend(g_sched_q, &e, pdMS_TO_TICKS(200));
    if (r == pdPASS) {
        xEventGroupSetBits(g_evt, MAIN_EVENT_SCHEDULE);
        return ESP_OK;
    }
    return ESP_FAIL;
}

/* ========== Entry point helpers (called from main.c) ========== */

/* ============================================================
 *  Init Phase Functions
 * ============================================================ */

/* P0: Boot — NVS Flash, default event loop, logging, RTOS primitives */
static void phase_boot(void)
{
    g_phase = H500_INIT_BOOT;

    /* NVS Flash init (required by device_mgr, config, OTA) */
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        H500_LOGW(LOG_INIT, "NVS corrupt → erasing & re-init");
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    /* Default event loop (required by ESP-IDF subsystems) */
    ESP_ERROR_CHECK(esp_event_loop_create_default());

    /* Module-tag log levels from Kconfig */
    h500_log_init();

    /* RTOS primitives used by main_loop and callbacks */
    g_evt   = xEventGroupCreate();
    g_sched_q = xQueueCreate(8, sizeof(sched_entry_t));
    g_cmd_q=xQueueCreate(H500_CMD_QUEUE_DEPTH,sizeof(queued_cmd_t*));
    g_cmd_free_q=xQueueCreate(H500_CMD_QUEUE_DEPTH,sizeof(queued_cmd_t*));
    g_cmd_pool=heap_caps_calloc(H500_CMD_QUEUE_DEPTH,sizeof(queued_cmd_t),MALLOC_CAP_SPIRAM|MALLOC_CAP_8BIT);
    if(!g_cmd_pool)g_cmd_pool=heap_caps_calloc(H500_CMD_QUEUE_DEPTH,sizeof(queued_cmd_t),MALLOC_CAP_8BIT);
    H500_ASSERT(g_evt != NULL && g_sched_q != NULL && g_cmd_q && g_cmd_free_q && g_cmd_pool);
    for(unsigned i=0;i<H500_CMD_QUEUE_DEPTH;i++) {
        queued_cmd_t *entry=&g_cmd_pool[i];
        H500_ASSERT(xQueueSend(g_cmd_free_q,&entry,0)==pdPASS);
    }
    H500_LOGI(LOG_INIT,"CMD queue depth=%u pool=%u bytes build=%s",H500_CMD_QUEUE_DEPTH,
              (unsigned)(H500_CMD_QUEUE_DEPTH*sizeof(queued_cmd_t)),H500_APP_BUILD);

    H500_LOGI(LOG_INIT, "=== Phase 0: Boot complete (NVS, event loop, log) ===");
}

/* P1: HAL bring-up — GPIO (LED/Button/ID-chain/Terminator/AMP_SD) */
static void phase_hal(void)
{
    g_phase = H500_INIT_HAL;

    /* GPIO init installs ISR service and configures all pins.
     * Must run BEFORE device_mgr registers ID_IN/button callbacks.
     * ADC, I2S, UART are initialised by their respective service inits. */
    ESP_ERROR_CHECK(h500_gpio_init_all());

    H500_LOGI(LOG_INIT, "=== Phase 1: HAL complete (GPIO) ===");
}

/* P2: Foundation — persistent config, watchdog */
static void phase_foundation(void)
{
    g_phase = H500_INIT_FOUNDATION;

    h500_config_init();
    h500_watchdog_init();

    H500_LOGI(LOG_INIT, "=== Phase 2: Foundation complete (config, watchdog) ===");
}

/* P3: Services — device_mgr, rs422_service, audio_service + callback wiring */
static void phase_services(void)
{
    g_phase = H500_INIT_SERVICES;

    /* Device manager: loads NVS (node_id/volume), registers ID_IN & button ISRs */
    h500_device_init();

    /* RS-422 service: init ring buffer, set dispatch → on_rs422_cmd */
    h500_rs422_service_init();
    h500_rs422_set_dispatch(on_rs422_cmd, NULL);

    /* Audio service: init I2S0/I2S1, create DMA queues, set encoded callback */
    h500_audio_service_init();
    h500_audio_set_encoded_cb(on_audio_encoded, NULL);

    /* CONFIG manager: 加载 NVS 双 bank 配置 → RAM active（音量等生效） */
    h500_config_mgr_init();

   // h500_wifi_init();
    
    H500_LOGI(LOG_INIT, "=== Phase 3: Services complete (device, rs422, audio, wifi) ===");
}

/* P4: Apps — diagnostics, OTA, clock timer, start services */
static void phase_apps(void)
{
    g_phase = H500_INIT_APPS;

    /* Diagnostics: inits ADC for 24V bus monitoring */
    h500_diag_init();
    h500_ota_init();

    /* [ECO-E1-0915] ECO-LISTEN 外设门控 (v1.5.4 S03/S05/S08 E1 期) */
    h500_eco_init();

    /* [L1 v1.5.4 S04] AI 尖叫检测: 注册回调 + 初始化 + 起任务
     * [WW-BRIDGE-0922] 桥接/唤醒模型缺失时 start 返回非 OK (init 日志已述) */
    h500_ai_register_trigger(on_ai_scream, NULL);
    h500_ai_init();
    esp_err_t ai_start_err = h500_ai_start();
    if (ai_start_err != ESP_OK) {
        H500_LOGW(LOG_APP, "AI source not started (err=%s) — EVENT.SCREAM 无触发源",
                  esp_err_to_name(ai_start_err));
    }

   // h500_wifi_start();

    //h500_wifi_ota_init();

    /* 1-second clock timer for periodic housekeeping (voltage, heartbeat) */
    g_clock = xTimerCreate("clock", pdMS_TO_TICKS(1000), pdTRUE, NULL, clock_cb);
    H500_ASSERT(g_clock != NULL);
    xTimerStart(g_clock, 0);

    /* Start RS-422 service (inits UART, spawns rx/tx tasks on Core0) */
    h500_rs422_service_start();

    /* Start audio service (starts I2S DMA, spawns audio tasks on Core1) */
    h500_audio_service_start();

    /* 开机喇叭自检: 启动后 I2S1 已 enable, 播放两声"嘀-嘀"判断喇叭正常 */
    //h500_audio_play_boot_beep();

    /* [TMP-DIAG] 音频链路回归测试入口 (验证收口后屏蔽, 需要时打开):
     * h500_audio_play_test_tone(1000, 1);     // 验证硬件链路连续无咔
     * h500_audio_play_adpcm_dump(1);          // 回放主机 dump 的 3s 1kHz 测试音, 验证解码-播放链路
     */

    H500_LOGI(LOG_INIT, "=== Phase 4: Apps complete (diag, ota, services started) ===");
}

/* [N4-LOCK-0928] 配置基线锁定 (AR-05/AR-22/N-4: Kconfig default 曾与现役 sdkconfig
 * 漂移三处——SUPERVISOR n/y、OUTPUT_RATE 16000/48000、WiFi 部署形态)。default 已
 * 对齐现役; 本函数在每次启动对发布基线逐项核对, 不符即 LOGW 留痕 (不阻断启动,
 * 调试构建可合法偏离, 发布产线凭日志/CI 抓漂移)。 */
static void config_baseline_check(void)
{
#if !defined(CONFIG_H500_ENABLE_SUPERVISOR) || !CONFIG_H500_ENABLE_SUPERVISOR
    H500_LOGW(LOG_INIT,
              "[CFG-BASELINE] supervisor OFF — 非发布基线 (S05:189 唯一喂狗者)");
#endif
#if !defined(CONFIG_H500_AUDIO_OUTPUT_SAMPLE_RATE) || \
    (CONFIG_H500_AUDIO_OUTPUT_SAMPLE_RATE != 48000)
    H500_LOGW(LOG_INIT,
              "[CFG-BASELINE] audio output rate=%d — 发布基线 48000 (S06 规格)",
              (int)CONFIG_H500_AUDIO_OUTPUT_SAMPLE_RATE);
#endif
#if !defined(CONFIG_UART_ISR_IN_IRAM) || !CONFIG_UART_ISR_IN_IRAM
    H500_LOGW(LOG_INIT, "[CFG-BASELINE] UART ISR not in IRAM — 非发布基线");
#endif
#if !defined(CONFIG_UHCI_ISR_HANDLER_IN_IRAM) || !CONFIG_UHCI_ISR_HANDLER_IN_IRAM
    H500_LOGW(LOG_INIT, "[CFG-BASELINE] UHCI ISR not in IRAM — 非发布基线 (AR-26)");
#endif
#if !defined(CONFIG_H500_ENABLE_WIFI) || !CONFIG_H500_ENABLE_WIFI
    H500_LOGW(LOG_INIT,
              "[CFG-BASELINE] WiFi OFF — 有线镜像部署形态, OTA 通道不可用");
#endif
    H500_LOGI(LOG_INIT,
              "[CFG-BASELINE] supv=%d out_rate=%d in_rate=%d wifi=%d wdt=%d",
              (int)CONFIG_H500_ENABLE_SUPERVISOR,
              (int)CONFIG_H500_AUDIO_OUTPUT_SAMPLE_RATE,
              (int)CONFIG_H500_AUDIO_INPUT_SAMPLE_RATE,
              (int)CONFIG_H500_ENABLE_WIFI,
              (int)CONFIG_ESP_TASK_WDT_EN);
}

void h500_app_init_all(void)
{
    /* 诊断期间压制 ESP-IDF 内部 wifi 的海量 info 日志，
     * 避免冲掉 audio 下行任务的诊断输出。仅影响日志级别，不改功能。 */
    esp_log_level_set("wifi", ESP_LOG_ERROR);

    config_baseline_check();
    phase_boot();
    phase_hal();
    phase_foundation();
    phase_services();
    phase_apps();
    //h500_config_set_node_id(0xfe);
    xTaskCreatePinnedToCore(main_loop_task, "main_loop",
                            CONFIG_H500_MAIN_LOOP_STACK, NULL,
                            H500_TASK_PRIO_MAIN_LOOP, &g_main_task, 0);
}
