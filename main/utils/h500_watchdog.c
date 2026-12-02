#include "h500_watchdog.h"
#include "h500_log.h"
#include "esp_task_wdt.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#ifdef CONFIG_H500_ENABLE_SUPERVISOR
#include "esp_timer.h"
#include "esp_system.h"   /* [SUPV-S2-0920] esp_restart (fast-fail 路径) */
#include "device_mgr.h"          /* [SUPV-S3-0920] FAULT 态 + EVENT.LINK_FAULT(kind=3) */
#include "hal/h500_gpio_hal.h"   /* [SUPV-S2-0920] safe: h500_amp_enable */
#include "hal/h500_uart_hal.h"   /* [SUPV-S2-0920] PTI-D03: h500_uart_de_enable */
#endif

esp_err_t h500_watchdog_init(void)
{
    /* Kconfig (CONFIG_ESP_TASK_WDT_INIT) already starts the task WDT and
     * monitors the two IDLE tasks. Do NOT add the main task here: app_main
     * returns and the main task is deleted, so it can never feed the WDT and
     * would trigger spurious timeouts. Long-lived business tasks (e.g.
     * main_loop) register themselves via h500_watchdog_add_current_task(). */
    H500_LOGI(LOG_INIT, "task_wdt enabled (idle tasks monitored)");
#ifdef CONFIG_H500_ENABLE_SUPERVISOR
    /* [SUPV-S1-0916→S2-0920] supervisor 任务创建 (S05:189: c0/prio8/
     * 100ms)。S2: 注册 TWDT 成为唯一喂狗者 (全 CRITICAL 新鲜才 reset),
     * main_loop 退订 (回退路径见 h500_app.c)。零误报 soak 后 Kconfig
     * default 转 y (设计方案 §6)。 */
    {
        extern void h500_supervisor_task(void *arg);
        TaskHandle_t th = NULL;
        xTaskCreatePinnedToCore(h500_supervisor_task, "supervisor", 4096,
                                NULL, 8, &th, 0);
        H500_LOGI(LOG_INIT, "[SUPV] S2 armed (sole feeder, action chain on critical stale)");
    }
#endif
    return ESP_OK;
}

#ifdef CONFIG_H500_ENABLE_SUPERVISOR
/* ---- [SUPV-S1-0916] heartbeat array (S05:189) ----
 * 任务上下文写 tick 心跳; supervisor 100ms 检查。
 * [SUPV-S2-0920] S2 接管: supervisor 为唯一喂狗者 — 全 CRITICAL 心跳
 * 新鲜才 esp_task_wdt_reset(); CRITICAL stale 300ms 确认 → 动作链
 * (EMERG 快照 → safe: amp off + PTI-D03 DE 拉低 → force_reset 饿 IDLE0
 * → TWDT PANIC 复位 + coredump)。S1 的阈值/宽限/时基修正全保留。
 * 快照不写 NVS: S05:194 Core0 循环禁 flash 擦写; 持久化由 panic 后的
 * coredump 承担 (panic 上下文不受该约束)。 */
static volatile uint32_t s_hb[H500_HB_COUNT];
/* [SUPV-S3R-0920] 监控范围收敛: 仅 4 个周期醒 CRITICAL 任务; evt_tx/btn
 * (事件驱动空闲挂起型) 与 rs422_tx (热路径) 不纳入 — 见 h500_watchdog.h 注释 */
static const uint32_t    s_hb_timeout_ms[H500_HB_COUNT] = {
    [H500_HB_MAIN_LOOP] = 5000,
    [H500_HB_RS422_RX]  = 2000,
    [H500_HB_AUD_IN]    = 2000,
    [H500_HB_AUD_OUT]   = 2000,
};
static const char *const s_hb_name[H500_HB_COUNT] = {
    "main_loop", "rs422_rx", "aud_in", "aud_out",
};

/* [SUPV-S2-0920] 动作链 (设计方案 §4)。
 * [SUPV-S3-0920] 复位前留痕: 迁入 FAULT 态 (v1.5.4 §3.1) + EVENT.LINK_FAULT
 * (复用 02/05, kind=3 supervisor — CCB 登记项) 入零丢失队列 (NVS 持久化),
 * 60ms 发送窗口后 safe: amp off + UL_DE 拉低 (PTI-D03) → force_reset
 * (饿 IDLE0 → TWDT PANIC → coredump → 复位; 复位后挂起事件由 NVS 队列补投)。 */
static void s_supv_action_chain(int hb_id, uint32_t elapsed)
{
    h500_device_set_state(H500_STATE_FAULT);
    h500_device_event_link(H500_LINK_ERR_KIND_SUPV, 1, elapsed);
    H500_LOGE(LOG_APP, "[SUPV] FAULT task=%s stale=%ums thr=%ums — "
              "safe(amp/de off) + force reset (S05:189 action chain)",
              s_hb_name[hb_id], elapsed, s_hb_timeout_ms[hb_id]);
    vTaskDelay(pdMS_TO_TICKS(60));   /* evt_tx 发送窗口 (尽力; 失败由 NVS 队列补投) */
    h500_amp_enable(false);          /* safe: 功放静默 */
    h500_uart_de_enable(false);      /* PTI-D03: UL_DE 立即拉低, 禁驱动总线 */
    h500_watchdog_force_reset();     /* 不返回 */
}

void h500_hb_touch(h500_hb_id_t id)
{
#ifdef CONFIG_H500_SUPV_INJECT_STALE_HB
    /* [SUPV-S2-0920] 故障注入钩子 (测试版): 命中即跳写 → 人为 stale,
     * 验证动作链/复位/coredump 全链 (设计方案 §7-2)。default -1 关。 */
    if ((int)id == CONFIG_H500_SUPV_INJECT_STALE_HB) return;
#endif
    if ((int)id < H500_HB_COUNT) s_hb[id] = xTaskGetTickCount() * portTICK_PERIOD_MS;
}

void h500_supervisor_task(void *arg)
{
    (void)arg;
    uint32_t stale_cnt[H500_HB_COUNT] = {0};
    const uint32_t boot_grace_ms = 3000;                /* B07 宽限 */
    const TickType_t period = pdMS_TO_TICKS(100);
    /* [SUPV-S2-0920] 注册自身进 TWDT: supervisor 卡死 → 不喂 → 10s 到期
     * → PANIC 复位 (自监控闭环, 它自己也在被检查)。
     * add 失败 (理论不可达, TWDT_INIT=y 固定) 时 main_loop 已退订、无人
     * 喂 → 若继续必成 10s 复位循环 — 快速失败重启给出确定出路。 */
    if (esp_task_wdt_add(NULL) != ESP_OK) {
        H500_LOGE(LOG_APP, "[SUPV] wdt_add self failed — fast-fail restart (no feeder)");
        esp_restart();
    }
    /* [SUPV-TIMEBASE-0916] 全程使用绝对 tick 毫秒 (与 h500_hb_touch 同域):
     * 旧版检查侧用相对 ms、touch 侧用绝对 ms, 两域相减回绕 → 首轮即
     * elapsed=4294967294 误报 (上机 0916i 抓获)。无符号减法天然容忍回绕。 */
    const uint32_t boot_abs_ms = xTaskGetTickCount() * portTICK_PERIOD_MS;

    while (1) {
        vTaskDelay(period);
        uint32_t now_abs_ms = xTaskGetTickCount() * portTICK_PERIOD_MS;
            if (now_abs_ms - boot_abs_ms < boot_grace_ms) {
                esp_task_wdt_reset();   /* 宽限期也要喂 */
                continue;
            }

        bool all_fresh = true;
        for (int i = 0; i < H500_HB_COUNT; i++) {
            uint32_t hb = s_hb[i];
            uint32_t elapsed = now_abs_ms - hb;
            if (hb != 0 && elapsed <= s_hb_timeout_ms[i]) {
                stale_cnt[i] = 0;
                continue;
            }
            all_fresh = false;
            /* hb==0: 该任务自 boot 未 touch 过 (含宽限期后首次) — 同 stale 处理 */
            if (++stale_cnt[i] >= 3) {   /* 300ms 确认窗 */
                s_supv_action_chain(i, hb ? elapsed : 0);  /* 不返回 */
            }
        }
        /* 唯一喂狗点: 全 CRITICAL 新鲜才喂 (S05:189 "全检查通过后才喂") */
        if (all_fresh) {
            esp_task_wdt_reset();
        }
    }
}
#else
void h500_hb_touch(h500_hb_id_t id) { (void)id; }
#endif

void h500_watchdog_feed(void)
{
    esp_task_wdt_reset();
}

void h500_watchdog_add_current_task(const char *name, uint32_t timeout_ms)
{
    (void)name;
    (void)timeout_ms;
    esp_task_wdt_add(NULL);
}

void h500_watchdog_force_reset(void)
{
    H500_LOGE(LOG_APP, "watchdog force reset requested");
    esp_task_wdt_delete(NULL);
    /* Spin forever to trigger WDT */
    for (;;) { asm volatile ("nop"); }
}

/* [STACK-STATS-0916] 任务栈高水位快照 — FAR-005 栈深对齐的实测基线
 * (固件架构批第一步: 按 uxTaskGetSystemState 实测余量定栈, 不照抄规格表 —
 * 规格表是主机参考实现的配置, 节点任务集不同; RING-OVF-02 事故证明栈
 * 溢出的杀伤力)。挂接点: boot+60s / AUDIO.CLOSE / ECO enter — 覆盖
 * 空闲/会话/门控三场景, OTA 场景由 CLOSE 前后的会话水位覆盖。
 * IDF FreeRTOS 的 usStackHighWaterMark 单位为字节 (历史最小剩余栈)。 */
void h500_stack_stats_dump(const char *scene)
{
    static TaskStatus_t s_stats[28];
    configRUN_TIME_COUNTER_TYPE total_rt = 0;
    UBaseType_t n = uxTaskGetSystemState(s_stats, 28, &total_rt);
    if (n == 0) {
        H500_LOGW(LOG_APP, "[STACK] uxTaskGetSystemState failed (array too small?)");
        return;
    }
    if (n > 28) n = 28;   /* 数组不足时 uxTaskGetSystemState 返回任务总数 */
    /* 按剩余余量升序 (最危险在前) — n≤28, 插入排序足够且无额外分配 */
    for (UBaseType_t i = 1; i < n; i++) {
        TaskStatus_t k = s_stats[i];
        UBaseType_t j = i;
        while (j > 0 && s_stats[j - 1].usStackHighWaterMark > k.usStackHighWaterMark) {
            s_stats[j] = s_stats[j - 1];
            j--;
        }
        s_stats[j] = k;
    }
    H500_LOGI(LOG_APP, "[STACK] scene=%s tasks=%u (hwm bytes, most-critical first):",
              scene, (unsigned)n);
    for (UBaseType_t i = 0; i < n; i++) {
        H500_LOGI(LOG_APP, "[STACK]   %-14s prio=%2u hwm=%uB",
                  s_stats[i].pcTaskName,
                  (unsigned)s_stats[i].uxCurrentPriority,
                  (unsigned)s_stats[i].usStackHighWaterMark);
    }
}
