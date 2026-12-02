#ifndef H500_WATCHDOG_H
#define H500_WATCHDOG_H
#include "esp_err.h"
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif
esp_err_t h500_watchdog_init(void);
void      h500_watchdog_feed(void);
/* Register a task handle so the task_wdt can check it */
void      h500_watchdog_add_current_task(const char *name, uint32_t timeout_ms);
/* Soft-reset via watchdog: stop feeding + wait */
void      h500_watchdog_force_reset(void);
/* [STACK-STATS-0916] 全任务栈高水位快照 (按余量升序, 字节) — FAR-005
 * 栈深对齐实测基线。scene 参数仅进日志 (boot60s/close/eco_enter)。 */
void      h500_stack_stats_dump(const char *scene);

/* [SUPV-S1-0916] Supervisor 喂狗契约 S1 观察期 (S05:189 heartbeat array)。
 * 各任务主循环 touch, supervisor_task 100ms 检查; S1 仅日志不接管 TWDT
 * (main_loop 仍自喂), 阈值校准零误报后 S2 接管 — 设计方案 §6 分期。 */
typedef enum {
    H500_HB_MAIN_LOOP = 0,
    H500_HB_RS422_RX,
    H500_HB_AUD_IN,
    H500_HB_AUD_OUT,
    /* [SUPV-S3R-0920] evt_tx/btn 不纳入: 事件驱动空闲挂起型 (portMAX_DELAY),
     * 有界唤醒会改其调度语义; 死亡症状功能性自现 (按钮失效/事件不发),
     * 且 RS422 呼叫核心职能不受影响。rs422_tx 同理延后。 */
    H500_HB_COUNT
} h500_hb_id_t;

/* 任务上下文调用 (ISR 禁用): 写 tick 心跳, <1µs。 */
void      h500_hb_touch(h500_hb_id_t id);
#ifdef __cplusplus
}
#endif
#endif
