#ifndef H500_ECO_MGR_H
#define H500_ECO_MGR_H

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* [ECO-E1-0915] v1.5.4 S03/S05/S08 ECO-LISTEN — E1 外设门控
 * (《ECO-LISTEN设计方案》v1.0 §4.2/§6 分期表 E1 期, 不含轻睡眠)。
 *
 * power_mode 由 device_mgr 状态派生 (设计方案 §3 矩阵):
 *   ECO_LISTEN 态 = ID_WAIT / ID_READY / IDLE / ECO_PENDING
 *   ACTIVE 态     = ACTIVE_CALL / OTA / DIAG / ERROR / INIT
 *
 * 进入: 处于 ECO_LISTEN 态且 CONFIG_H500_ECO_ENTER_DELAY_MS 内无
 *   单播命令/状态迁移 → 依次门控 (功放→WiFi→LED→I2S1 输出)。
 *   广播帧 (EVENT.GRANT sweep / DISCOVER) 不刷新活动窗 —— 空闲 sweep
 *   不能阻止 ECO 进入 (设计方案 §4.5 主机侧减速配合的节点侧前提)。
 * 退出: 迁入任何 ACTIVE 态时立即恢复 amp 门控前状态; WiFi/I2S1 不主动
 *   恢复 (OTA 流程 / DL 首次写分别自启)。
 *
 * RS422 RX 通路永不断电 (ECO 的"耳朵", 设计方案 §3); pre-roll 证据环
 * 不受影响 (不动 I2S0 采集, 占空比属 E3 期)。 */

void h500_eco_init(void);
void h500_eco_notify_activity(void);   /* 单播命令到达等 (任意任务上下文) */
void h500_eco_on_state_change(void);   /* device_mgr set_state 迁移后调用 */
void h500_eco_hold(bool on);           /* [ECO-HOLD] OTA 会话等临时抑制门控 (§7.3) */
void h500_eco_periodic(void);          /* main_loop ~500ms 周期 */
bool h500_eco_is_gated(void);

/* [DSCNN-ECOBOOST-0929] AI 推理突发全速: ECO 80MHz 天花板下 PM 锁无效,
 * 由策略层临时恢复 240 并在结束时回到当前策略频率。ai_infer 每 0.48s
 * 突发调用一对; 任务上下文。 */
void h500_eco_pm_boost(bool on);

#ifdef __cplusplus
}
#endif

#endif /* H500_ECO_MGR_H */
