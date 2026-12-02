/* [SENTRY-0928] 节点音频哨兵 — ECO 常开干扰飞行记录仪 (REQ-029)
 *
 * 方案: debug/08-项目调试/19-评审20260928/节点固件哨兵方案_20260928.md
 * 架构纪律:
 *   - 纯记录, 不进判决链 (NS-AI 红线): 不触发 EVENT、不影响唤醒/scream、
 *     不碰增益; 挂 audio_service 16k mono 帧喂点 (与 h500_ai_feed 同源同点,
 *     常开与会话/grant 无关 = ECO 期 100% 占空)。
 *   - 三级分级: L0 帧能量基线(常开 ~0.02%CPU) → L1 秒级确认+8频带紧凑谱
 *     (仅事件期) → L2 事件形态分类(v1 用 8 频带形态近似, 非 k×f0 全梳)。
 *   - 事件经 STATUS.COUNTERS page 3 查询型带出 (wire ABI 零变更, 不主动
 *     上总线); 串口 [SENTRY] 行同源留痕。
 *   - 环形 16 槽定容, 最老覆盖, 总数单调 (丢老不谎报)。
 */
#ifndef H500_SENTRY_MGR_H
#define H500_SENTRY_MGR_H

#include <stdint.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

#define H500_SENTRY_RECORD_BYTES  16   /* t32+dur16+peak8+cls8+band[8] */

/* 每 20ms 帧(320 样本@16k)喂一次; audio 任务上下文, 必须非阻塞、微秒级。
 * samples 固定 PCM_16K_SAMPLES; 允许任意 n(内部按帧累进)。 */
void h500_sentry_feed(const int16_t *mono, int samples);

/* ---- COUNTERS page 3 取数 (cmd 上下文, 与 feed 跨核 → 内部 portMUX) ---- */
uint32_t h500_sentry_evt_total(void);      /* 开机以来事件总数(单调) */
uint32_t h500_sentry_evt_pending(void);    /* 未读事件数 */
/* 弹出最老未读一条到 out(≥16B); 返回 16, 无待读返回 0。读即消费。 */
int      h500_sentry_pop_record(uint8_t *out);

#ifdef __cplusplus
}
#endif
#endif /* H500_SENTRY_MGR_H */
