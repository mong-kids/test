/**
 * @file preroll_ring.h
 * @brief H-500 Pre-roll 证据环 (AAI-006 §10 / H500-AAI-006 v0.1)
 *
 * 规格语义 (详见 debug/08-项目调试/09-v1.4/Pre-roll两段式会话设计方案.md):
 *   - 3s 本地环形证据缓冲: 160 描述符 (150 帧/3s + 10 帧余量), 每项含
 *     160B ADPCM + sample_counter + capture_time + predictor/index 快照 + CRC。
 *     任意描述符可独立解码 (自带编码前 IMA 状态)。
 *   - T0 触发冻结: 记 (写指针, 世代) 原子快照 → 任务上下文拷贝 150 帧到
 *     不可变快照区; 快照后环恢复自由覆盖, 实时路径零影响。
 *   - 并发触发: P 会话绑定期间新触发复用同一快照 (event_id 递增);
 *     无绑定的新触发取新鲜快照。
 *   - 会话 P (AUDIO.OPEN PRE_ROLL_MS=3000, dir=UL): 只发最新 0.96s = 48 帧
 *     优先片 (AAI-D12/PTI-CR-001), grant 驱动逐帧泵出; 不发 3s 全量
 *     (DEL-07: 同流 backlog 模式被规格禁止)。
 *   - PSRAM 不可用: 功能整体降级 (snapshot 返回 false), 事件照发
 *     (规格 audio_evidence=unavailable 语义)。
 *
 * 内存: 环 160×184B + 快照 150×184B ≈ 58KB PSRAM (AAI §18 预算 ≤64KiB 量级)。
 */

#ifndef H500_PREROLL_RING_H
#define H500_PREROLL_RING_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

#define H500_PREROLL_RING_DESCS    160  /* 环深: 150 帧/3s + 10 帧余量 (AAI-006 §10) */
#define H500_PREROLL_SNAP_FRAMES   150  /* 冻结快照帧数 = 3s */
#define H500_PREROLL_SLICE_FRAMES  48   /* 优先片 0.96s = 48 帧 = AI 输入窗口 (15360 样本) */
#define H500_PREROLL_ADPCM_BYTES   160  /* 320 样本 IMA-ADPCM4 */
#define H500_PREROLL_DESC_BYTES    184  /* 描述符定长 (static_assert 于 .c) */

/* AUDIO_FLAGS8 b2: 优先片标记 (AAI-006 §6 PCM frame ABI H500_AUDIO_F_PREROLL) */
#define H500_PREROLL_FRAME_FLAG    0x04

/**
 * 初始化: 分配环 + 快照区 (PSRAM; 失败则模块整体降级为 unavailable)。
 * 在 audio_service_init (任务启动前) 调用一次; 可重复调用 (幂等)。
 */
esp_err_t h500_preroll_ring_init(void);

/**
 * 环写入 (audio_input_task 每 20ms 一帧, 全时段含空闲 — T0 冻结才有 3s 证据)。
 * @param adpcm        编码产物 (160B)
 * @param len          编码字节数 (应 = 160)
 * @param pre_predictor 编码该帧前的 IMA predictor (描述符快照, 独立解码起点)
 * @param pre_step_index 编码该帧前的 IMA step_index
 * 不分配、不打日志 (codec task 预算约束, AAI §16)。
 */
void h500_preroll_ring_write(const uint8_t *adpcm, int len,
                             int16_t pre_predictor, int16_t pre_step_index);

/**
 * T0 冻结 (EVENT.BUTTON / EVENT.SCREAM 发送前调用, 任务上下文):
 * 记 (wr, 世代) → 拷贝 150 帧到不可变快照区。
 *   - P 会话绑定期间调用 → 复用现快照 (规格: 新触发不得破坏在使用快照);
 *   - 否则取新鲜快照 (顺序触发各自有独立证据)。
 * @return false = 模块降级 (PSRAM 不可用) — 事件照发, 上层按 unavailable 处理
 */
bool h500_preroll_ring_snapshot(uint16_t event_id);

/* 释放快照 (会话 P 结束时由 session_end 内部调用; 也可独立调用) */
void h500_preroll_ring_close(void);

/* 是否有可用快照 (P 会话 begin 的前置条件, 不满足时 begin 自动补冻结) */
bool h500_preroll_ring_have_snapshot(void);

/* ---- 会话 P (优先片泵) ---- */

/**
 * 绑定会话 P 并装载 48 帧优先片 (快照末尾 0.96s, 时间序)。
 * 无有效快照时自动补一次冻结 (debug 通道无事件触发的兜底, 日志标注 AUTO)。
 * 由 audio_service 在 AUDIO.OPEN (PRE_ROLL_MS=3000) 应答成功后调用。
 */
esp_err_t h500_preroll_session_begin(uint16_t session_id);

/* 解绑并释放快照 (audio_service set_session 换会话 / clear_session 时调用) */
void h500_preroll_session_end(void);

/* 当前会话是否为 P (优先片泵激活且 session_id 匹配) */
bool h500_preroll_session_active(uint16_t session_id);

/**
 * 泵: 取下一优先片帧 (grant 驱动, rs422 tx_task 在单 slot 空时拉取;
 * 丢 grant 不丢片 — 下一 grant 补发下一帧, 48 帧在 1.92s 硬限内发完)。
 * @param out_counter 描述符 ring 域 counter (时间序连续, STATE_SYNC 锚点同源)
 * @param out_adpcm   ADPCM 字节 (160B, 指向快照区, 消费者不得写)
 * @param out_len     ADPCM 字节数
 * @return false = 泵未激活 / 片已发完 / session 不匹配
 */
bool h500_preroll_session_next(uint16_t session_id, uint32_t *out_counter,
                               const uint8_t **out_adpcm, int *out_len);

/**
 * 优先片首帧编码器状态 (STATE_SYNC×2 数据源):
 * 返回 slice[0] 的 predictor/index/counter — 主机 UL 解码器锚定后
 * 即可从任意 IMA 状态起点无缝解码 48 帧链 (AAI-006 T2)。
 * @return false = P 未激活
 */
bool h500_preroll_session_encoder_state(uint16_t session_id, uint32_t *out_counter,
                                        int16_t *out_prev, int16_t *out_step);

/* 已发送优先片帧数 (诊断/日志) */
int h500_preroll_session_sent(void);

#ifdef __cplusplus
}
#endif

#endif /* H500_PREROLL_RING_H */
