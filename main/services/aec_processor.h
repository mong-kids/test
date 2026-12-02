#ifndef AEC_PROCESSOR_H
#define AEC_PROCESSOR_H
#include "esp_err.h"
#include <stdbool.h>
#include <stdint.h>
#include "h5xx_config.h"
#ifdef __cplusplus
extern "C" {
#endif

/* Wrapper around ESP-SR AFE. If CONFIG_H500_ENABLE_AEC=n, all functions are pass-through. */

esp_err_t h500_aec_init(int sample_rate, int channels, int frame_ms);
void      h500_aec_deinit(void);

/** [v5.2] Reset AGC internal state (called on AUDIO.OPEN to clear idle-mode gain residual) */
void      h500_aec_reset(void);

/** [AEC-GATE-0904] 会话方向门控: 仅全双工会话(dir=0x03)激活 AEC 级, 其他场景
 *  (DL-only/UL-only/空闲) mic 直通两级 AGC, 免 32ms 算法延迟与 AEC CPU 开销。
 *  切换时清内部三环, 防旧流残留与新流错位对齐。兼作 ERLE A/B 强制开关。 */
void      h500_aec_set_active(bool on);
bool      h500_aec_is_active(void);

/** [AEC-TIME-0904] 会话级 aec_process 耗时统计 (avg/max per 512样本 chunk=32ms, µs) */
void      h500_aec_get_timing(int32_t *avg_us, int32_t *max_us, uint32_t *cnt);

/** [ALIGN2-0920] S06:311 运行时 ref_delay setter (样本)。clamp [0,4096];
 *  生效于下一次 set_active 预填。CONFIG key 0x0005 (VT_I32) 经 config_mgr 调用。 */
void      h500_aec_set_ref_delay_samples(int samples);
int       h500_aec_get_ref_delay_samples(void);

/** [ALIGN2-0920] GCC-PHAT-lite 互相关探针统计 (每 ~1s 一测, 双门控: 远端活跃+近端静默):
 *  N̂ = 真回声路径延迟, 样本级精度。Z 对齐判据: |N̂−Z|→0。hist 16 桶 ×16ms 可为 NULL;
 *  任一指针可为 NULL; cnt=0 表示本会话尚无有效测量。 */
void      h500_aec_get_align_stats(int32_t *cnt, int32_t *min_us, int32_t *avg_us,
                                   int32_t *max_us, int32_t *last_us, uint32_t *hist);

/** Feed reference signal (speaker output PCM, 16-bit mono, 16kHz) */
void      h500_aec_feed_reference(const int16_t *ref, int samples);

/** Process mic input in place: returns AEC/NS-cleaned samples. */
void      h500_aec_process(int16_t *mic_mono_16k, int samples, bool *out_vad);

bool      h500_aec_enabled(void);

/** [VAD-CLIP-0917] S06:141 验收数据暴露 — VAD 连续性 + AFE-05 削波计数 */
typedef struct {
    uint32_t vad_frames_total;    /* VAD 总帧数 */
    uint32_t vad_frames_speech;   /* SPEECH 帧数 */
    uint32_t clip_total;          /* 累计削波样本 (跨会话) */
    uint32_t clip_session;        /* 本会话削波样本 */
} h500_aec_stats_t;
void h500_aec_get_stats(h500_aec_stats_t *out);
void h500_aec_reset_session_stats(void);  /* AUDIO.CLOSE 时调 */

#ifdef __cplusplus
}
#endif
#endif


