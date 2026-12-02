#ifndef AI_DETECTOR_H
#define AI_DETECTOR_H
#include "esp_err.h"
#include <stdbool.h>
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif

/* [SCREAM-ABI-0929] AR-02 根修: 触发回调随事件携带规格 ABI 元数据
 * (v1.5.4 S04 §7.1 event_scream: +10 CLASS_ID, +11 MODEL_REV)。
 * CLASS_ID 规格未列枚举表, 工程约定: 0=unknown (唤醒桥无类别概念;
 * 真尖叫模型 DS-CNN/yamnet 族上位后按其类别表填 1..255)。
 * MODEL_REV: 0=桥接占位 (ww 桥非 AAI-006 合同模型), 合同模型 1..255。 */
#define H500_AI_CLASS_UNKNOWN    0u
#define H500_AI_MODEL_REV_NONE   0u

typedef void (*h500_ai_trigger_cb_t)(float score, uint32_t duration_ms,
                                     uint8_t class_id, uint8_t model_rev,
                                     void *user);

esp_err_t h500_ai_init(void);
esp_err_t h500_ai_start(void);  /* Starts ai_infer task if CONFIG_H500_ENABLE_AI */
void      h500_ai_stop(void);
/* Runtime call gate; RAM only, never changes persistent AI configuration.
 * A master lease expires automatically after link/master failure. */
void      h500_ai_call_pause(uint16_t lease_ms);
bool      h500_ai_detection_allowed(void);
uint32_t  h500_ai_gate_revision(void);

/* Register callback invoked when the model triggers an emergency score > threshold */
void      h500_ai_register_trigger(h500_ai_trigger_cb_t cb, void *user);

/* [WW-BRIDGE-0922] 音频链路喂帧: 与证据环同源的 16k 单声道帧 (20ms/320 样本)。
 * 桥接模式 (CONFIG_H500_ENABLE_WAKEWORD) 下由 audio_service input_task 常开调用;
 * 未使能或任务未起时为空操作。 */
void      h500_ai_feed(const int16_t *mono, int samples);

/* Stubs for getting current inference stats */
float     h500_ai_last_score(void);
uint32_t  h500_ai_total_inferences(void);

#ifdef __cplusplus
}
#endif
#endif
