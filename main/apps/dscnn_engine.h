/* [DSCNN-LAND-0929] DS-CNN v0.1 TFLM 推理引擎 — C 接口 (实现 C++)
 *
 * NAI-02: esp-tflite-micro==1.3.7 / esp-nn==1.2.6 (idf_component.yml 精确锁版)
 * NAI-01: 模型 69.7KiB INT8 (嵌入数组 dscnn_model.cc)
 * NAI-04: arena ≤768KiB (CONFIG_H500_DSCNN_ARENA_KB, PSRAM 分配, 实测值日志留痕)
 * NAI-05: Invoke 耗时日志留痕 (p95 门 150ms 由 KAT/回归收口)
 */
#ifndef DSCNN_ENGINE_H
#define DSCNN_ENGINE_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define DSCNN_NUM_CLASSES 5   /* 0 scream/1 distress_shout/2 crying/3 impact/4 bg */

/* 装载模型 + 分配 arena。0=ok; <0 致命 (模型/算子/arena) */
int h500_dscnn_init(void);
/* feats: 96*40 float 原始 log-mel (无归一化); probs: 5 概率 (softmax 直读)
 * 返回 argmax 类号; <0 推理失败 */
int  h500_dscnn_infer(const float *feats, float *probs);
/* 开机自检: 内嵌尖叫正控特征推理, 打印 5 类概率+耗时+arena 实占
 * 返回 argmax; <0 失败 */
int  h500_dscnn_kat(void);
size_t h500_dscnn_arena_used(void);
void   h500_dscnn_invoke_stats(uint32_t *count, int64_t *max_us);

#ifdef __cplusplus
}
#endif
#endif
