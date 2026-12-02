/* [DSCNN-LAND-0929] 96×40 log-mel 冻结 ABI — 节点侧特征前端 (C)
 *
 * 数学定义与 h500-aid/src/feature.cpp 逐行同源 (三方对拍已证:
 *   C(RK, feature.cpp) ↔ Python(h500feat.py) max err 8.58e-06
 *   Python(Windows) ↔ C(146 prep) fixture 交叉 max err 9.5e-07)
 * 冻结参数 (AAI-D09, 任何修改 = ABI 破坏):
 *   16k s16 mono, x/32768, 无预加重; 窗 15360 (0.96s);
 *   帧起点 i*160 (i=0..95), 帧长 400 (25ms Hann 周期窗);
 *   FFT512 单侧功率谱; 40 mel bins 80–7600Hz Slaney 面积归一;
 *   ln(max(e,1e-6)); 输出 96×40 row-major [time][mel]。
 *
 * 流式用法: h500_aifeat_push() 每 20ms 喂 320 样本; 每积累 7680 样本
 * (0.48s, 窗级 hop = kFeatHopSamples) 返回 1, 调用方取
 * h500_aifeat_window() 指针 (96*40 float, 有效期至下次 push)。
 */
#ifndef AI_FEATURE_H
#define AI_FEATURE_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define H500_FEAT_RATE        16000
#define H500_FEAT_WIN         15360   /* 0.96s 窗 */
#define H500_FEAT_HOP         7680    /* 0.48s 窗级步进 (48 帧) */
#define H500_FEAT_STFT_FRAME  400     /* 25ms 帧 */
#define H500_FEAT_STFT_HOP    160     /* 10ms 帧级步进 */
#define H500_FEAT_FFT         512
#define H500_FEAT_TFRAMES     96
#define H500_FEAT_MEL         40
#define H500_FEAT_FLAT        (H500_FEAT_TFRAMES * H500_FEAT_MEL)  /* 3840 */

int  h500_aifeat_init(void);
/* Inference-task only: discard pre-call overlap when resuming detection. */
void h500_aifeat_reset_stream(void);
/* 返回 1 = 一个新窗特征就绪 (h500_aifeat_window); 0 = 继续积累; <0 = 参数错 */
int  h500_aifeat_push(const int16_t *mono, int samples);
const float *h500_aifeat_window(void);
/* [DSCNN-PMLOCK-0929] push(incoming) 前预判: 是否触发整窗提取 (重活,
 * 调用方据此持 PM 锁); 单消费者上下文调用 */
int  h500_aifeat_boost_needed(int incoming);

/* 非流式整窗提取 (KAT/离线对拍): pcm 须 15360 样本 */
int  h500_aifeat_extract_full(const int16_t *pcm, float *out);

#ifdef __cplusplus
}
#endif
#endif
