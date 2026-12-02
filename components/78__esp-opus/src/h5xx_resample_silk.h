/*
 * h5xx_resample_silk.h - libopus SILK resampler 的 H500 轻量封装
 *
 * 背景: 移植自 xiaozhi-esp32 的 78__esp-opus 组件 (libopus SILK 多相 FIR
 * 重采样器), 用于替代 h5xx_resample_up 的近似线性插值方案, 提供高质量
 * 重采样。源码见 components/78__esp-opus/ (libopus BSD-3 许可, 原样移植,
 * 目录布局与 xiaozhi 上游一致, 便于对比)。
 *
 * 说明: 内部状态为 silk_resampler_state_struct (约 288B), 此处以对齐的
 * uint32_t 数组形式暴露完整类型, 便于调用方静态分配, 同时不暴露 libopus
 * 内部头文件。H5XX_RS_SILK_STORAGE_WORDS 为内部状态大小的 4 字节对齐上限,
 * 不得缩小。
 */
#ifndef H5XX_RESAMPLE_SILK_H
#define H5XX_RESAMPLE_SILK_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define H5XX_RS_SILK_STORAGE_WORDS 96U /* 384B >= 内部状态 288B */

typedef struct {
    uint32_t storage[H5XX_RS_SILK_STORAGE_WORDS];
} h5xx_resample_silk_t;

/* 初始化重采样器。
 * fs_in_hz / fs_out_hz 支持与 libopus 相同的组合:
 *   解码方向(播放): 输入 8k/12k/16k, 输出 8k/12k/16k/24k/48k
 *   编码方向(录音): 输入 8k/12k/16k/24k/48k, 输出 8k/12k/16k
 * @return 0 成功; <0 失败(参数非法或采样率组合不支持)
 */
int h5xx_resample_silk_init(h5xx_resample_silk_t *rs, uint32_t fs_in_hz, uint32_t fs_out_hz);

/* 处理一段 mono PCM16 数据。
 * in:  输入 PCM16, 单次输入须 >= 1ms 采样数 (n_in >= fs_in_hz / 1000)
 * out: 输出 PCM16, 需能容纳 n_in * fs_out_hz / fs_in_hz 个样本
 * @return 实际输出样本数(正数); <0 失败
 */
int h5xx_resample_silk_process(h5xx_resample_silk_t *rs,
                               const int16_t *in, int n_in,
                               int16_t *out, int max_out);

#ifdef __cplusplus
}
#endif

#endif /* H5XX_RESAMPLE_SILK_H */
