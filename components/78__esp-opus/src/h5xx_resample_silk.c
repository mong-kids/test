/*
 * h5xx_resample_silk.c - libopus SILK resampler 的 H500 轻量封装
 *
 * 依赖: components/78__esp-opus/ 下原样移植的 libopus SILK resampler 子集
 * (移植自 xiaozhi-esp32 的 78__esp-opus, 目录布局与上游一致)。
 * 编译宏定义见 components/78__esp-opus/CMakeLists.txt:
 *   OPUS_BUILD, USE_ALLOCA, HAVE_ALLOCA_H
 */
#include "h5xx_resample_silk.h"

#include <string.h>

/* libopus SILK resampler 内部头 (原样移植, silk/ 为组件私有 include 路径)
 * 仅 include resampler_private.h 即可: 它内部已 include SigProc_FIX.h
 * -> typedef.h -> opus_types.h, 从而定义 opus_int32/opus_int16/opus_int
 * 之后才 include resampler_structs.h。若单独前置 include resampler_structs.h
 * 会因 opus_int32 等类型尚未定义而报 unknown type name 错误。 */
#include "resampler_private.h"

/* silk_resampler_init / silk_resampler 在 libopus 中无独立头文件声明 */
extern opus_int silk_resampler_init(silk_resampler_state_struct *S,
                                    opus_int32 Fs_Hz_in,
                                    opus_int32 Fs_Hz_out,
                                    opus_int forEnc);
extern opus_int silk_resampler(silk_resampler_state_struct *S,
                               opus_int16 out[],
                               const opus_int16 in[],
                               opus_int32 inLen);

int h5xx_resample_silk_init(h5xx_resample_silk_t *rs, uint32_t fs_in_hz, uint32_t fs_out_hz)
{
    if (rs == NULL || fs_in_hz == 0 || fs_out_hz == 0) {
        return -1;
    }
    memset(rs, 0, sizeof(*rs));

    /* forEnc=0: 解码(播放)方向, 支持 16k -> 48k 等上采样组合 */
    if (silk_resampler_init((silk_resampler_state_struct *)rs->storage,
                            (opus_int32)fs_in_hz, (opus_int32)fs_out_hz, 0) != 0) {
        return -2; /* 采样率组合不支持 */
    }
    return 0;
}

int h5xx_resample_silk_process(h5xx_resample_silk_t *rs,
                               const int16_t *in, int n_in,
                               int16_t *out, int max_out)
{
    const silk_resampler_state_struct *S;
    int out_len;

    if (rs == NULL || in == NULL || out == NULL || n_in <= 0 || max_out <= 0) {
        return -1;
    }
    S = (const silk_resampler_state_struct *)rs->storage;

    /* SILK 要求单次输入 >= 1ms 采样数 */
    if (n_in < S->Fs_in_kHz) {
        return -2;
    }
    /* 输出样本数 = n_in * Fs_out / Fs_in (silk_resampler 内部按此精确输出) */
    out_len = n_in * S->Fs_out_kHz / S->Fs_in_kHz;
    if (max_out < out_len) {
        return -3;
    }

    if (silk_resampler((silk_resampler_state_struct *)S,
                       (opus_int16 *)out, in, (opus_int32)n_in) != 0) {
        return -4;
    }
    return out_len;
}
