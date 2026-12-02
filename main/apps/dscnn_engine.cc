/* [DSCNN-LAND-0929] DS-CNN v0.1 TFLM 引擎 (micro_speech 1.3.7 API 姿势)
 *
 * 输入张量: int8 NHWC (1,96,40,1), 量化参数运行时自读 (scale/zero_point),
 *   不硬编码 — 换模型 (v0.2/v1) 无需改本文件。
 * 输出张量: int8 softmax 5 类 → dequant 概率直用 (多标签/softmax 教训:
 *   yamnet sigmoid 与 softmax 语义勿混, 本模型训练即 softmax 概率)。
 */
#include "dscnn_engine.h"

#include <math.h>
#include <string.h>

#include "esp_log.h"
#include "esp_timer.h"
#include "esp_heap_caps.h"

#include "tensorflow/lite/core/c/common.h"
#include "tensorflow/lite/micro/micro_interpreter.h"
#include "tensorflow/lite/micro/micro_mutable_op_resolver.h"
#include "tensorflow/lite/schema/schema_generated.h"

#include "ai_feature.h"
#include "dscnn_kat_scream.h"
#include "dscnn_model.h"

static const char *TAG = "h500.dscnn";

namespace {

tflite::MicroInterpreter *s_interp = nullptr;
TfLiteTensor *s_in = nullptr;
TfLiteTensor *s_out = nullptr;
float s_in_scale = 1.0f;
int32_t s_in_zp = 0;
float s_out_scale = 1.0f / 255.0f;
int32_t s_out_zp = -128;
uint8_t *s_arena = nullptr;
bool s_ready = false;
int64_t s_last_invoke_us = 0;
uint32_t s_invokes = 0;
int64_t s_invoke_max_us = 0;

float tensor_scale(const TfLiteTensor *t)
{
    /* 新版量化在 t->quantization (params 字段是旧版内联 scale/zero_point) */
    if (t->quantization.type == kTfLiteAffineQuantization) {
        auto *aff = reinterpret_cast<TfLiteAffineQuantization *>(
            t->quantization.params);
        if (aff != nullptr && aff->scale != nullptr && aff->scale->size > 0)
            return aff->scale->data[0];
    }
    return t->params.scale;   /* 旧版回退 (无量化参数时为 0, 调用方判异常) */
}

int32_t tensor_zero_point(const TfLiteTensor *t)
{
    if (t->quantization.type == kTfLiteAffineQuantization) {
        auto *aff = reinterpret_cast<TfLiteAffineQuantization *>(
            t->quantization.params);
        if (aff != nullptr && aff->zero_point != nullptr &&
            aff->zero_point->size > 0)
            return aff->zero_point->data[0];
    }
    return t->params.zero_point;
}

}  // namespace

int h500_dscnn_init(void)
{
    if (s_ready) return 0;

    const tflite::Model *model =
        tflite::GetModel(dscnn_model_tflite);
    if (model->version() != TFLITE_SCHEMA_VERSION) {
        ESP_LOGE(TAG, "model schema ver %lu != %d (ABI 不符, 拒载)",
                 (unsigned long)model->version(), TFLITE_SCHEMA_VERSION);
        return -1;
    }

    /* 算子清单 = quant.py 产物五件 (TFLM 1.3.7 全支持, 训练侧已核) */
    static tflite::MicroMutableOpResolver<5> resolver;
    if (resolver.AddConv2D() != kTfLiteOk ||
        resolver.AddDepthwiseConv2D() != kTfLiteOk ||
        resolver.AddFullyConnected() != kTfLiteOk ||
        resolver.AddMean() != kTfLiteOk ||
        resolver.AddSoftmax() != kTfLiteOk) {
        ESP_LOGE(TAG, "op resolver add failed");
        return -2;
    }

    s_arena = (uint8_t *)heap_caps_malloc(
        CONFIG_H500_DSCNN_ARENA_KB * 1024, MALLOC_CAP_SPIRAM);
    if (s_arena == nullptr) {
        ESP_LOGE(TAG, "arena %dKB PSRAM alloc failed", CONFIG_H500_DSCNN_ARENA_KB);
        return -3;
    }

    static tflite::MicroInterpreter interp(model, resolver, s_arena,
                                           (size_t)CONFIG_H500_DSCNN_ARENA_KB * 1024);
    s_interp = &interp;
    if (interp.AllocateTensors() != kTfLiteOk) {
        ESP_LOGE(TAG, "AllocateTensors failed (arena %dKB 不足? NAI-04 核对)",
                 CONFIG_H500_DSCNN_ARENA_KB);
        return -4;
    }

    s_in = interp.input(0);
    s_out = interp.output(0);
    if (s_in->dims->size != 4 || s_in->dims->data[1] != H500_FEAT_TFRAMES ||
        s_in->dims->data[2] != H500_FEAT_MEL || s_in->type != kTfLiteInt8 ||
        s_out->dims->data[s_out->dims->size - 1] != DSCNN_NUM_CLASSES) {
        ESP_LOGE(TAG, "tensor 形状/类型不符: in dims=%d type=%d",
                 s_in->dims->data[1], (int)s_in->type);
        return -5;
    }
    s_in_scale = tensor_scale(s_in);
    s_in_zp = tensor_zero_point(s_in);
    s_out_scale = tensor_scale(s_out);
    s_out_zp = tensor_zero_point(s_out);
    if (s_in_scale <= 0.0f || s_out_scale <= 0.0f) {
        ESP_LOGE(TAG, "量化参数缺失 (in_scale_e6=%ld out_scale_e6=%ld)",
                 (long)(s_in_scale * 1000000.0f),
                 (long)(s_out_scale * 1000000.0f));
        return -6;
    }

    s_ready = true;
    /* newlib nano 无 %f/%lld (项目已知坑) — scale 取微度整数 */
    ESP_LOGI(TAG, "DS-CNN v0.1 ready: arena=%dKB used=%uB in_scale_e6=%ld "
              "in_zp=%ld out_scale_e6=%ld",
              CONFIG_H500_DSCNN_ARENA_KB,
              (unsigned)h500_dscnn_arena_used(),
              (long)(s_in_scale * 1000000.0f), (long)s_in_zp,
              (long)(s_out_scale * 1000000.0f));
    return 0;
}

int h500_dscnn_infer(const float *feats, float *probs)
{
    if (!s_ready || feats == nullptr || probs == nullptr) return -1;

    int8_t *dst = tflite::GetTensorData<int8_t>(s_in);
    for (int i = 0; i < H500_FEAT_FLAT; ++i) {
        int q = (int)lroundf(feats[i] / s_in_scale) + s_in_zp;
        if (q > 127) q = 127;
        if (q < -128) q = -128;
        dst[i] = (int8_t)q;
    }

    int64_t t0 = esp_timer_get_time();
    if (s_interp->Invoke() != kTfLiteOk) {
        ESP_LOGE(TAG, "Invoke failed");
        return -2;
    }
    s_last_invoke_us = esp_timer_get_time() - t0;
    ++s_invokes;
    if (s_last_invoke_us > s_invoke_max_us) s_invoke_max_us = s_last_invoke_us;

    const int8_t *src = tflite::GetTensorData<int8_t>(s_out);
    int argmax = 0;
    for (int c = 0; c < DSCNN_NUM_CLASSES; ++c) {
        probs[c] = ((float)src[c] - (float)s_out_zp) * s_out_scale;
        if (probs[c] > probs[argmax]) argmax = c;
    }
    return argmax;
}

int h500_dscnn_kat(void)
{
    float probs[DSCNN_NUM_CLASSES];
    if (!s_ready) return -1;
    int cls = h500_dscnn_infer(dscnn_kat_scream_feat, probs);
    if (cls < 0) return cls;
    /* [DSCNN-KAT] 尖叫正控: 期望 scream(0) 为 argmax (PC h5 对照值待回归)
     * NAI-05 首测: invoke 耗时 p95 门 150ms; NAI-04: arena used ≤768KiB */
    ESP_LOGI(TAG, "[DSCNN-KAT] scream=%d shout=%d cry=%d imp=%d bg=%d "
              "(permille) -> argmax=%d | invoke=%luus arena=%uB",
              (int)(probs[0] * 1000.0f + 0.5f),
              (int)(probs[1] * 1000.0f + 0.5f),
              (int)(probs[2] * 1000.0f + 0.5f),
              (int)(probs[3] * 1000.0f + 0.5f),
              (int)(probs[4] * 1000.0f + 0.5f), cls,
              (unsigned long)s_last_invoke_us,
              (unsigned)h500_dscnn_arena_used());
    return cls;
}

size_t h500_dscnn_arena_used(void)
{
    return s_interp != nullptr ? s_interp->arena_used_bytes() : 0;
}

void h500_dscnn_invoke_stats(uint32_t *count, int64_t *max_us)
{
    if (count) *count = s_invokes;
    if (max_us) *max_us = s_invoke_max_us;
}
