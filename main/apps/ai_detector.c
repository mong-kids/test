/* [WW-BRIDGE-0922] AI 触发源 — WakeNet 唤醒桥 (AI 链路验证车)
 *
 * 定位 (docs/07 台账 [WW-BRIDGE-0922], REQ-028 E3 前置):
 *   用 esp-sr 组件自带 wn9s_nihaoxiaozhi ("你好小智") 作为 EVENT.SCREAM 触发源,
 *   打通 检测→pre-roll 冻结→事件上报→主机确认 全链。⚠ 非 AAI-006 合同实现
 *   (TFLM 1.3.7 + DS-CNN + 96×40 特征 ABI): 触发源为闭源 WakeNet, detect 不回
 *   置信度 → score 填 0.90 占位。自有模型就绪后在本文件内替换触发源, 下游零改动。
 *
 * 架构纪律:
 *   - 走 esp-sr 独立同步组件 API (同 aec/ns/agc/vad 模式), 不用 AFE feed/fetch
 *     框架 (7版连修教训)。
 *   - 模型经 esp_srmodel_init("model") 分区加载; esp-sr CMake 把选中模型打包
 *     srmodels.bin 挂在 idf.py flash 上 (选型见 Kconfig H500_ENABLE_WAKEWORD)。
 *   - ai_wake 任务 Core1/低优先级, 通知驱动; 音频压力 (环满) 丢帧计数不阻塞。
 *   - 检测触发经 h500_app_schedule 投递 main_loop (device 状态机写归 main_loop)。
 */
#include "ai_detector.h"
#include "device_mgr.h"
#include "audio_service.h"
#include "esp_timer.h"
#include "h500_log.h"
#include "h5xx_config.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <string.h>
#include <stdlib.h>

static TaskHandle_t g_th = NULL;
static bool         g_running = false;
static h500_ai_trigger_cb_t g_cb = NULL;
static void *g_ud = NULL;
static volatile float g_last_score = 0.0f;
static volatile uint32_t g_inferences = 0;

/* [AI-CALL-GATE-1021] All-node pause broadcast, with a fail-safe lease. */
static portMUX_TYPE g_gate_mux = portMUX_INITIALIZER_UNLOCKED;
static int64_t g_call_pause_until_us;
static bool g_gate_allowed = true;
static uint32_t g_gate_revision;

void h500_ai_call_pause(uint16_t lease_ms)
{
    int64_t now = esp_timer_get_time();
    int64_t until = lease_ms ? now + (int64_t)lease_ms * 1000 : 0;
    taskENTER_CRITICAL(&g_gate_mux);
    if ((g_call_pause_until_us > now) != (lease_ms != 0)) ++g_gate_revision;
    g_call_pause_until_us = until;
    taskEXIT_CRITICAL(&g_gate_mux);
}

bool h500_ai_detection_allowed(void)
{
    h500_state_t state = h500_device_get_state();
    uint16_t session = h500_audio_get_session();
    int64_t now = esp_timer_get_time();
    taskENTER_CRITICAL(&g_gate_mux);
    bool allowed = now >= g_call_pause_until_us &&
        state != H500_STATE_ECO_PENDING && state != H500_STATE_ACTIVE_CALL &&
        (session == 0 || session == 0xFFFFu);
    if (allowed != g_gate_allowed) {
        g_gate_allowed = allowed;
        ++g_gate_revision;
    }
    taskEXIT_CRITICAL(&g_gate_mux);
    return allowed;
}

uint32_t h500_ai_gate_revision(void)
{
    taskENTER_CRITICAL(&g_gate_mux);
    uint32_t revision = g_gate_revision;
    taskEXIT_CRITICAL(&g_gate_mux);
    return revision;
}


/* [DSCNN-LAND-0929] DS-CNN v0.1 真引擎 (AAI-006 合同形态): 96×40 冻结 ABI
 * 特征 (ai_feature.c, 与 h500-aid feature.cpp 逐行同源) → TFLM INT8 推理
 * (dscnn_engine.cc, 模型嵌入 dscnn_model.cc) → 0.90×3 连续窗判决 (AAI-06)
 * + 冷却 → 触发回调 ([SCREAM-ABI-0929] class/rev 透传)。
 * 与唤醒桥互斥使能 (Kconfig 二选一), 防未引用告警 (-Werror)。 */
#if defined(CONFIG_H500_ENABLE_AI) && !defined(CONFIG_H500_ENABLE_WAKEWORD)

#include "ai_feature.h"
#include "dscnn_engine.h"
#include "dscnn_kat_scream.h"        /* [DSCNN-FEATCHECK-0929] PCM/f32 fixture */
#include "eco_mgr.h"                 /* [DSCNN-ECOBOOST-0929] h500_eco_pm_boost */
#include "esp_attr.h"
#include "esp_log.h"
#include "esp_private/esp_clk.h"
#include "esp_timer.h"

/* [DSCNN-RING2-0929y] 16×20ms=320ms: 突发段 (提取+推理 ~420ms) 期间到达的帧
 * 必须被环吸收否则溢出丢帧 (实测 30% drop → 节拍 0.7s/窗, 3 连窗算术不可达);
 * esp-dsp 启用时突发 ~285ms < 320ms → 零丢帧节拍回 0.48s。+10.2KB 内部 BSS
 * (boot 余 39K→~29K, 0929c 事故红线 2K 安全余量足)。 */
#define AI_RING_CAP        (320 * 16)
#define AI_TRIG_CLASS_MASK 0x03u       /* bit0 scream / bit1 distress_shout */

static int16_t            ai_ring[AI_RING_CAP];
static volatile int       ai_ring_r = 0, ai_ring_w = 0, ai_ring_cnt = 0;
static volatile uint32_t  ai_drop_cnt = 0;
static portMUX_TYPE       ai_mux = portMUX_INITIALIZER_UNLOCKED;
static int64_t            ai_last_trig_us = 0;
/* [DSCNN-ECOBOOST-0929] ECO 门控 max=min=80MHz 是 esp_pm_configure 天花板,
 * PM 锁顶不过 — 推理突发全速改走策略层 h500_eco_pm_boost()。 */

/* 工程类别表 [SCREAM-ABI-0929]: 模型类 0..4 → 事件 CLASS_ID 1..5
 * (0=unknown 保留); MODEL_REV=1 (DS-CNN v0.1 合同模型首版)。 */
#define DSCNN_MODEL_REV    1u

/* [DSCNN-BUILDTAG-0929] 代码版本标签 — 每次改动 ai_* 后必须同步 bump
 * (与 docs/07 台账 tag 对齐; 判版本看此标签, 勿信 Compile time — IDF
 * 增量构建不刷新时间戳, 0929 两次误判教训)。日志出现在 init/心跳/TRIGGER。
 * 版本史: 0929s=NAI-07 双通道判决(single 0.92 + vote 2/3≥0.82); 0929q=会话期 AI 喂帧门控(0929u DL-only 升级为任意会话, 规格=检测属非活动节点); 0929p=日志降噪(pm INFO 压制+W 活动门控); 0929k=esp-dsp FFT 对齐+自校验回退; 0929j=esp-dsp 首版(翻车);
 * 0929i=FEAT-ABI 吸附根修; 0929h=B级对拍; 0929g=ECOBOOST; 0929f=测量版;
 * 0929e=PM锁; 0929c=RAMFIX; 首版=0929(DSCNN-LAND)。 */
#define DSCNN_BUILD_TAG    "1021-call-gate"

static void ai_infer_task(void *arg)
{
    (void)arg;
    int16_t buf[320];
    float probs[DSCNN_NUM_CLASSES];
    /* [DSCNN-NAI07-0929] 双通道判决 (NAI-07 种子, 替换 AAI-D10 连续 3 窗):
     *   single: score ≥0.92 一次即触发 (捕捉突发强窗)
     *   vote:   最近 3 窗滑动, 2 窗 ≥0.82 也触发 (容忍中间弱窗)
     * 滑动 3-slot 历史 (规格 S06 §14 "0.48s hop 단위의 3-slot score history") */
    float score_hist[3] = {0, 0, 0};      /* 最近 3 窗触发类分数 */
    int   hist_idx = 0;
    uint32_t gate_revision = h500_ai_gate_revision();
    int   vote_cnt = 0;                   /* 当前滑动窗内 ≥vote 阈的窗数 */
    H500_LOGI(LOG_AI, "[DSCNN] ai_infer task running (ring=%d smp, NAI-07 dual)",
              AI_RING_CAP);

    while (g_running) {
        ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(100));
        bool allowed = h500_ai_detection_allowed();
        uint32_t revision = h500_ai_gate_revision();
        if (!allowed || revision != gate_revision) {
            taskENTER_CRITICAL(&ai_mux);
            ai_ring_r = ai_ring_w = ai_ring_cnt = 0;
            taskEXIT_CRITICAL(&ai_mux);
            h500_aifeat_reset_stream();
            memset(score_hist, 0, sizeof(score_hist));
            hist_idx = vote_cnt = 0;
            gate_revision = revision;
            if (!allowed) continue;
        }
        while (g_running && ai_ring_cnt >= 320) {
            if (!h500_ai_detection_allowed()) break;
            taskENTER_CRITICAL(&ai_mux);
            for (int i = 0; i < 320; ++i) {
                buf[i] = ai_ring[ai_ring_r];
                if (++ai_ring_r == AI_RING_CAP) ai_ring_r = 0;
            }
            ai_ring_cnt -= 320;
            taskEXIT_CRITICAL(&ai_mux);

            /* [DSCNN-PMLOCK-0929] 细粒度持锁: 仅"本帧凑满推理窗"的重活期
             * (整窗 FFT + Invoke) 拿 CPU_FREQ_MAX; 平时 20ms 喂帧是 memcpy,
             * 80MHz 足够 — 保住 ECO 降频占空 (功耗权衡见台账)。 */
            bool boost = (h500_aifeat_boost_needed(320) == 1);
            if (boost) h500_eco_pm_boost(true);
            if (h500_aifeat_push(buf, 320) == 1) {
                const float *feat = h500_aifeat_window();
                int cls = (feat != NULL && h500_ai_detection_allowed() &&
                           gate_revision == h500_ai_gate_revision())
                        ? h500_dscnn_infer(feat, probs) : -1;
                if (cls >= 0) {
                    g_inferences++;       /* 窗级计数 (0.48s/窗) */
                    if ((g_inferences % 100) == 0) {
                        uint32_t cnt = 0;
                        int64_t mus = 0;
                        h500_dscnn_invoke_stats(&cnt, &mus);
                        H500_LOGI(LOG_AI, "[DSCNN] build=%s wins=%u "
                                  "invoke_max=%luus cpu=%uMHz drop=%u "
                                  "(NAI-05 门 150ms)",
                                  DSCNN_BUILD_TAG,
                                  (unsigned)g_inferences, (unsigned long)mus,
                                  (unsigned)(esp_clk_cpu_freq() / 1000000),
                                  (unsigned)ai_drop_cnt);
                    }

                    /* 触发类 (mask 内) 取最大概率; 非触发类仅遥测 */
                    float score = -1.0f;
                    int tcls = -1;
                    for (int c = 0; c < DSCNN_NUM_CLASSES; ++c) {
                        if ((AI_TRIG_CLASS_MASK & (1u << c)) &&
                            probs[c] > score) {
                            score = probs[c];
                            tcls = c;
                        }
                    }
                    float dbg_thr =
                        (float)CONFIG_H500_AI_TRIGGER_PERMILLE / 1000.0f;
#ifdef CONFIG_H500_AI_DEBUG_WINDOW
                    bool dbg_active = (score >= 0.1f) || (vote_cnt > 0);
                    if (dbg_active)
                    H500_LOGI(LOG_AI, "[DSCNN-W] w=%u trig=%d/1000 cls=%d "
                              "sc=%d sh=%d cr=%d im=%d bg=%d",
                              (unsigned)g_inferences,
                              (int)((score < 0 ? 0 : score) * 1000.0f + 0.5f),
                              cls,
                              (int)(probs[0] * 1000.0f + 0.5f),
                              (int)(probs[1] * 1000.0f + 0.5f),
                              (int)(probs[2] * 1000.0f + 0.5f),
                              (int)(probs[3] * 1000.0f + 0.5f),
                              (int)(probs[4] * 1000.0f + 0.5f));
#endif
                    /* [DSCNN-NAI07-0929] 双通道判决 (NAI-07 种子):
                     *   single_high: score ≥ 0.92 → 直接触发
                     *   vote_2of3:   滑动 3-slot 里 2 窗 ≥ 0.82 → 触发
                     *dbg_thr 用于测量阈值覆盖 (vote 门随 dbg_thr 走, single 固定 0.92) */
                    const float SINGLE_THR = 0.92f;
                    float vote_thr = dbg_thr;   /* 测量版可调, 正式=0.82 */
                    /* 滑动历史: 移出旧值, 移入新值 */
                    float old = score_hist[hist_idx];
                    score_hist[hist_idx] = (tcls >= 0) ? score : 0.0f;
                    hist_idx = (hist_idx + 1) % 3;
                    /* 重算 vote 计数 (简单全扫 3 slot, 比 diff 维护可靠) */
                    vote_cnt = 0;
                    for (int s = 0; s < 3; ++s)
                        if (score_hist[s] >= vote_thr) vote_cnt++;

                    bool fire = (score >= SINGLE_THR) || (vote_cnt >= 2);

                    int64_t now = esp_timer_get_time();
                    if (fire && h500_ai_detection_allowed() &&
                        gate_revision == h500_ai_gate_revision() &&
                        now - ai_last_trig_us >=
                            (int64_t)CONFIG_H500_AI_COOLDOWN_MS * 1000) {
                        ai_last_trig_us = now;
                        g_last_score = score;
                        const char *chan = (score >= SINGLE_THR)
                                            ? "single" : "vote";
                        H500_LOGW(LOG_AI, "[DSCNN] TRIGGER build=%s "
                                  "class=%d(%s) score=%d/1000 chan=%s "
                                  "vote=%d/3 drop=%u",
                                  DSCNN_BUILD_TAG,
                                  tcls, tcls == 0 ? "scream" : "distress",
                                  (int)(score * 1000.0f + 0.5f), chan,
                                  vote_cnt, (unsigned)ai_drop_cnt);
                        if (g_cb) {
                            g_cb(score, 480u,
                                 (uint8_t)(tcls + 1), DSCNN_MODEL_REV, g_ud);
                        }
                        /* 触发后清滑动窗 (冷却防连发) */
                        score_hist[0] = score_hist[1] = score_hist[2] = 0;
                        vote_cnt = 0;
                    }
                }
            }
            if (boost) h500_eco_pm_boost(false);
        }
    }
    vTaskDelete(NULL);
}

static void ai_feed(const int16_t *mono, int n)
{
    if (!g_running) return;
    taskENTER_CRITICAL(&ai_mux);
    for (int i = 0; i < n; i++) {
        if (ai_ring_cnt >= AI_RING_CAP) {
            ai_drop_cnt++;   /* 音频压力: AI 让位, 丢弃并计数 (AAI-006 §16) */
            break;
        }
        ai_ring[ai_ring_w] = mono[i];
        if (++ai_ring_w == AI_RING_CAP) ai_ring_w = 0;
        ai_ring_cnt++;
    }
    taskEXIT_CRITICAL(&ai_mux);
    if (g_th != NULL) xTaskNotifyGive(g_th);
}
#endif

#ifdef CONFIG_H500_ENABLE_WAKEWORD

#include "esp_wn_iface.h"
#include "esp_wn_models.h"
#include "model_path.h"
#include "esp_timer.h"

#define WW_COOLDOWN_US   3000000LL   /* 触发后 3s 冷却 (防 ECO_PENDING 期重触发) */

static srmodel_list_t      *s_models   = NULL;
static const esp_wn_iface_t *s_wn     = NULL;
static model_iface_data_t  *s_wn_data  = NULL;
static int                  s_chunk    = 0;      /* wakenet 单次检测样本数 (16k) */
static int16_t             *s_ring     = NULL;   /* wakenet chunk 对齐环形缓冲 */
static int                  s_ring_cap = 0;
static volatile int         s_ring_r = 0, s_ring_w = 0, s_ring_cnt = 0;
static volatile uint32_t    s_drop_cnt = 0;      /* 音频压力丢帧计数 (诊断) */
static portMUX_TYPE         s_mux = portMUX_INITIALIZER_UNLOCKED;
static int64_t              s_last_trig_us = 0;
static bool                 s_have_trig = false;

static void ai_wake_task(void *arg)
{
    (void)arg;
    int16_t *buf = malloc(s_chunk * sizeof(int16_t));
    if (buf == NULL) {
        H500_LOGE(LOG_AI, "[WW] chunk buffer alloc failed, bridge idle");
        g_running = false;
        vTaskDelete(NULL);
        return;
    }
    uint32_t gate_revision = h500_ai_gate_revision();
    const int chunk = s_chunk;
    H500_LOGI(LOG_AI, "[WW] ai_wake task running (chunk=%d)", chunk);

    while (g_running) {
        ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(100));
        bool allowed = h500_ai_detection_allowed();
        uint32_t revision = h500_ai_gate_revision();
        if (!allowed || revision != gate_revision) {
            taskENTER_CRITICAL(&s_mux);
            s_ring_r = s_ring_w = s_ring_cnt = 0;
            taskEXIT_CRITICAL(&s_mux);
            s_wn->clean(s_wn_data);
            gate_revision = revision;
            if (!allowed) continue;
        }
        while (g_running && s_ring_cnt >= chunk) {
            if (!h500_ai_detection_allowed()) break;
            taskENTER_CRITICAL(&s_mux);
            for (int i = 0; i < chunk; i++) {
                buf[i] = s_ring[s_ring_r];
                if (++s_ring_r == s_ring_cap) s_ring_r = 0;
            }
            s_ring_cnt -= chunk;
            taskEXIT_CRITICAL(&s_mux);

            g_inferences++;
            int r = s_wn->detect(s_wn_data, buf);
            if (r > 0 && h500_ai_detection_allowed() &&
                gate_revision == h500_ai_gate_revision()) {
                int64_t now = esp_timer_get_time();
                if (!s_have_trig || now - s_last_trig_us >= WW_COOLDOWN_US) {
                    s_have_trig = true;
                    s_last_trig_us = now;
                    g_last_score = 0.90f;   /* wakenet 无置信度输出, 占位值 */
                    H500_LOGW(LOG_AI, "[WW] wake word detected → trigger (drop=%u)",
                              (unsigned)s_drop_cnt);
                    if (g_cb) g_cb(g_last_score, 500, H500_AI_CLASS_UNKNOWN,
                                   H500_AI_MODEL_REV_NONE, g_ud);
                }
            }
        }
    }
    free(buf);
    vTaskDelete(NULL);
}

static esp_err_t ww_init(void)
{
    s_models = esp_srmodel_init("model");
    char *wn = (s_models != NULL) ? esp_srmodel_filter(s_models, ESP_WN_PREFIX, NULL) : NULL;
    if (wn == NULL) {
        H500_LOGE(LOG_AI, "[WW] wakenet model not found in 'model' partition — "
                          "idf.py flash 会自动烧 srmodels.bin, 在位后重启生效");
        return ESP_ERR_NOT_FOUND;
    }
    s_wn = esp_wn_handle_from_name(wn);
    if (s_wn == NULL) {
        H500_LOGE(LOG_AI, "[WW] no iface for model '%s'", wn);
        return ESP_ERR_NOT_SUPPORTED;
    }
    s_wn_data = s_wn->create(wn, DET_MODE_90);
    if (s_wn_data == NULL) {
        H500_LOGE(LOG_AI, "[WW] model create failed '%s'", wn);
        return ESP_FAIL;
    }
    s_chunk = s_wn->get_samp_chunksize(s_wn_data);
    int rate  = s_wn->get_samp_rate(s_wn_data);
    if (s_chunk <= 0 || rate != 16000) {
        H500_LOGE(LOG_AI, "[WW] unexpected model geometry chunk=%d rate=%d", s_chunk, rate);
        return ESP_ERR_NOT_SUPPORTED;
    }
    s_ring_cap = s_chunk * 4;   /* ≥2 chunk 积压 + 20ms 帧粒度余量 */
    s_ring = malloc(s_ring_cap * sizeof(int16_t));
    if (s_ring == NULL) {
        H500_LOGE(LOG_AI, "[WW] ring alloc failed (%d smp)", s_ring_cap);
        return ESP_ERR_NO_MEM;
    }
    s_ring_r = s_ring_w = s_ring_cnt = 0;
    H500_LOGI(LOG_AI, "[WW] wakenet '%s' ready (chunk=%d, %.0fms, ring=%d smp)",
              wn, s_chunk, s_chunk * 1000.0f / rate, s_ring_cap);
    return ESP_OK;
}

static void ww_feed(const int16_t *mono, int n)
{
    if (!g_running || s_ring == NULL) return;
    taskENTER_CRITICAL(&s_mux);
    for (int i = 0; i < n; i++) {
        if (s_ring_cnt >= s_ring_cap) {
            s_drop_cnt++;   /* 音频压力: AI 让位, 丢弃并计数 (AAI-006 §16 语义) */
            break;
        }
        s_ring[s_ring_w] = mono[i];
        if (++s_ring_w == s_ring_cap) s_ring_w = 0;
        s_ring_cnt++;
    }
    taskEXIT_CRITICAL(&s_mux);
    if (g_th != NULL) xTaskNotifyGive(g_th);
}

#endif /* CONFIG_H500_ENABLE_WAKEWORD */

esp_err_t h500_ai_init(void)
{
    g_running = false;
#if defined(CONFIG_H500_ENABLE_WAKEWORD)
    return ww_init();
#elif defined(CONFIG_H500_ENABLE_AI) && !defined(CONFIG_H500_ENABLE_WAKEWORD)
    /* [DSCNN-LAND-0929] 特征表 + 模型装载 + 开机 KAT (尖叫正控) */
    if (h500_aifeat_init() != 0) return ESP_FAIL;
    /* [DSCNN-FEATCHECK-0929] B级对拍 (执行计划阶段1): 片上 ai_feature 提取
     * 内嵌 PCM fixture, 与 PC h500feat 存档 (同窗) 逐位比对 — ai_feature.c
     * 移植正确性首证 (此前 KAT 用 PC 特征数组绕开了片上特征链)。
     * 判读: 参考 RK↔py 8.6e-6; >1e-2 (10000e-6) 移植可疑须查。 */
    {
        static EXT_RAM_BSS_ATTR float chk[H500_FEAT_FLAT]; /* 15KB PSRAM (内部 RAM 预算紧, 一次性用例无 cache 顾虑) */
        h500_aifeat_extract_full(dscnn_kat_scream_pcm, chk);
        float maxerr = 0.0f;
        for (int i = 0; i < H500_FEAT_FLAT; ++i) {
            float d = chk[i] - dscnn_kat_scream_feat[i];
            if (d < 0.0f) d = -d;
            if (d > maxerr) maxerr = d;
        }
        H500_LOGI(LOG_AI, "[DSCNN-FEATCHECK] 片上特征 vs PC 存档 max_err=%d e-6",
                  (int)(maxerr * 1000000.0f));
    }
    if (h500_dscnn_init() != 0) {
        H500_LOGE(LOG_AI, "[DSCNN] engine init failed → 触发源不可用");
        return ESP_FAIL;
    }
    /* [DSCNN-LOGDEN-0929p] esp_pm 每次变频打两条 INFO (0.48s 一对=刷屏主源),
     * boost 机制已板验 — 压到 WARN (变频失败仍可见)。 */
    esp_log_level_set("pm", ESP_LOG_WARN);
    int kat_cls = h500_dscnn_kat();
    /* [DSCNN-KAT-REV-0929] argmax 不断言: fixture=fs_win3 首窗, PC float 模型
     * 同窗 scream_max 也仅 0.44 (强窗在后面) — "期望 argmax=0" 撤回。
     * KAT 语义 = 管线自证 (推理通/概率和≈1/确定性/耗时)。
     * scream-argmax 断言待 146 恢复: PC 选强窗重制 fixture + h5/tflite
     * 双对照 (INT8 量化精度从未验过, 一并收口)。 */
    H500_LOGI(LOG_AI, "[DSCNN] init done (build=%s), KAT argmax=%d "
              "(管线自证, 不断言类别; 强窗 fixture 待 146)",
              DSCNN_BUILD_TAG, kat_cls);
    return ESP_OK;
#else
    H500_LOGW(LOG_AI, "ai init: no AI source enabled → stubbed out");
    return ESP_OK;
#endif
}

esp_err_t h500_ai_start(void)
{
    if (g_running) return ESP_OK;
#if defined(CONFIG_H500_ENABLE_WAKEWORD)
    if (s_wn_data == NULL) return ESP_ERR_INVALID_STATE;
    g_running = true;
    if (xTaskCreatePinnedToCore(ai_wake_task, "ai_wake",
                                CONFIG_H500_WAKEWORD_STACK, NULL,
                                H500_TASK_PRIO_AI_INFER, &g_th, 1) != pdPASS) {
        g_running = false;
        g_th = NULL;
        H500_LOGE(LOG_AI, "[WW] ai_wake task create failed");
        return ESP_FAIL;
    }
    return ESP_OK;
#elif defined(CONFIG_H500_ENABLE_AI)
    if (g_running) return ESP_OK;
    g_running = true;
    xTaskCreatePinnedToCore(ai_infer_task, "ai_infer",
                            CONFIG_H500_AI_INFER_STACK, NULL,
                            H500_TASK_PRIO_AI_INFER, &g_th, 1);
    return ESP_OK;
#else
    return ESP_ERR_NOT_SUPPORTED;
#endif
}

void h500_ai_stop(void)
{
    g_running = false;
    if (g_th) { vTaskDelete(g_th); g_th = NULL; }
}

void h500_ai_register_trigger(h500_ai_trigger_cb_t cb, void *user)
{
    g_cb = cb;
    g_ud = user;
}

void h500_ai_feed(const int16_t *mono, int samples)
{
    if (!h500_ai_detection_allowed()) return;
#if defined(CONFIG_H500_ENABLE_WAKEWORD)
    ww_feed(mono, samples);
#elif defined(CONFIG_H500_ENABLE_AI) && !defined(CONFIG_H500_ENABLE_WAKEWORD)
    ai_feed(mono, samples);
#else
    (void)mono;
    (void)samples;
#endif
}

float    h500_ai_last_score(void)       { return g_last_score; }
uint32_t h500_ai_total_inferences(void) { return g_inferences; }
