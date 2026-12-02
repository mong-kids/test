/* [SENTRY-0928] 节点音频哨兵实现 — 见 sentry_mgr.h 头注与方案文档。
 *
 * 判据常量依据: 0927 电波音实测(底噪 -21dB vs 净 -51~-67dB, 106Hz 梳+3Hz 包络)
 * + 0928m 分析器口径; 双门限 = max(基线+12dB, -40dBFS 绝对地板) 防基线漂移
 * (渐变劣化由主机侧 soak 轮兜底, 哨兵专抓突发)。
 *
 * [SENTRY-FIX-0929] 两处观测缺陷根修 (0929 长跑 57 事件实测定罪):
 *  a) dur 含会话时长: 会话门控停摆期秒 tick 不跑, 但 dur=挂钟差 → evt#11
 *     打出 110s 虚高。改为事件期实际 feed 秒数累计 (s_evt_fed_s)。
 *  b) 触发秒频带丢失: 事件在秒边界 (sen_sec_tick) 才置位, 该秒 50 帧已流过
 *     逐帧频带刷新判断 → 触发秒(常即峰值秒)形态全 -60, 短瞬态 56% 落
 *     cls=5 兜底。改为逐帧"破本秒纪录"即跑 Goertzel 存秒峰值帧形态,
 *     秒边界并入事件 (秒粒度 0.707 包络合并, 语义与原逐帧一致)。
 */
#include "sentry_mgr.h"
#include "ai_detector.h"
#include "h500_log.h"
#include "h5xx_config.h"
#include "audio_service.h"   /* [SENTRY-GATE-0928c] h500_audio_get_session 会话门控 */

#include "freertos/FreeRTOS.h"
#include "esp_timer.h"
#include <math.h>
#include <stdbool.h>
#include <string.h>

#ifdef CONFIG_H500_AUDIO_SENTRY

/* ---- 判据常量 (v1, 台架 V1/V2 用例后可校准; 动阈值属诊断, 不入 signed config) ---- */
#define SEN_WARMUP_S        60     /* 基线采集期: 60 个秒中值 */
#define SEN_EMA_A_PER_S     0.002f /* 秒中值 EMA (τ≈500s≈8min) */
#define SEN_EXCEED_DB       12.0f  /* 超基线门 */
#define SEN_ABS_FLOOR_DBFS  (-40.0f) /* 绝对地板 (净样本 p10 -51dB, 门留 11dB) */
#define SEN_EXIT_DB         6.0f   /* 事件退出迟滞 (回落到基线+6dB 之下) */
#define SEN_EXIT_HOLD_S     2      /* 连续 N 秒低于退出门才结束 */
#define SEN_SEC_FRAMES      50     /* 50 帧 = 1s (320 样本/20ms) */
#define SEN_RING_N          16     /* 事件环槽数 (16×16B=256B) */

/* 8 频带 (Hz): 低两根对准 TDMA 梳族 (106/217), 余下铺语音带 */
static const uint16_t s_band_hz[8] = { 106, 217, 500, 1000, 2000, 3500, 5000, 7000 };

/* 事件分类 */
enum {
    SEN_CLS_UNKNOWN = 0,
    SEN_CLS_RF_TDMA = 1,   /* 低频梳族主导 (b106/b217/b500 中最强且三者显著) */
    SEN_CLS_BROADBAND = 2, /* ≥4 频带接近最强 = 宽带 (0927 脏2 形态) */
    SEN_CLS_TONE = 3,      /* 单频带孤峰 */
    SEN_CLS_DC = 4,        /* 直流阶跃 (帧均值大幅偏移主导) */
    SEN_CLS_MIXED = 5,
};

typedef struct {
    uint32_t t_start_s;
    uint16_t dur_s;
    int8_t   peak_db;      /* 峰值 RMS 相对基线 dB (饱和 +60) */
    uint8_t  cls;
    int8_t   band_rel_db[8]; /* 峰值秒 8 频带相对最强带 (0=最强, 饱和 -60) */
} sentry_evt_t;

/* ---- 运行态 (feed: Core1 音频任务; pop: cmd 分发上下文 → portMUX) ---- */
static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;

static float    s_sec_rms[SEN_SEC_FRAMES];  /* 当前秒的帧 RMS 线性值 */
static int      s_sec_n = 0;
static float    s_sec_peak_lin = -1.0f; /* [FIX-0929b] 本秒帧峰值 RMS (-1 保证首帧必刷新) */
static int8_t   s_sec_peak_bands[8];    /* [FIX-0929b] 本秒峰值帧 8 频带 (相对最强带 dB) */
static float    s_warm[SEN_WARMUP_S];       /* 预热期秒中值缓存 */
static int      s_warm_n = 0;
static float    s_base_lin = 0.0f;          /* 基线 RMS 线性值 */
static bool     s_armed = false;

static bool     s_in_evt = false;
static uint32_t s_evt_t0 = 0;
static uint32_t s_evt_fed_s = 0;        /* [FIX-0929a] 事件期实际 feed 秒数 (会话停摆不计) */
static float    s_evt_peak_lin = 0.0f;
static int8_t   s_evt_bands[8];             /* 峰值秒频带 (相对 dB) */
static uint32_t s_evt_dc_frames = 0;        /* 事件期均值大幅偏移帧计数 */
static uint32_t s_evt_frames = 0;
static int      s_exit_below_s = 0;

static sentry_evt_t s_ring[SEN_RING_N];
static int      s_ring_head = 0;            /* 下一个写入槽 */
static uint32_t s_ring_total = 0;           /* 开机以来总数 (单调) */
static int      s_ring_unread = 0;          /* 未读数 (pop 递减, 覆盖不递减→可失真≤1) */

/* ---- 工具 ----
 * [SENTRY-FIX-0928b] 幅度域 dB: x 为 RMS 幅度(LSB) → dBFS = 20log10(x/32768)。
 * v1 误用 10log(x/32768²) 功率口径: 相对门实际=基线+24dB(设计 12dB)、
 * 绝对地板 −40dBFS 换算 1.07e5 LSB>满量程永不可达 → 台架粉噪/TTS 注入
 * 双双不触发(实测定罪)。sen_db/sen_lin 必须保持 20log/10^(db/20) 成对。 */
static inline float sen_db(float lin)
{
    return 20.0f * log10f(lin / 32768.0f + 1e-12f);
}
static inline float sen_lin(float db)
{
    return 32768.0f * powf(10.0f, db / 20.0f);
}

/* Goertzel 单频带功率 (320 样本帧); w 预算传址复用 */
static float sen_goertzel(const int16_t *x, int n, float k_float)
{
    float coeff = 2.0f * cosf(2.0f * (float)M_PI * k_float / (float)n);
    float s0 = 0, s1 = 0, s2 = 0;
    for (int i = 0; i < n; i++) {
        s0 = x[i] + coeff * s1 - s2;
        s2 = s1;
        s1 = s0;
    }
    return s1 * s1 + s2 * s2 - coeff * s1 * s2;
}

static void sen_classify(const int8_t *b, uint32_t dc_frames, uint32_t frames, uint8_t *cls)
{
    if (dc_frames * 4 > frames) { *cls = SEN_CLS_DC; return; }
    /* b 为相对最强带 dB (≤0)。带显著 = 距最强 ≤12dB */
    int sig = 0;
    for (int i = 0; i < 8; i++) if (b[i] >= -12) sig++;
    int low_sig = (b[0] >= -12) + (b[1] >= -12) + (b[2] >= -12);
    int hi_sig  = (b[4] >= -12) + (b[5] >= -12) + (b[6] >= -12) + (b[7] >= -12);
    if (low_sig >= 2 && hi_sig == 0) { *cls = SEN_CLS_RF_TDMA; return; }
    if (sig >= 4)                    { *cls = SEN_CLS_BROADBAND; return; }
    if (sig == 1)                    { *cls = SEN_CLS_TONE; return; }
    *cls = SEN_CLS_MIXED;
}

static void sen_evt_end(void)
{
    uint8_t cls = SEN_CLS_UNKNOWN;
    sen_classify(s_evt_bands, s_evt_dc_frames, s_evt_frames, &cls);
    sentry_evt_t e;
    e.t_start_s = s_evt_t0;
    e.dur_s = (uint16_t)s_evt_fed_s; /* [FIX-0929a] 实际拾音时长, 会话停摆不计 */
    float pk = sen_db(s_evt_peak_lin) - sen_db(s_base_lin);
    e.peak_db = (int8_t)(pk > 60.0f ? 60 : (pk < -60.0f ? -60 : pk));
    e.cls = cls;
    memcpy(e.band_rel_db, s_evt_bands, 8);

    taskENTER_CRITICAL(&s_mux);
    s_ring[s_ring_head] = e;
    s_ring_head = (s_ring_head + 1) % SEN_RING_N;
    s_ring_total++;
    if (s_ring_unread < SEN_RING_N) s_ring_unread++;
    taskEXIT_CRITICAL(&s_mux);

    H500_LOGW(LOG_DIAG,
        "[SENTRY] evt#%lu end t=%lus dur=%us peak=%+ddB cls=%u bands=%d/%d/%d/%d/%d/%d/%d/%d",
        (unsigned long)s_ring_total, (unsigned long)e.t_start_s, e.dur_s,
        (int)e.peak_db, cls,
        e.band_rel_db[0], e.band_rel_db[1], e.band_rel_db[2], e.band_rel_db[3],
        e.band_rel_db[4], e.band_rel_db[5], e.band_rel_db[6], e.band_rel_db[7]);
}

static void sen_sec_tick(uint32_t now_s)
{
    /* [FIX-0929b] 先取走本秒峰值帧数据并复位 (warmup return 路径同安全) */
    float sec_peak = s_sec_peak_lin;
    int8_t sec_bands[8];
    memcpy(sec_bands, s_sec_peak_bands, sizeof(sec_bands));
    s_sec_peak_lin = -1.0f;
    memset(s_sec_peak_bands, -60, sizeof(s_sec_peak_bands));

    /* 秒中值 (50 帧取第 25 位: 部分插入排序足够) */
    float tmp[SEN_SEC_FRAMES];
    memcpy(tmp, s_sec_rms, sizeof(float) * SEN_SEC_FRAMES);
    for (int i = 1; i < SEN_SEC_FRAMES; i++) {
        float v = tmp[i]; int j = i - 1;
        while (j >= 0 && tmp[j] > v) { tmp[j + 1] = tmp[j]; j--; }
        tmp[j + 1] = v;
    }
    float med = tmp[SEN_SEC_FRAMES / 2];

    if (!s_armed) {
        s_warm[s_warm_n++] = med;
        if (s_warm_n >= SEN_WARMUP_S) {
            /* 预热中值作初值 */
            float t2[SEN_WARMUP_S];
            memcpy(t2, s_warm, sizeof(float) * SEN_WARMUP_S);
            for (int i = 1; i < SEN_WARMUP_S; i++) {
                float v = t2[i]; int j = i - 1;
                while (j >= 0 && t2[j] > v) { t2[j + 1] = t2[j]; j--; }
                t2[j + 1] = v;
            }
            s_base_lin = t2[SEN_WARMUP_S / 2];
            s_armed = true;
            H500_LOGI(LOG_DIAG, "[SENTRY] armed (base=%.0fdBFS)",
                      sen_db(s_base_lin));
        }
        return;
    }
    /* 基线 EMA (慢) */
    s_base_lin += SEN_EMA_A_PER_S * (med - s_base_lin);

    /* 双门限 */
    float gate_lin = sen_lin(sen_db(s_base_lin) + SEN_EXCEED_DB);
    float abs_lin  = sen_lin(SEN_ABS_FLOOR_DBFS);
    if (abs_lin > gate_lin) gate_lin = abs_lin;
    float exit_lin = sen_lin(sen_db(s_base_lin) + SEN_EXIT_DB);

    /* 峰值追踪: sec_peak 已在 tick 开头取自逐帧破纪录值 (= 排序后 tmp[49], 同源) */

    if (!s_in_evt) {
        if (sec_peak > gate_lin) {
            s_in_evt = true;
            s_evt_t0 = now_s;
            s_evt_peak_lin = sec_peak;
            s_evt_fed_s = 1;                  /* [FIX-0929a] 触发秒即事件第 1 秒 */
            s_evt_dc_frames = 0;
            s_evt_frames = 0;
            s_exit_below_s = 0;
            memcpy(s_evt_bands, sec_bands, 8); /* [FIX-0929b] 触发秒(常即峰值秒)形态入环 */
            H500_LOGW(LOG_DIAG, "[SENTRY] evt#%lu start t=%lus (base=%.0fdB peak=%.0fdB)",
                      (unsigned long)(s_ring_total + 1), (unsigned long)now_s,
                      sen_db(s_base_lin), sen_db(sec_peak));
        }
    } else {
        s_evt_frames += SEN_SEC_FRAMES;
        s_evt_fed_s++;                        /* [FIX-0929a] */
        if (sec_peak > s_evt_peak_lin) {
            s_evt_peak_lin = sec_peak;
        }
        /* [FIX-0929b] 秒级包络合并: 秒峰值 ≥ 事件峰值×0.707 即并入 (原逐帧条件
         * 升为秒粒度; 新峰时 sec_peak==peak>0.707×peak 恒并入) */
        if (sec_peak > s_evt_peak_lin * 0.707f) {
            for (int i = 0; i < 8; i++)
                if (sec_bands[i] > s_evt_bands[i]) s_evt_bands[i] = sec_bands[i];
        }
        if (sec_peak < exit_lin) {
            if (++s_exit_below_s >= SEN_EXIT_HOLD_S) {
                sen_evt_end();
                s_in_evt = false;
            }
        } else {
            s_exit_below_s = 0;
        }
    }
}

/* ---- 公共接口 ---- */
void h500_sentry_feed(const int16_t *mono, int samples)
{
    if (mono == NULL || samples <= 0 || !h500_ai_detection_allowed()) return;

    /* [SENTRY-GATE-0928c] 会话门控: 会话期 mic 合法拾到 DL/激励声 (intercom
     * 实测 evt#37~39 peak +29~31dB 刷环), 挤掉空闲期事件记录=哨兵核心使命。
     * 会话期整段跳过——基线不学(防 DL 声抬高基线→会后漏报), 事件不记
     * (会话期已有 VAD-CLIP/FDX-STATS/soak 指纹覆盖)。语义=方案"无会话期补位"。 */
    uint16_t sess = h500_audio_get_session();
    if (sess != 0 && sess != 0xFFFFu) return;

    uint64_t now_us = esp_timer_get_time();

    for (int off = 0; off < samples; off += 320) {
        const int16_t *f = mono + off;
        int n = (samples - off >= 320) ? 320 : samples - off;

        /* L0: 帧 RMS */
        double sq = 0;
        double mean = 0;
        for (int i = 0; i < n; i++) mean += f[i];
        mean /= n;
        for (int i = 0; i < n; i++) {
            double d = f[i] - mean;
            sq += d * d;
        }
        float rms = (float)sqrt(sq / n);
        s_sec_rms[s_sec_n++] = rms;

        /* L1 [FIX-0929b]: 破本秒纪录的帧才跑 8 频带 Goertzel (随机序列均值
         * ~ln50≈4 次/s, 最坏 50 次/s) — 无需 32KB 帧缓存即保住峰值帧形态,
         * 触发秒不再漏 (原"事件期逐帧刷新"因 s_in_evt 秒边界才置位, 错过
         * 触发秒全部 50 帧 → 短瞬态 bands 全 -60 落 cls=5) */
        if (rms > s_sec_peak_lin) {
            s_sec_peak_lin = rms;
            float pw[8];
            for (int b = 0; b < 8; b++)
                pw[b] = sen_goertzel(f, n, s_band_hz[b] * n / 16000.0f);
            float mx = pw[0];
            for (int b = 1; b < 8; b++) if (pw[b] > mx) mx = pw[b];
            for (int b = 0; b < 8; b++) {
                int rel = (int)(10.0f * log10f(pw[b] / (mx + 1e-12f) + 1e-12f));
                if (rel < -60) rel = -60;
                if (rel > 0) rel = 0;
                s_sec_peak_bands[b] = (int8_t)rel; /* 覆盖=本秒绝对峰值帧形态 */
            }
        }
        if (s_in_evt && fabsf((float)mean) > 2000.0f) s_evt_dc_frames++;

        if (s_sec_n >= SEN_SEC_FRAMES) {
            s_sec_n = 0;
            sen_sec_tick((uint32_t)(now_us / 1000000));
        }
    }
}

uint32_t h500_sentry_evt_total(void)
{
    taskENTER_CRITICAL(&s_mux);
    uint32_t v = s_ring_total;
    taskEXIT_CRITICAL(&s_mux);
    return v;
}

uint32_t h500_sentry_evt_pending(void)
{
    taskENTER_CRITICAL(&s_mux);
    uint32_t v = (uint32_t)s_ring_unread;
    taskEXIT_CRITICAL(&s_mux);
    return v;
}

int h500_sentry_pop_record(uint8_t *out)
{
    if (out == NULL) return 0;
    taskENTER_CRITICAL(&s_mux);
    if (s_ring_unread <= 0) {
        taskEXIT_CRITICAL(&s_mux);
        return 0;
    }
    /* 最老未读 = head 往回数 unread 个 */
    int idx = (s_ring_head - s_ring_unread + SEN_RING_N) % SEN_RING_N;
    sentry_evt_t e = s_ring[idx];
    s_ring_unread--;
    taskEXIT_CRITICAL(&s_mux);

    /* LE 序列化 16B */
    uint32_t v;
    v = e.t_start_s;
    out[0] = v; out[1] = v >> 8; out[2] = v >> 16; out[3] = v >> 24;
    out[4] = e.dur_s; out[5] = e.dur_s >> 8;
    out[6] = (uint8_t)e.peak_db;
    out[7] = e.cls;
    for (int i = 0; i < 8; i++) out[8 + i] = (uint8_t)e.band_rel_db[i];
    return H500_SENTRY_RECORD_BYTES;
}

#else /* !CONFIG_H500_AUDIO_SENTRY */

void h500_sentry_feed(const int16_t *mono, int samples) { (void)mono; (void)samples; }
uint32_t h500_sentry_evt_total(void)   { return 0; }
uint32_t h500_sentry_evt_pending(void) { return 0; }
int h500_sentry_pop_record(uint8_t *out) { (void)out; return 0; }

#endif /* CONFIG_H500_AUDIO_SENTRY */
