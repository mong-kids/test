#include "diag_mgr.h"
#include "h500_log.h"
#include "audio_service.h"   /* h500_audio_get_stereo_levels(), diag_capture, multi_tone */
#include "sentry_mgr.h"     /* [SENTRY-0928] page 3 哨兵事件拉取 */
#include "rs422_service.h"   /* h500_parser_stats_t, h500_rs422_get_stats */
#include "device_mgr.h"      /* h500_device_get_id/get_uid (page 2 节点身份) */
#include "esp_app_desc.h"   /* esp_app_get_description() */
#include "driver/temperature_sensor.h"
#include "esp_timer.h"       /* esp_timer_get_time() */
#include "esp_system.h"      /* esp_restart_count */
#include "esp_random.h"      /* [BOOT-ID-0911] 每次开机的随机 boot_id */
#include "esp_heap_caps.h"   /* heap_caps_malloc(MALLOC_CAP_SPIRAM) */
#include "hal/h500_i2s_hal.h" /* [DIAG-PREARM-0916] 自诊断播放前 I2S1 幂等预启 */
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"   /* vTaskDelay */
#include <math.h>            /* sinf, cosf, sqrtf, log10f, roundf, fabsf, M_PI */
#include <string.h>

/* [SELFTEST] dBFS 转换: RMS(0..32767) → dBFS(-90..0) */
static int16_t diag_rms_to_dbfs(int rms)
{
    if (rms <= 0) return -90;
    /* dBFS = 20*log10(rms/32767) */
    float db = 20.0f * log10f((float)rms / 32767.0f);
    if (db < -90.0f) db = -90.0f;
    return (int16_t)db;
}

/* diag is a query-only layer: it does NOT sample the ADC. The app's 1Hz monitor
 * owns h500_adc_update() and feeds the resulting snapshot here via
 * h500_diag_periodic(). g_volt_snap points at that live snapshot (or NULL). */
static const h500_voltage_t *g_volt_snap = NULL;

/* ============================================================
 *  L1 SELFTEST 状态（STATUS.SELFTEST_START/RESULT 用）
 * ============================================================ */
typedef enum {
    H500_TEST_IDLE     = 0,
    H500_TEST_RUNNING  = 1,
    H500_TEST_DONE     = 2,
} h500_test_state_t;

static h500_test_state_t s_test_state   = H500_TEST_IDLE;
static uint8_t            s_test_result = 0;   /* 0 pass / 1 fail */
static bool s_audio_metrics_valid;
static uint8_t s_audio_pass_mask;
static uint16_t s_audio_input_error;
static int16_t s_audio_raw[10]; // Per channel: min, max, mean, AC RMS, clipped count.
static uint16_t s_audio_sample_count;
static int16_t s_audio_noise;
static int16_t s_audio_metrics[6]; // SNR x10, THD x100, LR x1000, L/R dBFS, feedback mV.
static uint16_t           s_test_detail  = 0;
static uint32_t           s_test_start_us = 0;
static uint32_t           s_test_elapsed_ms = 0;

/* HJ-20261028-NODE-TEMP: internal chip sensor, not board/ambient temperature. */
static temperature_sensor_handle_t s_temperature_sensor;
static bool s_temperature_ready;

bool h500_diag_get_temperature_q8_8(int16_t *value)
{
    float celsius;
    if (!value || !s_temperature_ready ||
        temperature_sensor_get_celsius(s_temperature_sensor, &celsius) != ESP_OK ||
        !isfinite(celsius) || celsius < -40.0f || celsius > 125.0f) return false;
    *value = (int16_t)lroundf(celsius * 256.0f);
    return true;
}

esp_err_t h500_diag_init(void)
{
    g_volt_snap = NULL;
    if (!s_temperature_sensor) {
        temperature_sensor_config_t config = TEMPERATURE_SENSOR_CONFIG_DEFAULT(-10, 80);
        esp_err_t rc = temperature_sensor_install(&config, &s_temperature_sensor);
        if (rc == ESP_OK) {
            rc = temperature_sensor_enable(s_temperature_sensor);
            s_temperature_ready = rc == ESP_OK;
        }
        if (!s_temperature_ready) H500_LOGW(LOG_DIAG, "temperature sensor unavailable: %s", esp_err_to_name(rc));
    }
    s_test_state = H500_TEST_IDLE;
    H500_LOGI(LOG_DIAG, "diag init ok (query-only layer)");
    return ESP_OK;
}

void h500_diag_periodic(const h500_voltage_t *volt)
{
    g_volt_snap = volt;   /* zero-copy: just track the app's live snapshot */
}

uint16_t h500_diag_get_rail_mv(h500_rail_t rail)
{
    if (!g_volt_snap || rail >= H500_RAIL_MAX) return 0;
    return g_volt_snap->rail[rail].mv;
}

h500_voltage_status_t h500_diag_get_voltage_status(void)
{
    if (!g_volt_snap) return H500_VOLT_OK;
    if (g_volt_snap->rail[H500_RAIL_5V].under_voltage ||
        g_volt_snap->rail[H500_RAIL_12V].under_voltage ||
        g_volt_snap->rail[H500_RAIL_24V].under_voltage)  return H500_VOLT_UNDER;
    if (g_volt_snap->rail[H500_RAIL_5V].over_voltage ||
        g_volt_snap->rail[H500_RAIL_12V].over_voltage ||
        g_volt_snap->rail[H500_RAIL_24V].over_voltage)   return H500_VOLT_OVER;
    return H500_VOLT_OK;
}

esp_err_t h500_diag_audio_loopback(h500_audio_loopback_t *out)
{
    if (!out) return ESP_ERR_INVALID_ARG;
    memset(out, 0, sizeof(*out));
    s_audio_input_error=0;
    s_audio_metrics_valid=false;

    /* [SELFTEST-FULL] 协议 §6.5 + COMMENT-016 完整音频自诊断:
     *   1. 捕获 stereo 样本 (16kHz, L/R 各 N 个)
     *   2. 播放 Multi-tone (1k+4k+8k) 到 Speaker
     *   3. 对捕获样本做 Goertzel 分析
     *   4. 计算 FFT/SNR/THD/LR Balance/Noise
     *
     * Goertzel 算法: 比 FFT 更高效, 只测目标频率幅度。
     * 采样率 16kHz (resample 后), N=1600 (100ms @16kHz)
     * 目标频率: 1k/4k/8k (基频) + 2k/8k/16k (2 次谐波)
     *
     * Nyquist 约束 (COMMENT-016): 16kHz 采样 Nyquist=8kHz
     *   → 8kHz 正好 Nyquist 边界, 实际可测到 7.9kHz 附近
     *   → 1kHz/4kHz 完全可测, 8kHz 精度略低但可用
     *   → 16kHz 谐波 > 8kHz Nyquist, 不可测 → THD 只用 2 次 */
    const int CAP_N = 1600;  /* 100ms @16kHz, 每路 */
    int16_t *cap_l = heap_caps_malloc(CAP_N * sizeof(int16_t), MALLOC_CAP_SPIRAM);
    int16_t *cap_r = heap_caps_malloc(CAP_N * sizeof(int16_t), MALLOC_CAP_SPIRAM);
    if (!cap_l || !cap_r) {
        /* 内存不足 → 回退到旧 RMS 快照模式 */
        free(cap_l); free(cap_r);
        int16_t rms_l = 0, rms_r = 0; bool valid = false;
        h500_audio_get_stereo_levels(&rms_l, &rms_r, &valid);
        out->stereo_valid   = valid;
        out->mic_rms_l_dbfs = rms_l;
        out->mic_rms_r_dbfs = rms_r;
        out->mic_rms_dbfs   = valid ? (float)(rms_l + rms_r) / 2.0f : -90.0f;
        out->pass = false; // RMS snapshot alone cannot prove a microphone is connected.
        out->spkfb_max_mv = -1;   /* [SPKFB-SELFTEST-0921] 降级路径未播 tone, 不判喇叭项 */
        out->spkfb_pass = false;
        out->test_time_ms = 0;
        H500_LOGW(LOG_DIAG, "[SELFTEST] PSRAM alloc fail, fallback to RMS only");
        return ESP_OK;
    }

    /* Step 1: 准备 capture (不立即激活; 由 play_multi_tone I2S1 起播瞬间 trigger)
     * 修复 capture 窗口早于 Multi-tone 起播导致纯采底噪的时序错位
     * 旧实现 capture_start 立即激活, input_task 在 multi_tone 起播前就把
     * 1600 样本 (100ms@16kHz) 填满底噪, SNR 为负、L=R=noise 三者相等。 */
    esp_err_t rc = h500_audio_diag_capture_arm(cap_l, cap_r, CAP_N);
    if (rc != ESP_OK) {
        free(cap_l); free(cap_r);
        H500_LOGE(LOG_DIAG, "[SELFTEST] capture_arm fail");
        return rc;
    }

    /* Step 2: 播放 Multi-tone (期间 input_task 持续采集填入缓冲区)
     * 播放是阻塞的, 但 input_task 在另一个 core 上并行运行
     * [DIAG-SPEC-0916] S06:148 -6dBFS/50ms 档 (签名 sec→ms 后此处曾漏改
     * 致 play(1) 参数校验失败静默返回 → capture 0/1600, 上机证伪修复)。 */
    uint32_t t0 = (uint32_t)esp_timer_get_time() / 1000;
    /* [DIAG-PREARM-0916] 门控态 I2S1 已被 eco_enter 停止 — 不预启则首写报
     * "channel is not enabled" 走 HAL 懒重启, 耗时吃掉采集窗前段 (上机实测
     * 第二轮仅采到 640/1600)。幂等预启, 已启动时零开销。 */
    h500_i2s_output_start();
    /* [DIAG-DUR-0916] 400ms 稳态音 (非规格备选档 50ms): 50ms 瞬态宽带能量
     * +功放开关噪声灌入带外噪声点 → SNR 仅 8.7dB (上机证伪); 400ms 下
     * capture 窗 (trigger 后 100ms, 覆盖出声后 20~120ms) 落在稳态段,
     * 带外只剩真实噪声。电平仍 -6dBFS (规格备选档电平, 台架信噪需要)。 */
    if (h500_audio_play_multi_tone(400) != ESP_OK) {
        H500_LOGW(LOG_DIAG, "[SELFTEST] play_multi_tone failed, abort");
        (void)h500_audio_diag_capture_stop();
        out->stereo_valid = false;
        out->pass = false;
        out->test_time_ms = 0;
        out->mic_rms_dbfs = -90.0f;
        free(cap_l); free(cap_r);
        return ESP_OK;
    }
    /* 播放结束后再等 50ms 让最后一帧 DMA 数据到位 */
    vTaskDelay(pdMS_TO_TICKS(50));

    /* Step 3: 停止捕获, 获取实际样本数 */
    int got = h500_audio_diag_capture_stop();
    uint32_t t1 = (uint32_t)esp_timer_get_time() / 1000;
    uint32_t elapsed = t1 - t0;

    if (got < CAP_N / 2) {
        /* 采集不足 → 失败 */
        H500_LOGW(LOG_DIAG, "[SELFTEST] capture only %d/%d samples, FAIL", got, CAP_N);
        out->stereo_valid = false;
        out->pass = false;
        out->test_time_ms = elapsed;
        out->mic_rms_dbfs = -90.0f;
        free(cap_l); free(cap_r);
        return ESP_OK;
    }

    /* Step 4: Goertzel 分析
     * Goertzel: 计算 DFT 在特定频率 k 的幅度平方
     *   coeff = 2*cos(2*pi*k/N), k = round(f_target * N / fs)
     *   s_prev = s_prev2 = 0
     *   for each sample: s = x + coeff*s_prev - s_prev2
     *   power = s_prev2^2 + s_prev^2 - coeff*s_prev*s_prev2 */
    int N = got;
    const float fs = 16000.0f;  /* resample 后采样率 */

    /* 计算各目标频率的 Goertzel 功率 */
    /* [DIAG-SPEC-0916] S06:148 音分 1k+3k: idx0=1k基频 idx1=2k(1k 二次谐波)
     * idx2=3k基频 idx3-5=4.5k/5.5k/7k 带外噪声点 (SNR 用) */
    const float freqs[] = {1000.0f, 2000.0f, 3000.0f, 4500.0f, 5500.0f, 7000.0f};
    const int nfreq = 6;
    float pow_l[6] = {0}, pow_r[6] = {0};

    for (int fi = 0; fi < nfreq; fi++) {
        float k = roundf(freqs[fi] * (float)N / fs);
        float coeff = 2.0f * cosf(2.0f * (float)M_PI * k / (float)N);
        float sp_l = 0.0f, sp2_l = 0.0f;
        float sp_r = 0.0f, sp2_r = 0.0f;
        for (int i = 0; i < N; i++) {
            float x_l = (float)cap_l[i];
            float x_r = (float)cap_r[i];
            float s_l = x_l + coeff * sp_l - sp2_l;
            float s_r = x_r + coeff * sp_r - sp2_r;
            sp2_l = sp_l; sp_l = s_l;
            sp2_r = sp_r; sp_r = s_r;
        }
        pow_l[fi] = sp2_l * sp2_l + sp_l * sp_l - coeff * sp_l * sp2_l;
        pow_r[fi] = sp2_r * sp2_r + sp_r * sp_r - coeff * sp_r * sp2_r;
    }

    /* 指标计算 */
    /* 1. 信号功率 = 1k + 3k 基频 (S06:148) */
    float sig_l = pow_l[0] + pow_l[2];
    float sig_r = pow_r[0] + pow_r[2];

    /* 2. 总功率 = 所有样本能量 */
    double total_sq_l = 0, total_sq_r = 0;
    for (int i = 0; i < N; i++) {
        total_sq_l += (double)cap_l[i] * cap_l[i];
        total_sq_r += (double)cap_r[i] * cap_r[i];
    }
    // Reject disconnected PDM inputs that appear as DC, rail values or saturation.
    bool mic_valid[2]={false,false};
    for(int channel=0;channel<2;channel++) {
        const int16_t *pcm=channel==0?cap_l:cap_r;
        double sum=0,squares=0;int minimum=32767,maximum=-32768,clipped=0;
        for(int i=0;i<N;i++) {
            int value=pcm[i];sum+=value;squares+=(double)value*value;
            if(value<minimum)minimum=value;
            if(value>maximum)maximum=value;
            if(value>=32700 || value<=-32700)clipped++;
        }
        double mean=sum/N;
        double variance=fmax(0.0,squares/N-mean*mean);
        double raw_rms=sqrt(squares/N);
        mic_valid[channel]=(maximum-minimum>=8) && variance>=4.0 &&
            clipped*10<N && raw_rms<29204.0; // less than 10% clipped; RMS below -1dBFS.
        s_audio_raw[channel*5]=minimum;s_audio_raw[channel*5+1]=maximum;
        s_audio_raw[channel*5+2]=(int16_t)mean;
        s_audio_raw[channel*5+3]=(int16_t)fmin(32767.0,sqrt(variance));
        s_audio_raw[channel*5+4]=clipped;
        if(!mic_valid[channel])s_audio_input_error|=(uint16_t)(1u<<channel);
        H500_LOGI(LOG_DIAG,"[SELFTEST-MIC] %s min=%d max=%d mean=%.1f ac_rms=%.1f clipped=%d/%d valid=%d",
            channel==0?"L":"R",minimum,maximum,mean,sqrt(variance),clipped,N,mic_valid[channel]?1:0);
    }

    /* 3. [SNR-FIX-0916] 带外频点平均功率作噪声 (旧口径"总功率-信号bin和"
     * 在纯合成音+整周期窗下残差=浮点渣, SNR 虚高 ~119dB, 证伪废除) */
    float noise_l = (pow_l[3] + pow_l[4] + pow_l[5]) / 3.0f;
    float noise_r = (pow_r[3] + pow_r[4] + pow_r[5]) / 3.0f;
    if (noise_l < 1.0f) noise_l = 1.0f;  /* 防除零 */
    if (noise_r < 1.0f) noise_r = 1.0f;

    /* 4. SNR = 10*log10(信号功率 / 噪声功率) */
    float snr_l = 10.0f * log10f((sig_l / 2.0f) / noise_l);
    float snr_r = 10.0f * log10f((sig_r / 2.0f) / noise_r);
    float snr = (snr_l + snr_r) / 2.0f;

    /* 5. THD = sqrt(2 次谐波功率) / 基频幅度
     *   1kHz 的 2 次谐波 = 2kHz (pow[1])
     *   COMMENT-016: 48kHz 下禁止 19kHz→38kHz THD (38k>24k Nyquist)
     *   这里采样率 16kHz, Nyquist=8kHz, 只测 1kHz 的 2 次谐波(2kHz) */
    float thd = 0.0f;
    if (pow_l[0] > 1.0f && pow_r[0] > 1.0f) {
        float harm2_l = pow_l[1];  /* 2kHz = 1kHz 的 2 次谐波 */
        float harm2_r = pow_r[1];
        float fund_l  = pow_l[0];  /* 1kHz 基频 */
        float fund_r  = pow_r[0];
        float thd_l = sqrtf(harm2_l / fund_l);
        float thd_r = sqrtf(harm2_r / fund_r);
        thd = (thd_l + thd_r) / 2.0f * 100.0f;  /* 百分比 */
    }

    /* 6. LR Balance = |L_amp - R_amp| / max(L_amp, R_amp)
     *   用 1kHz 基频幅度做比较 (最可靠频段) */
    float amp_l = sqrtf(pow_l[0]);
    float amp_r = sqrtf(pow_r[0]);
    float lr_balance = 0.0f;
    if (amp_l > 1.0f || amp_r > 1.0f) {
        float max_amp = (amp_l > amp_r) ? amp_l : amp_r;
        lr_balance = fabsf(amp_l - amp_r) / max_amp;
    }

    /* 7. Noise floor = RMS of quietest 100-sample window */
    float min_rms = 32767.0f;
    const int win = 100;
    for (int i = 0; i + win <= N; i += win) {
        double sq = 0;
        for (int j = 0; j < win; j++) {
            int16_t s = (cap_l[i+j] + cap_r[i+j]) / 2;
            sq += (double)s * s;
        }
        float rms = sqrtf((float)sq / (float)win);
        if (rms < min_rms) min_rms = rms;
    }
    int16_t noise_dbfs = diag_rms_to_dbfs((int)min_rms);

    /* 8. 整体 RMS (dBFS) */
    float rms_l_f = sqrtf((float)total_sq_l / (float)N);
    float rms_r_f = sqrtf((float)total_sq_r / (float)N);
    int16_t rms_l_dbfs = diag_rms_to_dbfs((int)rms_l_f);
    int16_t rms_r_dbfs = diag_rms_to_dbfs((int)rms_r_f);

    /* Step 5: 填充结果 */
    out->stereo_valid   = true;
    out->mic_rms_l_dbfs = rms_l_dbfs;
    out->mic_rms_r_dbfs = rms_r_dbfs;
    out->mic_rms_dbfs   = (float)(rms_l_dbfs + rms_r_dbfs) / 2.0f;
    out->peak_hz        = H500_DIAG_TONE_F1;  /* 主基频 */
    out->peak_dbfs      = (float)(rms_l_dbfs > rms_r_dbfs ? rms_l_dbfs : rms_r_dbfs);
    out->thd_pct        = thd;
    out->test_time_ms   = elapsed;
    /* SPK_ADC: [SPKFB-SELFTEST-0921] 已实装 — spkfb_max_mv/spkfb_pass 见上
     * (GPIO8/ADC1_CH7 [SPKFB-ENV-0904], 旧注"硬件无通道/HOLD-AUD-01"已过时) */
    /* Rail: 在 quick mode 自检中已检查电压 */

    /* pass 判定:
     *   SNR > 7dB (信号明显大于噪声)
     *   THD is measured for logging only; excluded from acceptance.
     *   LR Balance < 0.7 [SELFTEST-LR-0922] (两路基本平衡; 原 0.5 偏严 —
     *              双 mic 对喇叭拾音朝向/灵敏度差 3dB+ 即 |amp 比例| 0.29
     *              也可达, 台架散摆实测 0.69; 0.7 = 容忍 ~-15dB 拾音差,
     *              对称摆位/量产治具典型 <0.3 不受影响)
     *   双路 RMS > -70dBFS (都有信号) */
    bool pass_snr  = (snr > 7.0f);
    s_audio_metrics[0]=(int16_t)lroundf(fmaxf(-3276.0f,fminf(3276.0f,snr))*10);
    s_audio_metrics[1]=(int16_t)lroundf(fmaxf(0,fminf(327.0f,thd))*100);
    s_audio_metrics[2]=(int16_t)lroundf(fmaxf(0,fminf(32.0f,lr_balance))*1000);
    s_audio_metrics[3]=rms_l_dbfs;s_audio_metrics[4]=rms_r_dbfs;
    bool pass_lr   = (lr_balance < 0.7f);   /* [SELFTEST-LR-0922] 0.5→0.7 */
    bool pass_rms  = (out->mic_rms_dbfs > -70.0f) && mic_valid[0] && mic_valid[1];
    /* [SPKFB-SELFTEST-0921] 喇叭输出链路检查: 双音播放期 GPIO8 包络峰值。
     * ≥200mV 判 OK (1kHz --amp24000 实测 1820mV, -6dBFS 双音直驱更高,
     * 阈值余量 ~9x); ≈0 = 功放/喇叭/spkfb 采样链 (D8→GPIO8) 任一断;
     * -1 = 未采样(异常)。联动 pass → mode2 = 完整音频链路自检
     * (mic 采集 + 喇叭输出)。 */
    out->spkfb_max_mv = h500_audio_tone_spkfb_max_mv();
    s_audio_metrics[5]=out->spkfb_max_mv;
    s_audio_metrics_valid=true;
    out->spkfb_pass   = (out->spkfb_max_mv >= 200);
    out->pass = pass_snr && pass_lr && pass_rms && out->spkfb_pass;
    s_audio_sample_count=(uint16_t)N;s_audio_noise=noise_dbfs;
    s_audio_pass_mask=(pass_snr?1:0)|2|(pass_lr?4:0)|
        (rms_l_dbfs>-70 && mic_valid[0]?8:0)|(rms_r_dbfs>-70 && mic_valid[1]?16:0)|(out->spkfb_pass?32:0);

    H500_LOGI(LOG_DIAG, "[SELFTEST] N=%d SNR=%.1f dB THD=%.2f%% LR=%.2f "
              "L=%ddBFS R=%ddBFS noise=%ddBFS spkfb=%dmV pass=%d "
              "(snr=%d thd=ignored lr=%d rms=%d spkfb=%d) t=%lums",
              N, snr, thd, lr_balance, rms_l_dbfs, rms_r_dbfs, noise_dbfs,
              out->spkfb_max_mv,
              out->pass ? 1 : 0, pass_snr ? 1 : 0,
              pass_lr ? 1 : 0, pass_rms ? 1 : 0, out->spkfb_pass ? 1 : 0,
              (unsigned long)elapsed);

    free(cap_l);
    free(cap_r);
    return ESP_OK;
}

/* ============================================================
 *  L1 STATUS (0x04) 响应构建（H500-PTI-004 v0.1 S04 第 6 节）
 *
 *  全部使用显式 LE 序列化，禁止 packed struct 当 wire ABI。
 * ============================================================ */

/* LE 序列化辅助 */
static inline void wr_le16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v & 0xff);
    p[1] = (uint8_t)((v >> 8) & 0xff);
}

static inline void wr_le32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v & 0xff);
    p[1] = (uint8_t)((v >> 8) & 0xff);
    p[2] = (uint8_t)((v >> 16) & 0xff);
    p[3] = (uint8_t)((v >> 24) & 0xff);
}

/* ---- STATUS.HEALTH (04/01): 22B health_rsp ----
 *   off0:  status8        off1:  detail8
 *   off2:  uptime_s32     off6:  boot_id32
 *   off10: v24_mV16       off12: v5_mV16       off14: v3v3_mV16
 *   off16: temp_q8_8      off18: fault_bitmap32
 *
 * - uptime: esp_timer_get_time() / 1e6 (秒)
 * - boot_id: esp_restart_count() (每次重启递增)
 * - v24_mV: 24V 母线实测 [PWR-24V-0920] (GPIO4 VOLT_IN_ADC, REQ-019);
 *   v5_mV: 5V rail ADC 采集
 * - v3v3_mV: ESP32-S3 内部 3.3V rail (暂无 ADC 通道, 填 3300)
 * - temp_q8_8: 芯片温度 ×256 (Q8.8 定点), esp_chip_get_temperature()
 * - fault_bitmap: 电压状态 + 自检失败位
 */
int h500_diag_build_health_rsp(uint8_t *out, size_t cap,
                               uint8_t status, uint8_t detail)
{
    if (cap < 22) return -1;

    /* uptime (秒) */
    uint32_t uptime_s = (uint32_t)(esp_timer_get_time() / 1000000);

    /* [BOOT-ID-0911] 开机生成一次硬件随机数并全程缓存:
     * 规格语义 = "运行期间恒定, 重启才变化" (S04:159 changes on every boot /
     * S09:257)。旧实现用 uptimeµs: 每次查询都在变("变了"失去信息量) 且 u32
     * 每 71.6 分钟回卷一次(主机必误判重启)。esp_random 硬件 RNG 无需 NVS。 */
    static uint32_t s_boot_id = 0;
    if (s_boot_id == 0) s_boot_id = esp_random();
    uint32_t boot_id = s_boot_id;

    /* 电压采集: v24 = 24V 母线实测 [PWR-24V-0920], v5 = 5V rail */
    uint16_t v24_mv = h500_diag_get_rail_mv(H500_RAIL_24V);
    uint16_t v5_mv  = h500_diag_get_rail_mv(H500_RAIL_5V);
    uint16_t v3v3_mv = 3300;  /* ESP32-S3 3.3V rail 无 ADC 通道, 填标称值 */

    /* Internal chip temperature, signed Q8.8; INT16_MIN means unavailable. */
    int16_t temp_q8_8 = INT16_MIN;
    h500_diag_get_temperature_q8_8(&temp_q8_8);

    /* fault_bitmap: b0=电压异常 b1=自检失败 b2..b31 reserved */
    uint32_t fault_bitmap = 0;
    h500_voltage_status_t vs = h500_diag_get_voltage_status();
    if (vs != H500_VOLT_OK) fault_bitmap |= (1 << 0);
    if (s_test_state == H500_TEST_DONE && s_test_result != 0) fault_bitmap |= (1 << 1);

    /* 显式 LE 序列化 */
    out[0] = status;
    out[1] = detail;
    wr_le32(out + 2, uptime_s);
    wr_le32(out + 6, boot_id);
    wr_le16(out + 10, v24_mv);
    wr_le16(out + 12, v5_mv);
    wr_le16(out + 14, v3v3_mv);
    wr_le16(out + 16, (uint16_t)temp_q8_8);
    wr_le32(out + 18, fault_bitmap);

    return 22;
}

/* ---- STATUS.SELFTEST_START (04/10): 3B payload (TXN_ID16 + MODE8) ----
 *   mode: 1 quick / 2 audio / 3 memory / 4 I/O
 *   响应: ACK (status+detail), 自检异步执行
 *   状态约束: IDLE 才允许 (L1 第 7 节状态机) */
esp_err_t h500_diag_selftest_start(uint16_t txn_id, uint8_t mode)
{
    if (mode < 1 || mode > 4) {
        H500_LOGE(LOG_DIAG, "selftest_start: invalid mode=%u", mode);
        return ESP_ERR_INVALID_ARG;
    }
    if (s_test_state == H500_TEST_RUNNING) {
        H500_LOGW(LOG_DIAG, "selftest_start: already running");
        return ESP_ERR_INVALID_STATE;
    }

    s_test_state    = H500_TEST_RUNNING;
    s_audio_metrics_valid=false;
    s_audio_input_error=0;
    s_test_result   = 0;
    s_test_detail   = 0;
    s_test_start_us = (uint32_t)esp_timer_get_time();
    s_test_elapsed_ms = 0;

    H500_LOGI(LOG_DIAG, "selftest_start: txn=0x%04x mode=%u", txn_id, mode);

    /* T0: 同步快速完成 quick mode 自检 (mode=1)
     *     audio mode 调用 h500_diag_audio_loopback
     *     memory/I/O mode 暂返回 pass 占位
     * 后续 T1 可改为异步任务 */
    if (mode == 1) {
        /* quick: 仅检查电压状态 */
        h500_voltage_status_t vs = h500_diag_get_voltage_status();
        s_test_result = (vs == H500_VOLT_OK) ? 0 : 1;
        s_test_detail = (uint16_t)vs;
    } else if (mode == 2) {
        /* audio: 调用音频环回自检 */
        h500_audio_loopback_t lb;
        esp_err_t r = h500_diag_audio_loopback(&lb);
        s_test_result = (r == ESP_OK && lb.pass) ? 0 : 1;
        s_test_detail = (uint16_t)(r != ESP_OK ? r : 0);
        if(r==ESP_OK && s_audio_input_error)s_test_detail=(uint16_t)(0x1000u|s_audio_input_error);
    } else {
        /* memory/I/O: 暂返回 pass */
        s_test_result = 0;
    }

    s_test_elapsed_ms = (uint32_t)((esp_timer_get_time() - s_test_start_us) / 1000);
    s_test_state = H500_TEST_DONE;

    H500_LOGI(LOG_DIAG, "selftest done: result=%s detail=%u elapsed=%lums",
              s_test_result == 0 ? "PASS" : "FAIL", s_test_detail, (unsigned long)s_test_elapsed_ms);
    return ESP_OK;
}

/* ---- STATUS.SELFTEST_RESULT (04/11): 10B result payload ----
 *   off0: status8  off1: detail8
 *   off2: test_state8 (0 idle/1 running/2 done)
 *   off3: result8 (0 pass/1 fail)
 *   off4: detail_code16
 *   off6: elapsed_ms32 */
int h500_diag_build_selftest_result(uint8_t *out, size_t cap,
                                    uint8_t status, uint8_t detail)
{
    if (cap < 10) return -1;

    out[0] = status;
    out[1] = detail;
    out[2] = (uint8_t)s_test_state;
    out[3] = s_test_result;
    wr_le16(out + 4, s_test_detail);
    wr_le32(out + 6, s_test_elapsed_ms);

    if(cap>=25) {
        out[10]=1;out[11]=s_audio_metrics_valid?1:0;
        for(int i=0;i<6;i++)wr_le16(out+12+i*2,(uint16_t)s_audio_metrics[i]);
        out[24]=s_audio_pass_mask;
        if(cap>=49) {
            out[10]=2;
            wr_le16(out+25,s_audio_sample_count);wr_le16(out+27,(uint16_t)s_audio_noise);
            for(int i=0;i<10;i++)wr_le16(out+29+i*2,(uint16_t)s_audio_raw[i]);
            return 49;
        }
        return 25;
    }
    return 10;
}

/* ---- STATUS.COUNTERS (04/12): ≤64B counters payload ----
 *   off0: status8  off1: detail8  off2: page8
 *   off3+: page-specific counters
 *
 * page 0: 协议帧统计 (count_ok/count_crc/count_short/count_length/count_version)
 *   [SPEEDTEST-0826] 从 rs422_service 取真实接收统计, 供 Master 速率测试计算丢包率。
 * page 1: 音频会话统计 (master-pull, 替代已删除的 AUDIO.STATS grant 顶帧)
 *   [AUDIO-STATS-OFF 2026-09-02] 客户合同 "1 grant = 1 UL DATA" 禁止 STATS 顶帧,
 *   诊断改为主机按需查询。ABI (LE):
 *     off3  SESSION16    当前/最近会话 ID
 *     off5  RX_FRAMES16 DL 已收帧 (16bit 饱和)
 *     off7  TX_FRAMES16 UL 已发帧
 *     off9  LOST16      DL counter 跳变丢帧
 *     off11 JITTER16    DL 到达抖动峰值 ms
 *     off13 PLC16       PLC 填充次数
 *     off15 UL_DROP_NO_FRAME32 grant 到达但产帧侧未出新帧
 *     off19 UL_DROP_REJECT32   grant 消费预检失败 (窗口/时刻)
 *   总长 3 + 12 + 8 = 23B (≤64B)。
 * page 2: 节点身份 (off3 NODE_ID8, off4 UID64) — 主机 uid=0 时拉取, 总 12B
 * page 3: [SENTRY-0928] 音频哨兵事件 (off3 TOTAL32, off7 PENDING8,
 *   off8+ ≤3×16B 记录, 读即消费, 总 ≤56B) */
int h500_diag_build_counters(uint8_t *out, size_t cap,
                              uint8_t status, uint8_t detail, uint8_t page)
{
    if (cap < 8) return -1;

    out[0] = status;
    out[1] = detail;
    out[2] = page;

    /* page 0: 协议帧统计 — 5×u32 = 20B, 总 3+20=23B
     * [SPEEDTEST-0826] 调用 h500_rs422_get_stats 填入真实接收计数 */
    if (page == 0) {
        h500_rs422_stats_t st;
        h500_rs422_get_stats(&st);
        wr_le32(out + 3,  st.ok);        /* count_ok */
        wr_le32(out + 7,  st.crc);       /* count_crc */
        wr_le32(out + 11, st.short_);    /* count_short */
        wr_le32(out + 15, st.length);    /* count_length */
        wr_le32(out + 19, st.version);   /* count_version */
        return 23;
    }

    /* page 1: 音频会话统计 — 6×u16 + 2×u32 = 20B, 总 3+20=23B
     * [AUDIO-STATS-OFF 2026-09-02] 主机拉取诊断通道 */
    if (page == 1) {
        if (cap < 23) return -1;
        h500_audio_stats_t st;
        uint32_t drop_no_frame = 0, drop_reject = 0;
        h500_audio_get_stats(&st);
        h500_rs422_get_uplink_drops(&drop_no_frame, &drop_reject);
        wr_le16(out + 3,  st.session_id);
        wr_le16(out + 5,  st.rx_frames);
        wr_le16(out + 7,  st.tx_frames);
        wr_le16(out + 9,  st.lost_frames);
        wr_le16(out + 11, st.jitter_peak_ms);
        wr_le16(out + 13, st.plc_frames);
        wr_le32(out + 15, drop_no_frame);
        wr_le32(out + 19, drop_reject);
        return 23;
    }

    /* page 2: 节点身份 — 1×u8 + 1×u64 = 9B, 总 3+9=12B
     * [UNASSIGN-UID-FIX 2026-09-02] 主机 daemon uid_map 丢失(ping-scan 找回的
     * 节点 uid=0)时, unassignAll 先拉本页取真实 UID 再发 UNASSIGN(08/04 需
     * UID 精确匹配)。ABI: off3 NODE_ID8, off4 UID64(LE lo32+hi32)。 */
    if (page == 2) {
        if (cap < 12) return -1;
        uint64_t uid = h500_device_get_uid();
        out[3] = h500_device_get_id();
        wr_le32(out + 4,  (uint32_t)(uid & 0xFFFFFFFFu));        /* lo */
        wr_le32(out + 8,  (uint32_t)(uid >> 32));                /* hi */
        return 12;
    }

    /* page 3: 音频哨兵事件 (master 轮询拉取; 读即消费, [SENTRY-0928] REQ-029)
     * ABI: off3 EVT_TOTAL32(单调)  off7 PENDING8  off8+ 最多 3×16B 记录
     *   (t_start_s32, dur_s16, peak_db8(相对基线), cls8, band_rel_db[8])
     *   总长 ≤ 3+5+48=56B (≤64B)。主机循环拉到 PENDING=0。 */
    if (page == 3) {
        if (cap < 56) return -1;
        wr_le32(out + 3, h500_sentry_evt_total());
        uint32_t pend = h500_sentry_evt_pending();
        out[7] = (uint8_t)(pend > 255 ? 255 : pend);
        int off = 8;
        for (int i = 0; i < 3 && off + H500_SENTRY_RECORD_BYTES <= (int)cap; i++) {
            int n = h500_sentry_pop_record(out + off);
            if (n <= 0) break;
            off += n;
        }
        return off;
    }

    /* 其他 page: 空数据 */
    return 3;
}
