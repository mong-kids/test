/**
 * @file h500_adc_hal.c
 * @brief ADC HAL — Rail Voltage Monitors
 *        (5V: GPIO1/ADC1_CH0, 12V: GPIO2/ADC1_CH1, 24V: GPIO4/ADC1_CH3 [PWR-24V-0920])
 *
 * Uses the ESP-IDF v5.4 esp_adc oneshot API. All channels belong to ADC1 and
 * are configured on the same unit handle. Each rail has its own sliding window
 * and threshold state; 5V/12V run DB_0 (best accuracy), 24V runs DB_12 with a
 * dedicated calibration handle (different atten domain → cali not shareable).
 */

#include "hal/h500_adc_hal.h"
#include "h500_log.h"
#include "h500_error.h"

#include "esp_adc/adc_oneshot.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"

#include <string.h>

/* ---- Per-rail static descriptors ----
 * NOTE: not const — atten-domain cali refs and uv/ov/hyst thresholds are
 * filled in at init time. uv/ov/hyst preset ≠ 0 overrides the global ±PCT
 * computation (24V uses REQ-019 fixed values). */
typedef struct {
    adc_channel_t  channel;
    adc_atten_t    atten;       /* per-channel: 5V/12V = DB_0, 24V = DB_12 */
    uint16_t       div_num;     /* divider numerator   (R_top+R_bot)/R_bot × DEN */
    uint16_t       div_den;     /* divider denominator */
    uint16_t       nominal_mv;  /* nominal rail voltage */
    uint16_t       uv_preset;   /* explicit threshold (mV), 0 = compute from PCT */
    uint16_t       ov_preset;
    uint16_t       hyst_preset;
    uint16_t       uv_thresh;   /* computed under-voltage threshold (mV) */
    uint16_t       ov_thresh;   /* computed over-voltage threshold (mV) */
    uint16_t       hyst;        /* hysteresis (mV) */
    adc_cali_handle_t cali;     /* atten-domain calibration, assigned at init */
} rail_cfg_t;

static rail_cfg_t g_rail_cfg[H500_RAIL_MAX] = {
    [H500_RAIL_5V] = {
        .channel    = H500_ADC_5V_CHANNEL,
        .atten      = H500_ADC_ATTEN,
        .div_num    = H500_ADC_5V_DIV_NUM,
        .div_den    = H500_ADC_5V_DIV_DEN,
        .nominal_mv = H500_ADC_5V_NOMINAL_MV,
    },
    [H500_RAIL_12V] = {
        .channel    = H500_ADC_12V_CHANNEL,
        .atten      = H500_ADC_ATTEN,
        .div_num    = H500_ADC_12V_DIV_NUM,
        .div_den    = H500_ADC_12V_DIV_DEN,
        .nominal_mv = H500_ADC_12V_NOMINAL_MV,
    },
    /* [PWR-24V-0920] 24V 母线 VOLT_IN_ADC(GPIO4): DB_12 必要 — OV 上限 26.4V
     * 分压后 ≈1.185V 超 DB_0 满幅; 阈值取 REQ-019 受控值(21.6/26.4V, 迟滞 0.5V)。 */
    [H500_RAIL_24V] = {
        .channel     = H500_ADC_24V_CHANNEL,
        .atten       = H500_ADC_24V_ATTEN,
        .div_num     = H500_ADC_24V_DIV_NUM,
        .div_den     = H500_ADC_24V_DIV_DEN,
        .nominal_mv  = H500_ADC_24V_NOMINAL_MV,
        .uv_preset   = H500_ADC_24V_UV_MV,
        .ov_preset   = H500_ADC_24V_OV_MV,
        .hyst_preset = H500_ADC_24V_HYST_MV,
    },
};

/* ---- Static state ---- */
static adc_oneshot_unit_handle_t g_adc = NULL;
static adc_cali_handle_t         g_cali = NULL;
static adc_cali_handle_t         g_cali_spk = NULL;   /* [SPKFB-ENV-0904] DB_12 域 */
static adc_cali_handle_t         g_cali_24v = NULL;   /* [PWR-24V-0920] DB_12 域 */
static bool                      g_inited = false;

/* Sliding window per rail (rolling sum) */
static uint16_t g_window[H500_RAIL_MAX][CONFIG_H500_VOLTAGE_SAMPLE_WINDOW];
static uint32_t g_window_sum[H500_RAIL_MAX] = {0};
static int      g_window_idx = 0;
static int      g_window_fill = 0;
/* Threshold latches (hysteresis) */
static bool     g_uv_latch[H500_RAIL_MAX] = {false};
static bool     g_ov_latch[H500_RAIL_MAX] = {false};

/** Convert a raw 12-bit sample to mV at the ADC pin (per-rail cali/atten). */
static int adc_raw_to_pin_mv(int raw, adc_cali_handle_t cali, adc_atten_t atten)
{
    int mv = 0;
    if (cali) {
        adc_cali_raw_to_voltage(cali, raw, &mv);
    } else {
        /* Fallback when eFuse calibration is unavailable: full scale by atten
         * (DB_0 = Vref 1100mV; DB_12 ≈ 3100mV, 同 H500_ADC_SPKFB_FS_MV 口径). */
        int fs_mv = (atten == ADC_ATTEN_DB_12) ? 3100 : 1100;
        mv = (raw * fs_mv) / 4095;
    }
    return mv;
}

esp_err_t h500_adc_init(void)
{
    if (g_inited) return ESP_OK;

    adc_oneshot_unit_init_cfg_t ucfg = {
        .unit_id  = H500_ADC_UNIT,
        .ulp_mode = ADC_ULP_MODE_DISABLE,
    };
    H500_CHECK_ESP(adc_oneshot_new_unit(&ucfg, &g_adc), LOG_HAL, "adc_oneshot_new_unit");

    for (int i = 0; i < H500_RAIL_MAX; i++) {
        adc_oneshot_chan_cfg_t rcfg = {
            .atten    = g_rail_cfg[i].atten,
            .bitwidth = H500_ADC_BITWIDTH,
        };
        H500_CHECK_ESP(adc_oneshot_config_channel(g_adc, g_rail_cfg[i].channel, &rcfg),
                       LOG_HAL, "adc_oneshot_config_channel");
    }

    /* [SPKFB-ENV-0904] GPIO8/CH7 喇叭包络检测通道: 独立衰减 DB_12(包络可达
     * 数伏; oneshot 逐通道衰减独立, 与电压通道 DB_0 互不影响)。 */
    adc_oneshot_chan_cfg_t spk_cfg = {
        .atten    = H500_ADC_SPKFB_ATTEN,
        .bitwidth = H500_ADC_BITWIDTH,
    };
    H500_CHECK_ESP(adc_oneshot_config_channel(g_adc, H500_ADC_SPKFB_CHANNEL, &spk_cfg),
                   LOG_HAL, "adc_oneshot_config_channel(spkfb)");

    /* Try eFuse / curve-fitting calibration (shared across channels) */
    adc_cali_curve_fitting_config_t cfit = {
        .unit_id  = H500_ADC_UNIT,
        .atten    = H500_ADC_ATTEN,
        .bitwidth = H500_ADC_BITWIDTH,
    };
    esp_err_t err = adc_cali_create_scheme_curve_fitting(&cfit, &g_cali);
    if (err != ESP_OK) {
        H500_LOGW(LOG_HAL, "ADC calibration disabled (0x%x); raw samples will be used", err);
        g_cali = NULL;
    }
    /* [SPKFB-ENV-0904] 包络通道独立 cali(DB_12 域) */
    adc_cali_curve_fitting_config_t spk_fit = {
        .unit_id  = H500_ADC_UNIT,
        .atten    = H500_ADC_SPKFB_ATTEN,
        .bitwidth = H500_ADC_BITWIDTH,
    };
    if (adc_cali_create_scheme_curve_fitting(&spk_fit, &g_cali_spk) != ESP_OK) {
        H500_LOGW(LOG_HAL, "ADC spkfb calibration disabled; raw fallback used");
        g_cali_spk = NULL;
    }

    /* [PWR-24V-0920] 24V 通道独立 cali(DB_12 衰减域, 与 DB_0 轨通道不可共用) */
    adc_cali_curve_fitting_config_t fit24 = {
        .unit_id  = H500_ADC_UNIT,
        .atten    = H500_ADC_24V_ATTEN,
        .bitwidth = H500_ADC_BITWIDTH,
    };
    if (adc_cali_create_scheme_curve_fitting(&fit24, &g_cali_24v) != ESP_OK) {
        H500_LOGW(LOG_HAL, "ADC 24V calibration disabled; raw fallback used");
        g_cali_24v = NULL;
    }
    /* 按轨挂接 atten 域 cali: 5V/12V → DB_0, 24V → DB_12 */
    g_rail_cfg[H500_RAIL_5V].cali  = g_cali;
    g_rail_cfg[H500_RAIL_12V].cali = g_cali;
    g_rail_cfg[H500_RAIL_24V].cali = g_cali_24v;

    /* Pre-compute per-rail thresholds: REQ-019 显式预设(24V)优先,
     * 其余按 nominal ± 全局 PCT。 */
    for (int i = 0; i < H500_RAIL_MAX; i++) {
        rail_cfg_t *rc = &g_rail_cfg[i];
        if (rc->uv_preset != 0 || rc->ov_preset != 0) {
            rc->uv_thresh = rc->uv_preset;
            rc->ov_thresh = rc->ov_preset;
            rc->hyst      = rc->hyst_preset;
        } else {
            uint32_t nom = rc->nominal_mv;
            rc->uv_thresh = (uint16_t)(nom - (nom * H500_VOLTAGE_UV_PCT) / 100);
            rc->ov_thresh = (uint16_t)(nom + (nom * H500_VOLTAGE_OV_PCT) / 100);
            rc->hyst      = (uint16_t)(nom * H500_VOLTAGE_HYST_PCT) / 100;
        }
    }

    memset(g_window, 0, sizeof(g_window));
    memset(g_window_sum, 0, sizeof(g_window_sum));
    g_window_idx  = 0;
    g_window_fill = 0;
    memset(g_uv_latch, 0, sizeof(g_uv_latch));
    memset(g_ov_latch, 0, sizeof(g_ov_latch));

    g_inited = true;
    H500_LOGI(LOG_HAL, "ADC init ok (5V@GPIO1/CH0, 12V@GPIO2/CH1, 24V@GPIO4/CH3[DB12], spkfb-env@GPIO8/CH7)");
    return ESP_OK;
}

uint16_t h500_adc_sample_rail_mv(h500_rail_t rail)
{
    if (!g_inited || rail >= H500_RAIL_MAX) return 0;
    int raw = 0;
    esp_err_t err = adc_oneshot_read(g_adc, g_rail_cfg[rail].channel, &raw);
    if (err != ESP_OK) {
        H500_LOGW(LOG_HAL, "oneshot read fail (rail %d): 0x%x", rail, err);
        return 0;
    }
    int pin_mv = adc_raw_to_pin_mv(raw, g_rail_cfg[rail].cali, g_rail_cfg[rail].atten);
    /* Restore rail voltage: rail = pin_mv × div_num / div_den (fixed-point) */
    const rail_cfg_t *rc = &g_rail_cfg[rail];
    uint32_t rail_mv = ((uint32_t)pin_mv * rc->div_num) / rc->div_den;
    return (uint16_t)rail_mv;
}

/* [SPKFB-ENV-0904] 喇叭包络电平读取(播放/响度普通检测): 客户反馈电路为
 * D8 半波整流+C51/R102 RC 包络检波器——静音≈0mV, 播放时随响度升至伏级
 * (τ充10ms/放15ms, 跟踪语音起停)。按需 oneshot 读, 无任务无 DMA。
 * 返回 GPIO8 引脚 mV; 出错返回 -1。注: 只反映响度, 不含波形, 与 AEC 无关。 */
int h500_adc_spkfb_mv(void)
{
    if (!g_inited) return -1;
    int raw = 0;
    if (adc_oneshot_read(g_adc, H500_ADC_SPKFB_CHANNEL, &raw) != ESP_OK) {
        return -1;
    }
    if (g_cali_spk) {
        int mv = 0;
        adc_cali_raw_to_voltage(g_cali_spk, raw, &mv);
        return mv;
    }
    return (raw * H500_ADC_SPKFB_FS_MV) / 4095;   /* cali 失效粗回退 */
}

void h500_adc_update(h500_voltage_t *out)
{
    if (!out) return;
    if (!g_inited) {
        h500_adc_init();
    }

    /* Advance the single shared window index for all rails together */
    g_window_idx = (g_window_idx + 1) % CONFIG_H500_VOLTAGE_SAMPLE_WINDOW;
    if (g_window_fill < CONFIG_H500_VOLTAGE_SAMPLE_WINDOW) g_window_fill++;

    for (int r = 0; r < H500_RAIL_MAX; r++) {
        uint16_t new_mv = h500_adc_sample_rail_mv((h500_rail_t)r);

        /* Update sliding window (rolling sum) */
        g_window_sum[r] -= g_window[r][g_window_idx];
        g_window[r][g_window_idx] = new_mv;
        g_window_sum[r] += new_mv;

        uint32_t avg = (g_window_fill > 0) ? (g_window_sum[r] / g_window_fill) : new_mv;
        out->rail[r].mv = (uint16_t)avg;

        /* Threshold with hysteresis */
        if (!g_uv_latch[r]) {
            out->rail[r].under_voltage = (avg < g_rail_cfg[r].uv_thresh);
        } else {
            out->rail[r].under_voltage = (avg < g_rail_cfg[r].uv_thresh + g_rail_cfg[r].hyst);
        }
        if (!g_ov_latch[r]) {
            out->rail[r].over_voltage = (avg > g_rail_cfg[r].ov_thresh);
        } else {
            out->rail[r].over_voltage = (avg > g_rail_cfg[r].ov_thresh - g_rail_cfg[r].hyst);
        }
        g_uv_latch[r] = out->rail[r].under_voltage;
        g_ov_latch[r] = out->rail[r].over_voltage;

        /* [PWR-24V-0920] 内部错误计数仍屏蔽: 轨异常上报已改由 h500_app 1Hz tick 的
        EVENT.POWER_FAULT 边沿触发负责; 此处 5V/12V 轨在 ECO 门控/上电时序下的
        有效电平未经台架确认, 贸然计数会污染错误统计, 待实测后放开
        if (out->rail[r].under_voltage) {
            h500_error_report(H500_SEV_WARN, H500_ERR_PWR_UNDER_VOLT, avg);
        }
        if (out->rail[r].over_voltage) {
            h500_error_report(H500_SEV_WARN, H500_ERR_PWR_OVER_VOLT, avg);
        }
        */
    }
}
