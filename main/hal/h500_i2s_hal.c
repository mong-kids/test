/**
 * @file h500_i2s_hal.c
 * @brief I2S HAL Skeleton — new driver (i2s_chan_handle_t)
 */

#include "hal/h500_i2s_hal.h"
#include "h500_log.h"

#include "driver/i2s_std.h"
#include "driver/i2s_pdm.h"
#include "esp_attr.h"

#include "freertos/FreeRTOS.h"   /* [I2S-TXLOCK-0927d] g_tx 串行化锁 */
#include "freertos/semphr.h"

#include <string.h>

/* ---------- Handles ---------- */
static i2s_chan_handle_t g_rx = NULL;
static i2s_chan_handle_t g_tx = NULL;
static bool g_rx_inited = false;
static bool g_tx_inited = false;
static bool g_tx_enabled = false;
static h500_i2s_rx_cb_t g_rx_cb = NULL;
static void            *g_rx_ud = NULL;
static h500_i2s_tx_cb_t g_tx_cb = NULL;
static void            *g_tx_ud = NULL;

/* [I2S-TXLOCK-0927d] g_tx 通道串行化锁: write/start/stop 三入口此前无锁
 * 跨任务并发访问同一通道与 output_write 内部静态批状态 (s_ext/s_hold 三件套):
 *   - output_task 播放写 / 关断 flush 写
 *   - eco_exit 使能 (state 回调, rx 上下文) / eco_enter 停用 (main_loop)
 *   - amp_suspend 零帧写 (main_loop)
 * 0927 两次台架崩溃均落此窗口: #1 ECO 进入 (main_loop 卡死 5.2s)、
 * #2 ECO 退出 (aud_out 卡死 2.3s → 监督域复位)。全入口持锁串行, 封死
 * 写/写、写/使能、写/停用全部组合。持锁上界 ≈ 单次 chunk 写超时 (100ms 级)。
 * 创建失败退化无锁 (仅告警, 不阻断音频)。 */
static SemaphoreHandle_t g_tx_lock = NULL;

static void s_tx_lock(void)   { if (g_tx_lock) xSemaphoreTake(g_tx_lock, portMAX_DELAY); }
static void s_tx_unlock(void) { if (g_tx_lock) xSemaphoreGive(g_tx_lock); }

esp_err_t h500_i2s_input_init(void)
{
    if (g_rx_inited) return ESP_OK;

    i2s_chan_config_t ccfg = I2S_CHANNEL_DEFAULT_CONFIG(H500_I2S_INPUT_NUM, I2S_ROLE_MASTER);
    ccfg.dma_desc_num = H500_I2S_DMA_DESC_NUM;
    ccfg.dma_frame_num = H500_I2S_INPUT_DMA_FRAME_NUM;   /* 上行 960 pairs = 20ms = 1 ADPCM 帧 */
    ccfg.auto_clear_before_cb = false;
    H500_CHECK_ESP(i2s_new_channel(&ccfg, NULL, &g_rx), LOG_HAL, "new_channel rx");


    i2s_pdm_rx_clk_config_t clk_cfg = {
        .sample_rate_hz = H500_I2S_INPUT_RATE,
        .clk_src        = I2S_CLK_SRC_DEFAULT,
        .mclk_multiple  = I2S_MCLK_MULTIPLE_256,
        .dn_sample_mode = I2S_PDM_DSR_8S,   /* 32k×64=2.048MHz (OSR=64, 降底噪) */
        .bclk_div       = 10,               /* BDIV12-T9: compare internal division, retain PDM rate. */
    };
    i2s_pdm_rx_config_t cfg = {
        .clk_cfg = clk_cfg,
        .slot_cfg = I2S_PDM_RX_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_16BIT,
                                                   I2S_SLOT_MODE_STEREO),  /* 单 DATA 线双 mic 立体声: 硬件自动 I2S_PDM_SLOT_BOTH, 同一 DIN 上按 CLK 双沿抽 L/R */
        .gpio_cfg = {
            .clk = H500_I2S_INPUT_PDM_CLK,   /* 主机输出 PDM CLK (GPIO6) */
            .dins = {
                H500_I2S_INPUT_PDM_DIN,   /* LINE0: 实际麦克风 PDM DATA (GPIO7) */
                -1,                       /* LINE1: 未用 (I2S_GPIO_UNUSED=-1) */
                -1,                       /* LINE2: 未用 */
                -1,                       /* LINE3: 未用 */
            },
            .invert_flags = {
                .clk_inv = false,
            },
        },
    };

    cfg.slot_cfg.slot_mask = I2S_PDM_SLOT_BOTH;   /* 0x03: 只 L/R 两 slot */
    H500_CHECK_ESP(i2s_channel_init_pdm_rx_mode(g_rx, &cfg),
                   LOG_HAL, "i2s_input init pdm rx mode");

    g_rx_inited = true;
    H500_LOGW(LOG_HAL, "[PDM-TEST] BDIV12-T9 rate=%uHz DSR_8S requested_bclk_div=12 expected_clk=%luHz clk_inv=0 (not measured)",
              (unsigned)H500_I2S_INPUT_RATE,
              (unsigned long)(H500_I2S_INPUT_RATE * 64u));
    H500_LOGI(LOG_HAL, "I2S0 PDM input init ok %dkHz 16b STEREO DSR_8S(clk=%luHz) (dual mic, single data line)",
              H500_I2S_INPUT_RATE / 1000,
              (unsigned long)(H500_I2S_INPUT_RATE * 64u));  /* ×64 = DSR_8S 系数 */
    return ESP_OK;
}

esp_err_t h500_i2s_output_init(void)
{
    if (g_tx_inited) return ESP_OK;
    if (!g_tx_lock) {
        g_tx_lock = xSemaphoreCreateMutex();   /* [I2S-TXLOCK-0927d] */
        if (!g_tx_lock) {
            H500_LOGW(LOG_HAL, "I2S1 tx lock create FAILED (unlocked mode)");
        }
    }

    i2s_chan_config_t ccfg = I2S_CHANNEL_DEFAULT_CONFIG(H500_I2S_OUTPUT_NUM, I2S_ROLE_MASTER);
    ccfg.dma_desc_num = H500_I2S_DMA_DESC_NUM;
    ccfg.dma_frame_num = H500_I2S_DMA_FRAME_NUM;
    ccfg.auto_clear = true;
    esp_err_t r = i2s_new_channel(&ccfg, &g_tx, NULL);
    if (r != ESP_OK) {
        H500_LOGE(LOG_HAL, "I2S1 new_channel FAILED: %s (0x%x)", esp_err_to_name(r), r);
        g_tx = NULL;
        return r;
    }

    i2s_std_config_t cfg = {
        .clk_cfg  = I2S_STD_CLK_DEFAULT_CONFIG(H500_I2S_OUTPUT_RATE),
        .slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_32BIT,
                                                        I2S_SLOT_MODE_STEREO),
        .gpio_cfg = {
            .mclk = H500_I2S_OUTPUT_MCLK,
            .bclk = H500_I2S_OUTPUT_BCLK,
            .ws   = H500_I2S_OUTPUT_WS,
            .dout = H500_I2S_OUTPUT_DOUT,
            .din  = GPIO_NUM_NC,
            .invert_flags = {
                .mclk_inv = false,
                .bclk_inv = false,
                .ws_inv   = false,
            },
        },
    };
    r = i2s_channel_init_std_mode(g_tx, &cfg);
    if (r != ESP_OK) {
        H500_LOGE(LOG_HAL, "I2S1 init_std_mode FAILED: %s (0x%x) bclk=%d ws=%d dout=%d mclk=%d",
                  esp_err_to_name(r), r,
                  H500_I2S_OUTPUT_BCLK, H500_I2S_OUTPUT_WS,
                  H500_I2S_OUTPUT_DOUT, H500_I2S_OUTPUT_MCLK);
        i2s_del_channel(g_tx);
        g_tx = NULL;
        return r;
    }

    g_tx_inited = true;
    H500_LOGI(LOG_HAL, "I2S1 output init ok %dkHz 32b-slot stereo Philips (BCLK=%luHz)",
              H500_I2S_OUTPUT_RATE / 1000,
              (unsigned long)(H500_I2S_OUTPUT_RATE * 2UL * 32UL));
    return ESP_OK;
}

esp_err_t h500_i2s_input_start(void)
{
    esp_err_t r = i2s_channel_enable(g_rx);
    H500_LOGI(LOG_HAL, "I2S0 input start → %s", esp_err_to_name(r));
    return r;
}
esp_err_t h500_i2s_input_stop(void)  { return i2s_channel_disable(g_rx); }
/* [I2S-TXLOCK-0927d] 无锁内部使能体: 公共 h500_i2s_output_start 持锁调用;
 * h500_i2s_output_write 的 INVALID_STATE 自愈路径持锁复用本函数 (不可再入
 * 公共版 = 同锁递归死锁)。 */
static esp_err_t s_tx_enable_locked(void)
{
    /* [I2S-QUIET-0922] 幂等预启先查状态: 直接调 i2s_channel_enable 时
     * "已启用"分支 IDF 内部打 E log (i2s_common, 无害但污染日志) —
     * get_info 查 is_enabled 跳过 enable 调用即消音; INVALID_STATE
     * 容忍兜底保留 (查证与使能间的竞态)。 */
    i2s_chan_info_t tx_info = {0};
    if (i2s_channel_get_info(g_tx, &tx_info) == ESP_OK && tx_info.is_enabled) {
        g_tx_enabled = true;
        H500_LOGI(LOG_HAL, "I2S1 output start → ESP_OK (already enabled)");
        return ESP_OK;
    }
    esp_err_t r = i2s_channel_enable(g_tx);
    if (r == ESP_ERR_INVALID_STATE) {
        /* Channel already enabled from a prior call — treat as OK. */
        g_tx_enabled = true;
        r = ESP_OK;
    } else if (r == ESP_OK) {
        g_tx_enabled = true;
    } else {
        H500_LOGE(LOG_HAL, "I2S1 output start FAILED: %s (0x%x)", esp_err_to_name(r), r);
        g_tx_enabled = false;
    }
    H500_LOGI(LOG_HAL, "I2S1 output start → %s", g_tx_enabled ? "ESP_OK" : "FAIL");
    return r;
}

esp_err_t h500_i2s_output_start(void)
{
    if (!g_tx_inited || !g_tx) {
        H500_LOGE(LOG_HAL, "I2S1 output start FAILED: channel not initialized (g_tx=%p)",
                  (void *)g_tx);
        return ESP_ERR_INVALID_STATE;
    }
    s_tx_lock();   /* [I2S-TXLOCK-0927d] */
    esp_err_t r = s_tx_enable_locked();
    s_tx_unlock();
    return r;
}
esp_err_t h500_i2s_output_stop(void)
{
    g_tx_enabled = false;
    /* [ECO-E1-0915] 未初始化守卫 (ECO 门控可能先于 output_init 触发) +
     * 已停视为 OK (幂等, ECO 周期重复调用)。 */
    if (!g_tx_inited || !g_tx) return ESP_ERR_INVALID_STATE;
    s_tx_lock();   /* [I2S-TXLOCK-0927d] */
    esp_err_t r = i2s_channel_disable(g_tx);
    s_tx_unlock();
    return (r == ESP_ERR_INVALID_STATE) ? ESP_OK : r;
}

int h500_i2s_input_read(void *out, int want, int wait_ms)
{
    if (!g_rx_inited || !out || want <= 0) {
        static uint32_t hal_skip_cnt = 0;
        if ((hal_skip_cnt++ % 5000) == 0) {
            H500_LOGE(LOG_HAL, "[HAL-READ] skip: g_rx_inited=%d g_rx=%p want=%d",
                      (int)g_rx_inited, (void *)g_rx, want);
        }
        return 0;
    }
    size_t n = 0;

    esp_err_t r = i2s_channel_read(g_rx, out, (size_t)want, &n, wait_ms);
    if (r != ESP_OK || n == 0) {
        static uint32_t hal_err_cnt = 0;
        if ((hal_err_cnt++ % 1000) == 0) {
            H500_LOGE(LOG_HAL, "[HAL-READ] r=%s(0x%x) n=%d want=%d wait_ms=%d",
                      esp_err_to_name(r), r, (int)n, want, wait_ms);
        }
    }
    if (n && g_rx_cb) g_rx_cb(out, (int)n, g_rx_ud);
    return (int)n;
}

int h500_i2s_output_write(const void *in, int len, int wait_ms)
{
    if (!g_tx_inited || !in || len <= 0) {
        return 0;
    }

    static int32_t s_ext[512 * 2];
    static int s_hold = 0;        /* 当前批未写出的字节数 */
    static int s_hold_off = 0;    /* 当前批在 s_ext 中的续写偏移 */
    static int s_hold_in = 0;     /* 当前批对应的输入字节数(全部写出才计入返回) */
    const int16_t *src = (const int16_t *)in;
    int in_done = 0;
    len &= ~1;                    /* 输入按整样本(2B)计 */

    s_tx_lock();   /* [I2S-TXLOCK-0927d] 静态批状态+驱动调用整体原子 (跨任务双写者) */
    while (in_done < len || s_hold > 0) {
        if (s_hold == 0) {
            int smp = (len - in_done) / 2;
            if (smp > 512) smp = 512;
            for (int i = 0; i < smp; i++) {
                int32_t v = (int32_t)src[(in_done >> 1) + i] << 16;
                s_ext[i * 2]     = v;   /* L */
                s_ext[i * 2 + 1] = v;   /* R */
            }
            s_hold    = smp * 8;        /* 每样本 2 slot × 4B */
            s_hold_off = 0;
            s_hold_in = smp * 2;
        }

        size_t n = 0;
        esp_err_t r = i2s_channel_write(g_tx,
                                        (uint8_t *)s_ext + s_hold_off,
                                        (size_t)s_hold, &n, wait_ms);
        if (r == ESP_ERR_INVALID_STATE) {
            /* Channel somehow got disabled — re-enable and retry once.
             * [I2S-TXLOCK-0927d] 复用无锁内部使能体 (已持锁, 不可再入公共版)。 */
            (void)s_tx_enable_locked();
            n = 0;
            r = i2s_channel_write(g_tx,
                                  (uint8_t *)s_ext + s_hold_off,
                                  (size_t)s_hold, &n, wait_ms);
        }
        if (r != ESP_OK && r != ESP_ERR_TIMEOUT) {
            H500_LOGW(LOG_HAL, "i2s tx err 0x%x", r);
            break;   /* 硬错误: 本批残留保留, 下次调用先续写完再收新数据 */
        }
        s_hold_off += (int)n;
        s_hold     -= (int)n;
        if (s_hold == 0) {
            in_done += s_hold_in;      /* 本批完整落地才计入已消费输入 */
        } else if (n == 0) {
            break;                     /* 超时且零进展: 交还调用方重试 */
        }
    }
    s_tx_unlock();
    return in_done;
}

void h500_i2s_install_rx_cb(h500_i2s_rx_cb_t cb, void *user) { g_rx_cb = cb; g_rx_ud = user; }
void h500_i2s_install_tx_cb(h500_i2s_tx_cb_t cb, void *user) { g_tx_cb = cb; g_tx_ud = user; }
