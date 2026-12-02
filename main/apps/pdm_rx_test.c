/**
 * @file pdm_rx_test.c
 * @brief PDM RX 最小化测试：独立配置 I2S0 PDM RX, 不依赖项目 HAL 层。
 *
 * 用途：验证 ESP-IDF v5.4.3 PDM RX DMA 是否偶发超时。
 *      如果此测试也出现 ESP_ERR_TIMEOUT → driver/hardware 问题
 *      如果此测试正常 → 项目 HAL 层配置问题
 *
 * 启用方式：在 main.c 中:
 *   #define H500_PDM_TEST_ENABLE 1
 *   void h500_pdm_test_start(void);
 *   // 在 app_main 中:
 *   h500_pdm_test_start(); return;
 *
 * 测试配置（对齐项目当前配置）:
 *   - I2S0, GPIO6=PDM CLK, GPIO7=PDM DIN
 *   - 32kHz, 16bit, MONO, DSR_8S (PDM CLK=2.048MHz)
 *   - slot_mode = MONO, slot_mask = I2S_PDM_SLOT_LEFT — 对齐官方示例, 单 slot 单 DIN
 *     (STEREO+0xff 会触发 driver 强制 bclk_div=12 → mclk=24.576MHz → DMA 不产生 EOF)
 *   - DMA: desc_num=8, frame_num=640 (20ms @32k stereo)
 *   - 麦克风 VCC: GPIO9 (H500_GPIO_MIC_VCC)
 *   - 功放 EN: GPIO21 (H500_GPIO_AMP_SD, 测试时关闭避免干扰)
 */

#include <stdio.h>
#include <string.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/i2s_pdm.h"
#include "driver/gpio.h"
#include "esp_log.h"

/* ===== 测试参数（对齐项目配置） ===== */
#define TEST_I2S_PORT          I2S_NUM_0
#define TEST_PDM_CLK_PIN       GPIO_NUM_6
#define TEST_PDM_DIN_PIN       GPIO_NUM_7
#define TEST_MIC_VCC_PIN       GPIO_NUM_9
#define TEST_AMP_SD_PIN        GPIO_NUM_21

#define TEST_SAMPLE_RATE       32000
#define TEST_DMA_DESC_NUM      8
#define TEST_DMA_FRAME_NUM     640      /* 640 frames = 20ms @32k */
#define TEST_BLOCK_BYTES       (TEST_DMA_FRAME_NUM * 4)  /* STEREO: 640 × 4B = 2560B */
#define TEST_READ_TIMEOUT_MS   50

static const char *TAG = "PDM_TEST";

/* DMA 自动恢复阈值（连续超时次数） */
#define TEST_DMA_RECOVER_THRESHOLD 2   /* 降低阈值: consec 最多到 2, 5 永远不触发 */

static void pdm_test_task(void *arg)
{
    (void)arg;

    ESP_LOGI(TAG, "=== PDM RX Minimal Test Start ===");
    ESP_LOGI(TAG, "Config: I2S0, %dHz, MONO, DSR_8S, CLK=GPIO%d, DIN=GPIO%d",
             TEST_SAMPLE_RATE, TEST_PDM_CLK_PIN, TEST_PDM_DIN_PIN);
    ESP_LOGI(TAG, "DMA: desc=%d, frame=%d, block=%dB, timeout=%dms",
             TEST_DMA_DESC_NUM, TEST_DMA_FRAME_NUM, TEST_BLOCK_BYTES, TEST_READ_TIMEOUT_MS);

    /* 1. 使能麦克风 VCC, 关闭功放(避免啸叫) */
    gpio_config_t io_cfg = {
        .pin_bit_mask = (1ULL << TEST_MIC_VCC_PIN) | (1ULL << TEST_AMP_SD_PIN),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&io_cfg);
    gpio_set_level(TEST_MIC_VCC_PIN, 1);   /* 麦克风供电 */
    gpio_set_level(TEST_AMP_SD_PIN, 0);   /* 功放关闭 */
    vTaskDelay(pdMS_TO_TICKS(100));       /* 等麦克风稳定 100ms */
    ESP_LOGI(TAG, "MIC VCC=ON, AMP=OFF (waited 100ms for mic stabilize)");

    /* 2. 分配 I2S channel */
    i2s_chan_config_t chan_cfg = I2S_CHANNEL_DEFAULT_CONFIG(TEST_I2S_PORT, I2S_ROLE_MASTER);
    chan_cfg.dma_desc_num = TEST_DMA_DESC_NUM;
    chan_cfg.dma_frame_num = TEST_DMA_FRAME_NUM;
    chan_cfg.auto_clear_before_cb = false;
    chan_cfg.auto_clear = false;

    i2s_chan_handle_t rx_handle = NULL;
    esp_err_t r = i2s_new_channel(&chan_cfg, NULL, &rx_handle);
    if (r != ESP_OK) {
        ESP_LOGE(TAG, "i2s_new_channel FAILED: %s (0x%x)", esp_err_to_name(r), r);
        vTaskDelete(NULL);
        return;
    }
    ESP_LOGI(TAG, "i2s_new_channel OK (handle=%p)", rx_handle);

    /* 3. 配置 PDM RX 模式 */
    i2s_pdm_rx_clk_config_t clk_cfg = {
        .sample_rate_hz = TEST_SAMPLE_RATE,
        .clk_src        = I2S_CLK_SRC_DEFAULT,
        .mclk_multiple  = I2S_MCLK_MULTIPLE_256,
        .dn_sample_mode = I2S_PDM_DSR_8S,   /* 32k×64=2.048MHz */
        .bclk_div       = 8,
    };
    i2s_pdm_rx_config_t pdm_cfg = {
        .clk_cfg = clk_cfg,
        /* 对齐官方示例 esp-idf/examples/peripherals/i2s/i2s_basic/i2s_pdm/main/i2s_pdm_rx.c
         * ESP32-S3 必须 STEREO + SLOT_ALL, 显式设置 4 个 DIN (未用的设 UNUSED) */
        .slot_cfg = I2S_PDM_RX_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_16BIT,
                                                    I2S_SLOT_MODE_STEREO),
        .gpio_cfg = {
            .clk = TEST_PDM_CLK_PIN,
            .dins = {
                TEST_PDM_DIN_PIN,          /* LINE0: 实际麦克风 */
                -1,                        /* LINE1: 未用 (I2S_GPIO_UNUSED=-1) */
                -1,                        /* LINE2: 未用 */
                -1,                        /* LINE3: 未用 */
            },
            .invert_flags = {
                .clk_inv = false,
            },
        },
    };
    /* [FIX-0822] slot_mask = 0x03 (只 L/R), 避免 0xff 导致 DMA buf 4 倍膨胀 */
    pdm_cfg.slot_cfg.slot_mask = I2S_PDM_SLOT_BOTH;

    r = i2s_channel_init_pdm_rx_mode(rx_handle, &pdm_cfg);
    if (r != ESP_OK) {
        ESP_LOGE(TAG, "i2s_channel_init_pdm_rx_mode FAILED: %s (0x%x)", esp_err_to_name(r), r);
        i2s_del_channel(rx_handle);
        vTaskDelete(NULL);
        return;
    }
    ESP_LOGI(TAG, "i2s_channel_init_pdm_rx_mode OK (slot_mask=0x%02x, STEREO, DSR_8S, dins[1..3]=UNUSED)",
             (unsigned)pdm_cfg.slot_cfg.slot_mask);

    /* 4. 启用 channel */
    r = i2s_channel_enable(rx_handle);
    if (r != ESP_OK) {
        ESP_LOGE(TAG, "i2s_channel_enable FAILED: %s (0x%x)", esp_err_to_name(r), r);
        i2s_del_channel(rx_handle);
        vTaskDelete(NULL);
        return;
    }
    /* 验证 GPIO6 (CLK) 是否在输出 PDM CLK, GPIO9(MIC_VCC) 是否已上电 */
    ESP_LOGI(TAG, "GPIO6(CLK) lvl=%d | GPIO7(DIN) lvl=%d | GPIO9(MIC_VCC) lvl=%d",
             (int)gpio_get_level(TEST_PDM_CLK_PIN),
             (int)gpio_get_level(TEST_PDM_DIN_PIN),
             (int)gpio_get_level(TEST_MIC_VCC_PIN));
    ESP_LOGI(TAG, "i2s_channel_enable OK → entering read loop");

    /* 5. 循环读取 DMA 数据 */
    uint8_t *buf = heap_caps_malloc(TEST_BLOCK_BYTES, MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA);
    if (!buf) {
        ESP_LOGE(TAG, "malloc %d FAILED", TEST_BLOCK_BYTES);
        i2s_del_channel(rx_handle);
        vTaskDelete(NULL);
        return;
    }

    uint32_t ok_cnt = 0;
    uint32_t timeout_cnt = 0;
    uint32_t recover_cnt = 0;
    uint32_t consecutive_timeout = 0;
    uint32_t total_bytes = 0;
    uint32_t report_tick = xTaskGetTickCount();

    while (1) {
        size_t n_read = 0;
        /* 注意: i2s_channel_read 内部会自己调用 pdMS_TO_TICKS(timeout_ms),
         * 所以这里传毫秒值, 不能预先 pdMS_TO_TICKS! */
        r = i2s_channel_read(rx_handle, buf, TEST_BLOCK_BYTES, &n_read,
                             TEST_READ_TIMEOUT_MS);

        if (r != ESP_OK || n_read == 0) {
            /* 超时 */
            timeout_cnt++;
            consecutive_timeout++;
            /* 每次都打印, 便于诊断 consecutive 计数是否正常累加 */
            ESP_LOGW(TAG, "[TIMEOUT] total=%lu consec=%lu r=%s n=%d",
                     (unsigned long)timeout_cnt, (unsigned long)consecutive_timeout,
                     esp_err_to_name(r), (int)n_read);
            /* 连续超时自动恢复 */
            if (consecutive_timeout >= TEST_DMA_RECOVER_THRESHOLD) {
                ESP_LOGW(TAG, "[DMA-RECOVER] %lu consecutive timeouts, restarting RX...",
                         (unsigned long)consecutive_timeout);
                i2s_channel_disable(rx_handle);
                vTaskDelay(pdMS_TO_TICKS(10));
                r = i2s_channel_enable(rx_handle);
                recover_cnt++;
                consecutive_timeout = 0;
                ESP_LOGI(TAG, "[DMA-RECOVER] restart #%lu done r=%s",
                         (unsigned long)recover_cnt, esp_err_to_name(r));
            }
            vTaskDelay(pdMS_TO_TICKS(10));
            continue;
        }

        /* 读取成功 */
        ok_cnt++;
        consecutive_timeout = 0;
        total_bytes += n_read;
        /* 每次成功都打印, 确认数据是否有效 (n_read, 前4字节) */
        int16_t *s = (int16_t *)buf;
        ESP_LOGI(TAG, "[OK] #%lu n=%d s0=%d s1=%d",
                 (unsigned long)ok_cnt, (int)n_read, (int)s[0], (int)s[1]);

        /* 计算 RMS + 检查是否全0 (MONO 模式: 单声道) */
        int16_t *samples = (int16_t *)buf;
        int num_samples = n_read / 2;   /* MONO: 每个 sample 2B */
        int64_t sum_sq = 0;
        uint32_t zero_cnt = 0;
        int32_t peak = 0;
        for (int i = 0; i < num_samples; i++) {
            int16_t s = samples[i];
            sum_sq += (int64_t)s * s;
            if (s == 0) zero_cnt++;
            int32_t abs_s = (s < 0) ? -s : s;
            if (abs_s > peak) peak = abs_s;
        }
        int32_t rms = num_samples ? (int32_t)sqrtf((float)(sum_sq / num_samples)) : 0;

        /* 每 1s 报告一次（50 frames @ 20ms） */
        TickType_t now = xTaskGetTickCount();
        if ((now - report_tick) >= pdMS_TO_TICKS(1000)) {
            ESP_LOGI(TAG, "[1s] ok=%lu timeout=%lu recover=%lu bytes=%lu | "
                         "rms=%ld peak=%ld zero=%lu/%d (%d%%)",
                     (unsigned long)ok_cnt, (unsigned long)timeout_cnt,
                     (unsigned long)recover_cnt, (unsigned long)total_bytes,
                     (long)rms, (long)peak,
                     (unsigned long)zero_cnt, (int)num_samples,
                     num_samples ? (int)(100 * zero_cnt / num_samples) : 0);
            ok_cnt = 0;
            timeout_cnt = 0;
            recover_cnt = 0;
            total_bytes = 0;
            report_tick = now;
        }
    }

    /* 不会到达 */
    free(buf);
    i2s_channel_disable(rx_handle);
    i2s_del_channel(rx_handle);
    vTaskDelete(NULL);
}

void h500_pdm_test_start(void)
{
    /* PDM RX 测试任务: pin core 1, prio 14 (对齐项目 audio_input_task) */
    xTaskCreatePinnedToCore(pdm_test_task, "pdm_test", 4096,
                            NULL, 14, NULL, 1);
}
