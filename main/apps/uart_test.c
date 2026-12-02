/**
 * @file uart_test.c
 * @brief RS-422 收发裸测（独立测试固件，main.c H500_UART_TEST_ENABLE 启用，
 *        启用后协议栈不启动，本文件独占 UART1）
 *
 * TX（TEST_TX_ENABLE=1）: 持续发 0x55 x4 x50/s @230400，示波器抓 Y/Z 波形。
 * RX（恒开）:             打印收到的原始字节 + FRAME/PARITY/FIFO 错误事件。
 *                         期望主机 h500_host raw 0x55 4 → [RX-TEST] 4B: 55 55 55 55
 *
 * 判读（RX）:
 *   - 有 [RX-TEST] 且字节对      → 接收链路(线对/接收器/UART)正常
 *   - 完全无输出                 → 信号未到达(接线/电平/主机侧驱动)
 *   - 字节错 / FRAME_ERR 刷屏    → 线路电平/质量差
 */

#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "driver/uart.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "hal/h500_gpio_hal.h"    /* h500_terminator_set / H500_GPIO_TERM_EN */

/* ===== 与 h500_uart_hal.c 保持一致的引脚/参数 ===== */
#define TEST_UART_NUM       UART_NUM_1
#define TEST_TX_PIN         (43)
#define TEST_RX_PIN         (44)
#define TEST_DE_PIN         (10)
#define TEST_BAUD           (230400)  /* [UART-TEST-0909] 与现网一致, 波形可比 */

static const char *TAG = "UART_TEST";

/* [UART-TEST-0909] 方向开关: 0=纯 RX 测试(DE 拉低驱动器关闭, 不向总线注入任何
 * 信号, 排除本机发送对测量的干扰); 1=TX+RX 双向(示波器测 TX 波形时用)。 */
#define TEST_TX_ENABLE 0

/* [UART-TEST-0909] TX 极性反转开关: 先测 0(不反转), 再切 1 对比——
 * 与主机 h500_host raw 发出的原始波形一致者为正确极性。 */
#define TEST_TXD_INVERT 0

/* [TERM-TEST-0909] 终端电阻默认常开 120Ω(与现网 device_mgr.c 一致)。
 * 测试固件未跑 gpio HAL, 在 start 里直接配置 TERM_EN(GPIO11) 并置位。 */
static void uart_term_init(void)
{
    gpio_config_t io = {
        .pin_bit_mask = (1ULL << H500_GPIO_TERM_EN),
        .mode         = GPIO_MODE_OUTPUT,
        .pull_up_en   = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE,
    };
    gpio_config(&io);
    h500_terminator_set(true);
    ESP_LOGW(TAG, "TERMINATOR ON (120Ω inserted, GPIO%d=1)", H500_GPIO_TERM_EN);
}

/* 测试字节流: 0x55=01010101 每 bit 翻转, 便于示波器看边沿/振铃/反射;
 * 与 h500_host raw 0x55 4 同图案可比。(旧值 0xff 在 8N1 下 90% 时间为高) */
#if TEST_TX_ENABLE
static const uint8_t g_test_pattern[] = {0x55, 0x55, 0x55, 0x55};
#endif

static QueueHandle_t s_evtq = NULL;

/* RX 测试任务: 打印收到的原始字节 + 线路错误事件。
 * 4-wire 全双工: DE 电平只影响本机驱动器, RX 对独立不受影响。 */
static void uart_rx_test_task(void *arg)
{
    (void)arg;
    uart_event_t ev;
    uint8_t buf[128];
    while (1) {
        if (xQueueReceive(s_evtq, &ev, portMAX_DELAY) != pdPASS) continue;
        switch (ev.type) {
            case UART_DATA:
                while (1) {
                    int n = uart_read_bytes(TEST_UART_NUM, buf, sizeof(buf),
                                            pdMS_TO_TICKS(20));
                    if (n <= 0) break;
                    char hex[128 * 3 + 1];
                    int m = n < 40 ? n : 40;   /* 单行最多 40 字节 */
                    for (int i = 0; i < m; i++) snprintf(&hex[i * 3], 4, "%02X ", buf[i]);
                    if (m > 0) hex[m * 3 - 1] = '\0';
                    ESP_LOGI(TAG, "[RX-TEST] %dB: %s%s", n, hex,
                             n > m ? " ..." : "");
                }
                break;
            case UART_FRAME_ERR:
                ESP_LOGW(TAG, "[RX-TEST] FRAME_ERR (停止位打歪=线路电平/质量)");
                break;
            case UART_PARITY_ERR:
                ESP_LOGW(TAG, "[RX-TEST] PARITY_ERR");
                break;
            case UART_FIFO_OVF:
                ESP_LOGW(TAG, "[RX-TEST] FIFO_OVF (消费不过来)");
                break;
            default:
                break;
        }
    }
}

/* TX 任务(仅 TEST_TX_ENABLE=1 创建): DE 恒高使能驱动器, 持续发图案 */
#if TEST_TX_ENABLE
static void uart_test_task(void *arg)
{
    (void)arg;

    gpio_config_t de_io = {
        .pin_bit_mask = (1ULL << TEST_DE_PIN),
        .mode         = GPIO_MODE_OUTPUT,
        .pull_up_en   = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE,
    };
    if (gpio_config(&de_io) != ESP_OK) {
        ESP_LOGE(TAG, "gpio_config(DE) failed");
    }
    gpio_set_level(TEST_DE_PIN, 1);
    ESP_LOGI(TAG, "DE pin %d set HIGH (driver enabled)", TEST_DE_PIN);

#if TEST_TXD_INVERT
    uart_set_line_inverse(TEST_UART_NUM, UART_SIGNAL_TXD_INV);
    ESP_LOGI(TAG, "TXD inverted (TEST_TXD_INVERT=1)");
#else
    ESP_LOGI(TAG, "TXD normal polarity (TEST_TXD_INVERT=0)");
#endif

    int loop = 0;
    while (1) {
        loop++;
        for (int i = 0; i < 50; i++) {
            uart_write_bytes(TEST_UART_NUM, g_test_pattern, sizeof(g_test_pattern));
        }
        ESP_LOGI(TAG, "[%d] sent 0x55 x4 x50 @%d baud (invert=%d)", loop,
                 TEST_BAUD, TEST_TXD_INVERT);
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}
#endif /* TEST_TX_ENABLE */

void h500_uart_test_start(void)
{
    /* 公共配置: 参数/引脚/驱动(RX 独立于 DE, 两种模式都需要) */
    uart_config_t cfg = {
        .baud_rate           = TEST_BAUD,
        .data_bits           = UART_DATA_8_BITS,
        .parity              = UART_PARITY_DISABLE,
        .stop_bits           = UART_STOP_BITS_1,
        .flow_ctrl           = UART_HW_FLOWCTRL_DISABLE,
        .source_clk          = UART_SCLK_DEFAULT,
    };
    esp_err_t r = uart_param_config(TEST_UART_NUM, &cfg);
    if (r != ESP_OK) {
        ESP_LOGE(TAG, "uart_param_config failed: %s", esp_err_to_name(r));
        return;
    }
    r = uart_set_pin(TEST_UART_NUM, TEST_TX_PIN, TEST_RX_PIN,
                     UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
    if (r != ESP_OK) {
        ESP_LOGE(TAG, "uart_set_pin failed: %s", esp_err_to_name(r));
        return;
    }
    r = uart_driver_install(TEST_UART_NUM, 1024, 0, 20, &s_evtq, 0);
    if (r != ESP_OK) {
        ESP_LOGE(TAG, "uart_driver_install failed: %s", esp_err_to_name(r));
        return;
    }

    //uart_set_line_inverse(TEST_UART_NUM, UART_SIGNAL_RXD_INV);
    xTaskCreatePinnedToCore(uart_rx_test_task, "uart_rx_test", 3072,
                            NULL, 5, NULL, 0);
    uart_term_init();

    /* DE 引脚: 两种模式都必须是确定电平(浮空可能使驱动器半开, 向总线注入噪声) */
    gpio_config_t de_io = {
        .pin_bit_mask = (1ULL << TEST_DE_PIN),
        .mode         = GPIO_MODE_OUTPUT,
        .pull_up_en   = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE,
    };
    gpio_config(&de_io);
#if TEST_TX_ENABLE
    gpio_set_level(TEST_DE_PIN, 1);
    xTaskCreatePinnedToCore(uart_test_task, "uart_test", 3072,
                            NULL, 5, NULL, 0);
    ESP_LOGI(TAG, "TX+RX test running (DE high, %d baud)", TEST_BAUD);
#else
    gpio_set_level(TEST_DE_PIN, 0);
    ESP_LOGI(TAG, "RX-only test running (DE low, driver OFF, %d baud)", TEST_BAUD);
#endif
}
