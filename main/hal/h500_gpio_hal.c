/**
 * @file h500_gpio_hal.c
 * @brief GPIO HAL — Skeleton / bring-up
 *
 * This file wires the H-500 board GPIOs:
 *   LED1, LED2, Button, ID_IN/OUT, Terminator, 12V/5V out, AMP_SD
 */

#include "hal/h500_gpio_hal.h"
#include "h500_log.h"

#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"

#include <stdbool.h>
#include <string.h>

/* ---- Internal state ---- */
static h500_button_cb_t  g_btn_cb   = NULL;
static void             *g_btn_ud   = NULL;
static h500_idin_cb_t   g_id_cb    = NULL;
static void             *g_id_ud    = NULL;
static volatile bool     g_led[2]   = {false, false};

/* [ISR-SAFE] 按钮事件队列 + 专用任务 (2026-08-20 stack overflow 修复)。
 *   btn_cb → h500_device_request_emergency_call 调用 H500_LOGI / nvs_save /
 *   h500_rs422_send, 这些调用栈较深(NVS commit + UART write + COBS/CRC),
 *   原方案用 xTimerPendFunctionCallFromISR 延迟到 timer service task 执行,
 *   但 timer task 默认栈 2048B 不够 → stack overflow 崩溃。
 *
 *   解法: ISR 仅向 queue 发送事件(从 ISR 安全), 独立 btn_task 消费 queue
 *   并在自有 4096B 栈上下文调用 g_btn_cb, 栈足够深。
 *   btn_task 优先级低于 audio/rs422, 不影响实时性。 */
#define H500_BTN_QUEUE_DEPTH  4
#define H500_BTN_TASK_STACK   4096
#define H500_BTN_TASK_PRIO    2    /* 低优先级, 不抢 audio/rs422 */
typedef struct {
    bool long_press;
    bool released;   /* [BTN-RELEASE 2026-08-27] true=松开事件, false=按下事件 */
} btn_event_t;
static QueueHandle_t  g_btn_q   = NULL;
static TaskHandle_t   g_btn_task = NULL;

static void btn_task(void *arg)
{
    (void)arg;
    btn_event_t ev;
    while (1) {
        if (xQueueReceive(g_btn_q, &ev, portMAX_DELAY) != pdPASS) continue;
        /* 任务上下文: 可安全调用 LOG/NVS/UART 等阻塞 API */
        if (g_btn_cb) g_btn_cb(ev.long_press, ev.released, g_btn_ud);
    }
}

/* ---- ISR handlers ---- */
/* [BTN-DEBOUNCE] ISR 级软件去抖: 机械按钮按下抖动会产生多次 NEGEDGE
 *   (5-20ms 内几十次通断)。原实现每次 NEGEDGE 都 xQueueSendFromISR →
 *   一次物理按下被 btn_task 消费多次 → 多次 btn_cb → 多次 NVS save +
 *   多次 h500_rs422_send → 串口日志洪水 → idf.py monitor "Writing to serial
 *   is timing out"。修复: ISR 内用 esp_timer_get_time() 记录上次触发时间,
 *   间隔 < H500_BTN_DEBOUNCE_US 直接 return。esp_timer_get_time 在 ISR 中
 *   调用安全 (ESP-IDF 文档保证)。drivers/h500_button.c 的 poll_timer 去抖
 *   方案未启用 (h500_button_init 无调用点), HAL 层去抖是当前生效层。 */
/* [BTN-DEBOUNCE-0910] 去抖窗 50ms→20ms (与机械抖动上限同量级):
 *   50ms 窗会把"按下后 <50ms 的真实释放沿"一并吞掉 → btn_task 收不到
 *   released 事件 → 节点不回 EVENT.BUTTON clear → 主机 CLEAR_INCIDENT 被
 *   PHYSICAL_ACTIVE 拒绝 (S08 §13 状态机死锁)。20ms 仍覆盖机械抖动
 *   (本文件注释: 抖动 <20ms), 释放沿 ≥20ms 即可送达。 */
#define H500_BTN_DEBOUNCE_US  20000   /* 20ms 去抖窗 (机械抖动 < 20ms) */
static volatile int64_t s_btn_last_isr_us = 0;

static void IRAM_ATTR btn_isr_handler(void *arg)
{
    (void)arg;
    /* ISR 上下文: 仅向 queue 发事件(从 ISR 安全), 不做任何 I/O 或锁操作 */
    int64_t now = esp_timer_get_time();
    if (now - s_btn_last_isr_us < H500_BTN_DEBOUNCE_US) {
        return;   /* 去抖窗内重复边沿, 丢弃 */
    }
    s_btn_last_isr_us = now;
    BaseType_t hpw = pdFALSE;
    /* [BTN-RELEASE 2026-08-27] ANYEDGE 触发, 读电平判断按下/松开:
     *   GPIO 上拉, 按下=LOW(0), 松开=HIGH(1)
     *   gpio_get_level 在 ISR 中调用安全 (ESP-IDF 保证) */
    bool pressed = (gpio_get_level(H500_GPIO_BUTTON) == 0);
    btn_event_t ev = { .long_press = false, .released = !pressed };
    xQueueSendFromISR(g_btn_q, &ev, &hpw);
    if (hpw == pdTRUE) portYIELD_FROM_ISR();
}

static void IRAM_ATTR idin_isr_handler(void *arg)
{
    (void)arg;
    if (g_id_cb) g_id_cb(g_id_ud);
}

/* ---- Public API ---- */

esp_err_t h500_gpio_init_all(void)
{
    gpio_config_t io_conf;
    memset(&io_conf, 0, sizeof(io_conf));

    /* ----- Output pins ----- */
    io_conf.pin_bit_mask =
        (1ULL << H500_GPIO_LED1)     |
        (1ULL << H500_GPIO_LED2)     |
        (1ULL << H500_GPIO_LED3)     |
        (1ULL << H500_GPIO_LEDBLINK) |
        (1ULL << H500_GPIO_ID_OUT)   |
        (1ULL << H500_GPIO_TERM_EN)  |
        (1ULL << H500_GPIO_24V_OUT)  |
        (1ULL << H500_GPIO_12V_OUT)  |
        (1ULL << H500_GPIO_5V_OUT)   |
        (1ULL << H500_GPIO_MIC_VCC)  |
        (1ULL << H500_GPIO_AMP_MUTE) |   /* [MUTE-GATE-0926d] TPA3116 MUTE (飞线 IO3/TP1) */
        (1ULL << H500_GPIO_AMP_SD);
    io_conf.mode  = GPIO_MODE_OUTPUT;
    io_conf.pull_up_en   = GPIO_PULLUP_DISABLE;
    io_conf.pull_down_en = GPIO_PULLDOWN_DISABLE;
    io_conf.intr_type    = GPIO_INTR_DISABLE;
    ESP_ERROR_CHECK(gpio_config(&io_conf));
    /* [MUTE-GATE-0926d] MUTE 恒驱高 (输出 hi-Z 静音) 至会话时序释放:
     * boot/使能瞬态被静音窗口吞掉 (AA-H01 "mute 유지 HW+FW" FW 侧)。 */
    gpio_set_level(H500_GPIO_AMP_MUTE, 1);

    /* [TERM-RDBK-0924] TERM_EN 须回读校验 (term_apply 防线): ESP32-S3 的
     * gpio_get_level 读输入寄存器, 上面 GPIO_MODE_OUTPUT 未开 pad 输入缓冲
     * (FUN_IE) → 回读恒 0, "want=1 got=0" 每次冷启动必报、且为假告警。
     * 仅此一脚切 INPUT_OUTPUT 开输入缓冲 (驱动 AO3400 栅极不受影响),
     * 其余输出脚保持纯输出不开输入, 掩码不放大。 */
    ESP_ERROR_CHECK(gpio_set_direction(H500_GPIO_TERM_EN, GPIO_MODE_INPUT_OUTPUT));
    /* [TERM-RDBK-0924] boot 显性标记: 见此行 = 修复已入固件 (ESP_ERROR_CHECK
     * 已过 = FUN_IE 必置位); 其后仍报 mismatch 即 pad 真实电平为 0 →
     * 硬件侧 GPIO11 被外部拉低 (⚠v1.4.4 时代 GPIO11 历史绑定 = AMP SD_MODE,
     * 板级冲突嫌疑, 对照 Rev.A 原理图核实走线) 或旧固件无此行。 */
    H500_LOGI(LOG_HAL, "TERM_EN mode=INPUT_OUTPUT, readback armed [TERM-RDBK-0924]");

    /* [COMMENT-014] Idle state: 所有 LED OFF (Idle/Resolved 时关闭)
     *   LED1 (GPIO47): Status LED, Idle OFF
     *   LED2 (GPIO48): 下游供电指示, 跟随 24V_OUT_CONT, init 时 24V_OFF → OFF
     *   LED_BLINK (GPIO42) + LED3 (GPIO39): 闪烁灯, Idle OFF */
    h500_led_set(H500_LED_1, false);
    h500_led_set(H500_LED_2, false);
    h500_led3_set(false);
    h500_led_blink_set(false);
    h500_id_out_set(false);
    h500_terminator_set(false);
    h500_pwr_24v_out(false);
    h500_pwr_12v_out(false);
    h500_pwr_5v_out(false);
    h500_amp_enable(false);
    h500_mic_vcc_enable(false);

    /* ----- Input: BUTTON (GPIO14) with PU, ANYEDGE ISR -----
     * [BTN-RELEASE 2026-08-27] 改 ANYEDGE: 按下(下降沿) + 松开(上升沿) 都触发
     *   原 NEGEDGE 只能捕获按下, 无法上报 EVENT.BUTTON (STATE=0, PRESSED=0) 释放事件
     *   协议 §6.1 event_button PRESSED 字段要求 0=released 也要上报 */
    memset(&io_conf, 0, sizeof(io_conf));
    io_conf.pin_bit_mask  = (1ULL << H500_GPIO_BUTTON);
    io_conf.mode          = GPIO_MODE_INPUT;
    io_conf.pull_up_en    = GPIO_PULLUP_ENABLE;
    io_conf.pull_down_en = GPIO_PULLDOWN_DISABLE;
    io_conf.intr_type     = GPIO_INTR_ANYEDGE;
    ESP_ERROR_CHECK(gpio_config(&io_conf));

    /* ----- Input: ID_IN (GPIO40) with PD, rising ISR ----- */
    memset(&io_conf, 0, sizeof(io_conf));
    io_conf.pin_bit_mask  = (1ULL << H500_GPIO_ID_IN);
    io_conf.mode          = GPIO_MODE_INPUT;
    io_conf.pull_up_en    = GPIO_PULLUP_DISABLE;
    io_conf.pull_down_en  = GPIO_PULLDOWN_ENABLE;
    io_conf.intr_type     = GPIO_INTR_POSEDGE;
    ESP_ERROR_CHECK(gpio_config(&io_conf));

    /* Install GPIO ISR service & hook handlers */
    ESP_ERROR_CHECK(gpio_install_isr_service(0));
    ESP_ERROR_CHECK(gpio_isr_handler_add(H500_GPIO_BUTTON, btn_isr_handler, NULL));
    ESP_ERROR_CHECK(gpio_isr_handler_add(H500_GPIO_ID_IN, idin_isr_handler, NULL));

    /* [ISR-SAFE] 按钮事件 queue + 专用 task: ISR 发事件, btn_task 消费并调回调 */
    g_btn_q = xQueueCreate(H500_BTN_QUEUE_DEPTH, sizeof(btn_event_t));
    if (!g_btn_q) return ESP_ERR_NO_MEM;
    BaseType_t r = xTaskCreate(btn_task, "btn", H500_BTN_TASK_STACK,
                               NULL, H500_BTN_TASK_PRIO, &g_btn_task);
    if (r != pdPASS) return ESP_ERR_NO_MEM;

    H500_LOGI(LOG_HAL, "GPIO init complete");
    return ESP_OK;
}

void h500_led_set(h500_led_t led, bool on)
{
    gpio_num_t pin = (led == H500_LED_2) ? H500_GPIO_LED2 : H500_GPIO_LED1;
    g_led[led] = on;
    gpio_set_level(pin, on ? 1 : 0);
}

/* GPIO39 is the RS422/assigned-node status LED: steady normally, blinking for events.
 * GPIO42 is an independent button LED. GPIO48 indicates downstream power. */
void h500_led3_set(bool on)
{
    /* Device manager controls GPIO39 independently from GPIO42. */
    gpio_set_level(H500_GPIO_LED3, on ? 1 : 0);
}

void h500_led_blink_set(bool on)
{
    gpio_set_level(H500_GPIO_LEDBLINK, on ? 1 : 0);
}

bool h500_led_get(h500_led_t led) { return g_led[led]; }

void h500_led_toggle(h500_led_t led) { h500_led_set(led, !g_led[led]); }

void h500_led_flash(h500_led_t led, int times, int on_ms, int off_ms)
{
    for (int i = 0; i < times; i++) {
        h500_led_set(led, true);
        vTaskDelay(pdMS_TO_TICKS(on_ms));
        h500_led_set(led, false);
        vTaskDelay(pdMS_TO_TICKS(off_ms));
    }
}

void h500_button_register(h500_button_cb_t cb, void *user_data)
{
    g_btn_cb = cb;
    g_btn_ud = user_data;
}

bool h500_button_pressed(void)
{
    /* Button has PU; pressed = LOW */
    return (gpio_get_level(H500_GPIO_BUTTON) == 0);
}

void h500_id_register_rising_cb(h500_idin_cb_t cb, void *user_data)
{
    g_id_cb = cb;
    g_id_ud = user_data;
}

void h500_id_out_set(bool high)
{
    gpio_set_level(H500_GPIO_ID_OUT, high ? 1 : 0);
}

bool h500_id_in_level(void)
{
    return gpio_get_level(H500_GPIO_ID_IN) == 1;
}

void h500_terminator_set(bool on)
{
    /* TERM_EN drives AO3400 N-MOS → Active HIGH = 120Ω inserted */
    gpio_set_level(H500_GPIO_TERM_EN, on ? 1 : 0);
}

bool h500_terminator_get(void)
{
    return gpio_get_level(H500_GPIO_TERM_EN) == 1;
}

/* [ECO-E2-0916] 5V/12V OUT 使能影子 (同 amp 影子模式): v1.5.4 §6.1 ECO OFF
 * 清单项, eco_mgr 门控拉低 / 门控退出按影子恢复。 */
static bool s_pwr12v_on = false;
static bool s_pwr5v_on  = false;

void h500_pwr_12v_out(bool enable)
{
    s_pwr12v_on = enable;
    gpio_set_level(H500_GPIO_12V_OUT, enable ? 1 : 0);
}

bool h500_pwr_12v_out_get(void)
{
    return s_pwr12v_on;
}

void h500_pwr_24v_out(bool enable)
{
    /* [COMMENT-014] 24V_OUT_CONT 切换时同步 LED2 (GPIO48, 下游供电指示) */
    gpio_set_level(H500_GPIO_24V_OUT, enable ? 1 : 0);
    h500_led_set(H500_LED_2, enable);
}

void h500_pwr_5v_out(bool enable)
{
    s_pwr5v_on = enable;
    gpio_set_level(H500_GPIO_5V_OUT, enable ? 1 : 0);
}

bool h500_pwr_5v_out_get(void)
{
    return s_pwr5v_on;
}

static bool s_amp_on = false;   /* [ECO-E1-0915] amp 使能影子: GPIO21 回读
                                 * 不可靠 (ECO 设计方案 §7.4), 由本层跟踪 */

void h500_amp_enable  (bool enable)
{
    /* Board uses HT517 amp: EN pin is ACTIVE-HIGH (enable → GPIO21 = 1).
     * (MAX98357A SD is active-low, but the H-500 schematic is HT517 — see
     *  demo ht517_en_enable().) */
    s_amp_on = enable;
    gpio_set_level(H500_GPIO_AMP_SD, enable ? 1 : 0);
}

/* [MUTE-GATE-0926d] TPA3116 MUTE (pin12, 飞线 IO3/TP1→R97 上端):
 * true = MUTE 高 = 输出 hi-Z 静音; false = 输出使能。
 * 极性与 EN 相反, 调用方注意。上电/init 默认静音。 */
void h500_amp_mute_set(bool mute)
{
    gpio_set_level(H500_GPIO_AMP_MUTE, mute ? 1 : 0);
}

bool h500_amp_get(void)
{
    return s_amp_on;
}

void h500_mic_vcc_enable(bool enable)
{
    gpio_set_level(H500_GPIO_MIC_VCC, enable ? 1 : 0);
}
