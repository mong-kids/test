#include "h500_button.h"
#include "h500_log.h"
#include "hal/h500_gpio_hal.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/timers.h"

#define BTN_DEBOUNCE_MS 20
#define BTN_LONG_MS     1500

static h500_btn_click_cb_t g_cb = NULL;
static void *g_ud = NULL;
static TimerHandle_t g_t = NULL;
static volatile uint32_t g_press_tick = 0;
static volatile bool g_in_press = false;

static void on_button_isr(bool lp, bool released, void *ud)
{
    (void)lp; (void)released; (void)ud;
    BaseType_t hp = pdFALSE;
    /* Re-trigger debounce timer from ISR */
    if (g_t) xTimerStartFromISR(g_t, &hp);
    if (hp == pdTRUE) portYIELD_FROM_ISR();
}

static void poll_timer_cb(TimerHandle_t x)
{
    (void)x;
    bool pressed = h500_button_is_pressed();
    uint32_t now = (uint32_t)xTaskGetTickCount();
    if (pressed && !g_in_press) {
        g_in_press = true;
        g_press_tick = now;
    } else if (!pressed && g_in_press) {
        g_in_press = false;
        uint32_t ms = (now - g_press_tick) * portTICK_PERIOD_MS;
        bool is_long = (ms >= BTN_LONG_MS);
        if (g_cb) g_cb(is_long, ms, g_ud);
    }
}

esp_err_t h500_button_init(h500_btn_click_cb_t cb, void *user)
{
    g_cb = cb;
    g_ud = user;
    h500_button_register(on_button_isr, NULL);
    g_t = xTimerCreate("btn", pdMS_TO_TICKS(BTN_DEBOUNCE_MS), pdTRUE, NULL, poll_timer_cb);
    xTimerStart(g_t, 0);
    H500_LOGI(LOG_HAL, "button init done, long=%dms", BTN_LONG_MS);
    return ESP_OK;
}

bool h500_button_is_pressed(void) { return h500_button_pressed(); }
