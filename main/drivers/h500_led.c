#include "h500_led.h"
#include "h500_log.h"
#include "freertos/timers.h"
#include <string.h>

static h500_led_pattern_t g_pat[2] = {H500_PATTERN_OFF, H500_PATTERN_OFF};
static TimerHandle_t g_t = NULL;
static uint32_t g_tick = 0;

static void led_timer_cb(TimerHandle_t x)
{
    (void)x;
    g_tick++;
    for (int i = 0; i < 2; i++) {
        h500_led_t l = (h500_led_t)i;
        bool on = false;
        switch (g_pat[i]) {
            case H500_PATTERN_OFF: on = false; break;
            case H500_PATTERN_ON:  on = true; break;
            case H500_PATTERN_BLINK_SLOW: on = (g_tick & 1); break;
            case H500_PATTERN_BLINK_FAST: on = (g_tick & 3) == 0; break;
            case H500_PATTERN_HEARTBEAT: {
                uint32_t m = g_tick % 30; /* 30 ticks = 1.5s */
                on = (m < 2) || (m == 6);
                break;
            }
        }
        h500_led_set(l, on);
    }
}

void h500_led_init(void)
{
    g_t = xTimerCreate("led", pdMS_TO_TICKS(50), pdTRUE, NULL, led_timer_cb);
    xTimerStart(g_t, 0);
    H500_LOGI(LOG_HAL, "led pattern engine started");
}

void h500_led_set_pattern(h500_led_t led, h500_led_pattern_t p)
{
    g_pat[led] = p;
}

void h500_led_set_brightness(h500_led_t led, uint8_t pct)
{
    /* Stubs for now; if using LEDC we'd configure duty cycle here. */
    (void)led;
    (void)pct;
}
