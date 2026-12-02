#ifndef H500_LED_H
#define H500_LED_H
#include "hal/h500_gpio_hal.h"
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif

/* Higher-level LED patterns beyond GPIO HAL. Uses FreeRTOS software timer. */
typedef enum {
    H500_PATTERN_OFF = 0,
    H500_PATTERN_ON,
    H500_PATTERN_BLINK_SLOW,   /* 1 Hz */
    H500_PATTERN_BLINK_FAST,   /* 4 Hz */
    H500_PATTERN_HEARTBEAT,    /* double pulse every 1.5 s */
} h500_led_pattern_t;

void      h500_led_init(void);
void      h500_led_set_pattern(h500_led_t led, h500_led_pattern_t p);
/* Manual fade (PWM via LEDC) — optional if board config enables it */
void      h500_led_set_brightness(h500_led_t led, uint8_t pct_0_100);

#ifdef __cplusplus
}
#endif
#endif
