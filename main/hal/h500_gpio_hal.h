/**
 * @file h500_gpio_hal.h
 * @brief H-500 GPIO HAL — Buttons, LEDS, ID chain, Terminator, Power outputs
 */

#ifndef H500_GPIO_HAL_H
#define H500_GPIO_HAL_H

#include <stdint.h>
#include <stdbool.h>
#include "h5xx_config.h"
#include "driver/gpio.h"
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Button press callback type. Called from ISR context → keep it short. */
typedef void (*h500_button_cb_t)(bool long_press, bool released, void *user_data);

/* LED identifiers (enum value is an index, NOT a GPIO number).
 * Physical pins are H500_GPIO_LED1 (GPIO47) / H500_GPIO_LED2 (GPIO48).
 * NOTE: GPIO1/GPIO2 belong to ADC1 (5V/12V rail monitors) — do NOT reuse here. */
typedef enum {
    H500_LED_1   = 0,   /* → H500_GPIO_LED1 (GPIO47) */
    H500_LED_2   = 1,   /* → H500_GPIO_LED2 (GPIO48) */
} h500_led_t;

/* GPIO direction for ID chain */
typedef enum {
    H500_ID_UNKNOWN = 0,
    H500_ID_WAITING,       /* ID_IN low, ID_OUT low — waiting for upstream */
    H500_ID_ASSIGNED,      /* ID_IN received, but not yet propagated */
    H500_ID_PROPAGATED,    /* ID_OUT raised → downstream triggered */
} h500_id_state_t;

typedef void (*h500_idin_cb_t)(void *user_data);  /* Rising-edge on ID_IN, ISR ctx */

/* ======= GPIO init ======= */
esp_err_t h500_gpio_init_all(void);

/* ======= LED control ======= */
/* [COMMENT-014] LED3 (GPIO39) = 下游供电指示, 跟随 24V_OUT_CONT 状态;
 *              LED_BLINK (GPIO42) = 单色按钮 LED, Idle/Resolved OFF,
 *              事件受理至解决期间 0.5s 亮/0.5s 灭。两个 LED 独立控制。 */
void      h500_led3_set(bool on);        /* GPIO39: mode + assigned-ID status; steady normally, event blink */
void      h500_led_blink_set(bool on);   /* GPIO42: 单色按钮 LED (COMMENT-014) */
void      h500_led_set(h500_led_t led, bool on);
bool      h500_led_get(h500_led_t led);
void      h500_led_toggle(h500_led_t led);
/* Quick patterns (blocking, max 500ms) */
void      h500_led_flash(h500_led_t led, int times, int on_ms, int off_ms);

/* ======= Button ======= */
void      h500_button_register(h500_button_cb_t cb, void *user_data);
bool      h500_button_pressed(void);   /* Raw state (polled) */

/* ======= ID chain ======= */
void      h500_id_register_rising_cb(h500_idin_cb_t cb, void *user_data);
void      h500_id_out_set(bool high);  /* Drive ID_OUT high/low */
bool      h500_id_in_level(void);      /* Poll ID_IN level */

/* ======= Terminator (120Ω) ======= */
void      h500_terminator_set(bool on);
bool      h500_terminator_get(void);

/* ======= Power outputs ======= */
void      h500_pwr_24v_out(bool enable);  /* 24V_OUT_CONT (h5xx_config 宏为准) */
void      h500_pwr_12v_out(bool enable);  /* GPIO12, [ECO-E2-0916] 影子跟踪 */
bool      h500_pwr_12v_out_get(void);
void      h500_pwr_5v_out(bool enable);   /* GPIO13, [ECO-E2-0916] 影子跟踪 */
bool      h500_pwr_5v_out_get(void);
void      h500_amp_enable(bool enable);     /* HT517 EN: true = enable (GPIO21 high) */
void      h500_amp_mute_set(bool mute);     /* [MUTE-GATE-0926d] TPA3116 MUTE (飞线 IO3/TP1): true = 静音(hi-Z), false = 输出使能。极性与 EN 相反 */
bool      h500_amp_get(void);               /* [ECO-E1-0915] 使能影子 (回读不可靠) */
void      h500_mic_vcc_enable(bool enable);

#ifdef __cplusplus
}
#endif

#endif /* H500_GPIO_HAL_H */
