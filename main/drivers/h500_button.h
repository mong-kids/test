#ifndef H500_BUTTON_H
#define H500_BUTTON_H
#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"
#ifdef __cplusplus
extern "C" {
#endif

typedef void (*h500_btn_click_cb_t)(bool is_long, uint32_t press_ms, void *user);

esp_err_t h500_button_init(h500_btn_click_cb_t cb, void *user);
bool      h500_button_is_pressed(void);

#ifdef __cplusplus
}
#endif
#endif
