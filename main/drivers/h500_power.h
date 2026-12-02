#ifndef H500_POWER_H
#define H500_POWER_H
#include <stdbool.h>
#include "esp_err.h"
#ifdef __cplusplus
extern "C" {
#endif
esp_err_t h500_power_init(void);
void      h500_power_enter_sleep(void);  /* Low-power: amp sleep, 12V/5V off, etc. */
void      h500_power_exit_sleep(void);
bool      h500_power_is_sleeping(void);
/* Amp SD control helper */
void      h500_power_set_amp_active(bool on);
#ifdef __cplusplus
}
#endif
#endif
