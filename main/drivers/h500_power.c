#include "h500_power.h"
#include "h500_log.h"
#include "hal/h500_gpio_hal.h"

static bool g_sleeping = false;

esp_err_t h500_power_init(void)
{
    g_sleeping = false;
    H500_LOGI(LOG_HAL, "power init, amp active, 12V/5V off");
    h500_power_set_amp_active(true);
    h500_pwr_12v_out(false);
    h500_pwr_5v_out(false);
    return ESP_OK;
}

void h500_power_enter_sleep(void)
{
    if (g_sleeping) return;
    h500_power_set_amp_active(false);
    h500_pwr_12v_out(false);
    h500_pwr_5v_out(false);
    g_sleeping = true;
}
void h500_power_exit_sleep(void)
{
    if (!g_sleeping) return;
    h500_power_set_amp_active(true);
    g_sleeping = false;
}
bool h500_power_is_sleeping(void) { return g_sleeping; }

void h500_power_set_amp_active(bool on)
{
    /* MAX98357A SD: Low = sleep */
    h500_amp_enable(!on);
}
