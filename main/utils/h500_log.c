/**
 * @file h500_log.c
 * @brief Module verbosity initialization
 */

#include "h500_log.h"
#include "h5xx_config.h"

void h500_log_init(void)
{
#ifdef CONFIG_H500_LOG_MODE_PRODUCTION
    /* Production: RS422 keeps INFO to trace traffic,
     * others WARN/ERROR only. */
    esp_log_level_set(LOG_AUDIO, ESP_LOG_WARN);
    esp_log_level_set(LOG_RS422, ESP_LOG_INFO);
    esp_log_level_set(LOG_APP,   ESP_LOG_WARN);
    esp_log_level_set(LOG_DIAG,  ESP_LOG_WARN);
    esp_log_level_set(LOG_OTA,   ESP_LOG_INFO);
    esp_log_level_set(LOG_AI,    ESP_LOG_WARN);
    esp_log_level_set(LOG_HAL,   ESP_LOG_WARN);
    esp_log_level_set(LOG_INIT,  ESP_LOG_INFO);
    esp_log_level_set(LOG_CFG,   ESP_LOG_INFO);
#else
    /* Debug: Everything verbose */
    esp_log_level_set(LOG_AUDIO, ESP_LOG_DEBUG);
    esp_log_level_set(LOG_RS422, ESP_LOG_DEBUG);
    esp_log_level_set(LOG_APP,   ESP_LOG_DEBUG);
    esp_log_level_set(LOG_DIAG,  ESP_LOG_DEBUG);
    esp_log_level_set(LOG_OTA,   ESP_LOG_DEBUG);
    esp_log_level_set(LOG_AI,    ESP_LOG_DEBUG);
    esp_log_level_set(LOG_HAL,   ESP_LOG_DEBUG);
    esp_log_level_set(LOG_INIT,  ESP_LOG_INFO);
    esp_log_level_set(LOG_CFG,   ESP_LOG_DEBUG);
#endif
}
