/**
 * @file h500_log.h
 * @brief H-500 Logging Wrapper (module-tag-based verbosity)
 *
 * Modules: LOG_AUDIO / LOG_RS422 / LOG_APP / LOG_DIAG / LOG_OTA / LOG_AI / LOG_HAL
 * Usage:  H500_LOGI(LOG_RS422, "frame len=%d", len);
 */

#ifndef H500_LOG_H
#define H500_LOG_H

#include "esp_log.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Module tag definitions */
#define LOG_AUDIO    "h500.audio"
#define LOG_RS422    "h500.rs422"
#define LOG_APP      "h500.app"
#define LOG_DIAG     "h500.diag"
#define LOG_OTA      "h500.ota"
#define LOG_WIFI     "h500.wifi"
#define LOG_AI       "h500.ai"
#define LOG_HAL      "h500.hal"
#define LOG_INIT     "h500.init"
#define LOG_CFG      "h500.cfg"

/* Convenience wrappers (forward to ESP-IDF log subsystem) */
#define H500_LOGE(tag, format, ...)  ESP_LOGE(tag, format, ##__VA_ARGS__)
#define H500_LOGW(tag, format, ...)  ESP_LOGW(tag, format, ##__VA_ARGS__)
#define H500_LOGI(tag, format, ...)  ESP_LOGI(tag, format, ##__VA_ARGS__)
#define H500_LOGD(tag, format, ...)  ESP_LOGD(tag, format, ##__VA_ARGS__)
#define H500_LOGV(tag, format, ...)  ESP_LOGV(tag, format, ##__VA_ARGS__)

/* Critical assertions (abort on fail) */
#define H500_ASSERT(cond)            do { if (!(cond)) {                               \
        H500_LOGE(LOG_APP, "ASSERT FAILED: %s @ %s:%d", #cond, __FILE__, __LINE__);   \
        abort();                                                                       \
    } } while(0)

/* Return-value-check macro for esp_err_t */
#define H500_CHECK_ESP(err, tag, msg, ...) do {                                       \
    esp_err_t _r = (err);                                                              \
    if (_r != ESP_OK) {                                                                \
        H500_LOGE(tag, "ESP_ERR %s (0x%x): " msg, esp_err_to_name(_r), _r,             \
                   ##__VA_ARGS__);                                                     \
        return _r;                                                                     \
    }                                                                                  \
} while(0)

/**
 * @brief Initialize module log levels based on Kconfig H500_LOG_MODE.
 *        Called once from app_main before other subsystems start.
 */
void h500_log_init(void);

#ifdef __cplusplus
}
#endif

#endif /* H500_LOG_H */
