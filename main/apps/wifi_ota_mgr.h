/**
 * @file wifi_ota_mgr.h
 * @brief H-500 WiFi OTA Manager — firmware upgrade over HTTP(S)
 *
 * Downloads the firmware image from a URL and streams it into the
 * next OTA partition using the standard esp_ota_* flow (same dual-bank
 * partition scheme as the RS-422 OTA path). Requires an established
 * WiFi link (see wifi_service.h).
 */

#ifndef WIFI_OTA_MGR_H
#define WIFI_OTA_MGR_H

#include "esp_err.h"
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    H500_WIFI_OTA_IDLE = 0,
    H500_WIFI_OTA_DOWNLOADING,
    H500_WIFI_OTA_VERIFY,
    H500_WIFI_OTA_APPLY,
    H500_WIFI_OTA_ERROR,
    H500_WIFI_OTA_DONE,
} h500_wifi_ota_state_t;

/** Progress / completion callback (task context, keep it fast) */
typedef void (*h500_wifi_ota_cb_t)(h500_wifi_ota_state_t state, int percent,
                                   void *user);

/**
 * @brief Initialize WiFi OTA manager.
 */
esp_err_t h500_wifi_ota_init(void);

/**
 * @brief Start asynchronous OTA download from @p url.
 *
 * Requires WiFi connected. Non-blocking: spawns a worker task.
 * @return ESP_OK if download task started, ESP_ERR_INVALID_STATE if an
 *         OTA is already running, ESP_ERR_INVALID_ARG on bad URL.
 */
esp_err_t h500_wifi_ota_start(const char *url);

/**
 * @brief Abort a running OTA (safe to call from any context).
 */
void h500_wifi_ota_abort(void);

/** @brief Current OTA state. */
h500_wifi_ota_state_t h500_wifi_ota_get_state(void);

/** @brief True while a download / verify / apply is in progress. */
bool h500_wifi_ota_in_progress(void);

/** @brief Download progress in percent (0-100), 0 if idle. */
int h500_wifi_ota_progress(void);

/** @brief Register a state/progress callback (single slot; NULL to clear). */
esp_err_t h500_wifi_ota_register_cb(h500_wifi_ota_cb_t cb, void *user);

#ifdef __cplusplus
}
#endif

#endif /* WIFI_OTA_MGR_H */
