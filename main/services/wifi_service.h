/**
 * @file wifi_service.h
 * @brief H-500 WiFi STA Service — connect management for OTA firmware download
 *
 * Implements the STA connection standard flow (see
 * docs/02-知识储备/03-wifi功能/wifi框架分析.md §6):
 *   esp_netif_init → create default STA netif → esp_wifi_init → set mode/config
 *   → start → (event) connect → (event) GOT_IP → notify upper layer
 *
 * Credentials are loaded from NVS first, falling back to Kconfig defaults.
 * Disconnection triggers automatic reconnection up to a retry limit.
 */

#ifndef WIFI_SERVICE_H
#define WIFI_SERVICE_H

#include "esp_err.h"
#include "esp_netif.h"
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** WiFi link state reported to upper layers */
typedef enum {
    H500_WIFI_OFF = 0,          /* WiFi not started */
    H500_WIFI_CONNECTING,       /* STA started / connecting / awaiting DHCP */
    H500_WIFI_CONNECTED,        /* GOT_IP: link up, usable */
    H500_WIFI_DISCONNECTED,     /* Link lost (auto-reconnect may retry) */
    H500_WIFI_NO_CREDENTIALS,   /* No SSID configured, cannot connect */
} h500_wifi_state_t;

/** Callback for WiFi state changes (invoked from WiFi event task context) */
typedef void (*h500_wifi_event_cb_t)(h500_wifi_state_t state, void *user);

/**
 * @brief Initialize WiFi subsystem (STA mode).
 *        Safe to call multiple times; no-op after first success.
 */
esp_err_t h500_wifi_init(void);

/**
 * @brief Start STA and connect using stored credentials
 *        (NVS first, then Kconfig defaults).
 */
esp_err_t h500_wifi_start(void);

/** @brief Stop WiFi and disconnect. */
esp_err_t h500_wifi_stop(void);

/** @brief Current link state. */
h500_wifi_state_t h500_wifi_get_state(void);

/** @brief True if link is up (GOT_IP). */
bool h500_wifi_is_connected(void);

/**
 * @brief Copy current IPv4 string into buf.
 * @return ESP_OK if connected, ESP_ERR_INVALID_STATE otherwise.
 */
esp_err_t h500_wifi_get_ip_str(char *buf, size_t len);

/** @brief Current RSSI (dBm) of connected AP, 0 if not connected. */
int8_t h500_wifi_get_rssi(void);

/**
 * @brief Persist credentials to NVS and (re)start connection.
 * @param ssid SSID (<=32 chars)
 * @param pass Password (<=64 chars, may be empty for open network)
 */
esp_err_t h500_wifi_set_credentials(const char *ssid, const char *pass);

/** @brief Register a state-change callback (single slot; NULL to clear). */
esp_err_t h500_wifi_register_cb(h500_wifi_event_cb_t cb, void *user);

#ifdef __cplusplus
}
#endif

#endif /* WIFI_SERVICE_H */
