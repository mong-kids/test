/**
 * @file wifi_service.c
 * @brief H-500 WiFi STA Service implementation.
 *
 * Follows the STA standard flow from wifi框架分析.md §6:
 *   init → create STA netif → esp_wifi_init → set mode/config → start
 *   → WIFI_EVENT_STA_START → esp_wifi_connect()
 *   → WIFI_EVENT_STA_DISCONNECTED → auto-reconnect (bounded retries)
 *   → IP_EVENT_STA_GOT_IP → state = CONNECTED, notify upper layer
 */

#include "wifi_service.h"
#include "h5xx_config.h"
#include "h500_config.h"
#include "h500_log.h"
#include "h500_error.h"

#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_netif.h"

#include <string.h>

#define WIFI_TAG LOG_WIFI

/* Kconfig fallbacks so the module still compiles when WiFi is disabled */
#ifndef CONFIG_H500_WIFI_SSID
#define CONFIG_H500_WIFI_SSID ""
#endif
#ifndef CONFIG_H500_WIFI_PASSWORD
#define CONFIG_H500_WIFI_PASSWORD ""
#endif
#ifndef CONFIG_H500_WIFI_MAX_RETRY
#define CONFIG_H500_WIFI_MAX_RETRY 5
#endif

/* -------- globals -------- */
static bool                 g_init = false;
static h500_wifi_state_t    g_state = H500_WIFI_OFF;
static esp_netif_t         *g_netif = NULL;
static h500_wifi_event_cb_t g_cb = NULL;
static void                *g_cb_user = NULL;
static char                 g_ip[16] = "0.0.0.0";
static int8_t               g_rssi = 0;

static uint8_t g_retries = 0;

/* -------- helpers -------- */

static h500_wifi_state_t set_state(h500_wifi_state_t s)
{
    g_state = s;
    if (g_cb) g_cb(s, g_cb_user);
    return s;
}

/* Load SSID/password: NVS first, fallback to Kconfig defaults. */
static void load_credentials(char *ssid, size_t ssid_len,
                             char *pass, size_t pass_len)
{
    ssid[0] = '\0';
    pass[0] = '\0';

    size_t len = ssid_len;
    if (h500_config_get_str(H500_NVS_KEY_WIFI_SSID, ssid, &len) != ESP_OK) {
        ssid[0] = '\0';
    }
    len = pass_len;
    if (h500_config_get_str(H500_NVS_KEY_WIFI_PASS, pass, &len) != ESP_OK) {
        pass[0] = '\0';
    }

    if (ssid[0] == '\0') {
        strncpy(ssid, CONFIG_H500_WIFI_SSID, ssid_len - 1);
    }
    if (pass[0] == '\0') {
        strncpy(pass, CONFIG_H500_WIFI_PASSWORD, pass_len - 1);
    }
}

/* -------- event handlers -------- */

static void handle_sta_disconnected(void)
{
    set_state(H500_WIFI_DISCONNECTED);
    if (g_retries < CONFIG_H500_WIFI_MAX_RETRY) {
        g_retries++;
        H500_LOGW(WIFI_TAG, "WiFi disconnected, reconnect %u/%u",
                  (unsigned)g_retries, (unsigned)CONFIG_H500_WIFI_MAX_RETRY);
        esp_wifi_connect();
    } else {
        H500_LOGE(WIFI_TAG, "WiFi disconnected, max retries reached");
        h500_error_report(H500_SEV_WARN, H500_ERR_WIFI_DISCONNECT, g_retries);
        set_state(H500_WIFI_DISCONNECTED);
    }
}

static void wifi_event_handler(void *arg, esp_event_base_t base,
                               int32_t id, void *data)
{
    (void)arg; (void)base;
    switch (id) {
        case WIFI_EVENT_STA_START:
            g_retries = 0;
            set_state(H500_WIFI_CONNECTING);
            esp_wifi_connect();
            break;

        case WIFI_EVENT_STA_CONNECTED:
            /* connected to AP; DHCP follows — keep CONNECTING */
            break;

        case WIFI_EVENT_STA_DISCONNECTED:
            handle_sta_disconnected();
            break;

        default:
            break;
    }
}

static void ip_event_handler(void *arg, esp_event_base_t base,
                             int32_t id, void *data)
{
    (void)arg; (void)base;
    if (id != IP_EVENT_STA_GOT_IP) return;

    ip_event_got_ip_t *evt = (ip_event_got_ip_t *)data;
    esp_ip4addr_ntoa(&evt->ip_info.ip, g_ip, sizeof(g_ip));
    g_rssi = 0;
    wifi_ap_record_t ap;
    if (esp_wifi_sta_get_ap_info(&ap) == ESP_OK) {
        g_rssi = (int8_t)ap.rssi;
    }
    g_retries = 0;
    H500_LOGI(WIFI_TAG, "WiFi connected, IP=%s rssi=%d dBm", g_ip, g_rssi);
    set_state(H500_WIFI_CONNECTED);
}

/* -------- public API -------- */

esp_err_t h500_wifi_init(void)
{
    if (g_init) return ESP_OK;

    ESP_ERROR_CHECK(esp_netif_init());
    g_netif = esp_netif_create_default_wifi_sta();
    if (!g_netif) {
        H500_LOGE(WIFI_TAG, "create default wifi sta failed");
        return ESP_FAIL;
    }

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    esp_err_t r = esp_wifi_init(&cfg);
    if (r != ESP_OK) {
        h500_error_report(H500_SEV_CRIT, H500_ERR_WIFI_INIT, (uint32_t)r);
        return r;
    }

    r = esp_event_handler_instance_register(WIFI_EVENT, ESP_EVENT_ANY_ID,
                                            wifi_event_handler, NULL, NULL);
    if (r != ESP_OK) return r;
    r = esp_event_handler_instance_register(IP_EVENT, IP_EVENT_STA_GOT_IP,
                                            ip_event_handler, NULL, NULL);
    if (r != ESP_OK) return r;

    g_init = true;
    H500_LOGI(WIFI_TAG, "WiFi STA service initialized");
    return ESP_OK;
}

esp_err_t h500_wifi_start(void)
{
    if (!g_init) {
        esp_err_t r = h500_wifi_init();
        if (r != ESP_OK) return r;
    }

    char ssid[33] = {0};
    char pass[65] = {0};
    load_credentials(ssid, sizeof(ssid), pass, sizeof(pass));

    if (ssid[0] == '\0') {
        H500_LOGW(WIFI_TAG, "no SSID configured, stay off");
        set_state(H500_WIFI_NO_CREDENTIALS);
        return ESP_ERR_INVALID_STATE;
    }

    esp_err_t r = esp_wifi_set_mode(WIFI_MODE_STA);
    if (r != ESP_OK) return r;

    wifi_config_t wcfg = {
        .sta = {
            .threshold.authmode = WIFI_AUTH_WPA2_PSK,
        },
    };
    strncpy((char *)wcfg.sta.ssid, ssid, sizeof(wcfg.sta.ssid) - 1);
    strncpy((char *)wcfg.sta.password, pass, sizeof(wcfg.sta.password) - 1);

    r = esp_wifi_set_config(WIFI_IF_STA, &wcfg);
    if (r != ESP_OK) {
        h500_error_report(H500_SEV_CRIT, H500_ERR_WIFI_CONNECT, (uint32_t)r);
        return r;
    }

    r = esp_wifi_start();
    if (r != ESP_OK) {
        h500_error_report(H500_SEV_CRIT, H500_ERR_WIFI_CONNECT, (uint32_t)r);
        return r;
    }

    H500_LOGI(WIFI_TAG, "WiFi STA start, ssid='%s'", ssid);
    return ESP_OK;
}

esp_err_t h500_wifi_stop(void)
{
    if (!g_init) return ESP_OK;
    esp_err_t r = esp_wifi_stop();
    if (r != ESP_OK && r != ESP_ERR_WIFI_NOT_STARTED) return r;
    set_state(H500_WIFI_OFF);
    return ESP_OK;
}

h500_wifi_state_t h500_wifi_get_state(void) { return g_state; }

bool h500_wifi_is_connected(void) { return g_state == H500_WIFI_CONNECTED; }

esp_err_t h500_wifi_get_ip_str(char *buf, size_t len)
{
    if (!h500_wifi_is_connected()) return ESP_ERR_INVALID_STATE;
    strncpy(buf, g_ip, len - 1);
    buf[len - 1] = '\0';
    return ESP_OK;
}

int8_t h500_wifi_get_rssi(void)
{
    if (!h500_wifi_is_connected()) return 0;
    return g_rssi;
}

esp_err_t h500_wifi_set_credentials(const char *ssid, const char *pass)
{
    if (!ssid || !pass) return ESP_ERR_INVALID_ARG;

    esp_err_t r = h500_config_set_str(H500_NVS_KEY_WIFI_SSID, ssid);
    if (r == ESP_OK) r = h500_config_set_str(H500_NVS_KEY_WIFI_PASS, pass);

    if (r == ESP_OK) {
        H500_LOGI(WIFI_TAG, "credentials saved, ssid='%s'", ssid);
        /* Apply immediately: restart connection with new credentials */
        if (g_init) {
            wifi_mode_t mode;
            if (esp_wifi_get_mode(&mode) == ESP_OK && mode == WIFI_MODE_STA) {
                h500_wifi_stop();
                return h500_wifi_start();
            }
        }
    }
    return r;
}

esp_err_t h500_wifi_register_cb(h500_wifi_event_cb_t cb, void *user)
{
    g_cb = cb;
    g_cb_user = user;
    return ESP_OK;
}
