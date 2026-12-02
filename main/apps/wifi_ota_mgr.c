/**
 * @file wifi_ota_mgr.c
 * @brief H-500 WiFi OTA Manager implementation.
 *
 * Download flow:
 *   esp_http_client_open → esp_ota_begin(next_update_partition)
 *   → stream HTTP_EVENT_ON_DATA into esp_ota_write
 *   → HTTP_EVENT_ON_FINISH → esp_ota_end → esp_ota_set_boot_partition
 *   → DONE (reboot is left to the caller / upper layer)
 *
 * Abort path: abort flag checked in the data handler; on error the
 * partition is left untouched (boot partition unchanged → safe).
 */

#include "wifi_ota_mgr.h"
#include "wifi_service.h"
#include "h5xx_config.h"
#include "h500_log.h"
#include "h500_error.h"

#include "esp_ota_ops.h"
#include "esp_partition.h"
#include "esp_http_client.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include <stdlib.h>
#include <string.h>

#define WIFI_OTA_TAG    LOG_OTA
#define WIFI_OTA_STACK  (4 * 1024)
#define WIFI_OTA_TIMEOUT_MS 30000

typedef struct {
    h500_wifi_ota_state_t  state;
    volatile bool          abort_flag;
    volatile uint32_t      downloaded;
    uint32_t               total_size;
    esp_ota_handle_t       handle;
    const esp_partition_t *target;
    bool                   writing;
    h500_wifi_ota_cb_t     cb;
    void                  *cb_user;
} wifi_ota_ctx_t;

static wifi_ota_ctx_t g_ota;
static TaskHandle_t   g_task = NULL;
static char          *g_url = NULL;   /* owned by worker task */

static void set_state(h500_wifi_ota_state_t s)
{
    g_ota.state = s;
    if (g_ota.cb) {
        int pct = (g_ota.total_size > 0)
                  ? (int)((uint64_t)g_ota.downloaded * 100 / g_ota.total_size)
                  : 0;
        g_ota.cb(s, pct, g_ota.cb_user);
    }
}

static esp_err_t ota_http_event(esp_http_client_event_t *evt)
{
    if (evt->event_id == HTTP_EVENT_ON_DATA) {
        if (!g_ota.writing) {
            /* First data chunk → begin OTA write session */
            g_ota.target = esp_ota_get_next_update_partition(NULL);
            if (!g_ota.target) {
                H500_LOGE(WIFI_OTA_TAG, "no OTA partition available");
                g_ota.abort_flag = true;
                return ESP_OK;
            }
            esp_err_t r = esp_ota_begin(g_ota.target, OTA_SIZE_UNKNOWN,
                                        &g_ota.handle);
            if (r != ESP_OK) {
                h500_error_report(H500_SEV_CRIT, H500_ERR_OTA_START_FAIL,
                                  (uint32_t)r);
                g_ota.abort_flag = true;
                return ESP_OK;
            }
            g_ota.writing = true;
            H500_LOGI(WIFI_OTA_TAG, "wifi ota begin, target='%s'",
                      g_ota.target->label);
        }
        if (g_ota.abort_flag) return ESP_OK;
        esp_err_t r = esp_ota_write(g_ota.handle, evt->data,
                                    (size_t)evt->data_len);
        if (r != ESP_OK) {
            h500_error_report(H500_SEV_CRIT, H500_ERR_OTA_WRITE_FAIL,
                              (uint32_t)r);
            g_ota.abort_flag = true;
            return ESP_OK;
        }
        g_ota.downloaded += (uint32_t)evt->data_len;
        if (g_ota.cb && g_ota.total_size > 0) {
            int pct = (int)((uint64_t)g_ota.downloaded * 100 / g_ota.total_size);
            if (pct % 10 == 0) set_state(H500_WIFI_OTA_DOWNLOADING);
        }
    } else if (evt->event_id == HTTP_EVENT_ON_FINISH) {
        if (g_ota.writing && !g_ota.abort_flag) {
            g_ota.state = H500_WIFI_OTA_VERIFY;
            esp_err_t r = esp_ota_end(g_ota.handle);
            g_ota.handle = 0;
            if (r != ESP_OK) {
                h500_error_report(H500_SEV_CRIT, H500_ERR_OTA_VERIFY_FAIL,
                                  (uint32_t)r);
                g_ota.abort_flag = true;
                return ESP_OK;
            }
            r = esp_ota_set_boot_partition(g_ota.target);
            if (r != ESP_OK) {
                h500_error_report(H500_SEV_CRIT, H500_ERR_OTA_VERIFY_FAIL,
                                  (uint32_t)r);
                g_ota.abort_flag = true;
                return ESP_OK;
            }
            H500_LOGI(WIFI_OTA_TAG, "wifi ota done: %u bytes",
                      (unsigned)g_ota.downloaded);
            set_state(H500_WIFI_OTA_DONE);
        }
    } else if (evt->event_id == HTTP_EVENT_DISCONNECTED) {
        if (g_ota.writing && g_ota.handle != 0 &&
            g_ota.state == H500_WIFI_OTA_DOWNLOADING) {
            esp_ota_abort(g_ota.handle);
            g_ota.handle = 0;
            H500_LOGW(WIFI_OTA_TAG, "wifi ota aborted on disconnect");
        }
    }
    return ESP_OK;
}

static void wifi_ota_task(void *arg)
{
    (void)arg;
    esp_err_t r = ESP_OK;

    if (g_ota.total_size == 0) {
        esp_http_client_config_t cfg = {
            .url = g_url,
            .event_handler = ota_http_event,
            .timeout_ms = WIFI_OTA_TIMEOUT_MS,
        };
        esp_http_client_handle_t client = esp_http_client_init(&cfg);
        if (!client) {
            r = ESP_ERR_NO_MEM;
        } else {
            r = esp_http_client_open(client, 0);
            if (r == ESP_OK) {
                int len = esp_http_client_fetch_headers(client);
                if (len > 0) g_ota.total_size = (uint32_t)len;
                r = esp_http_client_perform(client);
            }
            esp_http_client_cleanup(client);
        }
    }

    if (r != ESP_OK && g_ota.state != H500_WIFI_OTA_DONE) {
        g_ota.abort_flag = true;
    }

    /* Abort any still-open OTA write session (safe no-op if already closed) */
    if (g_ota.writing && g_ota.handle != 0) {
        esp_ota_abort(g_ota.handle);
        g_ota.handle = 0;
    }

    if (g_ota.abort_flag) {
        H500_LOGW(WIFI_OTA_TAG, "wifi ota failed: %s", esp_err_to_name(r));
        h500_error_report(H500_SEV_CRIT, H500_ERR_OTA_TIMEOUT, (uint32_t)r);
        g_ota.writing = false;
        set_state(H500_WIFI_OTA_ERROR);
    }

    free(g_url);
    g_url = NULL;
    g_task = NULL;
    vTaskDelete(NULL);
}

esp_err_t h500_wifi_ota_init(void)
{
    g_ota.state = H500_WIFI_OTA_IDLE;
    g_ota.abort_flag = false;
    H500_LOGI(WIFI_OTA_TAG, "wifi ota manager ready");
    return ESP_OK;
}

esp_err_t h500_wifi_ota_start(const char *url)
{
    if (!url || url[0] == '\0') return ESP_ERR_INVALID_ARG;
    if (!h500_wifi_is_connected()) {
        H500_LOGW(WIFI_OTA_TAG, "wifi not connected, cannot start ota");
        return ESP_ERR_INVALID_STATE;
    }
    if (g_task != NULL || g_ota.state != H500_WIFI_OTA_IDLE) {
        H500_LOGW(WIFI_OTA_TAG, "ota already in progress");
        return ESP_ERR_INVALID_STATE;
    }

    g_url = strdup(url);
    if (!g_url) return ESP_ERR_NO_MEM;

    g_ota.abort_flag  = false;
    g_ota.downloaded  = 0;
    g_ota.total_size  = 0;
    g_ota.writing     = false;
    g_ota.handle      = 0;
    g_ota.state       = H500_WIFI_OTA_DOWNLOADING;

    BaseType_t ok = xTaskCreate(wifi_ota_task, "wifi_ota",
                                WIFI_OTA_STACK, NULL,
                                H500_TASK_PRIO_WIFI_OTA, &g_task);
    if (ok != pdPASS) {
        free(g_url);
        g_url = NULL;
        g_ota.state = H500_WIFI_OTA_IDLE;
        return ESP_ERR_NO_MEM;
    }
    H500_LOGI(WIFI_OTA_TAG, "wifi ota started: %s", url);
    return ESP_OK;
}

void h500_wifi_ota_abort(void)
{
    if (g_ota.state == H500_WIFI_OTA_IDLE) return;
    g_ota.abort_flag = true;
    H500_LOGW(WIFI_OTA_TAG, "wifi ota abort requested");
}

h500_wifi_ota_state_t h500_wifi_ota_get_state(void) { return g_ota.state; }

bool h500_wifi_ota_in_progress(void)
{
    return (g_ota.state == H500_WIFI_OTA_DOWNLOADING ||
            g_ota.state == H500_WIFI_OTA_VERIFY ||
            g_ota.state == H500_WIFI_OTA_APPLY);
}

int h500_wifi_ota_progress(void)
{
    if (g_ota.total_size == 0) return 0;
    return (int)((uint64_t)g_ota.downloaded * 100 / g_ota.total_size);
}

esp_err_t h500_wifi_ota_register_cb(h500_wifi_ota_cb_t cb, void *user)
{
    g_ota.cb = cb;
    g_ota.cb_user = user;
    return ESP_OK;
}
