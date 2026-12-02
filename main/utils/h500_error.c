/**
 * @file h500_error.c
 * @brief Error reporting & categorization
 */

#include "h500_error.h"
#include "h500_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include <string.h>

#define H500_ERROR_LOG_DEPTH  16

typedef struct {
    h500_err_event_t log[H500_ERROR_LOG_DEPTH];
    volatile uint32_t log_idx;
    volatile uint32_t active_mask;
    volatile uint32_t total_count;
    volatile bool     fatal_flag;
} h500_err_ctx_t;

static h500_err_ctx_t g_err;

static const char *severity_str(h500_severity_t s)
{
    switch (s) {
        case H500_SEV_INFO:  return "INFO";
        case H500_SEV_WARN:  return "WARN";
        case H500_SEV_CRIT:  return "CRIT";
        case H500_SEV_FATAL: return "FATAL";
    }
    return "?";
}

void h500_error_report(h500_severity_t sev, h500_err_code_t code, uint32_t data)
{
    uint32_t cat_mask;
    switch (code >> 12) {
        case 1:  cat_mask = H500_ECAT_RS422; break;
        case 2:  cat_mask = H500_ECAT_AUDIO; break;
        case 3:  cat_mask = H500_ECAT_POWER; break;
        case 4:  cat_mask = H500_ECAT_OTA;   break;
        case 5:  cat_mask = H500_ECAT_SOFT;  break;
        case 6:  cat_mask = H500_ECAT_WIFI;  break;
        default: cat_mask = H500_ECAT_SOFT;  break;
    }

    /* Log into ring buffer */
    uint32_t i = g_err.log_idx++ % H500_ERROR_LOG_DEPTH;
    g_err.log[i].timestamp_ms = (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);
    g_err.log[i].severity     = sev;
    g_err.log[i].code         = code;
    g_err.log[i].data         = data;

    g_err.total_count++;

    if (sev >= H500_SEV_CRIT)            g_err.active_mask |= cat_mask;
    /* WARN 仅记入 ring buffer (供心跳/OTA 上报 err_count), 不再同步打印。
     * 原因: h500_error_report 常被 rs422_rx_task / 播放线程在实时路径调用,
     * 同步 H500_LOGW 会阻塞 UART 进而漏字节/断顿。CRIT/FATAL 才打印以便现场定位。 */
    if (sev >= H500_SEV_CRIT) {
        H500_LOGW(LOG_APP, "ERR [%s] code=0x%04x data=0x%08x",
                  severity_str(sev), (unsigned)code, (unsigned)data);
    }
    if (sev == H500_SEV_FATAL) {
        g_err.fatal_flag = true;
        H500_LOGE(LOG_APP, "FATAL error 0x%04x → system will reset", (unsigned)code);
        /* Defer reset a short while to let log flush out of UART */
        vTaskDelay(pdMS_TO_TICKS(50));
        esp_restart();
    }
}

uint32_t h500_error_mask(void)   { return g_err.active_mask; }
uint32_t h500_error_count(void)  { return g_err.total_count; }
bool     h500_error_fatal_occurred(void) { return g_err.fatal_flag; }

void h500_error_clear(void)
{
    memset((void *)g_err.log, 0, sizeof(g_err.log));
    g_err.log_idx     = 0;
    g_err.active_mask = 0;
    g_err.fatal_flag  = false;
}
