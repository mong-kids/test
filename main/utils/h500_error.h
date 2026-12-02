/**
 * @file h500_error.h
 * @brief H-500 Error Handling
 *
 *   4 Severity Levels:
 *     - FATAL  : System cannot function → reboot
 *     - CRITICAL: Subsystem broken, device still can boot
 *     - WARN   : Recoverable / transient problem
 *     - INFO   : Diagnostics only
 *
 *   5 Error Categories:
 *     - ERR_RS422    : Bus / frame / CRC / timeout
 *     - ERR_AUDIO    : I2S / DMA overflow / codec failure
 *     - ERR_POWER    : Under / over voltage, brownout
 *     - ERR_OTA      : Upgrade step failures
 *     - ERR_SOFTWARE : Code assertions, null deref, stack overflow
 */

#ifndef H500_ERROR_H
#define H500_ERROR_H

#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ---------- Severity ---------- */
typedef enum {
    H500_SEV_INFO    = 0,
    H500_SEV_WARN    = 1,
    H500_SEV_CRIT    = 2,
    H500_SEV_FATAL   = 3,
} h500_severity_t;

/* ---------- Category ---------- */
typedef enum {
    H500_ECAT_RS422   = (1 << 0),
    H500_ECAT_AUDIO   = (1 << 1),
    H500_ECAT_POWER   = (1 << 2),
    H500_ECAT_OTA     = (1 << 3),
    H500_ECAT_SOFT    = (1 << 4),
    H500_ECAT_WIFI    = (1 << 5),
} h500_err_category_t;

/* ---------- Code ---------- */
typedef enum {
    H500_ERR_OK = 0,

    /* RS422 */
    H500_ERR_RS422_CRC        = 0x1001,
    H500_ERR_RS422_TIMEOUT    = 0x1002,
    H500_ERR_RS422_OVERFLOW   = 0x1003,
    H500_ERR_RS422_FRAMING    = 0x1004,
    H500_ERR_RS422_NO_ACK     = 0x1005,

    /* Audio */
    H500_ERR_AUDIO_I2S_TX     = 0x2001,
    H500_ERR_AUDIO_I2S_RX     = 0x2002,
    H500_ERR_AUDIO_UNDERRUN   = 0x2003,
    H500_ERR_AUDIO_OVERRUN    = 0x2004,
    H500_ERR_AUDIO_LOOP_FAIL  = 0x2005,

    /* Power */
    H500_ERR_PWR_UNDER_VOLT   = 0x3001,
    H500_ERR_PWR_OVER_VOLT    = 0x3002,
    H500_ERR_PWR_BROWNOUT     = 0x3003,

    /* OTA */
    H500_ERR_OTA_START_FAIL   = 0x4001,
    H500_ERR_OTA_WRITE_FAIL   = 0x4002,
    H500_ERR_OTA_CRC_FAIL     = 0x4003,
    H500_ERR_OTA_VERIFY_FAIL  = 0x4004,
    H500_ERR_OTA_TIMEOUT      = 0x4005,

    /* Software */
    H500_ERR_SOFT_ASSERT      = 0x5001,
    H500_ERR_SOFT_NULLPTR     = 0x5002,
    H500_ERR_SOFT_INVALID_ARG = 0x5003,
    H500_ERR_SOFT_FSM         = 0x5004,

    /* WiFi */
    H500_ERR_WIFI_INIT        = 0x6001,
    H500_ERR_WIFI_CONNECT     = 0x6002,
    H500_ERR_WIFI_DISCONNECT  = 0x6003,
    H500_ERR_WIFI_CREDENTIALS = 0x6004,
} h500_err_code_t;

/* ---------- Reported Event ---------- */
typedef struct {
    uint32_t        timestamp_ms;  /* xTaskGetTickCount*portTICK_PERIOD_MS */
    h500_severity_t severity;
    h500_err_code_t code;
    uint32_t        data;          /* Extra context: voltage / length / id / etc. */
} h500_err_event_t;

/**
 * @brief Report an error event.
 *
 * @param sev       Severity
 * @param code      Error code
 * @param data      Optional 32-bit context value
 */
void h500_error_report(h500_severity_t sev, h500_err_code_t code, uint32_t data);

/** @return OR'd bitmask of active categories (h500_err_category_t), or 0 if no error */
uint32_t h500_error_mask(void);

/** @return Cumulative error count since boot */
uint32_t h500_error_count(void);

/** @return True if any FATAL-category event has occurred */
bool h500_error_fatal_occurred(void);

/** Clear all errors. (Used after factory reset, or diagnostic clear) */
void h500_error_clear(void);

#ifdef __cplusplus
}
#endif

#endif /* H500_ERROR_H */
