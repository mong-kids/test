/**
 * @file h500_app.h
 * @brief H-500 Application Orchestrator — entry point, wiring, main_loop
 *
 * app_main() initializes in phases:
 *   P0: boot (NVS, event loop, log levels, heap stats)
 *   P1: HAL bring-up (GPIO, ADC, I2S, UART)
 *   P2: Foundation modules (config, watchdog, error)
 *   P3: L3 algorithms + L2 services (device_mgr, rs422_service, audio_service)
 *   P4: L1 diagnostics / OTA / AI and main_loop task
 */

#ifndef H500_APP_H
#define H500_APP_H

#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ---- Init phases (for traceability) ---- */
typedef enum {
    H500_INIT_BOOT       = 0,
    H500_INIT_HAL        = 1,
    H500_INIT_FOUNDATION = 2,
    H500_INIT_SERVICES   = 3,
    H500_INIT_APPS       = 4,
    H500_INIT_DONE       = 5,
} h500_init_phase_t;

/* ---- Get last init phase; useful for debug dump ---- */
h500_init_phase_t h500_app_init_phase(void);

/**
 * @brief Run all init phases (boot → hal → foundation → services → apps)
 *        and start the main_loop task. Called from app_main().
 */
void h500_app_init_all(void);

/* ---- main_loop task helpers ---- */
typedef void (*h500_schedule_fn_t)(void *arg);

/**
 * @brief Defer execution of a callback onto the main_loop task.
 *        Thread-safe.
 *
 * @return ESP_OK if scheduled, ESP_FAIL if queue full.
 */
esp_err_t h500_app_schedule(h500_schedule_fn_t fn, void *arg, uint32_t delay_ms);

/* [FDX-SNAP-0927] FDX-STATS 会话收发统计快照 (幂等只读)。两条会话收尾路径
 * 共用: 主机 AUDIO.CLOSE (h500_app dispatch) 与 节点自拆 LOSS-CLOSE
 * (audio_service §9 看门狗)。须在 h500_audio_clear_session 之前调用。 */
void h500_app_dump_fdx_stats(void);

#ifdef __cplusplus
}
#endif

#endif /* H500_APP_H */
