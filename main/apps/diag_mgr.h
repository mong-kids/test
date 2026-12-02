#ifndef DIAG_MGR_H
#define DIAG_MGR_H
#include "h5xx_config.h"
#include "esp_err.h"
#include <stdbool.h>
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif

/* F3: rail voltage diagnostic status (aggregates 5V + 12V) */
typedef enum {
    H500_VOLT_OK = 0,
    H500_VOLT_UNDER = 1,
    H500_VOLT_OVER  = 2,
} h500_voltage_status_t;

/* Voltage snapshot types (rail ids, per-rail/aggregate state) are defined by the
 * ADC HAL; diag is a consumer of that snapshot. Include it so this header is
 * self-contained for h500_voltage_t / h500_rail_t / H500_RAIL_*. */
#include "hal/h500_adc_hal.h"

/* F8/F9: audio loopback test results */
typedef struct {
    bool     pass;
    float    mic_rms_dbfs;   /* Mic RMS level (dBFS, legacy single-mic) */
    float    thd_pct;        /* THD+N % */
    float    peak_hz;        /* Peak frequency (Hz) */
    float    peak_dbfs;      /* Peak amplitude (dBFS) */
    uint32_t test_time_ms;
    /* [STEREO-DIAG] 双 mic 各自能量(dBFS), 直接证明 L/R 两路都录到 */
    int16_t  mic_rms_l_dbfs; /* Left  mic RMS (dBFS) */
    int16_t  mic_rms_r_dbfs; /* Right mic RMS (dBFS) */
    bool     stereo_valid;   /* 是否有有效 stereo 快照(音频任务已跑过) */
    /* [SPKFB-SELFTEST-0921] 喇叭输出链路检查: 双音播放期 GPIO8 包络峰值。
     * ≥200mV 判 OK (1kHz 会话实测 1820mV, 阈值余量 ~9x);
     * ≈0 = 功放/喇叭/spkfb 采样链 (D8→GPIO8) 任一断; -1 = 未采样。 */
    int      spkfb_max_mv;
    bool     spkfb_pass;
} h500_audio_loopback_t;

esp_err_t h500_diag_init(void);
/* Returns false when the internal temperature sensor is unavailable. */
bool h500_diag_get_temperature_q8_8(int16_t *value);

/* Consume the latest voltage snapshot produced by the app's 1Hz monitor.
 * diag is a query-only layer (host polls via RS-422); it does NOT sample ADC
 * itself. Call this once per tick after h500_adc_update() so the getters below
 * return live data instead of stale zeros. Pass NULL to clear the snapshot. */
void      h500_diag_periodic(const h500_voltage_t *volt);

/* Get rail voltage sample (mV). rail: H500_RAIL_5V / H500_RAIL_12V / H500_RAIL_24V.
 * Returns 0 until h500_diag_periodic() is fed a valid snapshot. */
uint16_t            h500_diag_get_rail_mv(h500_rail_t rail);
h500_voltage_status_t h500_diag_get_voltage_status(void);

/* Run audio loopback test synchronously (blocks ~3s). Returns ESP_OK if passed. */
esp_err_t h500_diag_audio_loopback(h500_audio_loopback_t *out);

/* ============================================================
 *  L1 STATUS (0x04) 响应构建接口（H500-PTI-004 v0.1 S04 第 6 节）
 *
 *  以下函数构建 L1 规定的响应 payload（显式 LE 序列化），
 *  写入 out_buf，返回字节数；返回 -1 表示 buffer 不足。
 *  调用方（h500_app.c handle_status）负责附加帧头并通过 h500_rs422_send 发送。
 * ============================================================ */

/* STATUS.HEALTH (04/01): 构建 22B health_rsp payload
 *   off0:  status8        off1:  detail8
 *   off2:  uptime_s32     off6:  boot_id32
 *   off10: v24_mV16       off12: v5_mV16       off14: v3v3_mV16
 *   off16: temp_q8_8      off18: fault_bitmap32
 *
 * boot_id: 每次启动变更（esp_restart_count 或随机值），用于主机识别重启 */
int h500_diag_build_health_rsp(uint8_t *out, size_t cap,
                               uint8_t status, uint8_t detail);

/* STATUS.SELFTEST_START (04/10): 启动自检
 *   payload: 3B (TXN_ID16 + MODE8), mode=1 quick/2 audio/3 memory/4 I/O
 *   响应: ACK (status+detail)，自检异步执行
 *   返回 ESP_OK 表示已接受，ESP_ERR_INVALID_STATE 表示当前状态不允许 */
esp_err_t h500_diag_selftest_start(uint16_t txn_id, uint8_t mode);

/* STATUS.SELFTEST_RESULT (04/11): 构建 10B result payload
 *   off0: status8  off1: detail8  off2: test_state8 (0 idle/1 running/2 done)
 *   off3: result8 (0 pass/1 fail)  off4: detail_code16  off6: elapsed_ms32 */
int h500_diag_build_selftest_result(uint8_t *out, size_t cap,
                                    uint8_t status, uint8_t detail);

/* STATUS.COUNTERS (04/12): 构建 ≤64B counters payload
 *   off0: status8  off1: detail8  off2: page8
 *   off3+: counters data (page 0: 帧统计/CRC错/版本错/超时等) */
int h500_diag_build_counters(uint8_t *out, size_t cap,
                              uint8_t status, uint8_t detail, uint8_t page);

#ifdef __cplusplus
}
#endif
#endif
