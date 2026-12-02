/**
 * @file h500_adc_hal.h
 * @brief H-500 ADC HAL — 5V/12V/24V Rail Voltage Monitors + Speaker Envelope
 *
 * One-shot ADC1, four channels:
 *   - 5V  rail: GPIO1 = ADC1_CH0 (DB_0,  分压后 ~1V, 最佳精度)
 *   - 12V rail: GPIO2 = ADC1_CH1 (DB_0,  分压后 ~1V, 最佳精度)
 *   - 24V rail: GPIO4 = ADC1_CH3 (DB_12, 22.28:1 分压, 26.4V@pin 1.185V 超量程
 *                               DB_0 → 独立衰减域/独立 cali) [PWR-24V-0920]
 *   - spkfb env: GPIO8 = ADC1_CH7 (DB_12, 喇叭包络电平, 见下)
 * Rails: external resistor divider → eFuse curve-fitting calibration →
 * scaled back by the channel's divider constant.
 * spkfb: [SPKFB-ENV-0904] 客户反馈电路(D8 半波整流+RC)输出音频包络直流,
 *   仅作播放/响度普通检测(按需读取), 不作 AEC 参考。
 */

#ifndef H500_ADC_HAL_H
#define H500_ADC_HAL_H

#include <stdint.h>
#include <stdbool.h>
#include "h5xx_config.h"
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/** Monitored rail identifiers. */
typedef enum {
    H500_RAIL_5V  = 0,
    H500_RAIL_12V = 1,
    H500_RAIL_24V = 2,   /* [PWR-24V-0920] DC24V 母线 VOLT_IN_ADC (GPIO4) */
    H500_RAIL_MAX
} h500_rail_t;

/** Per-rail voltage snapshot. */
typedef struct {
    uint16_t mv;             /* rail voltage in mV (averaged) */
    bool     under_voltage;  /* below UV threshold */
    bool     over_voltage;   /* above OV threshold */
} h500_rail_volt_t;

/** Aggregate state for all rails. */
typedef struct {
    h500_rail_volt_t rail[H500_RAIL_MAX];
} h500_voltage_t;

esp_err_t h500_adc_init(void);

/**
 * @brief Read a single rail (no averaging).
 * @return rail voltage in mV (divider-compensated), or 0 on read error.
 */
uint16_t h500_adc_sample_rail_mv(h500_rail_t rail);

/**
 * @brief Update the rolling-window average + thresholds for ALL rails.
 *
 * Maintains one sliding window per rail (size = CONFIG_H500_VOLTAGE_SAMPLE_WINDOW).
 * Intended to be called periodically (e.g. 1Hz from the main clock tick).
 */
void h500_adc_update(h500_voltage_t *out);

/**
 * @brief [SPKFB-ENV-0904] Read speaker envelope level at GPIO8 (ADC1_CH7).
 *
 * Customer feedback circuit = half-wave rectifier + RC envelope detector:
 * silence ≈ 0 mV, playback rises to volts with loudness (τ_charge≈10ms,
 * τ_discharge≈15ms). Plain presence/loudness detection only — NOT a waveform,
 * NOT usable as AEC reference (AEC uses the digital reference path).
 *
 * @return pin voltage in mV (DB_12 calibrated), or -1 on read error.
 */
int h500_adc_spkfb_mv(void);

#ifdef __cplusplus
}
#endif

#endif /* H500_ADC_HAL_H */
