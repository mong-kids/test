/**
 * @file h500_i2s_hal.h
 * @brief H-500 I2S HAL — Dual I2S for MIC (Input) and SPK (Output)
 *
 *   I2S0 (Input) : ICS-43434 PDM mics, 48kHz/16bit/Stereo (dual mic, single DATA line)
 *   I2S1 (Output): MAX98357A Class-D amp, 48kHz/16bit/1ch (mono I2S)
 *
 *   Uses new driver API (i2s_chan_handle_t) from ESP-IDF v5.3+
 */

#ifndef H500_I2S_HAL_H
#define H500_I2S_HAL_H

#include <stdint.h>
#include <stdbool.h>
#include "h5xx_config.h"
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ----- Input & Output data formats ----- */

/* I2S input read callback: driver gives raw samples → audio_service copies/decodes */
typedef void (*h500_i2s_rx_cb_t)(const void *buf, int bytes_available, void *user);

/* I2S output callback: audio_service fills the playback buffer (Mono 16-bit @ code-rate) */
typedef int  (*h500_i2s_tx_cb_t)(void *out_buf, int want_bytes, void *user);

esp_err_t h500_i2s_input_init(void);
esp_err_t h500_i2s_output_init(void);

esp_err_t h500_i2s_input_start(void);
esp_err_t h500_i2s_input_stop(void);

esp_err_t h500_i2s_output_start(void);
esp_err_t h500_i2s_output_stop(void);

/**
 * @brief Blocking read from I2S input DMA buffer.
 *
 * @param out       Output buffer (will receive interleaved stereo 16-bit PDM samples)
 * @param want      Bytes to read
 * @param wait_ms   Timeout
 * @return          Bytes read
 */
int h500_i2s_input_read(void *out, int want, int wait_ms);

/**
 * @brief Blocking write to I2S output DMA buffer.
 *
 * @param in        Mono 16-bit PCM samples (already upsampled to 48kHz)
 * @param len       Byte count
 * @param wait_ms   Timeout
 * @return          Bytes actually written
 */
int h500_i2s_output_write(const void *in, int len, int wait_ms);

/** Register callback (optional; alternative to polled read/write) */
void h500_i2s_install_rx_cb(h500_i2s_rx_cb_t cb, void *user);
void h500_i2s_install_tx_cb(h500_i2s_tx_cb_t cb, void *user);

#ifdef __cplusplus
}
#endif

#endif /* H500_I2S_HAL_H */
