#ifndef ADPCM_CODEC_H
#define ADPCM_CODEC_H
#include <stdint.h>
#include <stddef.h>
#include "h5xx_config.h"
#ifdef __cplusplus
extern "C" {
#endif

/* IMA-ADPCM encoder state */
typedef struct {
    int16_t  prev_sample;
    int16_t  step_index;
} adpcm_enc_t;

/* IMA-ADPCM decoder state */
typedef struct {
    int16_t  prev_sample;
    int16_t  step_index;
} adpcm_dec_t;

void adpcm_enc_init(adpcm_enc_t *s);
void adpcm_dec_init(adpcm_dec_t *s);
int16_t adpcm_decode_sample(adpcm_dec_t *s, uint8_t code);

/**
 * @brief Encode `n` mono 16-bit PCM samples into packed IMA-ADPCM bytes (4:1).
 *
 * @param n_samples   Must be even; typical = H500_ADPCM_FRAME_SAMPLES (128 for 8ms @ 16k)
 * @param out_bytes   Must be at least n_samples / 2 bytes
 * @return bytes written to out_bytes (n_samples / 2)
 */
int adpcm_encode(adpcm_enc_t *s, const int16_t *pcm, int n_samples, uint8_t *out_bytes);

/**
 * @brief Decode packed IMA-ADPCM bytes into 16-bit PCM samples.
 */
int adpcm_decode(adpcm_dec_t *s, const uint8_t *adpcm, int in_bytes, int16_t *out_pcm, int max_samples);

#ifdef __cplusplus
}
#endif
#endif
