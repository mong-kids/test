#ifndef H500_VOLUME_H
#define H500_VOLUME_H
#include <stdint.h>
#include <stddef.h>
#ifdef __cplusplus
extern "C" {
#endif

/**
 * Apply 0-100 volume to a mono 16-bit PCM block.
 * Volume mapping: 0 → 0, 100 → 1.0 (×1). Uses fixed-point (Q15) gain table.
 * Logarithmic (dB) scale for perceptually-uniform loudness.
 */
void h500_volume_apply(uint8_t volume_pct, int16_t *block, int n_samples);

/** @return Current Q15 gain (for debug) */
int32_t h500_volume_gain_q15(uint8_t volume_pct);

#ifdef __cplusplus
}
#endif
#endif
