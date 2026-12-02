#include "h500_volume.h"
#include <math.h>

/* Build ~-50dB to 0dB log ramp, 101 steps (0..100), Q15. */
int32_t h500_volume_gain_q15(uint8_t v)
{
    if (v == 0) return 0;
    if (v >= 100) return 1 << 15;
    /* Log interpolation: gain(dB) = -50 + v/2 → max 0dB @ 100 */
    float db = -50.0f + (float)v * 0.5f;
    float lin = 32768.0f * powf(10.0f, db / 20.0f);
    if (lin > 32767.0f) lin = 32767.0f;
    return (int32_t)(lin + 0.5f);
}

void h500_volume_apply(uint8_t vol, int16_t *blk, int n)
{
    if (vol == 0) { for (int i = 0; i < n; i++) blk[i] = 0; return; }
    int32_t g = h500_volume_gain_q15(vol);
    if (g == (1 << 15)) return; /* unity, no-op */
    for (int i = 0; i < n; i++) {
        int32_t s = ((int32_t)blk[i] * g) >> 15;
        if (s > 32767) s = 32767;
        if (s < -32768) s = -32768;
        blk[i] = (int16_t)s;
    }
}
