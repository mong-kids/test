#pragma once
#include <stdint.h>
#include <stddef.h>

// Experimental stereo 48k -> 16k decimator. No gain or noise suppression.
// 63-tap Hamming-windowed sinc, cutoff 6.5kHz, Q15 coefficients (sum=32768).
// State and phase persist across calls. Do not use a single state from multiple tasks.
typedef struct {
    int16_t history[2][63];
    unsigned position;
    unsigned phase;
} h500_mic_test_fir_t;

static const int16_t h500_mic_test_taps[63] = {
    25, 11, -14, -36, -38, -7, 45, 83, 67,
    -16, -122, -170, -92, 94, 273, 292, 76, -276,
    -525, -430, 46, 648, 934, 559, -426, -1473, -1762,
    -650, 1890, 5121, 7822, 8870, 7822, 5121, 1890, -650,
    -1762, -1473, -426, 559, 934, 648, 46, -430, -525,
    -276, 76, 292, 273, 94, -92, -170, -122, -16,
    67, 83, 45, -7, -38, -36, -14, 11, 25,
};

static inline size_t h500_mic_test_decimate(h500_mic_test_fir_t *state,
        const int16_t *input, size_t pairs, int16_t *output)
{
    size_t written = 0;
    for (size_t i = 0; i < pairs; ++i) {
        unsigned pos = state->position;
        state->history[0][pos] = input[i*2];
        state->history[1][pos] = input[i*2+1];
        if (++state->phase == 3) {
            state->phase = 0;
            for (unsigned ch = 0; ch < 2; ++ch) {
                int64_t sum = 0;
                unsigned index = pos;
                for (unsigned tap = 0; tap < 63; ++tap) {
                    sum += (int32_t)state->history[ch][index] * h500_mic_test_taps[tap];
                    index = index ? index-1 : 62;
                }
                int32_t sample = (int32_t)(sum / 32768);
                if (sample > 32767) sample = 32767;
                if (sample < -32768) sample = -32768;
                output[written*2+ch] = (int16_t)sample;
            }
            ++written;
        }
        state->position = (pos+1) % 63;
    }
    return written;
}
