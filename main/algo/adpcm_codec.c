#include "adpcm_codec.h"

/* Standard IMA step size table (88 entries) */
static const int16_t s_step_tab[89] = {
    7,8,9,10,11,12,13,14,16,17,
    19,21,23,25,28,31,34,37,41,45,
    50,55,60,66,73,80,88,97,107,118,
    130,143,157,173,190,209,230,253,279,307,
    337,371,408,449,494,544,598,658,724,796,
    876,963,1060,1166,1282,1411,1552,1707,1878,2066,
    2272,2499,2749,3024,3327,3660,4026,4428,4871,5358,
    5894,6484,7132,7845,8630,9493,10442,11487,12635,13899,
    15289,16818,18500,20350,22385,24623,27086,29794,32767
};
/* Index adjustment table */
static const int8_t s_index_tab[16] = {
    -1, -1, -1, -1, 2, 4, 6, 8,
    -1, -1, -1, -1, 2, 4, 6, 8,
};

void adpcm_enc_init(adpcm_enc_t *s)  { s->prev_sample = 0; s->step_index = 0; }
void adpcm_dec_init(adpcm_dec_t *s)  { s->prev_sample = 0; s->step_index = 0; }

static inline uint8_t encode_nibble(adpcm_enc_t *s, int16_t sample)
{
    int step = s_step_tab[s->step_index];
    int diff = (int)sample - (int)s->prev_sample;
    uint8_t code;
    int sign = (diff < 0) ? 8 : 0;
    if (sign) diff = -diff;
    int pred = step >> 3;
    if (diff >= step)     { code = 4; diff -= step; pred += step; } else code = 0;
    step >>= 1;
    if (diff >= step)     { code |= 2; diff -= step; pred += step; }
    step >>= 1;
    if (diff >= step)     { code |= 1; pred += step; }
    code |= sign;
    if (sign) pred = -pred;
    int new_s = (int)s->prev_sample + pred;
    if (new_s > 32767) new_s = 32767;
    if (new_s < -32768) new_s = -32768;
    s->prev_sample = (int16_t)new_s;
    s->step_index += s_index_tab[code];
    if (s->step_index < 0) s->step_index = 0;
    if (s->step_index > 88) s->step_index = 88;
    return code & 0x0F;
}

int adpcm_encode(adpcm_enc_t *s, const int16_t *pcm, int n_samples, uint8_t *out)
{
    if (n_samples & 1) return -1; /* must be even for byte packing */
    int out_n = n_samples / 2;
    /* [L1 v1.4.4 §6.2] ADPCM_NIBBLES 要求 "low nibble first":
     *   第 2k 个样本 → 低 nibble, 第 2k+1 个样本 → 高 nibble。
     * 旧实现 hi/lo 颠倒, 虽本机自洽, 但跨设备(主机/L1 golden vector)解码错位。 */
    for (int i = 0; i < out_n; i++) {
        uint8_t lo = encode_nibble(s, pcm[2 * i]);       /* 第一个样本 → 低 nibble */
        uint8_t hi = encode_nibble(s, pcm[2 * i + 1]);  /* 第二个样本 → 高 nibble */
        out[i] = (uint8_t)((hi << 4) | lo);
    }
    return out_n;
}

static inline int16_t decode_nibble(adpcm_dec_t *s, uint8_t code)
{
    code &= 0x0F;
    int step = s_step_tab[s->step_index];
    int pred = step >> 3;
    if (code & 4) pred += step;
    if (code & 2) pred += (step >> 1);
    if (code & 1) pred += (step >> 2);
    if (code & 8) pred = -pred;
    int new_s = (int)s->prev_sample + pred;
    if (new_s > 32767) new_s = 32767;
    if (new_s < -32768) new_s = -32768;
    s->prev_sample = (int16_t)new_s;
    s->step_index += s_index_tab[code];
    if (s->step_index < 0) s->step_index = 0;
    if (s->step_index > 88) s->step_index = 88;
    return s->prev_sample;
}

int16_t adpcm_decode_sample(adpcm_dec_t *s, uint8_t code) { return decode_nibble(s,code); }

int adpcm_decode(adpcm_dec_t *s, const uint8_t *adpcm, int in_bytes, int16_t *out_pcm, int max_samples)
{
    int out_n = in_bytes * 2;
    if (out_n > max_samples) out_n = max_samples;
    int i;
    /* [L1 v1.4.4 §6.2] ADPCM_NIBBLES "low nibble first":
     *   低 nibble → 第 2k 个样本, 高 nibble → 第 2k+1 个样本。
     *   与 adpcm_encode 配对, 保证跨设备一致。 */
    for (i = 0; i < in_bytes; i++) {
        if ((i * 2) >= out_n) break;
        out_pcm[i * 2]     = decode_nibble(s, adpcm[i] & 0x0F);  /* 低 nibble → 第一个样本 */
        out_pcm[i * 2 + 1] = decode_nibble(s, adpcm[i] >> 4);    /* 高 nibble → 第二个样本 */
    }
    return out_n;
}
