#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "esp_err.h"
// HJ-20261027-LOCAL-WAV. AUDIO.LOCAL_WAV=0x06, session16 + asset8 + gain8 + flags8.
// flags bit0: loop; bit1: status/lease refresh (does not restart playback).
void h500_local_wav_hold(void);
void h500_local_wav_stop(void);
// Generated scale note (index 1..16); uses the existing audio-output task.
esp_err_t h500_local_wav_assignment_note(uint8_t id, uint8_t gain);
bool h500_local_wav_claimed(void);
esp_err_t h500_local_wav_command(uint8_t asset, uint8_t gain, uint8_t flags);
// One 20ms 48kHz frame; commands and the existing audio-output task share a lock.
size_t h500_local_wav_render(int16_t *pcm, size_t capacity, uint8_t node_volume);
void h500_local_wav_output_error(void);
