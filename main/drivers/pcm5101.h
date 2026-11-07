#pragma once

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>
#include "esp_err.h"
#include "driver/i2s_std.h"

/**
 * @brief PCM5101A I2S DAC driver (no control interface, I2S std TX only).
 *
 * Board wiring:
 *   LRCK (word select / WS) : GPIO38
 *   DIN  (data, ESP -> DAC) : GPIO47
 *   BCK  (bit clock / BCLK) : GPIO48
 *
 * The DAC has no I2C/SPI control; playback is done by streaming PCM samples
 * over I2S standard (Philips) format.
 */

#define PCM5101_WS_GPIO       38
#define PCM5101_DIN_GPIO      47
#define PCM5101_BCK_GPIO      48

#define PCM5101_I2S_PORT      I2S_NUM_1
#define PCM5101_SAMPLE_RATE   44100

/** @brief Initialize the I2S TX channel for the PCM5101A. */
esp_err_t pcm5101_init(uint32_t sample_rate);

/** @brief Release the I2S TX channel. */
esp_err_t pcm5101_deinit(void);

/** @brief Set the software volume (0..100), applied when writing samples. */
void pcm5101_set_volume(uint8_t volume);

/** @brief Get the current software volume (0..100). */
uint8_t pcm5101_get_volume(void);

/**
 * @brief Write interleaved 16-bit stereo PCM samples (applies volume).
 * @param samples  interleaved L,R,L,R... int16 samples
 * @param count    number of int16 values (frames * 2 for stereo)
 */
esp_err_t pcm5101_write(const int16_t *samples, size_t count, uint32_t timeout_ms);

/** @brief Play a simple sine tone of the given frequency/duration. */
esp_err_t pcm5101_play_tone(uint32_t freq_hz, uint32_t duration_ms);

/** @brief Whether an async playback (via the audio player) is in progress. */
bool pcm5101_is_playing(void);

/** @brief Stop the current async playback. */
esp_err_t pcm5101_stop(void);

/** @brief Start async playback of an MP3/WAV file (returns immediately). */
esp_err_t pcm5101_play_file(const char *path);
