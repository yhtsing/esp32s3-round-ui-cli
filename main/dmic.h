#pragma once

#include <stdint.h>
#include <stddef.h>
#include "esp_err.h"

/**
 * @brief Digital MEMS microphone (I2S / Philips standard format) driver.
 *
 * Microphone interface pins:
 *   WS  (word select / LRCK) : GPIO2
 *   SCK (bit clock / BCLK)   : GPIO15
 *   SD  (data, mic -> ESP)   : GPIO39
 *   L/R : tied HIGH  -> the mic drives the RIGHT channel
 */

#define DMIC_WS_GPIO        2
#define DMIC_SCK_GPIO       15
#define DMIC_SD_GPIO        39

#define DMIC_SAMPLE_RATE    16000
#define DMIC_I2S_PORT       I2S_NUM_0

/** Stack size (bytes) for the DMIC capture task. */
#define DMIC_TASK_STACK_SIZE 4096
/** Priority for the DMIC capture task. */
#define DMIC_TASK_PRIORITY   3

/** @brief Initialize the I2S RX channel for the digital microphone. */
esp_err_t dmic_init(void);

/** @brief Release the I2S RX channel. */
esp_err_t dmic_deinit(void);

/**
 * @brief Read PCM samples (16-bit) from the microphone.
 *
 * The mic is wired to the right channel (L/R high); this reads the I2S data,
 * right-aligns it and returns `samples` 16-bit values.
 *
 * @param buf          destination buffer (int16_t)
 * @param samples      number of samples to read
 * @param bytes_read   optional, receives the raw byte count
 * @param timeout_ms   read timeout
 */
esp_err_t dmic_read(int16_t *buf, size_t samples, size_t *bytes_read, uint32_t timeout_ms);

/**
 * @brief FreeRTOS task: reads the mic for a fixed window and reports the
 *        signal level (peak / RMS) on the console log.
 */
void dmic_task(void *arg);

/** @brief Register the "mic" CLI command (DMIC test). */
void dmic_register_commands(void);
