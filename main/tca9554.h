#pragma once

#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"

/**
 * @brief TCA9554PWR 8-bit I2C GPIO expander driver (I2C address 0x20).
 *
 * Registers:
 *   0x00 Input port, 0x01 Output port,
 *   0x02 Polarity inversion, 0x03 Configuration (1 = input, 0 = output).
 */

/** 7-bit I2C address of the TCA9554PWR. */
#define TCA9554_I2C_ADDR      0x20

#define TCA9554_REG_INPUT     0x00
#define TCA9554_REG_OUTPUT    0x01
#define TCA9554_REG_POLARITY  0x02
#define TCA9554_REG_CONFIG    0x03

/* Pins are 1..8 in the CLI, mapping to bits 0..7 of the registers. */

/** @brief Initialize the device: all pins as output, outputs low. */
esp_err_t tca9554_init(void);

/** @brief Read a single register. */
esp_err_t tca9554_read_reg(uint8_t reg, uint8_t *val);

/** @brief Write a single register. */
esp_err_t tca9554_write_reg(uint8_t reg, uint8_t val);

/** @brief Set one pin (1..8) direction: true = input, false = output. */
esp_err_t tca9554_set_mode(uint8_t pin, bool input);

/** @brief Set the whole configuration register (bit=1 input, 0 output). */
esp_err_t tca9554_set_config(uint8_t config);

/** @brief Set one output pin (1..8) level, leaving other pins unchanged. */
esp_err_t tca9554_set_level(uint8_t pin, bool level);

/** @brief Write the whole output register. */
esp_err_t tca9554_write_output(uint8_t value);

/** @brief Read the raw input port register. */
esp_err_t tca9554_read_input(uint8_t *val);

/** @brief Read one pin (1..8) input level. */
esp_err_t tca9554_get_level(uint8_t pin, bool *level);

/** @brief Register the "exio" CLI command (TCA9554 test). */
void tca9554_register_commands(void);
