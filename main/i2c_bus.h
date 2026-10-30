#pragma once

#include <stdint.h>
#include "esp_err.h"
#include "driver/i2c_master.h"

/* Default I2C master settings for the board. */
#define I2C_BUS_PORT          0
#define I2C_BUS_SDA_GPIO      11
#define I2C_BUS_SCL_GPIO      10
#define I2C_BUS_DEFAULT_SPEED 400000
#define I2C_BUS_TIMEOUT_MS    1000

/**
 * @brief Get the shared I2C master bus, creating it on first use.
 *
 * All I2C devices (CLI commands, the RTC driver, ...) must share this single
 * bus instance because only one master bus can own a given port.
 *
 * @return bus handle, or NULL on failure.
 */
i2c_master_bus_handle_t i2c_bus_get(void);

/**
 * @brief Register the "i2c" CLI command (scan/read/write).
 *        Call after the console REPL environment has been created.
 */
void i2c_register_commands(void);
