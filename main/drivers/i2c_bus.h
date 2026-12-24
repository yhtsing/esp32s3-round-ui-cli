#pragma once

#include <stdint.h>
#include <stddef.h>
#include "esp_err.h"
#include "driver/i2c_master.h"

/* Default I2C master settings for the board. */
#define I2C_BUS_PORT          0
#define I2C_BUS_SDA_GPIO      11
#define I2C_BUS_SCL_GPIO      10
#define I2C_BUS_DEFAULT_SPEED 400000
#define I2C_BUS_TIMEOUT_MS    1000

/**
 * @brief Explicitly initialize the shared I2C master bus (idempotent).
 *
 * Call once from app_main() before creating tasks that use I2C so no task
 * races to acquire the bus on startup.
 */
esp_err_t i2c_bus_init(void);

/**
 * @brief Get the shared I2C master bus, creating it on first use.
 *
 * All I2C devices (CLI commands, the RTC driver, ...) must share this single
 * bus instance because only one master bus can own a given port.
 *
 * @return bus handle, or NULL on failure.
 */
i2c_master_bus_handle_t i2c_bus_get(void);

/* -------------------------------------------------------------------------
 * Generic bus operations on a temporary device handle (for the CLI/test tool).
 * These add a device handle, do one transaction, then remove it.
 * ------------------------------------------------------------------------- */

/** @brief Probe whether a device ACKs at the given 7-bit address. */
esp_err_t i2c_bus_probe(uint16_t addr);

/** @brief Read `len` bytes starting at register `reg` from device `addr`. */
esp_err_t i2c_bus_read(uint16_t addr, uint8_t reg, uint8_t *buf, size_t len);

/** @brief Write one value to register `reg` of device `addr`. */
esp_err_t i2c_bus_write(uint16_t addr, uint8_t reg, uint8_t val);
