#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

/**
 * @brief BLE (NimBLE) GATT server for the ESP32-S3 CLI.
 *
 * Provides:
 *   - Device advertising (connectable, name "ESP32-S3-CLI")
 *   - Current Time Service (0x1805 / characteristic 0x2A2B), read + write:
 *       reads/sets the onboard PCF85063 RTC (supports standard 7..10-byte
 *       Bluetooth CTS binary format and UTF-8 "YYYY-MM-DD HH:MM:SS" text)
 *   - Heart Rate service (0x180D / characteristic 0x2A37), read + notify
 *   - Custom service (128-bit UUID) with:
 *       * a read characteristic returning custom data
 *       * a write characteristic to accept commands/data from the phone
 *
 * Started automatically at boot; can also be controlled at runtime via the
 * "ble on" / "ble off" CLI commands ("ble status" reports the current state).
 */

/** Advertised device name. */
#define BLE_DEVICE_NAME   "ESP32-S3-CLI"

/**
 * @brief Start the BLE stack, register services and begin advertising.
 *        Initializes NVS if needed. Safe to call when already running.
 */
esp_err_t ble_start(void);

/** @brief Stop advertising and de-initialize the BLE stack. */
esp_err_t ble_stop(void);

/** @brief Whether the BLE stack is currently running. */
bool ble_is_running(void);

/** @brief Set the value reported by the heart-rate characteristic (bpm). */
void ble_set_heart_rate(uint8_t bpm);

/** @brief Set the value reported by the custom read characteristic. */
void ble_set_custom_value(uint32_t value);

/** @brief Latest value written by the phone to the custom write characteristic. */
uint32_t ble_get_custom_write(void);

/** @brief Current heart-rate value (bpm). */
uint8_t ble_get_heart_rate(void);

/** @brief Current custom read characteristic value. */
uint32_t ble_get_custom_value(void);

/** @brief Copy the local BLE address (6 bytes); false if unavailable. */
bool ble_get_addr(uint8_t addr[6]);
