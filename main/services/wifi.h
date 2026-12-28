#pragma once

#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>
#include "esp_err.h"

/**
 * @brief WiFi (STA) support for the ESP32-S3 CLI.
 *
 * - Single saved SSID/password stored in NVS (later writes overwrite earlier).
 * - On boot, the app-layer WiFi task starts WiFi and auto-connects using the saved
 *   credentials (if any).
 * - Managed at runtime via the "wifi" CLI command.
 */


/**
 * @brief Initialize WiFi (STA) and connect using saved NVS credentials.
 *        Does nothing to the connection if already connected with the same
 *        SSID/password.
 */
esp_err_t wifi_init_and_connect(void);

/**
 * @brief Connect to the given AP and optionally persist the credentials.
 *
 * Smart reconnect: if already connected with the same SSID and password, the
 * live connection is kept and nothing is torn down. Otherwise WiFi is
 * (re)configured and reconnected.
 *
 * @param ssid  AP SSID
 * @param pwd   AP password ("" for open networks)
 * @param save  if true, store ssid/pwd to NVS for the next boot
 */
esp_err_t wifi_connect(const char *ssid, const char *pwd, bool save);

/**
 * @brief Block until the current connection attempt succeeds (got IP), fails
 *        (all retries exhausted), or timeout_ms elapses.
 *
 * Returns immediately with ESP_OK if already connected.
 * @return ESP_OK connected, ESP_FAIL failed, ESP_ERR_TIMEOUT timed out.
 */
esp_err_t wifi_wait_connected(uint32_t timeout_ms);

/** @brief Disconnect from the current AP (keeps WiFi initialized). */
esp_err_t wifi_disconnect(void);

/** @brief Whether the station is currently connected (got an IP). */
bool wifi_is_connected(void);

/** @brief Current IP address string ("" if not connected). */
const char *wifi_get_ip(void);

/** @brief Current connected SSID ("" if not connected). */
const char *wifi_get_ssid(void);

/** @brief Scan and print nearby APs (blocking). */
void wifi_scan(void);

/** @brief Load the SSID saved in NVS; false if none/empty. */
bool wifi_get_saved_ssid(char *ssid, size_t len);

/** @brief Erase saved credentials from NVS. */
esp_err_t wifi_clear_credentials(void);

