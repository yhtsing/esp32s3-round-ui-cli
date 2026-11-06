#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

/**
 * @brief WiFi (STA) support for the ESP32-S3 CLI.
 *
 * - Single saved SSID/password stored in NVS (later writes overwrite earlier).
 * - On boot, wifi_task() starts WiFi and auto-connects using the saved
 *   credentials (if any).
 * - Managed at runtime via the "wifi" CLI command.
 */

/** Stack size (bytes) for the WiFi startup task. */
#define WIFI_TASK_STACK_SIZE   (4 * 1024)
/** Priority for the WiFi startup task. */
#define WIFI_TASK_PRIORITY     2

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

/** @brief Disconnect from the current AP (keeps WiFi initialized). */
esp_err_t wifi_disconnect(void);

/** @brief Whether the station is currently connected (got an IP). */
bool wifi_is_connected(void);

/** @brief Current IP address string ("" if not connected). */
const char *wifi_get_ip(void);

/** @brief FreeRTOS task entry: initialize WiFi + auto-connect at boot. */
void wifi_task(void *arg);

/** @brief Register the "wifi" CLI command. */
void wifi_register_commands(void);
