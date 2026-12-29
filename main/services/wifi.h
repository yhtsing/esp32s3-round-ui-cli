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
 * - Automatic reconnect (driven by wifi_reconnect_loop(), run by the app-layer
 *   WiFi task):
 *     * Signal/normal disconnects: (re)connect immediately at first; after
 *       each failure retry with exponential backoff 1 s, 2 s, 4 s, ... capped
 *       at 10 minutes, retrying forever.
 *     * Definitive authentication errors (e.g. WIFI_REASON_AUTH_FAIL): retry
 *       with the same backoff, but after 3 failures stop and enter
 *       WIFI_STATE_AUTH_FAILED until new credentials / a manual connect.
 *     * After a connection has been stable for 10 s the backoff counters are
 *       reset.
 *     * wifi_disconnect() enters WIFI_STATE_OFF and cancels auto reconnect
 *       until the next wifi_connect().
 */

/** Connection / reconnect state (see wifi_get_status()). */
typedef enum {
    WIFI_STATE_OFF = 0,     /* manually disconnected, no auto reconnect */
    WIFI_STATE_IDLE,        /* initialized, no credentials / nothing to do */
    WIFI_STATE_CONNECTING,  /* esp_wifi_connect() in progress */
    WIFI_STATE_CONNECTED,   /* got IP */
    WIFI_STATE_BACKOFF,     /* waiting for the next retry (next_retry_ms) */
    WIFI_STATE_AUTH_FAILED, /* 3 definitive auth failures, auto retry paused */
} wifi_state_t;

/** Snapshot of the current WiFi state (for CLI / BLE status / UI). */
typedef struct {
    wifi_state_t state;       /* current state */
    int      last_reason;     /* last disconnect reason code (0 = none) */
    uint8_t  attempts;        /* failed attempts in the current retry round */
    uint32_t next_retry_ms;   /* ms until next retry (BACKOFF only, else 0) */
    char     ssid[33];        /* SSID currently configured / connected */
    char     ip[16];          /* current IP ("" if not connected) */
} wifi_status_t;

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
 * (re)configured and reconnected. This also cancels any pending backoff and
 * resets the retry / auth-failure counters.
 *
 * @param ssid  AP SSID
 * @param pwd   AP password ("" for open networks)
 * @param save  if true, store ssid/pwd to NVS for the next boot
 */
esp_err_t wifi_connect(const char *ssid, const char *pwd, bool save);

/**
 * @brief Block until the current connection attempt succeeds (got IP),
 *        terminally fails (3 auth failures, see wifi_get_status()), or
 *        timeout_ms elapses.
 *
 * Signal/AP-not-found failures keep retrying in the background with backoff,
 * so they normally surface as ESP_ERR_TIMEOUT here while retries continue.
 * Returns immediately with ESP_OK if already connected.
 * @return ESP_OK connected, ESP_FAIL auth failure, ESP_ERR_TIMEOUT timed out.
 */
esp_err_t wifi_wait_connected(uint32_t timeout_ms);

/** @brief Disconnect from the current AP (keeps WiFi initialized). */
esp_err_t wifi_disconnect(void);

/**
 * @brief Reconnect manager loop. Call once (from the boot WiFi task) after
 *        wifi_init_and_connect(); never returns unless WiFi was never
 *        initialized.
 */
void wifi_reconnect_loop(void);

/** @brief Whether the station is currently connected (got IP). */
bool wifi_is_connected(void);

/** @brief Current IP address string ("" if not connected). */
const char *wifi_get_ip(void);

/** @brief Current connected SSID ("" if not connected). */
const char *wifi_get_ssid(void);

/** @brief Scan and print nearby APs (blocking). */
void wifi_scan(void);

/** @brief Load the SSID saved in NVS; false if none/empty. */
bool wifi_get_saved_ssid(char *ssid, size_t len);

/** @brief Erase saved credentials from NVS (also cancels pending backoff retries). */
esp_err_t wifi_clear_credentials(void);

/** @brief Take a snapshot of the reconnect state. Returns false if out is NULL. */
bool wifi_get_status(wifi_status_t *out);

/** @brief Human-readable name of a wifi_state_t value. */
const char *wifi_state_text(wifi_state_t state);

/** @brief Human-readable description of a WIFI_REASON_* disconnect code. */
const char *wifi_reason_text(int reason);
