#pragma once

#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"
#include "sdmmc_cmd.h"
#include "driver/sdmmc_host.h"

/**
 * @brief SD card (SDMMC, 1-bit mode) driver with FAT filesystem.
 *
 * Board wiring:
 *   CLK : GPIO14
 *   CMD : GPIO17
 *   D0  : GPIO16
 *   D1  : not connected
 *   D2  : not connected
 *   D3  : not connected (used as card-detect)
 *   CD  : card-detect is routed to the TCA9554PWR expander input P2
 *
 * Because D1/D2/D3 are not connected, the bus runs in 1-bit mode.
 * The card-detect line is not on an ESP32 GPIO, so it is read through the
 * TCA9554 expander (see SD_CD_TCA_PIN / SD_CD_ACTIVE_LOW).
 */

#define SD_CLK_GPIO          14
#define SD_CMD_GPIO          17
#define SD_D0_GPIO           16

/** TCA9554 expander pin (1..8) connected to the SD card-detect line. */
#define SD_CD_TCA_PIN        3
/** Card-detect polarity: true if a low level means "card inserted". */
#define SD_CD_ACTIVE_LOW     false

/** Card-detect poll period in ms. */
#define SD_CD_POLL_MS        50
/** Debounce time in ms: CD must stay stable this long before acting. */
#define SD_CD_DEBOUNCE_MS    500

/** Filesystem mount point. */
#define SD_MOUNT_POINT       "/sdcard"

/** @brief Initialize SDMMC and mount the FAT filesystem. */
esp_err_t sd_init(void);

/** @brief Unmount the filesystem and release SDMMC resources. */
esp_err_t sd_deinit(void);

/** @brief Whether a card is currently detected (via TCA9554 CD line). */
bool sd_card_present(void);

/** @brief Whether the filesystem is currently mounted. */
bool sd_is_mounted(void);

/**
 * @brief Mounted card capacity in megabytes (0 if not mounted).
 */
uint32_t sd_card_size_mb(void);

/** @brief Raw card handle (NULL if not mounted); for sdmmc_card_print_info(). */
sdmmc_card_t *sd_get_card(void);

/**
 * @brief 填充本板的 SDMMC 主机配置（1 位总线、默认频率）。
 *        usb_msc 模块复用它，保证与 FATFS 挂载时的总线参数一致。
 */
void sd_fill_host_config(sdmmc_host_t *host);

/**
 * @brief 填充本板的 SDMMC 槽配置（CLK/CMD/D0，1 位，内部上拉）。
 */
void sd_fill_slot_config(sdmmc_slot_config_t *slot);


