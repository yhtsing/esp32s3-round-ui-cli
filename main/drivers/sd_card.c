/*
 * sd_card.c - SD 卡（SDMMC 1 位模式 + FATFS）
 * ============================================================================
 * 负责：
 *   - 用 SDMMC 主机的 1 位模式挂载 SD 卡到 FAT 文件系统；
 *   - 通过 TCA9554 扩展器读取卡检测(CD)线判断卡是否在位；
 *   - 提供容量查询、挂载/卸载、原始卡句柄。
 *
 * 热插拔任务和 sd 命令在 app/cmd_sd.c。
 *
 * 为什么是 1 位：本板 D1/D2/D3 没接，只有 CLK/CMD/D0 三根线。
 * ============================================================================
 */

#include <string.h>
#include <sys/stat.h>

#include "esp_log.h"
#include "esp_vfs_fat.h"          /* FATFS 挂载/卸载 */
#include "driver/sdmmc_host.h"    /* SDMMC 主机 */
#include "sdmmc_cmd.h"            /* sdmmc_card_t */
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "tca9554.h"
#include "sd_card.h"

static const char *TAG = "sd";

static sdmmc_card_t *s_card;   /* 卡句柄（挂载后有效） */
static bool s_mounted;         /* 文件系统是否已挂载 */

/*
 * 填充本板 SDMMC 主机配置（1 位总线、默认频率）。
 * usb_msc 模块也复用它，保证两处引脚/总线参数完全一致。
 */
void sd_fill_host_config(sdmmc_host_t *host)
{
    *host = (sdmmc_host_t)SDMMC_HOST_DEFAULT();
    host->max_freq_khz = SDMMC_FREQ_DEFAULT;
}

/*
 * 填充本板 SDMMC 槽配置：只用 CLK/CMD/D0 三根线（1 位），
 * D1/D2/D3 未接，CD/WP 不走 ESP32 GPIO（CD 在扩展器上）。
 */
void sd_fill_slot_config(sdmmc_slot_config_t *slot)
{
    *slot = (sdmmc_slot_config_t)SDMMC_SLOT_CONFIG_DEFAULT();
    slot->width = 1; /* D1/D2/D3 not connected -> 1-bit bus */
    slot->clk = SD_CLK_GPIO;
    slot->cmd = SD_CMD_GPIO;
    slot->d0 = SD_D0_GPIO;
    slot->d1 = GPIO_NUM_NC;
    slot->d2 = GPIO_NUM_NC;
    slot->d3 = GPIO_NUM_NC;
    /* CD is on the expander, not an ESP32 GPIO. */
    slot->gpio_cd = GPIO_NUM_NC;
    slot->gpio_wp = GPIO_NUM_NC;
    slot->flags |= SDMMC_SLOT_FLAG_INTERNAL_PULLUP;
}

/* 执行实际的 FATFS 挂载（用上面的共享 host/slot 配置）。 */
static esp_err_t do_mount(void)
{
    esp_vfs_fat_sdmmc_mount_config_t mount_config = {
        .format_if_mount_failed = false,
        .max_files = 5,
        .allocation_unit_size = 16 * 1024,
    };

    sdmmc_host_t host;
    sd_fill_host_config(&host);

    sdmmc_slot_config_t slot;
    sd_fill_slot_config(&slot);

    esp_err_t err = esp_vfs_fat_sdmmc_mount(SD_MOUNT_POINT, &host, &slot,
                                            &mount_config, &s_card);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "mount failed: %s", esp_err_to_name(err));
        s_card = NULL;
        s_mounted = false;
        return err;
    }
    s_mounted = true;
    ESP_LOGI(TAG, "filesystem mounted at %s", SD_MOUNT_POINT);
    return ESP_OK;
}

/* 卡是否在位：通过扩展器读 CD 引脚，并按极性判断。 */
bool sd_card_present(void)
{
    bool level = true;
    if (tca9554_get_level(SD_CD_TCA_PIN, &level) != ESP_OK) {
        return false;
    }
    return SD_CD_ACTIVE_LOW ? (level == false) : (level == true);
}

/* 文件系统是否已挂载。 */
bool sd_is_mounted(void)
{
    return s_mounted;
}

/* 已挂载卡的容量（MB）；未挂载返回 0。 */
uint32_t sd_card_size_mb(void)
{
    if (!s_mounted || s_card == NULL) {
        return 0;
    }
    return (uint32_t)(((uint64_t)s_card->csd.capacity * s_card->csd.sector_size) /
                      (1024 * 1024));
}

/*
 * 初始化并挂载 SD 卡。已挂载则直接返回成功；
 * 未插卡返回 ESP_ERR_NOT_FOUND。
 */
esp_err_t sd_init(void)
{
    if (s_mounted) {
        return ESP_OK;
    }

    /* 把 CD 引脚设为输入。 */
    tca9554_set_mode(SD_CD_TCA_PIN, true);

    /* 只有确实插了卡才挂载（CD 来自 TCA9554 P2）。 */
    if (!sd_card_present()) {
        ESP_LOGW(TAG, "no card inserted (CD via TCA P%d)", SD_CD_TCA_PIN);
        return ESP_ERR_NOT_FOUND;
    }

    return do_mount();
}

/* 卸载文件系统并释放 SDMMC 资源。 */
esp_err_t sd_deinit(void)
{
    if (!s_mounted || s_card == NULL) {
        return ESP_OK;
    }
    esp_err_t err = esp_vfs_fat_sdcard_unmount(SD_MOUNT_POINT, s_card);
    if (err == ESP_OK) {
        s_card = NULL;
        s_mounted = false;
        ESP_LOGI(TAG, "unmounted");
    } else {
        ESP_LOGE(TAG, "unmount failed: %s", esp_err_to_name(err));
    }
    return err;
}


/* 返回原始卡句柄（未挂载时 NULL），供 sdmmc_card_print_info() 使用。 */
sdmmc_card_t *sd_get_card(void)
{
    return s_card;
}
