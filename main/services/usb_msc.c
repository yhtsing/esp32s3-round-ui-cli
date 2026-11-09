/*
 * usb_msc.c - USB 大容量存储（U 盘）模式：把 SD 卡经 USB 暴露给 PC
 * ============================================================================
 * 本板只有一个 USB 口，内部 USB PHY 在「USB-Serial-JTAG 控制台」和
 * 「USB-OTG(TinyUSB)」之间二选一，所以只能在屏上通过 UI 切换：
 *
 *   APP 模式  : SD 卡挂 FATFS 到 /sdcard，固件自己用（音乐/图片页）。
 *   DISK 模式 : SD 卡交给 PC 当 U 盘（读写），固件不再访问 /sdcard。
 *
 * 进入 DISK 的步骤：
 *   1. sd_deinit()            卸载 FATFS（同时释放 SDMMC host、free 掉 card）
 *   2. 重新 host.init + init_slot + sdmmc_card_init  以“裸卡”方式初始化
 *   3. tinyusb_msc_new_storage_sdmmc()  创建 MSC 存储（内部自动装 MSC 驱动）
 *   4. tinyusb_driver_install()         安装 TinyUSB 设备（接管 USB PHY）
 *
 * 回到 APP 的步骤：
 *   1. tinyusb_driver_uninstall()       卸载 TinyUSB（归还 USB PHY）
 *   2. tinyusb_msc_delete_storage()     删除 MSC 存储
 *   3. 释放裸卡 + host
 *   4. sd_init()                        重新挂 FATFS
 *
 * 注意：切换后 PC 侧 USB 会重新枚举（串口消失/出现），属正常现象。
 * ============================================================================
 */

#include <stdio.h>
#include <string.h>
#include <stdlib.h>

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

#include "driver/sdmmc_host.h"
#include "sdmmc_cmd.h"

#include "tinyusb.h"
#include "tinyusb_default_config.h"
#include "tinyusb_msc.h"

#include "sd_card.h"
#include "usb_msc.h"

static const char *TAG = "usb_msc";

/* TinyUSB 描述符用默认即可（CONFIG_TINYUSB_MSC_ENABLED=y 已包含 MSC 接口）。 */

static usb_msc_mode_t s_mode = USB_MSC_MODE_APP;

/* 裸卡句柄与存储句柄（DISK 模式期间有效）。 */
static sdmmc_card_t *s_disk_card;
static tinyusb_msc_storage_handle_t s_msc_storage;

/* 切换互斥：防止 UI 连点导致并发切换。 */
static SemaphoreHandle_t s_lock;

static void ensure_lock(void)
{
    if (s_lock == NULL) {
        s_lock = xSemaphoreCreateMutex();
    }
}

usb_msc_mode_t usb_msc_get_mode(void)
{
    return s_mode;
}

/*
 * 以“裸卡”方式初始化 SD 卡（不挂 FATFS），供 TinyUSB MSC 直接读写扇区。
 * 复用 sd_card.c 里的引脚/总线配置，保证与 FATFS 模式一致。
 */
static esp_err_t disk_card_init(sdmmc_card_t **out_card)
{
    sdmmc_host_t host;
    sd_fill_host_config(&host);

    sdmmc_slot_config_t slot;
    sd_fill_slot_config(&slot);

    /* 初始化主机的“基础部分”，再初始化具体 slot。 */
    esp_err_t err = host.init();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "host init failed: %s", esp_err_to_name(err));
        return err;
    }
    err = sdmmc_host_init_slot(host.slot, &slot);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "host init slot failed: %s", esp_err_to_name(err));
        if (host.flags & SDMMC_HOST_FLAG_DEINIT_ARG) {
            host.deinit_p(host.slot);
        } else {
            host.deinit();
        }
        return err;
    }

    sdmmc_card_t *card = calloc(1, sizeof(sdmmc_card_t));
    if (card == NULL) {
        ESP_LOGE(TAG, "no mem for card");
        if (host.flags & SDMMC_HOST_FLAG_DEINIT_ARG) {
            host.deinit_p(host.slot);
        } else {
            host.deinit();
        }
        return ESP_ERR_NO_MEM;
    }

    err = sdmmc_card_init(&host, card);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "card init failed: %s", esp_err_to_name(err));
        free(card);
        if (host.flags & SDMMC_HOST_FLAG_DEINIT_ARG) {
            host.deinit_p(host.slot);
        } else {
            host.deinit();
        }
        return err;
    }

    sdmmc_card_print_info(stdout, card);
    *out_card = card;
    return ESP_OK;
}

/* 释放裸卡 + 卸载 SDMMC host。 */
static void disk_card_release(void)
{
    if (s_disk_card != NULL) {
        sdmmc_host_t host = s_disk_card->host;
        if (host.flags & SDMMC_HOST_FLAG_DEINIT_ARG) {
            host.deinit_p(host.slot);
        } else {
            host.deinit();
        }
        free(s_disk_card);
        s_disk_card = NULL;
    }
}

esp_err_t usb_msc_enter_disk(void)
{
    ensure_lock();
    if (s_lock == NULL) {
        return ESP_ERR_NO_MEM;
    }
    xSemaphoreTake(s_lock, portMAX_DELAY);

    esp_err_t ret = ESP_OK;

    if (s_mode == USB_MSC_MODE_DISK) {
        ret = ESP_OK;   /* 已是 U 盘模式 */
        goto done;
    }

    if (!sd_card_present()) {
        ESP_LOGW(TAG, "no SD card inserted");
        ret = ESP_ERR_NOT_FOUND;
        goto done;
    }

    /* 1) 卸载 FATFS，让出 SD 卡 */
    sd_deinit();

    /* 2) 裸卡重新初始化 */
    ret = disk_card_init(&s_disk_card);
    if (ret != ESP_OK) {
        /* 失败则尽量恢复到 APP 模式 */
        sd_init();
        goto done;
    }

    /* 3) 创建 MSC 存储（读写；内部自动装 MSC 驱动） */
    tinyusb_msc_storage_config_t storage_cfg = {
        .mount_point = TINYUSB_MSC_STORAGE_MOUNT_USB,
        .fat_fs = {
            .base_path = NULL,
            .config = {
                .format_if_mount_failed = false,
                .max_files = 5,
                .allocation_unit_size = 16 * 1024,
            },
            .do_not_format = true,
        },
        .medium.card = s_disk_card,
    };

    ret = tinyusb_msc_new_storage_sdmmc(&storage_cfg, &s_msc_storage);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "create MSC storage failed: %s", esp_err_to_name(ret));
        tinyusb_msc_delete_storage(s_msc_storage);
        disk_card_release();
        sd_init();
        goto done;
    }

    /* 4) 安装 TinyUSB 设备（接管 USB PHY）。用默认描述符（含 MSC 接口）。 */
    tinyusb_config_t tusb_cfg = TINYUSB_DEFAULT_CONFIG();
    ret = tinyusb_driver_install(&tusb_cfg);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "tinyusb install failed: %s", esp_err_to_name(ret));
        tinyusb_msc_delete_storage(s_msc_storage);
        s_msc_storage = NULL;
        disk_card_release();
        sd_init();
        goto done;
    }

    s_mode = USB_MSC_MODE_DISK;
    ESP_LOGI(TAG, "entered USB disk mode");

done:
    xSemaphoreGive(s_lock);
    return ret;
}

esp_err_t usb_msc_back_to_app(void)
{
    ensure_lock();
    if (s_lock == NULL) {
        return ESP_ERR_NO_MEM;
    }
    xSemaphoreTake(s_lock, portMAX_DELAY);

    esp_err_t ret = ESP_OK;

    if (s_mode == USB_MSC_MODE_APP) {
        ret = ESP_OK;
        goto done;
    }

    /* 1) 卸载 TinyUSB（归还 USB PHY） */
    esp_err_t e = tinyusb_driver_uninstall();
    if (e != ESP_OK) {
        ESP_LOGW(TAG, "tinyusb uninstall: %s", esp_err_to_name(e));
    }

    /* 2) 删除 MSC 存储 */
    if (s_msc_storage != NULL) {
        e = tinyusb_msc_delete_storage(s_msc_storage);
        if (e != ESP_OK) {
            ESP_LOGW(TAG, "delete storage: %s", esp_err_to_name(e));
        }
        s_msc_storage = NULL;
    }

    /* 3) 释放裸卡与 host */
    disk_card_release();

    /* 4) 重新挂 FATFS 给固件用 */
    ret = sd_init();
    if (ret == ESP_ERR_NOT_FOUND) {
        /* 卡被拔了也算回到 APP 模式，UI 会显示 No SD card */
        ESP_LOGW(TAG, "back to APP but no card");
        ret = ESP_OK;
    }

    s_mode = USB_MSC_MODE_APP;
    ESP_LOGI(TAG, "back to APP mode");

done:
    xSemaphoreGive(s_lock);
    return ret;
}
