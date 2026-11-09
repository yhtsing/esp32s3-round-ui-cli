#pragma once

#include <stdbool.h>
#include "esp_err.h"

/**
 * @brief USB 大容量存储（U 盘）模式管理。
 *
 * 把 SD 卡通过 USB 线作为“U 盘”暴露给 PC，PC 上出现盘符即可直接拷入/拷出
 * 音频、图片等文件（读写模式）。
 *
 * 两种模式：
 *   - APP  ：固件独占 SD 卡（FATFS 挂载在 /sdcard），UI 的音乐/图片页可用。
 *   - DISK ：SD 卡交给 PC（USB MSC），固件不能访问 /sdcard；
 *            UI 的音乐/图片页在这期间不可用。
 *
 * 说明（硬件限制）：
 *   - 本板只有一个 USB 口，内部 USB PHY 在“USB-Serial-JTAG 控制台”和
 *     “USB-OTG(TinyUSB)”之间二选一。切到 DISK 后，PC 上原来的串口会消失、
 *     变成 U 盘；切回 APP 后串口恢复。因此只能在屏上通过按钮切换。
 *   - 切换前会先停止音频播放、关闭图片预览、卸载 FATFS，保证 SD 卡不被
 *     两方同时占用。
 */

typedef enum {
    USB_MSC_MODE_APP = 0,   /* SD 卡归固件（FATFS） */
    USB_MSC_MODE_DISK,      /* SD 卡归 PC（USB MSC） */
} usb_msc_mode_t;

/** @brief 当前模式。 */
usb_msc_mode_t usb_msc_get_mode(void);

/**
 * @brief APP -> DISK：进入 U 盘模式。
 *
 * 会依次：停止播放/关预览（由调用方或内部完成）、卸载 FATFS、以裸卡方式
 * 重新初始化 SDMMC、安装 TinyUSB MSC 并把卡以读写方式暴露给 PC。
 *
 * @return ESP_OK 成功；未插卡/初始化失败返回错误码。
 */
esp_err_t usb_msc_enter_disk(void);

/**
 * @brief DISK -> APP：退出 U 盘模式。
 *
 * 卸载 TinyUSB MSC（归还 USB PHY），再重新以 FATFS 挂载 SD 卡。
 *
 * @return ESP_OK 成功。
 */
esp_err_t usb_msc_back_to_app(void);
