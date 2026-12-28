/*
 * cmd_ble.c - BLE（NimBLE）："ble" 命令
 * ============================================================================
 * 用法：
 *   ble on             启动 BLE（广播 + GATT 服务）
 *   ble off            停止 BLE
 *   ble status         查看运行状态和各特征值
 *   ble addr           查看设备名和本机 BLE 地址
 *   ble hr <bpm>       设置心率特征值
 *   ble set <value>    设置自定义“读”特征值
 *   ble get            查看手机最后写入自定义“写”特征的值
 *
 * 分层说明：BLE 协议栈、GATT 服务、广播都在 services/ble.c；
 * 本文件只做命令解析。
 * ============================================================================
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "esp_err.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "commands.h"
#include "ble.h"
#include "pcf85063.h"

static const char *TAG = "ble";

/* 开机任务：启动 BLE 广播与 GATT 服务（含 0x1805/0x2A2B RTC 对时），然后退出。 */
void ble_task(void *arg)
{
    (void)arg;
    if (ble_start() != ESP_OK) {
        ESP_LOGE(TAG, "startup BLE init failed");
    }
    vTaskDelete(NULL);
}

/* ble <on|off|status|addr|hr|set|get> */
static int cmd_ble(int argc, char **argv)
{
    if (argc < 2) {
        printf("Usage: ble <cmd>\r\n");
        printf("  ble on          start BLE (advertising + GATT server)\r\n");
        printf("  ble off         stop BLE\r\n");
        printf("  ble status      show BLE state\r\n");
        printf("  ble addr        show BLE device name and address\r\n");
        printf("  ble hr <bpm>    set heart-rate value\r\n");
        printf("  ble set <value> set custom read characteristic value\r\n");
        printf("  ble get         show last value written by the phone\r\n");
        return 1;
    }

    const char *sub = argv[1];

    if (strcmp(sub, "addr") == 0) {
        printf("ble: name = \"%s\"\r\n", BLE_DEVICE_NAME);
        uint8_t addr[6];
        if (ble_get_addr(addr)) {
            printf("ble: address = %02X:%02X:%02X:%02X:%02X:%02X\r\n",
                   addr[5], addr[4], addr[3], addr[2], addr[1], addr[0]);
        } else if (!ble_is_running()) {
            printf("ble: address not available (BLE stopped; run 'ble on')\r\n");
        } else {
            printf("ble: address not available (stack not synced yet)\r\n");
        }
        return 0;
    }

    if (strcmp(sub, "on") == 0) {
        esp_err_t err = ble_start();
        if (err != ESP_OK) {
            printf("ble: start failed: %s\r\n", esp_err_to_name(err));
            return 1;
        }
        printf("ble: started, advertising as \"%s\"\r\n", BLE_DEVICE_NAME);
        return 0;
    }

    if (strcmp(sub, "off") == 0) {
        ble_stop();
        printf("ble: stopped\r\n");
        return 0;
    }

    if (strcmp(sub, "status") == 0) {
        printf("ble: %s\r\n", ble_is_running() ? "running" : "stopped");
        printf("  CTS (RTC sync) = svc 0x1805 / chr 0x2A2B (read+write)\r\n");
        printf("  WiFi prov      = svc 7f8a0000-6b2c-4d3e-9f10-2a4b6c8d0e11\r\n");
        printf("                   SSID 7f8a0001.. / PWD 7f8a0002.. / CTRL 7f8a0003.. / STATUS 7f8a0004..\r\n");
        pcf85063_time_t now;
        if (pcf85063_get_time(&now) == ESP_OK) {
            printf("  RTC now        = %04u-%02u-%02u %02u:%02u:%02u (wd=%u)\r\n",
                   now.year, now.month, now.day,
                   now.hour, now.minute, now.second, now.weekday);
        }
        printf("  heart rate = %u bpm\r\n", ble_get_heart_rate());
        printf("  custom read = %lu\r\n", (unsigned long)ble_get_custom_value());
        printf("  custom write(last) = %lu\r\n", (unsigned long)ble_get_custom_write());
        return 0;
    }

    if (strcmp(sub, "hr") == 0) {
        if (argc < 3) {
            printf("Usage: ble hr <bpm>\r\n");
            return 1;
        }
        int v = atoi(argv[2]);
        if (v < 0 || v > 255) {
            printf("ble: bpm must be 0..255\r\n");
            return 1;
        }
        ble_set_heart_rate((uint8_t)v);
        printf("ble: heart rate = %d bpm\r\n", v);
        return 0;
    }

    if (strcmp(sub, "set") == 0) {
        if (argc < 3) {
            printf("Usage: ble set <value>\r\n");
            return 1;
        }
        uint32_t v = (uint32_t)strtoul(argv[2], NULL, 0);
        ble_set_custom_value(v);
        printf("ble: custom read = %lu\r\n", (unsigned long)v);
        return 0;
    }

    if (strcmp(sub, "get") == 0) {
        printf("ble: custom write(last) = %lu\r\n",
               (unsigned long)ble_get_custom_write());
        return 0;
    }

    printf("Unknown ble subcommand '%s' (use on|off|status|addr|hr|set|get)\r\n", sub);
    return 1;
}

static const cli_cmd_desc_t ble_commands[] = {
    { "ble", "BLE: on|off|status|addr|hr <bpm>|set <value>|get", cmd_ble, NULL, 0 },
};

void ble_register_commands(void)
{
    cli_register_commands(ble_commands,
                          sizeof(ble_commands) / sizeof(ble_commands[0]));
}
