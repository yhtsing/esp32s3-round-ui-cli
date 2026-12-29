/*
 * cmd_wifi.c - WiFi（STA）：启动任务 + "wifi" 命令
 * ============================================================================
 * 分为两部分：
 *   1. wifi_task：开机任务，初始化 WiFi 并从 NVS 读取保存的账号密码自动连接，
 *      然后常驻运行重连管理循环 wifi_reconnect_loop()（指数退避自动重连）。
 *   2. cmd_wifi："wifi ..." 命令，连接/扫描/查看状态/断开/清除凭据。
 *
 * 分层说明：WiFi 协议栈、事件处理、NVS 存取都在 services/wifi.c；
 * 本文件只做命令解析和开机任务包装。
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
#include "wifi.h"

static const char *TAG = "wifi";   /* 日志标签 */

/* 开机任务：初始化 WiFi 并自动连接，然后常驻运行重连管理循环
 * （连接在后台异步进行；断线后由 wifi_reconnect_loop 按退避间隔重连）。 */
void wifi_task(void *arg)
{
    (void)arg;
    if (wifi_init_and_connect() != ESP_OK) {
        ESP_LOGE(TAG, "WiFi init/connect failed");
        vTaskDelete(NULL);
        return;
    }
    /* 常驻循环：管理退避重试 / 连接超时 / 稳定后清零计数 */
    wifi_reconnect_loop();
    vTaskDelete(NULL);
}

/* wifi <sta|scan|status|off|clear> */
static int cmd_wifi(int argc, char **argv)
{
    if (argc < 2) {
        printf("Usage: wifi <cmd>\r\n");
        printf("  wifi sta <ssid> <pwd>  connect and save for next boot\r\n");
        printf("  wifi scan              scan nearby APs\r\n");
        printf("  wifi status            show state / IP / retry info\r\n");
        printf("  wifi off               disconnect and disable auto reconnect\r\n");
        printf("  wifi clear             erase saved credentials\r\n");
        return 1;
    }

    const char *sub = argv[1];

    if (strcmp(sub, "sta") == 0) {
        if (argc < 4) {
            printf("Usage: wifi sta <ssid> <pwd>\r\n");
            return 1;
        }
        esp_err_t err = wifi_connect(argv[2], argv[3], true);
        if (err != ESP_OK) {
            printf("wifi: connect failed: %s\r\n", esp_err_to_name(err));
            return 1;
        }
        printf("wifi: connecting to \"%s\" (saved)\r\n", argv[2]);
        return 0;
    }

    if (strcmp(sub, "scan") == 0) {
        wifi_scan();
        return 0;
    }

    if (strcmp(sub, "status") == 0) {
        wifi_status_t st;
        if (wifi_get_status(&st)) {
            printf("wifi: %s\r\n", wifi_state_text(st.state));
            if (st.ssid[0] != '\0') {
                printf("  SSID = %s\r\n", st.ssid);
            }
            if (st.state == WIFI_STATE_CONNECTED) {
                printf("  IP   = %s\r\n", st.ip);
            }
            if (st.state == WIFI_STATE_BACKOFF) {
                printf("  retry: attempt %u, next in %u.%03u s\r\n",
                       (unsigned)st.attempts,
                       (unsigned)(st.next_retry_ms / 1000),
                       (unsigned)(st.next_retry_ms % 1000));
            }
            if (st.last_reason != 0) {
                printf("  last disconnect: reason=%d (%s)\r\n",
                       st.last_reason, wifi_reason_text(st.last_reason));
            }
        } else {
            printf("wifi: %s (not initialized)\r\n",
                   wifi_state_text(st.state));
        }
        char ssid[33] = {0};
        if (wifi_get_saved_ssid(ssid, sizeof(ssid))) {
            printf("  saved SSID = %s\r\n", ssid);
        } else {
            printf("  saved SSID = (none)\r\n");
        }
        return 0;
    }

    if (strcmp(sub, "off") == 0) {
        wifi_disconnect();
        printf("wifi: disconnected (auto reconnect off; use 'wifi sta' to reconnect)\r\n");
        return 0;
    }

    if (strcmp(sub, "clear") == 0) {
        if (wifi_clear_credentials() == ESP_OK) {
            printf("wifi: saved credentials cleared\r\n");
        } else {
            printf("wifi: failed to clear credentials\r\n");
        }
        return 0;
    }

    printf("Unknown wifi subcommand '%s' (use sta|scan|status|off|clear)\r\n", sub);
    return 1;
}

static const cli_cmd_desc_t wifi_commands[] = {
    { "wifi", "WiFi: sta <ssid> <pwd>|scan|status|off|clear", cmd_wifi, NULL, 0 },
};

void wifi_register_commands(void)
{
    cli_register_commands(wifi_commands,
                          sizeof(wifi_commands) / sizeof(wifi_commands[0]));
}
