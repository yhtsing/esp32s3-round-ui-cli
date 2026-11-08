/*
 * cmd_ui.c - LVGL 界面：启动任务 + "ui" 命令
 * ============================================================================
 * 分为两部分：
 *   1. lvgl_start_task：开机任务，初始化 LCD+LVGL 并进入应用主界面后退出。
 *   2. cmd_ui："ui init|boot|demo" 命令，手动初始化/切界面/跑 demo。
 * 主界面本身在 services/ui_app.c（时间+IMU / 音乐 / 图库 三页）。
 *
 * 注意：LVGL 不是线程安全的，外部调用 LVGL 前必须加锁（lvgl_port_lock），
 * 这部分封装在 services/lvgl_port.c 里，本文件只调用其公开接口。
 * ============================================================================
 */

#include <stdio.h>
#include <string.h>

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "commands.h"
#include "lvgl_port.h"
#include "ui_app.h"

static const char *TAG = "ui";   /* 日志标签 */

/* 开机任务：初始化 LCD + LVGL、构建应用主界面，然后退出
 * （LVGL 的刷新在 lvgl_port 自己的后台任务里持续运行）。 */
void lvgl_start_task(void *arg)
{
    if (lvgl_port_init() != ESP_OK) {
        ESP_LOGE(TAG, "startup init failed");
        vTaskDelete(NULL);
        return;
    }
    /* 开机直接进入应用主界面（时间+IMU / 音乐 / 图库 三页） */
    ui_app_show();
    ESP_LOGI(TAG, "LCD + LVGL initialized at startup");
    vTaskDelete(NULL);
}

/* ui <init|boot|demo> */
static int cmd_ui(int argc, char **argv)
{
    if (argc < 2) {
        printf("Usage: ui <cmd>\r\n");
        printf("  ui init   initialize LVGL + display + touch\r\n");
        printf("  ui boot   show the app home UI (clock-imu / music / photos)\r\n");
        printf("  ui demo   run the LVGL widgets demo\r\n");
        return 1;
    }

    const char *sub = argv[1];

    if (strcmp(sub, "init") == 0) {
        if (lvgl_port_init() != ESP_OK) {
            printf("ui: init failed\r\n");
            return 1;
        }
        printf("ui: LVGL init ok\r\n");
        return 0;
    }

    if (strcmp(sub, "boot") == 0) {
        if (lvgl_port_init() != ESP_OK) {
            printf("ui: init failed\r\n");
            return 1;
        }
        ui_app_show();
        printf("ui: home UI shown\r\n");
        return 0;
    }

    if (strcmp(sub, "demo") == 0) {
        if (lvgl_port_init() != ESP_OK) {
            printf("ui: init failed\r\n");
            return 1;
        }
        lvgl_port_show_demo();
        printf("ui: widgets demo started\r\n");
        return 0;
    }

    printf("Unknown ui subcommand '%s' (use init|boot|demo)\r\n", sub);
    return 1;
}

static const cli_cmd_desc_t lvgl_port_commands[] = {
    { "ui", "LVGL: init | boot | demo", cmd_ui, NULL, 0 },
};

void lvgl_port_register_commands(void)
{
    cli_register_commands(lvgl_port_commands,
                          sizeof(lvgl_port_commands) / sizeof(lvgl_port_commands[0]));
}
