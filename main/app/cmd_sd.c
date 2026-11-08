/*
 * cmd_sd.c - SD 卡：热插拔任务 + "sd" 命令
 * ============================================================================
 * 分为两部分：
 *   1. sd_task：后台任务，通过 IO 扩展器读取“卡检测(CD)”引脚，做防抖后
 *      自动挂载（插卡）/卸载（拔卡）。
 *   2. cmd_sd："sd ..." 命令，手动挂载/卸载、列目录、读写删文件。
 *
 * 说明：
 *   - 卡检测线接在 TCA9554 扩展器 P2，不是 ESP32 GPIO。
 *   - FAT 文件系统挂到 SD_MOUNT_POINT（默认 "/sdcard"）。
 *   - 真正的 SDMMC/FATFS 操作在 drivers/sd_card.c。
 * ============================================================================
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <unistd.h>
#include <dirent.h>
#include <errno.h>

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "commands.h"
#include "sd_card.h"
#include "tca9554.h"

static const char *TAG = "sd";

/* ------------------------------------------------------------------ */
/* sd <init|deinit|info|ls|cat|write|rm> command                       */
/* ------------------------------------------------------------------ */
static int sd_do_ls(const char *path)
{
    DIR *dir = opendir(path);
    if (dir == NULL) {
        printf("sd: cannot open dir %s (errno=%d)\r\n", path, errno);
        return 1;
    }
    struct dirent *e;
    int n = 0;
    printf("Listing %s:\r\n", path);
    while ((e = readdir(dir)) != NULL) {
        if (strcmp(e->d_name, ".") == 0 || strcmp(e->d_name, "..") == 0) {
            continue;
        }
        printf("  %s\r\n", e->d_name);
        n++;
    }
    closedir(dir);
    printf("%d item(s)\r\n", n);
    return 0;
}

static int sd_do_cat(const char *path)
{
    FILE *f = fopen(path, "r");
    if (f == NULL) {
        printf("sd: cannot open %s (errno=%d)\r\n", path, errno);
        return 1;
    }
    char line[128];
    while (fgets(line, sizeof(line), f) != NULL) {
        printf("%s", line);
    }
    fclose(f);
    printf("\r\n");
    return 0;
}

static int sd_do_write(const char *path, const char *text)
{
    FILE *f = fopen(path, "w");
    if (f == NULL) {
        printf("sd: cannot open %s for writing (errno=%d)\r\n", path, errno);
        return 1;
    }
    fprintf(f, "%s\n", text);
    fclose(f);
    printf("sd: wrote '%s' to %s\r\n", text, path);
    return 0;
}

static int sd_do_rm(const char *path)
{
    if (unlink(path) != 0) {
        printf("sd: cannot remove %s (errno=%d)\r\n", path, errno);
        return 1;
    }
    printf("sd: removed %s\r\n", path);
    return 0;
}

static int cmd_sd(int argc, char **argv)
{
    if (argc < 2) {
        printf("Usage: sd <cmd>\r\n");
        printf("  sd init             mount the SD card\r\n");
        printf("  sd deinit           unmount the SD card\r\n");
        printf("  sd info             show presence / mount / size\r\n");
        printf("  sd ls [dir]         list files (default %s)\r\n", SD_MOUNT_POINT);
        printf("  sd cat <file>       print a file\r\n");
        printf("  sd write <file> <text>  write a line to a file\r\n");
        printf("  sd rm <file>        delete a file\r\n");
        return 1;
    }

    const char *sub = argv[1];

    if (strcmp(sub, "init") == 0) {
        esp_err_t err = sd_init();
        if (err == ESP_ERR_NOT_FOUND) {
            printf("sd: no card inserted (CD via TCA P%d)\r\n", SD_CD_TCA_PIN);
            return 1;
        }
        if (err != ESP_OK) {
            printf("sd: init failed: %s\r\n", esp_err_to_name(err));
            return 1;
        }
        printf("sd: mounted, size=%lu MB\r\n", (unsigned long)sd_card_size_mb());
        if (sd_get_card() != NULL) {
            sdmmc_card_print_info(stdout, sd_get_card());
        }
        return 0;
    }

    if (strcmp(sub, "deinit") == 0) {
        sd_deinit();
        printf("sd: deinit ok\r\n");
        return 0;
    }

    if (strcmp(sub, "info") == 0) {
        printf("sd: present=%d mounted=%d size=%lu MB\r\n",
               sd_card_present(), sd_is_mounted(),
               (unsigned long)sd_card_size_mb());
        return 0;
    }

    /* The remaining commands require the filesystem to be mounted. */
    if (strcmp(sub, "ls") == 0 || strcmp(sub, "cat") == 0 ||
        strcmp(sub, "write") == 0 || strcmp(sub, "rm") == 0) {
        if (!sd_is_mounted()) {
            if (sd_init() != ESP_OK) {
                printf("sd: not mounted (run 'sd init')\r\n");
                return 1;
            }
        }
    }

    if (strcmp(sub, "ls") == 0) {
        return sd_do_ls(argc >= 3 ? argv[2] : SD_MOUNT_POINT);
    }

    if (strcmp(sub, "cat") == 0) {
        if (argc < 3) {
            printf("Usage: sd cat <file>\r\n");
            return 1;
        }
        return sd_do_cat(argv[2]);
    }

    if (strcmp(sub, "write") == 0) {
        if (argc < 4) {
            printf("Usage: sd write <file> <text>\r\n");
            return 1;
        }
        return sd_do_write(argv[2], argv[3]);
    }

    if (strcmp(sub, "rm") == 0) {
        if (argc < 3) {
            printf("Usage: sd rm <file>\r\n");
            return 1;
        }
        return sd_do_rm(argv[2]);
    }

    printf("Unknown sd subcommand '%s' (use init|deinit|info|ls|cat|write|rm)\r\n", sub);
    return 1;
}

static const cli_cmd_desc_t sd_commands[] = {
    { "sd", "SD card: init|deinit|info|ls|cat|write|rm", cmd_sd, NULL, 0 },
};

void sd_register_commands(void)
{
    cli_register_commands(sd_commands,
                          sizeof(sd_commands) / sizeof(sd_commands[0]));
}

/* ------------------------------------------------------------------ */
/* Hot-plug task                                                       */
/* ------------------------------------------------------------------ */
void sd_task(void *arg)
{
    /* CD line lives on the TCA9554 expander: configure as input. */
    tca9554_set_mode(SD_CD_TCA_PIN, true);

    bool stable = sd_card_present();   /* debounced state */
    bool last_raw = stable;            /* last raw sample */
    uint32_t stable_ms = 0;            /* how long last_raw has been constant */

    /* 开机时卡就已经插好的情况：直接尝试挂载一次。
     * 不能依赖下面的状态迁移分支 —— stable 初始即为 true，
     * 条件 "raw != stable" 永远不成立，插卡挂载分支不会被触发，
     * 卡会一直处于未挂载状态（直到手动 sd init 或重新插拔）。 */
    if (stable) {
        ESP_LOGI(TAG, "card present at boot, mounting...");
        if (sd_init() == ESP_OK) {
            ESP_LOGI(TAG, "mounted, size=%lu MB",
                     (unsigned long)sd_card_size_mb());
        } else {
            ESP_LOGW(TAG, "boot mount failed, insert/remove or run 'sd init' to retry");
        }
    }

    while (1) {
        bool raw = sd_card_present();

        if (raw != last_raw) {
            last_raw = raw;
            stable_ms = 0;
        } else {
            stable_ms += SD_CD_POLL_MS;
        }

        if (stable_ms >= SD_CD_DEBOUNCE_MS && raw != stable) {
            stable = raw;
            if (stable) {
                ESP_LOGI(TAG, "card inserted, mounting...");
                if (sd_init() == ESP_OK) {
                    ESP_LOGI(TAG, "mounted, size=%lu MB",
                             (unsigned long)sd_card_size_mb());
                }
            } else {
                ESP_LOGI(TAG, "card removed, unmounting...");
                sd_deinit();
            }
        }

        vTaskDelay(pdMS_TO_TICKS(SD_CD_POLL_MS));
    }
}
