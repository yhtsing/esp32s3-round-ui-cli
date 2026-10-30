#include <stdio.h>
#include <string.h>
#include <sys/stat.h>
#include <unistd.h>
#include <dirent.h>
#include <errno.h>

#include "esp_log.h"
#include "esp_vfs_fat.h"
#include "driver/sdmmc_host.h"
#include "sdmmc_cmd.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "commands.h"
#include "tca9554.h"
#include "sd_card.h"

static const char *TAG = "sd";

static sdmmc_card_t *s_card;
static bool s_mounted;

static esp_err_t do_mount(void)
{
    esp_vfs_fat_sdmmc_mount_config_t mount_config = {
        .format_if_mount_failed = false,
        .max_files = 5,
        .allocation_unit_size = 16 * 1024,
    };

    sdmmc_host_t host = SDMMC_HOST_DEFAULT();
    host.max_freq_khz = SDMMC_FREQ_DEFAULT;

    sdmmc_slot_config_t slot = SDMMC_SLOT_CONFIG_DEFAULT();
    slot.width = 1; /* D1/D2/D3 not connected -> 1-bit bus */
    slot.clk = SD_CLK_GPIO;
    slot.cmd = SD_CMD_GPIO;
    slot.d0 = SD_D0_GPIO;
    slot.d1 = GPIO_NUM_NC;
    slot.d2 = GPIO_NUM_NC;
    slot.d3 = GPIO_NUM_NC;
    /* CD is on the expander, not an ESP32 GPIO. */
    slot.gpio_cd = GPIO_NUM_NC;
    slot.gpio_wp = GPIO_NUM_NC;
    slot.flags |= SDMMC_SLOT_FLAG_INTERNAL_PULLUP;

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

bool sd_card_present(void)
{
    bool level = true;
    if (tca9554_get_level(SD_CD_TCA_PIN, &level) != ESP_OK) {
        return false;
    }
    return SD_CD_ACTIVE_LOW ? (level == false) : (level == true);
}

bool sd_is_mounted(void)
{
    return s_mounted;
}

uint32_t sd_card_size_mb(void)
{
    if (!s_mounted || s_card == NULL) {
        return 0;
    }
    return (uint32_t)(((uint64_t)s_card->csd.capacity * s_card->csd.sector_size) /
                      (1024 * 1024));
}

esp_err_t sd_init(void)
{
    if (s_mounted) {
        return ESP_OK;
    }

    /* Configure the CD expander pin as an input. */
    tca9554_set_mode(SD_CD_TCA_PIN, true);

    /* Only mount when a card is actually inserted (CD via TCA9554 P2). */
    if (!sd_card_present()) {
        ESP_LOGW(TAG, "no card inserted (CD via TCA P%d)", SD_CD_TCA_PIN);
        return ESP_ERR_NOT_FOUND;
    }

    return do_mount();
}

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

/* ------------------------------------------------------------------ */
/* sd <init|deinit|info|ls|cat|write|rm> test command                  */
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
        if (s_card != NULL) {
            sdmmc_card_print_info(stdout, s_card);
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
        if (!s_mounted) {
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

    while (1) {
        bool raw = sd_card_present();

        if (raw != last_raw) {
            /* level changed: restart the debounce timer */
            last_raw = raw;
            stable_ms = 0;
        } else {
            stable_ms += SD_CD_POLL_MS;
        }

        /* Once the level has been stable long enough and differs from the
         * committed state, act on it. */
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
