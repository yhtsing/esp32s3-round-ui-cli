#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

#include "esp_log.h"
#include "driver/i2s_std.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "commands.h"
#include "dmic.h"

static const char *TAG = "dmic";

static i2s_chan_handle_t s_rx;

esp_err_t dmic_init(void)
{
    if (s_rx != NULL) {
        return ESP_OK;
    }

    i2s_chan_config_t chan_cfg = I2S_CHANNEL_DEFAULT_CONFIG(DMIC_I2S_PORT, I2S_ROLE_MASTER);
    esp_err_t err = i2s_new_channel(&chan_cfg, NULL, &s_rx);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "i2s_new_channel failed: %s", esp_err_to_name(err));
        s_rx = NULL;
        return err;
    }

    i2s_std_config_t std_cfg = {
        .clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(DMIC_SAMPLE_RATE),
        .slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_32BIT, I2S_SLOT_MODE_MONO),
        .gpio_cfg = {
            .mclk = I2S_GPIO_UNUSED,
            .bclk = DMIC_SCK_GPIO,
            .ws = DMIC_WS_GPIO,
            .dout = I2S_GPIO_UNUSED,
            .din = DMIC_SD_GPIO,
            .invert_flags = {
                .mclk_inv = false,
                .bclk_inv = false,
                .ws_inv = false,
            },
        },
    };
    /* L/R is tied high -> the mic outputs on the RIGHT channel. */
    std_cfg.slot_cfg.slot_mask = I2S_STD_SLOT_RIGHT;

    err = i2s_channel_init_std_mode(s_rx, &std_cfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "init_std_mode failed: %s", esp_err_to_name(err));
        i2s_del_channel(s_rx);
        s_rx = NULL;
        return err;
    }

    err = i2s_channel_enable(s_rx);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "channel_enable failed: %s", esp_err_to_name(err));
        i2s_del_channel(s_rx);
        s_rx = NULL;
        return err;
    }

    ESP_LOGI(TAG, "I2S mic ready: WS=%d SCK=%d SD=%d, %d Hz (right ch)",
             DMIC_WS_GPIO, DMIC_SCK_GPIO, DMIC_SD_GPIO, DMIC_SAMPLE_RATE);
    return ESP_OK;
}

esp_err_t dmic_deinit(void)
{
    if (s_rx == NULL) {
        return ESP_OK;
    }
    i2s_channel_disable(s_rx);
    i2s_del_channel(s_rx);
    s_rx = NULL;
    return ESP_OK;
}

esp_err_t dmic_read(int16_t *buf, size_t samples, size_t *bytes_read, uint32_t timeout_ms)
{
    if (s_rx == NULL || buf == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    /* I2S delivers 32-bit samples; read into a temp buffer and shift to 16-bit. */
    size_t want = samples * sizeof(int32_t);
    int32_t *tmp = (int32_t *)malloc(want);
    if (tmp == NULL) {
        return ESP_ERR_NO_MEM;
    }

    size_t br = 0;
    esp_err_t err = i2s_channel_read(s_rx, tmp, want, &br, timeout_ms);
    if (err == ESP_OK) {
        size_t got = br / sizeof(int32_t);
        for (size_t i = 0; i < got && i < samples; i++) {
            /* 32-bit data has significant bits high; >>14 gives a usable 16-bit PCM. */
            buf[i] = (int16_t)(tmp[i] >> 14);
        }
        if (bytes_read != NULL) {
            *bytes_read = got * sizeof(int16_t);
        }
    }
    free(tmp);
    return err;
}

/* ------------------------------------------------------------------ */
/* mic <init|deinit|read|level> test command                           */
/* ------------------------------------------------------------------ */
static int cmd_mic(int argc, char **argv)
{
    if (argc < 2) {
        printf("Usage: mic <cmd>\r\n");
        printf("  mic init     initialize the I2S microphone\r\n");
        printf("  mic deinit   release the I2S microphone\r\n");
        printf("  mic level    read ~1s and print peak/RMS level\r\n");
        printf("  mic read     read 256 samples and print a few values\r\n");
        return 1;
    }

    const char *sub = argv[1];

    if (strcmp(sub, "init") == 0) {
        if (dmic_init() != ESP_OK) {
            printf("mic: init failed\r\n");
            return 1;
        }
        printf("mic: init ok\r\n");
        return 0;
    }

    if (strcmp(sub, "deinit") == 0) {
        dmic_deinit();
        printf("mic: deinit ok\r\n");
        return 0;
    }

    if (strcmp(sub, "read") == 0) {
        if (dmic_init() != ESP_OK) {
            printf("mic: init failed\r\n");
            return 1;
        }
        int16_t buf[256];
        esp_err_t err = dmic_read(buf, 256, NULL, 1000);
        dmic_deinit();  /* stop the I2S clocks right after use */
        if (err != ESP_OK) {
            printf("mic: read failed\r\n");
            return 1;
        }
        for (int i = 0; i < 8; i++) {
            printf("  s[%d]=%d\r\n", i, buf[i]);
        }
        return 0;
    }

    if (strcmp(sub, "level") == 0) {
        if (dmic_init() != ESP_OK) {
            printf("mic: init failed\r\n");
            return 1;
        }
        int16_t buf[256];
        int peak = 0;
        double sum_sq = 0;
        long total = 0;
        int reads = (DMIC_SAMPLE_RATE / 256);  /* ~1 second */
        esp_err_t err = ESP_OK;
        for (int r = 0; r < reads; r++) {
            if (dmic_read(buf, 256, NULL, 1000) != ESP_OK) {
                err = ESP_FAIL;
                break;
            }
            for (int i = 0; i < 256; i++) {
                int v = buf[i];
                int a = v < 0 ? -v : v;
                if (a > peak) {
                    peak = a;
                }
                sum_sq += (double)v * v;
            }
            total += 256;
        }
        dmic_deinit();  /* stop the I2S clocks right after use */
        if (err != ESP_OK) {
            printf("mic: read failed\r\n");
            return 1;
        }
        double rms = total ? sqrt(sum_sq / total) : 0;
        printf("mic: peak=%d rms=%.1f (over %ld samples)\r\n", peak, rms, total);
        return 0;
    }

    printf("Unknown mic subcommand '%s' (use init|deinit|read|level)\r\n", sub);
    return 1;
}

static const cli_cmd_desc_t dmic_commands[] = {
    { "mic", "I2S digital mic: init|deinit|read|level", cmd_mic, NULL, 0 },
};

void dmic_register_commands(void)
{
    cli_register_commands(dmic_commands,
                          sizeof(dmic_commands) / sizeof(dmic_commands[0]));
}

/* ------------------------------------------------------------------ */
/* Optional background capture task                                    */
/* ------------------------------------------------------------------ */
void dmic_task(void *arg)
{
    if (dmic_init() != ESP_OK) {
        ESP_LOGE(TAG, "DMIC init failed, task exiting");
        vTaskDelete(NULL);
        return;
    }

    ESP_LOGI(TAG, "capture task started");

    int16_t buf[256];
    while (1) {
        size_t br = 0;
        if (dmic_read(buf, 256, &br, 1000) == ESP_OK) {
            int peak = 0;
            for (int i = 0; i < 256; i++) {
                int a = buf[i] < 0 ? -buf[i] : buf[i];
                if (a > peak) {
                    peak = a;
                }
            }
            ESP_LOGD(TAG, "peak=%d", peak);
        }
        vTaskDelay(pdMS_TO_TICKS(100));
    }
}
