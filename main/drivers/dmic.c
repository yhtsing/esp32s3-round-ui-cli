/*
 * dmic.c - I2S 数字麦克风（DMIC）驱动
 * ============================================================================
 * 只负责 I2S 接收通道的初始化/释放/读取：
 *   - dmic_init()   创建并启用 I2S RX（32 位、单声道、右声道）
 *   - dmic_read()   读 32 位样本并右移成可用的 16 位 PCM
 *   - dmic_deinit() 关闭并释放通道
 *
 * 录音成 WAV、回环到喇叭、mic 命令都在 app/cmd_mic.c。
 *
 * 为什么右移 14 位：数字麦克风的 24/32 位数据有效位靠高位，右移可得到
 * 幅度合适的 16 位 PCM。
 * ============================================================================
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

#include "esp_log.h"
#include "driver/i2s_std.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "dmic.h"

static const char *TAG = "dmic";

static i2s_chan_handle_t s_rx;   /* I2S 接收通道句柄 */

/* 初始化 I2S 麦克风（幂等）。 */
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

/* 关闭并释放 I2S 接收通道。 */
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

/*
 * 读取 samples 个 16 位样本。
 * I2S 实际给出 32 位样本，这里内部用临时缓冲接收后右移 14 位转成 16 位。
 * bytes_read 可选，返回实际读到的字节数。
 */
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

