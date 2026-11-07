/*
 * cmd_mic.c - 数字麦克风（I2S DMIC）：录音/回环 + "mic" 命令
 * ============================================================================
 * 功能：
 *   - mic init/deinit       初始化或释放 I2S 麦克风
 *   - mic read              读一小段原始采样值
 *   - mic level             读约 1 秒，打印峰值/均方根
 *   - mic rec <path> [秒]   录制成 WAV 文件（存到 SD 卡）
 *   - mic loop [秒]         实时回环：麦克风 -> 喇叭（0=一直运行）
 *
 * 分层说明：
 *   - 纯 I2S 收发在 drivers/dmic.c（dmic_init/read/deinit）。
 *   - WAV 文件封装、回环流程、命令解析都在本文件。
 *
 * WAV 小知识：
 *   WAV 文件 = 44 字节文件头（RIFF/WAVE/fmt/data）+ 原始 PCM 数据。
 *   录音时先写占位头，录完再回填真实长度。
 * ============================================================================
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "commands.h"
#include "dmic.h"
#include "pcm5101.h"
#include "sd_card.h"

static const char *TAG = "mic";   /* 日志标签 */

/* ------------------------------------------------------------------ */
/* WAV recording helpers                                              */
/* ------------------------------------------------------------------ */
static void write_le16(FILE *f, uint16_t v)
{
    fputc(v & 0xFF, f);
    fputc((v >> 8) & 0xFF, f);
}

static void write_le32(FILE *f, uint32_t v)
{
    fputc(v & 0xFF, f);
    fputc((v >> 8) & 0xFF, f);
    fputc((v >> 16) & 0xFF, f);
    fputc((v >> 24) & 0xFF, f);
}

/* Write a 16-bit mono PCM WAV header. */
static void write_wav_header(FILE *f, uint32_t sample_rate, uint32_t data_bytes)
{
    uint32_t byte_rate = sample_rate * 2; /* mono, 16-bit */
    fwrite("RIFF", 1, 4, f);
    write_le32(f, 36 + data_bytes);
    fwrite("WAVE", 1, 4, f);
    fwrite("fmt ", 1, 4, f);
    write_le32(f, 16);           /* PCM chunk size */
    write_le16(f, 1);            /* audio format: PCM */
    write_le16(f, 1);            /* channels: mono */
    write_le32(f, sample_rate);
    write_le32(f, byte_rate);
    write_le16(f, 2);            /* block align */
    write_le16(f, 16);           /* bits per sample */
    fwrite("data", 1, 4, f);
    write_le32(f, data_bytes);
}

/* Record `seconds` of audio to a WAV file, streaming to avoid RAM limits. */
static int mic_record(const char *path, int seconds)
{
    FILE *f = fopen(path, "wb");
    if (f == NULL) {
        printf("mic: cannot open %s for writing\r\n", path);
        return -1;
    }

    /* Placeholder header; fixed up after recording. */
    write_wav_header(f, DMIC_SAMPLE_RATE, 0);

    int16_t buf[256];
    int remaining = seconds * DMIC_SAMPLE_RATE; /* samples left */
    uint32_t written = 0;

    while (remaining > 0) {
        int chunk = remaining < 256 ? remaining : 256;
        if (dmic_read(buf, chunk, NULL, 1000) != ESP_OK) {
            break;
        }
        size_t n = fwrite(buf, sizeof(int16_t), chunk, f);
        written += (uint32_t)(n * sizeof(int16_t));
        remaining -= chunk;
    }

    /* Fix up RIFF/data sizes. */
    fseek(f, 4, SEEK_SET);
    write_le32(f, 36 + written);
    fseek(f, 40, SEEK_SET);
    write_le32(f, written);
    fclose(f);
    return (int)written;
}

/*
 * Real-time loopback: read from the DMIC and write to the PCM5101 speaker.
 * The mic is mono; the sample is duplicated to left+right for the DAC.
 */
static void mic_loop(int seconds)
{
    if (dmic_init() != ESP_OK) {
        printf("mic: init failed\r\n");
        return;
    }
    if (pcm5101_init(DMIC_SAMPLE_RATE) != ESP_OK) {
        printf("mic: dac init failed\r\n");
        dmic_deinit();
        return;
    }

    printf("mic: loopback started (%s)\r\n",
           seconds > 0 ? "timed" : "press reset to stop");

    const size_t frames = 256;
    int16_t *mono = malloc(frames * sizeof(int16_t));
    int16_t *stereo = malloc(frames * 2 * sizeof(int16_t));
    if (mono == NULL || stereo == NULL) {
        free(mono);
        free(stereo);
        pcm5101_deinit();
        dmic_deinit();
        printf("mic: out of memory\r\n");
        return;
    }
    int32_t total_frames = seconds > 0 ? seconds * DMIC_SAMPLE_RATE : -1;

    while (total_frames != 0) {
        size_t n = frames;
        if (total_frames > 0 && (int32_t)n > total_frames) {
            n = total_frames;
        }
        if (dmic_read(mono, n, NULL, 1000) != ESP_OK) {
            break;
        }
        for (size_t i = 0; i < n; i++) {
            stereo[i * 2 + 0] = mono[i];
            stereo[i * 2 + 1] = mono[i];
        }
        if (pcm5101_write(stereo, n * 2, 1000) != ESP_OK) {
            break;
        }
        if (total_frames > 0) {
            total_frames -= (int32_t)n;
        }
    }

    free(mono);
    free(stereo);
    pcm5101_deinit();
    dmic_deinit();
    printf("mic: loopback stopped\r\n");
}

/* ------------------------------------------------------------------ */
/* mic <init|deinit|read|level|rec|loop> command                      */
/* ------------------------------------------------------------------ */
static int cmd_mic(int argc, char **argv)
{
    if (argc < 2) {
        printf("Usage: mic <cmd>\r\n");
        printf("  mic init     initialize the I2S microphone\r\n");
        printf("  mic deinit   release the I2S microphone\r\n");
        printf("  mic level    read ~1s and print peak/RMS level\r\n");
        printf("  mic read     read 256 samples and print a few values\r\n");
        printf("  mic rec <path> [sec]  record a WAV to SD (default 5s)\r\n");
        printf("  mic loop [sec]  real-time loopback: mic -> speaker (0=forever)\r\n");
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
        dmic_deinit();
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
        dmic_deinit();
        if (err != ESP_OK) {
            printf("mic: read failed\r\n");
            return 1;
        }
        double rms = total ? sqrt(sum_sq / total) : 0;
        printf("mic: peak=%d rms=%.1f (over %ld samples)\r\n", peak, rms, total);
        return 0;
    }

    if (strcmp(sub, "rec") == 0) {
        if (argc < 3) {
            printf("Usage: mic rec <path> [seconds]\r\n");
            printf("  e.g. mic rec /sdcard/rec.wav 5\r\n");
            return 1;
        }
        const char *path = argv[2];
        int seconds = (argc >= 4) ? atoi(argv[3]) : 5;
        if (seconds <= 0 || seconds > 600) {
            printf("mic: invalid duration %d (1..600 s)\r\n", seconds);
            return 1;
        }

        if (!sd_card_present()) {
            printf("mic: no SD card inserted (insert a card first)\r\n");
            return 1;
        }
        if (!sd_is_mounted() && sd_init() != ESP_OK) {
            printf("mic: failed to mount SD card\r\n");
            return 1;
        }

        if (dmic_init() != ESP_OK) {
            printf("mic: init failed\r\n");
            return 1;
        }

        printf("mic: recording %d s to %s ...\r\n", seconds, path);
        int bytes = mic_record(path, seconds);
        dmic_deinit();

        if (bytes < 0) {
            printf("mic: recording failed\r\n");
            return 1;
        }
        printf("mic: saved %d bytes (%d s) to %s\r\n",
               bytes, (int)(bytes / (DMIC_SAMPLE_RATE * 2)), path);
        return 0;
    }

    if (strcmp(sub, "loop") == 0) {
        int seconds = (argc >= 3) ? atoi(argv[2]) : 10;
        if (seconds < 0 || seconds > 600) {
            printf("mic: invalid duration %d (0..600 s, 0=forever)\r\n", seconds);
            return 1;
        }
        mic_loop(seconds);
        return 0;
    }

    printf("Unknown mic subcommand '%s' (use init|deinit|read|level|rec|loop)\r\n", sub);
    return 1;
}

static const cli_cmd_desc_t dmic_commands[] = {
    { "mic", "I2S digital mic: init|deinit|read|level|rec <path> [sec]|loop [sec]", cmd_mic, NULL, 0 },
};

void dmic_register_commands(void)
{
    cli_register_commands(dmic_commands,
                          sizeof(dmic_commands) / sizeof(dmic_commands[0]));
}

/* ------------------------------------------------------------------ */
/* Optional background capture task                                   */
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
