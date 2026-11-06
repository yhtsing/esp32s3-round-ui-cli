#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdbool.h>
#include <math.h>

#include "esp_log.h"
#include "driver/i2s_std.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "audio_player.h"

#include "commands.h"
#include "sd_card.h"
#include "pcm5101.h"

static const char *TAG = "pcm5101";

static i2s_chan_handle_t s_tx;
static uint32_t s_rate = PCM5101_SAMPLE_RATE;
static uint8_t s_volume = 80;
static bool s_player_ready;
static volatile bool s_playing;

esp_err_t pcm5101_init(uint32_t sample_rate)
{
    if (s_tx != NULL) {
        if (sample_rate == s_rate) {
            return ESP_OK;
        }
        /* reconfigure clock for a new rate */
        pcm5101_deinit();
    }
    s_rate = sample_rate ? sample_rate : PCM5101_SAMPLE_RATE;

    i2s_chan_config_t chan_cfg = I2S_CHANNEL_DEFAULT_CONFIG(PCM5101_I2S_PORT, I2S_ROLE_MASTER);
    chan_cfg.auto_clear = true; /* send silence when no data queued */

    esp_err_t err = i2s_new_channel(&chan_cfg, &s_tx, NULL);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "i2s_new_channel failed: %s", esp_err_to_name(err));
        s_tx = NULL;
        return err;
    }

    i2s_std_config_t std_cfg = {
        .clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(s_rate),
        .slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_STEREO),
        .gpio_cfg = {
            .mclk = I2S_GPIO_UNUSED,
            .bclk = PCM5101_BCK_GPIO,
            .ws = PCM5101_WS_GPIO,
            .dout = PCM5101_DIN_GPIO,
            .din = I2S_GPIO_UNUSED,
            .invert_flags = {
                .mclk_inv = false,
                .bclk_inv = false,
                .ws_inv = false,
            },
        },
    };

    err = i2s_channel_init_std_mode(s_tx, &std_cfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "init_std_mode failed: %s", esp_err_to_name(err));
        i2s_del_channel(s_tx);
        s_tx = NULL;
        return err;
    }

    err = i2s_channel_enable(s_tx);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "channel_enable failed: %s", esp_err_to_name(err));
        i2s_del_channel(s_tx);
        s_tx = NULL;
        return err;
    }

    ESP_LOGI(TAG, "I2S DAC ready: LRCK=%d DIN=%d BCK=%d, %lu Hz, stereo 16-bit",
             PCM5101_WS_GPIO, PCM5101_DIN_GPIO, PCM5101_BCK_GPIO, (unsigned long)s_rate);
    return ESP_OK;
}

esp_err_t pcm5101_deinit(void)
{
    if (s_tx == NULL) {
        return ESP_OK;
    }
    i2s_channel_disable(s_tx);
    i2s_del_channel(s_tx);
    s_tx = NULL;
    return ESP_OK;
}

void pcm5101_set_volume(uint8_t volume)
{
    if (volume > 100) {
        volume = 100;
    }
    s_volume = volume;
}

uint8_t pcm5101_get_volume(void)
{
    return s_volume;
}

esp_err_t pcm5101_write(const int16_t *samples, size_t count, uint32_t timeout_ms)
{
    if (s_tx == NULL || samples == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    /* Apply volume into a temp buffer (avoid modifying caller data). */
    size_t bytes = count * sizeof(int16_t);
    int16_t *tmp = (int16_t *)malloc(bytes);
    if (tmp == NULL) {
        return ESP_ERR_NO_MEM;
    }
    float factor = s_volume / 100.0f;
    for (size_t i = 0; i < count; i++) {
        tmp[i] = (int16_t)(samples[i] * factor);
    }

    size_t written = 0;
    esp_err_t err = i2s_channel_write(s_tx, tmp, bytes, &written, timeout_ms);
    free(tmp);
    return err;
}

esp_err_t pcm5101_play_tone(uint32_t freq_hz, uint32_t duration_ms)
{
    if (s_tx == NULL) {
        esp_err_t err = pcm5101_init(PCM5101_SAMPLE_RATE);
        if (err != ESP_OK) {
            return err;
        }
    }

    const size_t frame_chunk = 256;             /* frames per write */
    int16_t *buf = (int16_t *)malloc(frame_chunk * 2 * sizeof(int16_t));
    if (buf == NULL) {
        return ESP_ERR_NO_MEM;
    }

    const double two_pi = 2.0 * M_PI;
    double phase = 0.0;
    double dphase = two_pi * (double)freq_hz / (double)s_rate;
    uint32_t total_frames = (uint32_t)((uint64_t)s_rate * duration_ms / 1000);
    uint32_t done = 0;

    while (done < total_frames) {
        size_t n = total_frames - done;
        if (n > frame_chunk) {
            n = frame_chunk;
        }
        for (size_t i = 0; i < n; i++) {
            int16_t s = (int16_t)(sin(phase) * 16000.0); /* ~half scale */
            buf[i * 2 + 0] = s; /* left */
            buf[i * 2 + 1] = s; /* right */
            phase += dphase;
            if (phase >= two_pi) {
                phase -= two_pi;
            }
        }
        esp_err_t err = pcm5101_write(buf, n * 2, 1000);
        if (err != ESP_OK) {
            free(buf);
            return err;
        }
        done += n;
    }

    free(buf);
    return ESP_OK;
}

/* ------------------------------------------------------------------ */
/* Async playback via chmorgan/esp-audio-player (MP3 + WAV)            */
/* ------------------------------------------------------------------ */
static esp_err_t player_write_cb(void *buf, size_t len, size_t *written, uint32_t timeout_ms)
{
    if (s_tx == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    /* Apply software volume in place-safe way: the player's buffer is ours to
     * consume, so scale directly (16-bit samples). */
    int16_t *p = (int16_t *)buf;
    size_t count = len / sizeof(int16_t);
    float factor = s_volume / 100.0f;
    if (factor != 1.0f) {
        for (size_t i = 0; i < count; i++) {
            p[i] = (int16_t)(p[i] * factor);
        }
    }
    return i2s_channel_write(s_tx, buf, len, written, timeout_ms);
}

static esp_err_t player_clk_cb(uint32_t rate, uint32_t bits, i2s_slot_mode_t ch)
{
    if (s_tx == NULL) {
        esp_err_t err = pcm5101_init(rate);
        if (err != ESP_OK) {
            return err;
        }
        return ESP_OK;
    }
    i2s_std_clk_config_t clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(rate);
    i2s_std_slot_config_t slot_cfg =
        I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG((i2s_data_bit_width_t)bits, ch);
    i2s_channel_disable(s_tx);
    i2s_channel_reconfig_std_clock(s_tx, &clk_cfg);
    i2s_channel_reconfig_std_slot(s_tx, &slot_cfg);
    i2s_channel_enable(s_tx);
    s_rate = rate;
    return ESP_OK;
}

static esp_err_t player_mute_cb(AUDIO_PLAYER_MUTE_SETTING setting)
{
    (void)setting;
    return ESP_OK;
}

static void player_event_cb(audio_player_cb_ctx_t *ctx)
{
    switch (ctx->audio_event) {
    case AUDIO_PLAYER_CALLBACK_EVENT_IDLE:
        ESP_LOGI(TAG, "playback finished");
        s_playing = false;
        break;
    case AUDIO_PLAYER_CALLBACK_EVENT_PLAYING:
        ESP_LOGI(TAG, "playback started");
        s_playing = true;
        break;
    case AUDIO_PLAYER_CALLBACK_EVENT_PAUSE:
        ESP_LOGI(TAG, "playback paused");
        break;
    case AUDIO_PLAYER_CALLBACK_EVENT_UNKNOWN_FILE_TYPE:
        ESP_LOGE(TAG, "unknown file type");
        s_playing = false;
        break;
    default:
        break;
    }
}

static esp_err_t player_ensure_init(void)
{
    if (s_player_ready) {
        return ESP_OK;
    }
    if (s_tx == NULL) {
        esp_err_t err = pcm5101_init(PCM5101_SAMPLE_RATE);
        if (err != ESP_OK) {
            return err;
        }
    }
    audio_player_config_t cfg = {
        .mute_fn = player_mute_cb,
        .write_fn = player_write_cb,
        .clk_set_fn = player_clk_cb,
        .priority = 5,
        .coreID = tskNO_AFFINITY,
    };
    esp_err_t err = audio_player_new(cfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "audio_player_new failed: %s", esp_err_to_name(err));
        return err;
    }
    audio_player_callback_register(player_event_cb, NULL);
    s_player_ready = true;
    return ESP_OK;
}

/* Start async playback of an MP3/WAV file. Returns immediately. */
static esp_err_t player_play_file(const char *path)
{
    esp_err_t err = player_ensure_init();
    if (err != ESP_OK) {
        return err;
    }
    FILE *fp = fopen(path, "rb");
    if (fp == NULL) {
        ESP_LOGE(TAG, "cannot open %s", path);
        return ESP_FAIL;
    }
    err = audio_player_play(fp);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "audio_player_play failed: %s", esp_err_to_name(err));
        fclose(fp);
        return err;
    }
    /* fp is owned/fclosed by the player from here on. */
    s_playing = true;
    return ESP_OK;
}

bool pcm5101_is_playing(void)
{
    return s_playing;
}

esp_err_t pcm5101_stop(void)
{
    if (!s_player_ready) {
        return ESP_OK;
    }
    s_playing = false;
    return audio_player_stop();
}

/* ------------------------------------------------------------------ */
/* WAV playback helper (handwritten, kept for reference; not called)   */
/* ------------------------------------------------------------------ */
static uint16_t rd_le16(const uint8_t *p)
{
    return (uint16_t)(p[0] | (p[1] << 8));
}

static uint32_t rd_le32(const uint8_t *p)
{
    return (uint32_t)(p[0] | (p[1] << 8) | (p[2] << 16) | ((uint32_t)p[3] << 24));
}

/*
 * Play a PCM WAV file from the SD card.
 * Supports 16-bit PCM, mono or stereo (mono is duplicated to both channels).
 */
static esp_err_t play_wav(const char *path)
{
    FILE *f = fopen(path, "rb");
    if (f == NULL) {
        ESP_LOGE(TAG, "cannot open %s", path);
        return ESP_FAIL;
    }

    uint8_t hdr[12];
    if (fread(hdr, 1, 12, f) != 12 ||
        memcmp(hdr, "RIFF", 4) != 0 || memcmp(hdr + 8, "WAVE", 4) != 0) {
        ESP_LOGE(TAG, "not a RIFF/WAVE file");
        fclose(f);
        return ESP_FAIL;
    }

    uint16_t channels = 0, bits = 0;
    uint32_t rate = 0;
    bool have_fmt = false;

    /* Walk chunks until we hit fmt, remember where data starts. */
    uint8_t ck[8];
    long data_off = -1;
    uint32_t data_len = 0;
    while (fread(ck, 1, 8, f) == 8) {
        uint32_t sz = rd_le32(ck + 4);
        if (memcmp(ck, "fmt ", 4) == 0) {
            uint8_t fmt[16];
            if (fread(fmt, 1, 16, f) != 16) {
                break;
            }
            channels = rd_le16(fmt + 2);
            rate = rd_le32(fmt + 4);
            bits = rd_le16(fmt + 14);
            have_fmt = true;
            /* skip any extra fmt bytes */
            if (sz > 16) {
                fseek(f, sz - 16, SEEK_CUR);
            }
        } else if (memcmp(ck, "data", 4) == 0) {
            data_off = ftell(f);
            data_len = sz;
            break;
        } else {
            fseek(f, sz + (sz & 1), SEEK_CUR); /* chunks are word-aligned */
        }
    }

    if (!have_fmt || data_off < 0 || bits != 16 || (channels != 1 && channels != 2)) {
        ESP_LOGE(TAG, "unsupported WAV (ch=%u bits=%u)", channels, bits);
        fclose(f);
        return ESP_FAIL;
    }

    if (pcm5101_init(rate) != ESP_OK) {
        fclose(f);
        return ESP_FAIL;
    }
    fseek(f, data_off, SEEK_SET);

    const size_t frames = 256;
    int16_t *in = (int16_t *)malloc(frames * channels * sizeof(int16_t));
    int16_t *out = (int16_t *)malloc(frames * 2 * sizeof(int16_t));
    if (in == NULL || out == NULL) {
        free(in);
        free(out);
        fclose(f);
        return ESP_ERR_NO_MEM;
    }

    uint32_t remaining = data_len;
    while (remaining >= channels * 2) {
        size_t want = frames * channels * 2;
        if (want > remaining) {
            want = remaining;
        }
        size_t got = fread(in, 1, want, f);
        if (got < channels * 2) {
            break;
        }
        size_t nframes = got / (channels * 2);
        for (size_t i = 0; i < nframes; i++) {
            int16_t l = in[i * channels];
            int16_t r = (channels == 2) ? in[i * channels + 1] : l;
            out[i * 2 + 0] = l;
            out[i * 2 + 1] = r;
        }
        if (pcm5101_write(out, nframes * 2, 2000) != ESP_OK) {
            break;
        }
        remaining -= got;
    }

    free(in);
    free(out);
    fclose(f);
    return ESP_OK;
}

/* ------------------------------------------------------------------ */
/* spk <init|deinit|vol|tone|play> test command                      */
/* ------------------------------------------------------------------ */
static int cmd_spk(int argc, char **argv)
{
    if (argc < 2) {
        printf("Usage: spk <cmd>\r\n");
        printf("  spk init              initialize I2S DAC (44100 Hz)\r\n");
        printf("  spk deinit            release I2S DAC\r\n");
        printf("  spk vol <0-100>       set software volume\r\n");
        printf("  spk tone <hz> [ms]    play a sine tone (default 1000 ms)\r\n");
        printf("  spk play <path>       play MP3/WAV from SD (async)\r\n");
        printf("  spk stop              stop the current playback\r\n");
        printf("  spk status            show playback state\r\n");
        return 1;
    }

    const char *sub = argv[1];

    if (strcmp(sub, "init") == 0) {
        if (pcm5101_init(PCM5101_SAMPLE_RATE) != ESP_OK) {
            printf("spk: init failed\r\n");
            return 1;
        }
        printf("spk: init ok\r\n");
        return 0;
    }

    if (strcmp(sub, "deinit") == 0) {
        pcm5101_deinit();
        printf("spk: deinit ok\r\n");
        return 0;
    }

    if (strcmp(sub, "vol") == 0) {
        if (argc < 3) {
            printf("Usage: spk vol <0-100>\r\n");
            return 1;
        }
        int v = atoi(argv[2]);
        if (v < 0 || v > 100) {
            printf("spk: volume must be 0..100\r\n");
            return 1;
        }
        pcm5101_set_volume((uint8_t)v);
        printf("spk: volume = %d\r\n", pcm5101_get_volume());
        return 0;
    }

    if (strcmp(sub, "tone") == 0) {
        if (argc < 3) {
            printf("Usage: spk tone <hz> [ms]\r\n");
            return 1;
        }
        uint32_t hz = (uint32_t)atoi(argv[2]);
        uint32_t ms = (argc >= 4) ? (uint32_t)atoi(argv[3]) : 1000;
        if (pcm5101_init(PCM5101_SAMPLE_RATE) != ESP_OK) {
            printf("spk: init failed\r\n");
            return 1;
        }
        printf("spk: playing %lu Hz for %lu ms\r\n", (unsigned long)hz, (unsigned long)ms);
        if (pcm5101_play_tone(hz, ms) != ESP_OK) {
            printf("spk: tone failed\r\n");
            return 1;
        }
        printf("spk: done\r\n");
        return 0;
    }

    if (strcmp(sub, "play") == 0) {
        if (argc < 3) {
            printf("Usage: spk play <path>\r\n");
            printf("  e.g. spk play /sdcard/song.mp3\r\n");
            return 1;
        }
        if (!sd_card_present()) {
            printf("spk: no SD card inserted\r\n");
            return 1;
        }
        if (!sd_is_mounted() && sd_init() != ESP_OK) {
            printf("spk: failed to mount SD card\r\n");
            return 1;
        }
        if (player_play_file(argv[2]) != ESP_OK) {
            printf("spk: playback failed\r\n");
            return 1;
        }
        printf("spk: playing %s (use 'spk stop' to stop)\r\n", argv[2]);
        return 0;
    }

    if (strcmp(sub, "stop") == 0) {
        pcm5101_stop();
        printf("spk: stopped\r\n");
        return 0;
    }

    if (strcmp(sub, "status") == 0) {
        printf("spk: %s\r\n", pcm5101_is_playing() ? "playing" : "idle");
        return 0;
    }

    printf("Unknown spk subcommand '%s' (use init|deinit|vol|tone|play|stop|status)\r\n", sub);
    return 1;
}

static const cli_cmd_desc_t pcm5101_commands[] = {
    { "spk", "PCM5101A DAC: init|deinit|vol <0-100>|tone <hz> [ms]|play <path>|stop|status",
      cmd_spk, NULL, 0 },
};

void pcm5101_register_commands(void)
{
    cli_register_commands(pcm5101_commands,
                          sizeof(pcm5101_commands) / sizeof(pcm5101_commands[0]));
}

