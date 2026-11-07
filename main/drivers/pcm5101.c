/*
 * pcm5101.c - PCM5101A I2S 音频 DAC 驱动
 * ============================================================================
 * 通过 I2S 标准（Philips）格式把 PCM 数据发给 DAC 播放：
 *   - pcm5101_init/deinit   创建/释放 I2S 发送通道
 *   - pcm5101_write         直接写原始立体声样本（带软件音量）
 *   - pcm5101_play_tone     生成并播放正弦波测试音
 *   - pcm5101_play_file     借助 chmorgan/esp-audio-player 异步播放 MP3/WAV
 *   - pcm5101_stop/is_playing 控制/查询异步播放
 *
 * spk 命令在 app/cmd_spk.c。
 * ============================================================================
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdbool.h>
#include <math.h>

#include "esp_log.h"
#include "driver/i2s_std.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "audio_player.h"   /* chmorgan 音频播放器（解码 MP3/WAV） */

#include "pcm5101.h"

static const char *TAG = "pcm5101";

static i2s_chan_handle_t s_tx;                     /* I2S 发送通道句柄 */
static uint32_t s_rate = PCM5101_SAMPLE_RATE;      /* 当前采样率 */
static uint8_t  s_volume = 80;                     /* 软件音量 0..100 */
static bool     s_player_ready;                    /* 播放器是否已初始化 */
static volatile bool s_playing;                    /* 是否正在异步播放 */

/* 初始化 I2S 发送通道（可指定采样率；相同速率重复调用直接返回）。 */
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

/* 关闭并释放 I2S 发送通道。 */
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

/* 设置软件音量（0..100，超过 100 按 100 处理）。 */
void pcm5101_set_volume(uint8_t volume)
{
    if (volume > 100) {
        volume = 100;
    }
    s_volume = volume;
}

/* 读取当前软件音量。 */
uint8_t pcm5101_get_volume(void)
{
    return s_volume;
}

/*
 * 写一段交错立体声 16 位 PCM（L,R,L,R...）。
 * 音量作用在临时缓冲上，避免修改调用者的数据。
 */
esp_err_t pcm5101_write(const int16_t *samples, size_t count, uint32_t timeout_ms)
{
    if (s_tx == NULL || samples == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    /* 先把音量乘到临时缓冲，避免改动调用者数据。 */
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

/* 生成指定频率/时长的正弦波并播放（用于测试喇叭）。 */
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
esp_err_t pcm5101_play_file(const char *path)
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

/* 是否正在异步播放。 */
bool pcm5101_is_playing(void)
{
    return s_playing;
}

/* 停止当前异步播放。 */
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
 * 手写的 WAV 播放示例（保留参考，当前未被调用）。
 * 支持 16 位 PCM、单声道或立体声（单声道会复制到两个声道）。
 */
static esp_err_t __attribute__((unused)) play_wav(const char *path)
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


