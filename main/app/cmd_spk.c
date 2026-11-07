/*
 * cmd_spk.c - PCM5101A 音频 DAC："spk" 命令
 * ============================================================================
 * 用法：
 *   spk init              初始化 I2S DAC（44100 Hz）
 *   spk deinit            释放 I2S DAC
 *   spk vol <0-100>       设置软件音量
 *   spk tone <hz> [ms]    播放正弦波测试音
 *   spk play <path>       播放 SD 卡上的 MP3/WAV（异步）
 *   spk stop              停止播放
 *   spk status            查看播放状态
 *
 * 分层说明：I2S 收发与音频播放器在 drivers/pcm5101.c；
 * 本文件只做命令解析，并在播放前确保 SD 卡已挂载。
 * ============================================================================
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "esp_err.h"

#include "commands.h"
#include "pcm5101.h"
#include "sd_card.h"

/* spk <init|deinit|vol|tone|play|stop|status> */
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
        if (pcm5101_play_file(argv[2]) != ESP_OK) {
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
