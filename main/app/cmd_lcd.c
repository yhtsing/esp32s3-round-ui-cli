/*
 * cmd_lcd.c - SPD2010 显示屏/触摸："lcd" 命令
 * ============================================================================
 * 用法：
 *   lcd init              初始化显示屏 + 触摸
 *   lcd fill <color>      整屏填充某个 RGB565 颜色
 *   lcd pattern           画彩条测试图案
 *   lcd te                采样 TE 引脚（诊断撕裂）
 *   lcd bl <0-100>        设置背光亮度
 *   lcd touch             读一次触摸点
 *   lcd touchloop [sec]   持续打印触摸坐标
 *
 * 分层说明：QSPI 写屏、背光 PWM、触摸读取都在 drivers/spd2010.c；
 * 本文件只做命令解析。
 * ============================================================================
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "driver/gpio.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "commands.h"
#include "spd2010.h"

/* lcd <init|fill|pattern|te|bl|touch|touchloop> */
static int cmd_lcd(int argc, char **argv)
{
    if (argc < 2) {
        printf("Usage: lcd <cmd>\r\n");
        printf("  lcd init             initialize display + touch\r\n");
        printf("  lcd fill <0xRRGGBB565-hex>  fill screen with RGB565 color\r\n");
        printf("  lcd pattern          draw a color-bar test pattern\r\n");
        printf("  lcd te               sample the TE pin (diagnose tearing)\r\n");
        printf("  lcd bl <0-100>       set backlight brightness\r\n");
        printf("  lcd touch            read one touch point\r\n");
        printf("  lcd touchloop [sec]  print touches for a while\r\n");
        return 1;
    }

    const char *sub = argv[1];

    if (strcmp(sub, "init") == 0) {
        if (spd2010_init() != ESP_OK) {
            printf("lcd: init failed\r\n");
            return 1;
        }
        printf("lcd: init ok (%dx%d)\r\n", SPD2010_LCD_WIDTH, SPD2010_LCD_HEIGHT);
        return 0;
    }

    if (strcmp(sub, "fill") == 0) {
        if (argc < 3) {
            printf("Usage: lcd fill <0xRRGGBB565>\r\n");
            return 1;
        }
        if (spd2010_init() != ESP_OK) {
            printf("lcd: init failed\r\n");
            return 1;
        }
        uint16_t color = (uint16_t)strtol(argv[2], NULL, 0);
        if (spd2010_fill(color) != ESP_OK) {
            printf("lcd: fill failed\r\n");
            return 1;
        }
        printf("lcd: filled 0x%04X\r\n", color);
        return 0;
    }

    if (strcmp(sub, "pattern") == 0) {
        if (spd2010_init() != ESP_OK) {
            printf("lcd: init failed\r\n");
            return 1;
        }
        if (spd2010_test_pattern() != ESP_OK) {
            printf("lcd: pattern failed\r\n");
            return 1;
        }
        printf("lcd: pattern drawn\r\n");
        return 0;
    }

    if (strcmp(sub, "te") == 0) {
        /* Sample the TE pin for ~200ms and report how it behaves. */
        int highs = 0, lows = 0, edges = 0;
        int last = gpio_get_level(SPD2010_PIN_TE);
        int samples = 0;
        TickType_t start = xTaskGetTickCount();
        while (xTaskGetTickCount() - start < pdMS_TO_TICKS(200)) {
            int lv = gpio_get_level(SPD2010_PIN_TE);
            if (lv) highs++; else lows++;
            if (lv != last) { edges++; last = lv; }
            samples++;
        }
        printf("lcd: TE(GPIO%d) 200ms: samples=%d high=%d low=%d edges=%d\r\n",
               SPD2010_PIN_TE, samples, highs, lows, edges);
        if (edges == 0) {
            printf("lcd: TE static -> not wired / TEON off / wrong pin\r\n");
        } else {
            printf("lcd: TE toggles ~%d Hz\r\n", (edges / 2) * 5);
        }
        return 0;
    }

    if (strcmp(sub, "bl") == 0) {
        if (argc < 3) {
            printf("Usage: lcd bl <0-100>\r\n");
            return 1;
        }
        int v = atoi(argv[2]);
        if (v < 0 || v > 100) {
            printf("lcd: brightness must be 0..100\r\n");
            return 1;
        }
        spd2010_set_backlight((uint8_t)v);
        printf("lcd: backlight = %d%%\r\n", v);
        return 0;
    }

    if (strcmp(sub, "touch") == 0) {
        /* SPD2010 walks an internal state machine (bios->cpu->point mode)
         * over several read cycles before it reports coordinates, so poll
         * continuously; reset first to restart the state machine. */
        spd2010_touch_reset();
        uint16_t x = 0, y = 0;
        uint8_t n = 0;
        bool got = false;
        TickType_t end = xTaskGetTickCount() + pdMS_TO_TICKS(3000);
        while (xTaskGetTickCount() < end) {
            if (spd2010_get_touch(&x, &y, &n)) {
                got = true;
                break;
            }
            vTaskDelay(pdMS_TO_TICKS(10));
        }
        if (got) {
            printf("lcd: touch %d point(s), x=%u y=%u\r\n", n, x, y);
        } else {
            printf("lcd: no touch (touch the panel within 3s)\r\n");
        }
        return 0;
    }

    if (strcmp(sub, "touchloop") == 0) {
        int sec = (argc >= 3) ? atoi(argv[2]) : 10;
        if (sec <= 0 || sec > 300) {
            sec = 10;
        }
        spd2010_touch_reset();
        printf("lcd: touch loop %d s (touch the panel)\r\n", sec);
        TickType_t end = xTaskGetTickCount() + pdMS_TO_TICKS(sec * 1000);
        uint16_t lastx = 0xFFFF, lasty = 0xFFFF;
        while (xTaskGetTickCount() < end) {
            uint16_t x, y;
            uint8_t n;
            if (spd2010_get_touch(&x, &y, &n)) {
                if (x != lastx || y != lasty) {
                    printf("  x=%u y=%u (n=%u)\r\n", x, y, n);
                    lastx = x;
                    lasty = y;
                }
            } else {
                lastx = lasty = 0xFFFF;
            }
            vTaskDelay(pdMS_TO_TICKS(10));
        }
        printf("lcd: touch loop done\r\n");
        return 0;
    }

    printf("Unknown lcd subcommand '%s' (use init|fill|pattern|te|bl|touch|touchloop)\r\n", sub);
    return 1;
}

static const cli_cmd_desc_t spd2010_commands[] = {
    { "lcd", "SPD2010 LCD: init|fill <c>|pattern|te|bl <0-100>|touch|touchloop [sec]",
      cmd_lcd, NULL, 0 },
};

void spd2010_register_commands(void)
{
    cli_register_commands(spd2010_commands,
                          sizeof(spd2010_commands) / sizeof(spd2010_commands[0]));
}
