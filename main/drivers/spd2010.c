/*
 * spd2010.c - SPD2010 圆形屏（412x412, QSPI）+ 触摸 驱动
 * ============================================================================
 * 本文件负责：
 *   1. 屏幕初始化：复位 -> QSPI 总线 -> 面板 -> 开显示 -> 背光
 *   2. 背光亮度控制（LEDK 接 GPIO5，用 LEDC 产生 PWM 调亮度）
 *   3. 整屏填充 / 彩条测试图案（分块写入 GRAM）
 *   4. 触摸读取（SPD2010 触摸芯片，I2C 地址 0x53，16 位寄存器地址）
 *   5. 与 LVGL 的互斥（写屏时加锁，避免和 LVGL 后台刷新抢 GRAM）
 *   6. "lcd" 串口命令（init/fill/pattern/te/bl/touch/touchloop）
 *
 * 新手必读概念：
 *   - QSPI：用 4 条数据线传像素，比普通 SPI 快。本屏用 QSPI 接口。
 *   - GRAM：屏幕内部的显存。我们通过 CASET/RASET(设窗口)+RAMWR(写数据) 往
 *     指定矩形区域写像素。
 *   - TE(Tearing Effect)：面板每刷新一帧会在 TE 引脚输出一个脉冲(本例约60Hz)。
 *     在 TE 上升沿后再写 GRAM，可让写入和面板扫描对齐，减少"撕裂"。
 *   - RGB565：每像素 16 位(红5绿6蓝5)，2 字节；送屏前要交换高低字节。
 *   - 分块写：整屏 412x412x2≈340KB，内部内存放不下，所以按若干行一块分多次写。
 * ============================================================================
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "esp_log.h"
#include "esp_heap_caps.h"
#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "driver/ledc.h"
#include "esp_lcd_panel_io.h"
#include "esp_lcd_panel_ops.h"
#include "esp_lcd_panel_vendor.h"
#include "driver/i2c_master.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "esp_lcd_spd2010.h"

#include "commands.h"
#include "i2c_bus.h"
#include "tca9554.h"
#include "lvgl_port.h"
#include "spd2010.h"

static const char *TAG = "spd2010";

static esp_lcd_panel_handle_t s_panel;
static bool s_ready;
static uint8_t s_bl = 70;

/* Touch helpers (defined later). */
static void tp_reset(void);
static esp_err_t tp_read_version(void);

/* ------------------------------------------------------------------ */
/* TE (tearing effect) sync on GPIO18                                  */
/* ------------------------------------------------------------------ */
/* The panel already outputs a frame-sync pulse on TE (TEON 0x35 0x00 is
 * sent during init). We sample it and start drawing right after a rising
 * edge, so the GRAM updates line up with the panel's refresh and don't
 * tear. If TE never toggles (e.g. not connected), we time out and draw
 * anyway. */
static void te_gpio_init(void)
{
    gpio_config_t cfg = {
        .pin_bit_mask = (1ULL << SPD2010_PIN_TE),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&cfg);
}

/* Block until a rising edge on TE is seen (or timeout). Returns true if synced. */
static bool te_wait_rising(uint32_t timeout_ms)
{
    TickType_t start = xTaskGetTickCount();
    /* First ensure we are at the idle-low level, then catch the rising edge. */
    while (gpio_get_level(SPD2010_PIN_TE) != 0) {
        if (xTaskGetTickCount() - start > pdMS_TO_TICKS(timeout_ms)) {
            return false;
        }
    }
    while (gpio_get_level(SPD2010_PIN_TE) == 0) {
        if (xTaskGetTickCount() - start > pdMS_TO_TICKS(timeout_ms)) {
            return false;
        }
    }
    return true;
}

/* Public wrapper so other modules (e.g. the LVGL port) can sync a frame
 * to the panel's refresh and avoid tearing. */
bool spd2010_wait_te(uint32_t timeout_ms)
{
    return te_wait_rising(timeout_ms);
}

/* ------------------------------------------------------------------ */
/* Backlight (LEDK on GPIO5, LEDC PWM)                                 */
/* ------------------------------------------------------------------ */
#define BK_LEDC_MODE     LEDC_LOW_SPEED_MODE
#define BK_LEDC_TIMER    LEDC_TIMER_0
#define BK_LEDC_CHANNEL  LEDC_CHANNEL_0
#define BK_LEDC_RES      LEDC_TIMER_13_BIT
#define BK_LEDC_MAX      ((1 << BK_LEDC_RES) - 1)

static void backlight_init(void)
{
    /* 配置 LEDC 定时器：13 位分辨率、5kHz，避免人眼看到闪烁 */
    ledc_timer_config_t timer = {
        .duty_resolution = BK_LEDC_RES,
        .freq_hz = 5000,
        .speed_mode = BK_LEDC_MODE,
        .timer_num = BK_LEDC_TIMER,
        .clk_cfg = LEDC_AUTO_CLK,
    };
    ledc_timer_config(&timer);

    /* 配置 LEDC 通道，绑定 GPIO5（LEDK），初始占空比 0（最暗） */
    ledc_channel_config_t ch = {
        .channel = BK_LEDC_CHANNEL,
        .duty = 0,
        .gpio_num = SPD2010_PIN_BK_LIGHT,
        .speed_mode = BK_LEDC_MODE,
        .timer_sel = BK_LEDC_TIMER,
        .hpoint = 0,
    };
    ledc_channel_config(&ch);
}

/* Apply a PWM duty directly without touching the saved brightness value. */
static void backlight_apply(uint8_t percent)
{
    if (percent > 100) {
        percent = 100;
    }
    uint32_t duty = (uint32_t)((uint64_t)BK_LEDC_MAX * percent / 100);
    ledc_set_duty(BK_LEDC_MODE, BK_LEDC_CHANNEL, duty);
    ledc_update_duty(BK_LEDC_MODE, BK_LEDC_CHANNEL);
}

void spd2010_set_backlight(uint8_t percent)
{
    if (percent > 100) {
        percent = 100;
    }
    s_bl = percent;
    backlight_apply(percent);
}

uint8_t spd2010_get_backlight(void)
{
    return s_bl;
}

void *spd2010_get_panel(void)
{
    return (void *)s_panel;
}

/* ------------------------------------------------------------------ */
/* Display reset + QSPI init                                           */
/* ------------------------------------------------------------------ */
/* 复位屏幕：RST 接在 TCA9554 扩展器的 P2 上（不是 ESP32 的 GPIO），
 * 所以通过 I2C 扩展器拉低/拉高来复位。低电平保持 100ms，拉高后再等 100ms
 * 让面板内部稳定，这是厂商要求的复位时序。 */
static void panel_reset(void)
{
    tca9554_set_mode(SPD2010_LCD_RST_TCA_PIN, false);
    tca9554_set_level(SPD2010_LCD_RST_TCA_PIN, false);
    vTaskDelay(pdMS_TO_TICKS(100));
    tca9554_set_level(SPD2010_LCD_RST_TCA_PIN, true);
    vTaskDelay(pdMS_TO_TICKS(100));
}

static esp_err_t qspi_init(void)
{
    /* 1. 初始化 QSPI 总线（SPI2），data0~data3 四条数据线 + 时钟 */
    static const spi_bus_config_t bus_cfg = {
        .data0_io_num = SPD2010_PIN_SDA0,
        .data1_io_num = SPD2010_PIN_SDA1,
        .sclk_io_num = SPD2010_PIN_SCK,
        .data2_io_num = SPD2010_PIN_SDA2,
        .data3_io_num = SPD2010_PIN_SDA3,
        .data4_io_num = -1,
        .data5_io_num = -1,
        .data6_io_num = -1,
        .data7_io_num = -1,
        .max_transfer_sz = SPD2010_LCD_WIDTH * SPD2010_LCD_HEIGHT * 2,
        .flags = SPICOMMON_BUSFLAG_MASTER,
        .intr_flags = 0,
    };
    esp_err_t err = spi_bus_initialize(SPI2_HOST, &bus_cfg, SPI_DMA_CH_AUTO);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "spi_bus_initialize failed: %s", esp_err_to_name(err));
        return err;
    }

    const esp_lcd_panel_io_spi_config_t io_cfg = {
        .cs_gpio_num = SPD2010_PIN_CS,
        .dc_gpio_num = -1,          /* QSPI 没有独立的 D/C 脚，命令用 opcode 区分 */
        .spi_mode = 0,
        .pclk_hz = 80 * 1000 * 1000,/* 80MHz */
        .trans_queue_depth = 10,
        .on_color_trans_done = NULL,
        .user_ctx = NULL,
        .lcd_cmd_bits = 32,         /* QSPI 命令是 32 位(含 opcode) */
        .lcd_param_bits = 8,
        .flags = {
            .dc_low_on_data = 0,
            .octal_mode = 0,
            .quad_mode = 1,         /* 用 4 条数据线传数据 = QSPI */
            .sio_mode = 0,
            .lsb_first = 0,
            .cs_high_active = 0,
        },
    };
    esp_lcd_panel_io_handle_t io = NULL;
    err = esp_lcd_new_panel_io_spi((esp_lcd_spi_bus_handle_t)SPI2_HOST, &io_cfg, &io);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "new_panel_io_spi failed: %s", esp_err_to_name(err));
        return err;
    }

    spd2010_vendor_config_t vendor_cfg = {
        .flags = { .use_qspi_interface = 1 },
    };
    esp_lcd_panel_dev_config_t panel_cfg = {
        .reset_gpio_num = -1,   /* reset via TCA9554 */
        .rgb_ele_order = LCD_RGB_ELEMENT_ORDER_RGB,
        .bits_per_pixel = 16,
        .flags = { .reset_active_high = 0 },
        .vendor_config = (void *)&vendor_cfg,
    };
    err = esp_lcd_new_panel_spd2010(io, &panel_cfg, &s_panel);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "new_panel_spd2010 failed: %s", esp_err_to_name(err));
        return err;
    }

    esp_lcd_panel_reset(s_panel);
    esp_lcd_panel_init(s_panel);
    esp_lcd_panel_disp_on_off(s_panel, true);
    return ESP_OK;
}

esp_err_t spd2010_init(void)
{
    if (s_ready) {
        return ESP_OK;   /* 已初始化过，直接返回，避免重复初始化 */
    }

    backlight_init();               /* 初始化背光 PWM */
    backlight_apply(0);             /* 先关背光，避免初始化时白屏闪烁(不影响 s_bl 记录值) */

    te_gpio_init();                 /* TE 引脚设成输入，用于刷屏同步 */
    panel_reset();                  /* 通过扩展器复位屏幕 */
    esp_err_t err = qspi_init();    /* 初始化 QSPI + 面板 + 发初始化命令 + 开显示 */
    if (err != ESP_OK) {
        return err;
    }

    spd2010_set_backlight(s_bl);    /* 面板就绪后再按记录的亮度开背光 */
    s_ready = true;

    /* 初始化触摸芯片(I2C 0x53)并读一次固件版本，确认通信正常 */
    tp_reset();
    tp_read_version();

    ESP_LOGI(TAG, "SPD2010 ready (%dx%d QSPI)", SPD2010_LCD_WIDTH, SPD2010_LCD_HEIGHT);
    return ESP_OK;
}

/* ------------------------------------------------------------------ */
/* Drawing                                                             */
/* ------------------------------------------------------------------ */
#define SPD2010_MAX_CHUNK_LINES   128   /* upper bound for one draw chunk */

/* Pick the tallest chunk (in lines) whose RGB565 buffer fits in internal DMA
 * RAM. Bigger chunks mean fewer CASET/RASET/RAMWR command sequences, so the
 * full-screen write finishes sooner and is less likely to fall behind the
 * panel scan (which caused a fixed misaligned line on a single-shot draw). */
static int pick_chunk_lines(int *out_bytes)
{
    int lines = SPD2010_MAX_CHUNK_LINES;
    if (lines > SPD2010_LCD_HEIGHT) {
        lines = SPD2010_LCD_HEIGHT;
    }
    for (; lines >= 8; lines >>= 1) {
        size_t bytes = (size_t)SPD2010_LCD_WIDTH * lines * 2;
        if (heap_caps_get_largest_free_block(MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL) >= bytes) {
            if (out_bytes) {
                *out_bytes = (int)bytes;
            }
            return lines;
        }
    }
    /* fall back to a small chunk even if it may need fragmentation-free mem */
    if (out_bytes) {
        *out_bytes = SPD2010_LCD_WIDTH * 8 * 2;
    }
    return 8;
}

esp_err_t spd2010_fill(uint16_t color)
{
    if (s_panel == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    int bytes = 0;
    const int lines = pick_chunk_lines(&bytes);
    size_t pixels = (size_t)SPD2010_LCD_WIDTH * lines;
    uint16_t *buf = (uint16_t *)heap_caps_malloc(pixels * 2, MALLOC_CAP_DMA);
    if (buf == NULL) {
        return ESP_ERR_NO_MEM;
    }
    uint16_t c = (uint16_t)((color >> 8) | (color << 8)); /* big-endian for LCD */
    for (size_t i = 0; i < pixels; i++) {
        buf[i] = c;
    }

    /* Take the LVGL lock so the background LVGL refresh can't interleave its
     * own CASET/RASET/RAMWR between our chunks (that mixing left a permanent
     * misaligned line). Safe/no-op if LVGL isn't initialized. */
    lvgl_port_lock();
    esp_err_t err = ESP_OK;
    te_wait_rising(100);
    for (int y = 0; y < SPD2010_LCD_HEIGHT; y += lines) {
        int y_end = y + lines;
        if (y_end > SPD2010_LCD_HEIGHT) {
            y_end = SPD2010_LCD_HEIGHT;   /* clamp last chunk to panel height */
        }
        err = esp_lcd_panel_draw_bitmap(s_panel, 0, y, SPD2010_LCD_WIDTH,
                                        y_end, buf);
        if (err != ESP_OK) {
            break;
        }
    }
    lvgl_port_unlock();
    free(buf);
    return err;
}

esp_err_t spd2010_test_pattern(void)
{
    if (s_panel == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    /* Fill horizontal bands with different RGB565 colors. */
    static const uint16_t colors[] = {
        0xF800, /* red */
        0x07E0, /* green */
        0x001F, /* blue */
        0xFFE0, /* yellow */
        0x07FF, /* cyan */
        0xF81F, /* magenta */
        0xFFFF, /* white */
        0x0000, /* black */
    };
    int bands = sizeof(colors) / sizeof(colors[0]);
    int band_h = SPD2010_LCD_HEIGHT / bands;
    if (band_h < 1) {
        band_h = 1;
    }

    int bytes = 0;
    const int lines = pick_chunk_lines(&bytes);
    size_t pixels = (size_t)SPD2010_LCD_WIDTH * lines;
    uint16_t *buf = (uint16_t *)heap_caps_malloc(pixels * 2, MALLOC_CAP_DMA);
    if (buf == NULL) {
        return ESP_ERR_NO_MEM;
    }

    /* Hold the LVGL lock for the whole frame so the background refresh can't
     * interleave and corrupt the draw (leaves a fixed misaligned line). */
    lvgl_port_lock();
    esp_err_t err = ESP_OK;
    te_wait_rising(100);   /* sync frame start to TE to avoid tearing */
    for (int y = 0; y < SPD2010_LCD_HEIGHT; y += lines) {
        int y_end = y + lines;
        if (y_end > SPD2010_LCD_HEIGHT) {
            y_end = SPD2010_LCD_HEIGHT;   /* clamp last chunk to panel height */
        }
        /* Color each physical row by its own band so a chunk that straddles a
         * band boundary is still drawn correctly (previously the whole chunk
         * used one color -> looked scrambled). */
        for (int row = y; row < y_end; row++) {
            int band = row / band_h;
            if (band >= bands) {
                band = bands - 1;
            }
            uint16_t color = colors[band];
            uint16_t c = (uint16_t)((color >> 8) | (color << 8)); /* big-endian */
            uint16_t *rowp = &buf[(row - y) * SPD2010_LCD_WIDTH];
            for (int x = 0; x < SPD2010_LCD_WIDTH; x++) {
                rowp[x] = c;
            }
        }
        err = esp_lcd_panel_draw_bitmap(s_panel, 0, y, SPD2010_LCD_WIDTH,
                                        y_end, buf);
        if (err != ESP_OK) {
            break;
        }
    }
    lvgl_port_unlock();
    free(buf);
    return err;
}

/* ------------------------------------------------------------------ */
/* Touch (I2C 0x53, 16-bit register addressing)                        */
/* ------------------------------------------------------------------ */
static i2c_master_dev_handle_t s_tp_dev;

/* 懒加载：第一次用到触摸时，把 0x53 设备挂到共享 I2C 总线上（只建一次） */
static esp_err_t tp_dev(void)
{
    if (s_tp_dev != NULL) {
        return ESP_OK;
    }
    i2c_master_bus_handle_t bus = i2c_bus_get();
    if (bus == NULL) {
        return ESP_FAIL;
    }
    i2c_device_config_t cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = SPD2010_TP_I2C_ADDR,
        .scl_speed_hz = I2C_BUS_DEFAULT_SPEED,
    };
    return i2c_master_bus_add_device(bus, &cfg, &s_tp_dev);
}

/* 读触摸寄存器：触摸芯片用 16 位寄存器地址(先发高字节再发低字节) */
static esp_err_t tp_read16(uint16_t reg, uint8_t *buf, size_t len)
{
    if (tp_dev() != ESP_OK) {
        return ESP_FAIL;
    }
    uint8_t addr[2] = { (uint8_t)(reg >> 8), (uint8_t)reg };
    return i2c_master_transmit_receive(s_tp_dev, addr, 2, buf, len, I2C_BUS_TIMEOUT_MS);
}

/* 写触摸寄存器：拼成 [高地址, 低地址, 数据...] 一次发送 */
static esp_err_t tp_write16(uint16_t reg, const uint8_t *data, size_t len)
{
    if (tp_dev() != ESP_OK) {
        return ESP_FAIL;
    }
    uint8_t b[8];
    if (len + 2 > sizeof(b)) {
        return ESP_ERR_INVALID_SIZE;
    }
    b[0] = (uint8_t)(reg >> 8);
    b[1] = (uint8_t)reg;
    memcpy(&b[2], data, len);
    return i2c_master_transmit(s_tp_dev, b, len + 2, I2C_BUS_TIMEOUT_MS);
}

/* 复位触摸：TP_RST 接在 TCA9554 扩展器 P1，通过 I2C 扩展器拉低/拉高 */
static void tp_reset(void)
{
    tca9554_set_mode(SPD2010_TP_RST_TCA_PIN, false);
    tca9554_set_level(SPD2010_TP_RST_TCA_PIN, false);
    vTaskDelay(pdMS_TO_TICKS(50));
    tca9554_set_level(SPD2010_TP_RST_TCA_PIN, true);
    vTaskDelay(pdMS_TO_TICKS(50));
}

/* 清除触摸中断标志(向寄存器 0x0200 写 1) */
static void tp_clear_int(void)
{
    uint8_t d[2] = { 0x01, 0x00 };
    tp_write16(0x0200, d, 2);
}

/* Read firmware version (also confirms I2C comms). */
static esp_err_t tp_read_version(void)
{
    uint8_t d[18];
    esp_err_t err = tp_read16(0x2600, d, sizeof(d));
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "touch version read failed: %s", esp_err_to_name(err));
        return err;
    }
    uint16_t dver = (uint16_t)((d[5] << 8) | d[4]);
    uint32_t name_l = ((uint32_t)d[13] << 24) | ((uint32_t)d[12] << 16) |
                      ((uint32_t)d[11] << 8) | d[10];
    uint32_t name_h = ((uint32_t)d[17] << 24) | ((uint32_t)d[16] << 16) |
                      ((uint32_t)d[15] << 8) | d[14];
    ESP_LOGI(TAG, "touch fw: ver=%u name=%08lx%08lx", dver,
             (unsigned long)name_h, (unsigned long)name_l);
    return ESP_OK;
}

/* Read HDP report at 0x0003 into the caller buffer. */
static esp_err_t tp_read_hdp(uint16_t read_len, uint8_t *rep)
{
    return tp_read16(0x0003, rep, read_len);
}

/* Read HDP status at 0xFC02: status byte + next packet length. */
static esp_err_t tp_read_hdp_status(uint8_t *status, uint16_t *next_len)
{
    uint8_t d[8];
    esp_err_t err = tp_read16(0xFC02, d, sizeof(d));
    if (err != ESP_OK) {
        return err;
    }
    *status = d[5];
    *next_len = (uint16_t)(d[2] | (d[3] << 8));
    return ESP_OK;
}

/* Drain any remaining HDP data (0x0003) until status == 0x82, then clear INT.
 * Skipping this leaves the controller's HDP buffer un-drained and it stalls,
 * which is why touch stopped updating after a while. */
static void tp_drain_hdp(void)
{
    uint8_t status = 0;
    uint16_t next_len = 0;
    for (int guard = 0; guard < 32; guard++) {
        if (tp_read_hdp_status(&status, &next_len) != ESP_OK) {
            break;
        }
        if (status == 0x82) {
            tp_clear_int();
            return;
        }
        if (status == 0x00 && next_len > 0 && next_len <= 32) {
            uint8_t tmp[32];
            tp_read16(0x0003, tmp, next_len);
            continue;
        }
        break;
    }
    tp_clear_int();
}

/* 读取并解析一次触摸报告。
 * SPD2010 触摸有个内部状态机：先 bios 阶段、再 cpu 阶段、最后才进入 point(坐标)
 * 模式。所以调用方需要"连续多次轮询"才能拿到坐标，单次读通常返回无触摸。
 * 返回 true 表示拿到坐标，写入 x / y / point_num 三个输出参数。 */
bool spd2010_get_touch(uint16_t *x, uint16_t *y, uint8_t *point_num)
{
    if (x == NULL || y == NULL || point_num == NULL) {
        return false;
    }
    *point_num = 0;

    /* Status/length at 0x2000: 4 bytes. */
    uint8_t st[4];
    if (tp_read16(0x2000, st, 4) != ESP_OK) {
        return false;
    }
    bool pt_exist = (st[0] & 0x01);
    bool gesture = (st[0] & 0x02);
    bool aux = (st[0] & 0x08);
    bool tic_in_bios = ((st[1] & 0x40) >> 6);
    bool tic_in_cpu = ((st[1] & 0x20) >> 5);
    bool tint_low = ((st[1] & 0x10) >> 4);
    bool cpu_run = ((st[1] & 0x08) >> 3);
    uint16_t read_len = (uint16_t)((st[3] << 8) | st[2]);

    if (tic_in_bios) {
        /* Clear TINT + CPU start. */
        uint8_t d[2] = { 0x01, 0x00 };
        tp_write16(0x0200, d, 2);    /* clear int */
        uint8_t c[2] = { 0x01, 0x00 };
        tp_write16(0x0400, c, 2);    /* cpu start */
        return false;
    }
    if (tic_in_cpu) {
        uint8_t p[2] = { 0x00, 0x00 };
        tp_write16(0x5000, p, 2);    /* point mode */
        tp_write16(0x4600, p, 2);    /* start */
        tp_clear_int();
        return false;
    }
    if (cpu_run && read_len == 0) {
        tp_clear_int();
        return false;
    }
    if (cpu_run && aux) {
        tp_clear_int();
        return false;
    }
    if (!(pt_exist || gesture)) {
        return false;
    }
    if (read_len < 10 || read_len > 64) {
        tp_drain_hdp();
        return false;
    }

    uint8_t rep[64];
    if (tp_read_hdp(read_len, rep) != ESP_OK) {
        tp_drain_hdp();
        return false;
    }

    uint8_t check_id = rep[4];
    if (check_id > 0x0A) {
        /* Not a point report (e.g. gesture); just drain + clear. */
        tp_drain_hdp();
        return false;
    }

    uint8_t num = (uint8_t)((read_len - 4) / 6);
    if (num == 0) {
        tp_drain_hdp();
        return false;
    }

    /* First point. */
    uint16_t px = (uint16_t)(((rep[7] & 0xF0) << 4) | rep[5]);
    uint16_t py = (uint16_t)(((rep[7] & 0x0F) << 8) | rep[6]);
    *x = px;
    *y = py;
    *point_num = num;

    /* Must drain + clear INT after consuming the report. */
    tp_drain_hdp();
    return true;
}

/* ------------------------------------------------------------------ */
/* lcd <init|on|off|fill|pattern|bl|touch> test command                */
/* ------------------------------------------------------------------ */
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
         * over several read cycles before it reports coordinates, so we must
         * poll continuously — a single read almost always returns nothing. */
        tp_reset();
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
        /* No INT gating: poll the controller continuously, like the vendor
         * LVGL driver does. */
        tp_reset();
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

    printf("Unknown lcd subcommand '%s' (use init|fill|pattern|bl|touch|touchloop)\r\n", sub);
    return 1;
}

static const cli_cmd_desc_t spd2010_commands[] = {
    { "lcd", "SPD2010 LCD: init|fill <c>|pattern|bl <0-100>|touch|touchloop [sec]",
      cmd_lcd, NULL, 0 },
};

void spd2010_register_commands(void)
{
    cli_register_commands(spd2010_commands,
                          sizeof(spd2010_commands) / sizeof(spd2010_commands[0]));
}
