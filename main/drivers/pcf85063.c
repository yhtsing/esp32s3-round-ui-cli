/*
 * pcf85063.c - PCF85063 实时时钟（RTC）驱动
 * ============================================================================
 * 通过 I2C 访问，提供：
 *   - 初始化（启动晶振、24 小时制）
 *   - 读时间/写时间
 *   - 设置闹钟/查闹钟标志/清闹钟
 *
 * 时间以 BCD 编码存在芯片寄存器里，本驱动负责 BCD<->十进制转换。
 * 闹钟中断任务和 rtc 命令在 app/cmd_rtc.c。
 * ============================================================================
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "esp_log.h"
#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "i2c_bus.h"
#include "pcf85063.h"

static const char *TAG = "pcf85063";

/* 本驱动用到的寄存器地址（完整寄存器表见头文件注释）。 */
#define REG_CTRL1       0x00
#define REG_CTRL2       0x01
#define REG_SECOND      0x04
#define REG_ALARM_SEC   0x0B

static i2c_master_dev_handle_t s_dev;   /* 本芯片在共享总线上的设备句柄 */

/* ------------------------------------------------------------------ */
/* 底层 I2C 读写辅助                                                    */
/* ------------------------------------------------------------------ */
static esp_err_t pcf_dev(void)
{
    if (s_dev != NULL) {
        return ESP_OK;
    }
    i2c_master_bus_handle_t bus = i2c_bus_get();
    if (bus == NULL) {
        return ESP_FAIL;
    }
    i2c_device_config_t cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = PCF85063_I2C_ADDR,
        .scl_speed_hz = I2C_BUS_DEFAULT_SPEED,
    };
    esp_err_t err = i2c_master_bus_add_device(bus, &cfg, &s_dev);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "add device failed: %s", esp_err_to_name(err));
        s_dev = NULL;
    }
    return err;
}

static esp_err_t reg_write(uint8_t reg, const uint8_t *data, size_t len)
{
    if (pcf_dev() != ESP_OK) {
        return ESP_FAIL;
    }
    uint8_t buf[8];
    if (len + 1 > sizeof(buf)) {
        return ESP_ERR_INVALID_SIZE;
    }
    buf[0] = reg;
    memcpy(&buf[1], data, len);
    return i2c_master_transmit(s_dev, buf, len + 1, I2C_BUS_TIMEOUT_MS);
}

static esp_err_t reg_read(uint8_t reg, uint8_t *data, size_t len)
{
    if (pcf_dev() != ESP_OK) {
        return ESP_FAIL;
    }
    return i2c_master_transmit_receive(s_dev, &reg, 1, data, len, I2C_BUS_TIMEOUT_MS);
}

static uint8_t dec_to_bcd(uint8_t v)
{
    return (uint8_t)(((v / 10) << 4) | (v % 10));
}

static uint8_t bcd_to_dec(uint8_t v)
{
    return (uint8_t)(((v >> 4) * 10) + (v & 0x0F));
}

/* ------------------------------------------------------------------ */
/* Public API                                                          */
/* ------------------------------------------------------------------ */
esp_err_t pcf85063_init(void)
{
    /* Normal mode, 24h, internal 12.5pF load cap, oscillator running. */
    uint8_t ctrl1 = PCF85063_CTRL1_CAP_SEL;
    esp_err_t err = reg_write(REG_CTRL1, &ctrl1, 1);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "init ctrl1 failed: %s", esp_err_to_name(err));
        return err;
    }
    /* Clear Control_2 (interrupts/flags off). */
    uint8_t ctrl2 = 0x00;
    err = reg_write(REG_CTRL2, &ctrl2, 1);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "init ctrl2 failed: %s", esp_err_to_name(err));
        return err;
    }
    ESP_LOGI(TAG, "initialized (addr 0x%02X)", PCF85063_I2C_ADDR);
    return ESP_OK;
}

esp_err_t pcf85063_get_time(pcf85063_time_t *t)
{
    if (t == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    uint8_t b[7];
    esp_err_t err = reg_read(REG_SECOND, b, sizeof(b));
    if (err != ESP_OK) {
        return err;
    }
    t->second  = bcd_to_dec(b[0] & 0x7F);
    t->minute  = bcd_to_dec(b[1] & 0x7F);
    t->hour    = bcd_to_dec(b[2] & 0x3F);
    t->day     = bcd_to_dec(b[3] & 0x3F);
    t->weekday = bcd_to_dec(b[4] & 0x07);
    t->month   = bcd_to_dec(b[5] & 0x1F);
    t->year    = PCF85063_YEAR_BASE + bcd_to_dec(b[6]);
    return ESP_OK;
}

esp_err_t pcf85063_set_time(const pcf85063_time_t *t)
{
    if (t == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    uint8_t b[7] = {
        dec_to_bcd(t->second),
        dec_to_bcd(t->minute),
        dec_to_bcd(t->hour),
        dec_to_bcd(t->day),
        dec_to_bcd(t->weekday),
        dec_to_bcd(t->month),
        dec_to_bcd((uint8_t)(t->year % 100)),
    };
    return reg_write(REG_SECOND, b, sizeof(b));
}

bool pcf85063_is_running(void)
{
    uint8_t ctrl1 = 0;
    if (reg_read(REG_CTRL1, &ctrl1, 1) != ESP_OK) {
        return false;
    }
    return (ctrl1 & PCF85063_CTRL1_STOP) == 0;
}

esp_err_t pcf85063_set_alarm(const pcf85063_time_t *t)
{
    if (t == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    /* Alarm fields: a field with AEN set (bit7) is ignored/wildcard.
     * We use 0xFF as the "don't care" marker. */
    uint8_t b[5] = {
        (t->second == 0xFF) ? PCF85063_ALARM_DISABLE : dec_to_bcd(t->second),
        (t->minute == 0xFF) ? PCF85063_ALARM_DISABLE : dec_to_bcd(t->minute),
        (t->hour   == 0xFF) ? PCF85063_ALARM_DISABLE : dec_to_bcd(t->hour),
        (t->day    == 0xFF) ? PCF85063_ALARM_DISABLE : dec_to_bcd(t->day),
        (t->weekday == 0xFF) ? PCF85063_ALARM_DISABLE : dec_to_bcd(t->weekday),
    };
    esp_err_t err = reg_write(REG_ALARM_SEC, b, sizeof(b));
    if (err != ESP_OK) {
        return err;
    }
    /* Enable alarm interrupt, clear AF. */
    uint8_t ctrl2 = PCF85063_CTRL2_AIE;
    return reg_write(REG_CTRL2, &ctrl2, 1);
}

esp_err_t pcf85063_get_alarm_flag(uint8_t *ctrl2)
{
    if (ctrl2 == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    return reg_read(REG_CTRL2, ctrl2, 1);
}

esp_err_t pcf85063_clear_alarm(void)
{
    uint8_t ctrl2 = 0x00;
    return reg_write(REG_CTRL2, &ctrl2, 1);
}

