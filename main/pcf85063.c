#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "esp_log.h"
#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "commands.h"
#include "i2c_bus.h"
#include "pcf85063.h"

static const char *TAG = "pcf85063";

/* Register addresses */
#define REG_CTRL1       0x00
#define REG_CTRL2       0x01
#define REG_SECOND      0x04
#define REG_ALARM_SEC   0x0B

static i2c_master_dev_handle_t s_dev;

/* ------------------------------------------------------------------ */
/* Low-level I2C helpers                                               */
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

/* ------------------------------------------------------------------ */
/* Interrupt handling                                                  */
/* ------------------------------------------------------------------ */
static TaskHandle_t s_int_task;

/* GPIO ISR: runs in interrupt context, so it must be short. It cannot touch
 * the I2C bus; it only notifies the task, which does the I2C work. */
static void IRAM_ATTR pcf85063_isr(void *arg)
{
    BaseType_t higher_prio_woken = pdFALSE;
    vTaskNotifyGiveFromISR(s_int_task, &higher_prio_woken);
    if (higher_prio_woken) {
        portYIELD_FROM_ISR();
    }
}

void pcf85063_task(void *arg)
{
    s_int_task = xTaskGetCurrentTaskHandle();

    pcf85063_init();

    /* INT pin: open-drain active-low output from the RTC -> input w/ pull-up.
     * Interrupt on the falling edge (alarm asserted). */
    gpio_config_t int_cfg = {
        .pin_bit_mask = (1ULL << PCF85063_INT_GPIO),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_NEGEDGE,
    };
    gpio_config(&int_cfg);

    /* Install the GPIO ISR service once (ignore if already installed). */
    esp_err_t err = gpio_install_isr_service(0);
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
        ESP_LOGE(TAG, "gpio_install_isr_service failed: %s", esp_err_to_name(err));
    }
    err = gpio_isr_handler_add(PCF85063_INT_GPIO, pcf85063_isr, NULL);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "gpio_isr_handler_add failed: %s", esp_err_to_name(err));
    }

    ESP_LOGI(TAG, "task started, INT on GPIO%d (interrupt driven)", PCF85063_INT_GPIO);

    while (1) {
        /* Sleep until the ISR signals an alarm. */
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

        uint8_t ctrl2 = 0;
        if (pcf85063_get_alarm_flag(&ctrl2) == ESP_OK &&
            (ctrl2 & PCF85063_CTRL2_AF)) {
            pcf85063_time_t now;
            if (pcf85063_get_time(&now) == ESP_OK) {
                ESP_LOGI(TAG, "ALARM! %04u-%02u-%02u %02u:%02u:%02u",
                         now.year, now.month, now.day,
                         now.hour, now.minute, now.second);
            } else {
                ESP_LOGI(TAG, "ALARM!");
            }
            pcf85063_clear_alarm();
        } else {
            ESP_LOGW(TAG, "INT fired but no alarm flag set");
        }
    }
}

/* ------------------------------------------------------------------ */
/* rtc <get|set|alarm|clear> command                                   */
/* ------------------------------------------------------------------ */
static int cmd_rtc(int argc, char **argv)
{
    if (argc < 2) {
        printf("Usage: rtc <get|set|alarm|clear> ...\r\n");
        printf("  rtc get\r\n");
        printf("  rtc set <YYYY-MM-DD> <HH:MM:SS> [weekday 0-6]\r\n");
        printf("  rtc alarm <HH:MM:SS>\r\n");
        printf("  rtc clear\r\n");
        return 1;
    }

    const char *sub = argv[1];

    if (strcmp(sub, "get") == 0) {
        pcf85063_time_t t;
        if (pcf85063_get_time(&t) != ESP_OK) {
            printf("RTC read failed\r\n");
            return 1;
        }
        printf("RTC: %04u-%02u-%02u %02u:%02u:%02u weekday=%u running=%d\r\n",
               t.year, t.month, t.day, t.hour, t.minute, t.second, t.weekday,
               pcf85063_is_running());
        return 0;
    }

    if (strcmp(sub, "set") == 0) {
        if (argc < 4) {
            printf("Usage: rtc set <YYYY-MM-DD> <HH:MM:SS> [weekday 0-6]\r\n");
            return 1;
        }
        pcf85063_time_t t = {0};
        int y = 0, mo = 0, d = 0, h = 0, mi = 0, s = 0;
        if (sscanf(argv[2], "%d-%d-%d", &y, &mo, &d) != 3 ||
            sscanf(argv[3], "%d:%d:%d", &h, &mi, &s) != 3) {
            printf("Invalid date/time format\r\n");
            return 1;
        }
        t.year = (uint16_t)y;
        t.month = (uint8_t)mo;
        t.day = (uint8_t)d;
        t.hour = (uint8_t)h;
        t.minute = (uint8_t)mi;
        t.second = (uint8_t)s;
        t.weekday = (argc >= 5) ? (uint8_t)strtol(argv[4], NULL, 0) : 0;
        if (pcf85063_set_time(&t) != ESP_OK) {
            printf("RTC set failed\r\n");
            return 1;
        }
        printf("RTC time set: %04u-%02u-%02u %02u:%02u:%02u\r\n",
               t.year, t.month, t.day, t.hour, t.minute, t.second);
        return 0;
    }

    if (strcmp(sub, "alarm") == 0) {
        if (argc < 3) {
            printf("Usage: rtc alarm <HH:MM:SS>\r\n");
            return 1;
        }
        pcf85063_time_t t = { .hour = 0xFF, .minute = 0xFF, .second = 0xFF,
                              .day = 0xFF, .weekday = 0xFF };
        int h = 0, mi = 0, s = 0;
        if (sscanf(argv[2], "%d:%d:%d", &h, &mi, &s) != 3) {
            printf("Invalid alarm time format\r\n");
            return 1;
        }
        t.hour = (uint8_t)h;
        t.minute = (uint8_t)mi;
        t.second = (uint8_t)s;
        if (pcf85063_set_alarm(&t) != ESP_OK) {
            printf("RTC alarm set failed\r\n");
            return 1;
        }
        printf("RTC alarm set for %02d:%02d:%02d\r\n", h, mi, s);
        return 0;
    }

    if (strcmp(sub, "clear") == 0) {
        if (pcf85063_clear_alarm() != ESP_OK) {
            printf("RTC clear failed\r\n");
            return 1;
        }
        printf("RTC alarm flag cleared\r\n");
        return 0;
    }

    printf("Unknown rtc subcommand '%s' (use get|set|alarm|clear)\r\n", sub);
    return 1;
}

static const cli_cmd_desc_t rtc_commands[] = {
    { "rtc", "RTC: get | set <YYYY-MM-DD> <HH:MM:SS> [wd] | alarm <HH:MM:SS> | clear",
      cmd_rtc, NULL, 0 },
};

void pcf85063_register_commands(void)
{
    cli_register_commands(rtc_commands, sizeof(rtc_commands) / sizeof(rtc_commands[0]));
}
