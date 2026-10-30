#include <stdio.h>
#include <string.h>

#include "esp_log.h"
#include "driver/gpio.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "commands.h"
#include "battery.h"

static const char *TAG = "battery";

#define BAT_OFF_LOW_MS   6000   /* 6s low level on KEY_BAT => power off */
#define BAT_POLL_MS      50
#define BAT_VBAT_PERIOD_MS  1000  /* voltage sample period */

/* ------------------------------------------------------------------ */
/* Battery voltage via ADC                                             */
/* ------------------------------------------------------------------ */
static adc_oneshot_unit_handle_t s_adc_handle;
static adc_cali_handle_t         s_adc_cali;
static adc_channel_t             s_adc_channel;
static bool                      s_adc_ready;

static bool battery_adc_init(void)
{
    if (s_adc_ready) {
        return true;
    }

    adc_unit_t unit;
    if (adc_oneshot_io_to_channel(BAT_ADC_GPIO, &unit, &s_adc_channel) != ESP_OK) {
        ESP_LOGE(TAG, "GPIO%d is not a valid ADC pin", BAT_ADC_GPIO);
        return false;
    }

    adc_oneshot_unit_init_cfg_t unit_cfg = {
        .unit_id = unit,
        .clk_src = 0,               /* 0 = driver default clock source */
        .ulp_mode = ADC_ULP_MODE_DISABLE,
    };
    if (adc_oneshot_new_unit(&unit_cfg, &s_adc_handle) != ESP_OK) {
        ESP_LOGE(TAG, "failed to create ADC unit");
        return false;
    }

    adc_oneshot_chan_cfg_t chan_cfg = {
        .atten = ADC_ATTEN_DB_12,
        .bitwidth = ADC_BITWIDTH_DEFAULT,
    };
    if (adc_oneshot_config_channel(s_adc_handle, s_adc_channel, &chan_cfg) != ESP_OK) {
        ESP_LOGE(TAG, "failed to configure ADC channel");
        return false;
    }

    /* Create calibration scheme. ESP32-S3 supports curve fitting. */
    adc_cali_handle_t cali = NULL;
    adc_cali_curve_fitting_config_t curve_cfg = {
        .unit_id = unit,
        .chan = s_adc_channel,
        .atten = ADC_ATTEN_DB_12,
        .bitwidth = ADC_BITWIDTH_DEFAULT,
    };
    if (adc_cali_create_scheme_curve_fitting(&curve_cfg, &cali) == ESP_OK) {
        s_adc_cali = cali;
    } else {
        ESP_LOGW(TAG, "ADC calibration unavailable, voltage will be uncalibrated");
        s_adc_cali = NULL;
    }

    s_adc_ready = true;
    return true;
}

int battery_read_voltage_mv(void)
{
    /* ADC is initialized once by battery_adc_init() (called from battery_task). */
    if (!s_adc_ready) {
        return -1;
    }

    int raw = 0;
    if (adc_oneshot_read(s_adc_handle, s_adc_channel, &raw) != ESP_OK) {
        return -1;
    }

    int mv;
    if (s_adc_cali != NULL) {
        if (adc_cali_raw_to_voltage(s_adc_cali, raw, &mv) != ESP_OK) {
            return -1;
        }
    } else {
        /* Uncalibrated fallback: assume 12 dB atten, ~3.1V full scale, 12-bit. */
        mv = (raw * 3100) / 4095;
    }

    return (int)(mv * BAT_ADC_DIVIDER_RATIO);
}

/* ------------------------------------------------------------------ */
/* Power control + main task                                           */
/* ------------------------------------------------------------------ */
void battery_task(void *arg)
{
    gpio_config_t key_cfg = {
        .pin_bit_mask = (1ULL << KEY_BAT_GPIO),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&key_cfg);

    gpio_config_t ctrl_cfg = {
        .pin_bit_mask = (1ULL << BAT_CONTROL_GPIO),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&ctrl_cfg);

    /* Battery boot: latch power on. */
    if (gpio_get_level(KEY_BAT_GPIO) == 0) {
        gpio_set_level(BAT_CONTROL_GPIO, 1);
        ESP_LOGI(TAG, "battery boot detected, BAT_CONTROL high (power latched)");
    }

    /* Bring up the ADC so voltage can be reported. */
    if (battery_adc_init()) {
        int mv = battery_read_voltage_mv();
        if (mv >= 0) {
            ESP_LOGI(TAG, "battery voltage: %d mV", mv);
        }
    }

    /* Loop: sample voltage periodically and power off after KEY_BAT stays
     * low for >= 6s. */
    uint32_t low_ms = 0;
    // uint32_t vbat_ms = 0;
    while (1) {
        if (gpio_get_level(KEY_BAT_GPIO) == 0) {
            low_ms += BAT_POLL_MS;
            if (low_ms >= BAT_OFF_LOW_MS) {
                gpio_set_level(BAT_CONTROL_GPIO, 0);
                ESP_LOGI(TAG, "KEY_BAT low for %d ms, BAT_CONTROL low (power off)",
                         BAT_OFF_LOW_MS);
                break;
            }
        } else {
            low_ms = 0;
        }

        // vbat_ms += BAT_POLL_MS;
        // if (vbat_ms >= BAT_VBAT_PERIOD_MS) {
        //     vbat_ms = 0;
        //     int mv = battery_read_voltage_mv();
        //     if (mv >= 0) {
        //         ESP_LOGI(TAG, "battery voltage: %d mV", mv);
        //     }
        // }

        vTaskDelay(pdMS_TO_TICKS(BAT_POLL_MS));
    }

    vTaskDelete(NULL);
}

/* ------------------------------------------------------------------ */
/* bat <vget> command                                                  */
/* ------------------------------------------------------------------ */
static int cmd_bat(int argc, char **argv)
{
    if (argc < 2) {
        printf("Usage: bat <vget>\r\n");
        printf("  bat vget   Read the battery voltage\r\n");
        return 1;
    }

    const char *sub = argv[1];
    if (strcmp(sub, "vget") == 0) {
        int mv = battery_read_voltage_mv();
        if (mv < 0) {
            printf("Failed to read battery voltage\r\n");
            return 1;
        }
        printf("Battery voltage: %d mV (%d.%03d V)\r\n", mv, mv / 1000, mv % 1000);
        return 0;
    }

    printf("Unknown bat subcommand '%s' (use vget)\r\n", sub);
    return 1;
}

static const cli_cmd_desc_t battery_commands[] = {
    { "bat", "Battery: bat vget (read voltage)", cmd_bat, NULL, 0 },
};

void battery_register_commands(void)
{
    cli_register_commands(battery_commands,
                          sizeof(battery_commands) / sizeof(battery_commands[0]));
}
