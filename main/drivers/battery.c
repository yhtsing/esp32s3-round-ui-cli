/*
 * battery.c - 电池电压采样（ADC 单次转换 + 校准）
 * ============================================================================
 * 只负责“读电池电压”这一件事：
 *   - 用 ADC oneshot 驱动读 BAT_ADC_GPIO 上的原始值；
 *   - 用 eFuse 校准曲线把原始值换算成毫伏；
 *   - 再乘以分压比 BAT_ADC_DIVIDER_RATIO 得到真实电池电压。
 *
 * 电源锁存/长按关机等流程在 app/cmd_battery.c 里，不在本文件。
 * ============================================================================
 */

#include <stdio.h>
#include <string.h>

#include "esp_log.h"
#include "driver/gpio.h"
#include "esp_adc/adc_oneshot.h"      /* ADC 单次读取 */
#include "esp_adc/adc_cali.h"         /* ADC 校准 */
#include "esp_adc/adc_cali_scheme.h"  /* 校准方案（曲线拟合） */
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "battery.h"

static const char *TAG = "battery";

#define BAT_OFF_LOW_MS   6000   /* KEY_BAT 持续低 6 秒 => 断电 */
#define BAT_POLL_MS      50     /* 轮询周期 */
#define BAT_VBAT_PERIOD_MS  1000  /* 电压采样周期 */

/* ------------------------------------------------------------------ */
/* ADC 相关状态（首次初始化后复用）                                    */
/* ------------------------------------------------------------------ */
static adc_oneshot_unit_handle_t s_adc_handle;   /* ADC 单元句柄 */
static adc_cali_handle_t         s_adc_cali;     /* 校准句柄（可能为 NULL） */
static adc_channel_t             s_adc_channel;  /* 电池电压对应的 ADC 通道 */
static bool                      s_adc_ready;    /* 是否已初始化 */

/*
 * 初始化电池 ADC（幂等：重复调用直接返回 true）。
 * 失败返回 false。
 */
bool battery_adc_init(void)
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

/*
 * 读一次电池电压（毫伏）。返回 -1 表示失败（未初始化或读取/换算出错）。
 */
int battery_read_voltage_mv(void)
{
    /* ADC 需先由 battery_adc_init() 初始化（app 层开机时已调用）。 */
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
        /* 没有校准数据时的粗略估算：12dB 衰减、满量程约 3.1V、12 位。 */
        mv = (raw * 3100) / 4095;
    }

    return (int)(mv * BAT_ADC_DIVIDER_RATIO);
}


