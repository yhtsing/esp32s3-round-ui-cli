#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "esp_log.h"
#include "driver/i2c_master.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "commands.h"
#include "i2c_bus.h"
#include "tca9554.h"
#include "qmi8658.h"

static const char *TAG = "qmi8658";

/* CTRL2/CTRL3 field masks & offsets */
#define ACC_ODR_MASK     0x0F
#define GYRO_ODR_MASK    0x0F
#define ACC_SCALE_MASK   0x70
#define GYRO_SCALE_MASK  0x70
#define ACC_SCALE_SHIFT  4
#define GYRO_SCALE_SHIFT 4

/* Default ranges used by the conversion helpers. */
#define ACC_RANGE_G      4      /* +/- 4 g */
#define GYRO_RANGE_DPS   64     /* +/- 64 dps */

static i2c_master_dev_handle_t s_dev;
static float s_acc_lsb;   /* g per LSB */
static float s_gyro_lsb;  /* dps per LSB */
static bool s_inited;     /* true once qmi8658_init() has completed */
static bool s_sensor_on;  /* true while accel+gyro sampling is enabled */
static bool s_int_enabled;/* true while INT1/INT2 output is enabled */

static esp_err_t qmi_dev(void)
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
        .device_address = QMI8658_I2C_ADDR,
        .scl_speed_hz = I2C_BUS_DEFAULT_SPEED,
    };
    esp_err_t err = i2c_master_bus_add_device(bus, &cfg, &s_dev);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "add device failed: %s", esp_err_to_name(err));
        s_dev = NULL;
    }
    return err;
}

static esp_err_t qmi_read_reg(uint8_t reg, uint8_t *val)
{
    if (qmi_dev() != ESP_OK) {
        return ESP_FAIL;
    }
    return i2c_master_transmit_receive(s_dev, &reg, 1, val, 1, I2C_BUS_TIMEOUT_MS);
}

static esp_err_t qmi_write_reg(uint8_t reg, uint8_t val)
{
    if (qmi_dev() != ESP_OK) {
        return ESP_FAIL;
    }
    uint8_t buf[2] = { reg, val };
    return i2c_master_transmit(s_dev, buf, sizeof(buf), I2C_BUS_TIMEOUT_MS);
}

static esp_err_t qmi_read_regs(uint8_t reg, uint8_t *buf, size_t len)
{
    if (qmi_dev() != ESP_OK) {
        return ESP_FAIL;
    }
    return i2c_master_transmit_receive(s_dev, &reg, 1, buf, len, I2C_BUS_TIMEOUT_MS);
}

/*
 * Issue a CTRL9 command and wait for completion (STATUS_INT.CTRL9_DONE),
 * then ACK it. CTRL9 is used to commit motion/tap configuration written to
 * the CAL1..CAL4 scratch registers.
 */
static esp_err_t qmi_ctrl9_command(uint8_t cmd)
{
    esp_err_t err = qmi_write_reg(QMI8658_CTRL9, cmd);
    if (err != ESP_OK) {
        return err;
    }
    /* Wait until done. */
    for (int i = 0; i < 100; i++) {
        uint8_t st = 0;
        if (qmi_read_reg(QMI8658_STATUSINT, &st) == ESP_OK &&
            (st & QMI8658_STAT_CTRL9_DONE)) {
            break;
        }
        vTaskDelay(pdMS_TO_TICKS(1));
    }
    /* ACK and wait until the done bit clears. */
    qmi_write_reg(QMI8658_CTRL9, QMI8658_CTRL9_ACK);
    for (int i = 0; i < 100; i++) {
        uint8_t st = 0;
        if (qmi_read_reg(QMI8658_STATUSINT, &st) == ESP_OK &&
            !(st & QMI8658_STAT_CTRL9_DONE)) {
            return ESP_OK;
        }
        vTaskDelay(pdMS_TO_TICKS(1));
    }
    return ESP_ERR_TIMEOUT;
}

esp_err_t qmi8658_whoami(uint8_t *id)
{
    if (id == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    return qmi_read_reg(QMI8658_WHO_AM_I, id);
}

esp_err_t qmi8658_init(void)
{
    if (s_inited) {
        return ESP_OK;
    }
    if (qmi_dev() != ESP_OK) {
        return ESP_FAIL;
    }

    /* CTRL1: enable oscillator, auto address increment for block reads. */
    uint8_t ctrl1;
    if (qmi_read_reg(QMI8658_CTRL1, &ctrl1) != ESP_OK) {
        return ESP_FAIL;
    }
    ctrl1 &= 0xFE;   /* enable 2MHz oscillator */
    ctrl1 |= 0x40;   /* auto address increment */
    qmi_write_reg(QMI8658_CTRL1, ctrl1);

    /* CTRL7: enable accel + gyro, full mode.
     * bit5 = 1 -> disable data-ready routing to the INT pin, so INT is only
     * asserted by activity events (tap/motion), not by every sample. */
    qmi_write_reg(QMI8658_CTRL7, 0x43 | QMI8658_CTRL7_DRDY_OFF);

    /* Accelerometer: ODR 1000Hz (0x03), +/-4g (scale field 01). */
    uint8_t ctrl2 = 0;
    qmi_read_reg(QMI8658_CTRL2, &ctrl2);
    ctrl2 &= (uint8_t)~(ACC_ODR_MASK | ACC_SCALE_MASK);
    ctrl2 |= (0x03 & ACC_ODR_MASK);
    ctrl2 |= ((1 << ACC_SCALE_SHIFT) & ACC_SCALE_MASK);
    qmi_write_reg(QMI8658_CTRL2, ctrl2);

    /* Gyroscope: ODR 1000Hz (0x03), +/-64dps (scale field 10). */
    uint8_t ctrl3 = 0;
    qmi_read_reg(QMI8658_CTRL3, &ctrl3);
    ctrl3 &= (uint8_t)~(GYRO_ODR_MASK | GYRO_SCALE_MASK);
    ctrl3 |= (0x03 & GYRO_ODR_MASK);
    ctrl3 |= ((2 << GYRO_SCALE_SHIFT) & GYRO_SCALE_MASK);
    qmi_write_reg(QMI8658_CTRL3, ctrl3);

    /* Low-pass filters on. */
    qmi_write_reg(QMI8658_CTRL5, 0x11);

    s_acc_lsb = (float)ACC_RANGE_G / 32768.0f;
    s_gyro_lsb = (float)GYRO_RANGE_DPS / 32768.0f;

    s_inited = true;
    s_sensor_on = true;
    ESP_LOGI(TAG, "initialized (addr 0x%02X)", QMI8658_I2C_ADDR);
    return ESP_OK;
}

esp_err_t qmi8658_reset(void)
{
    if (qmi_dev() != ESP_OK) {
        return ESP_FAIL;
    }
    s_inited = false;
    s_sensor_on = false;

    /* Soft reset via RESET register (0x60) = 0xB0. */
    esp_err_t err = qmi_write_reg(QMI8658_RESET, QMI8658_RESET_CMD);
    if (err != ESP_OK) {
        return err;
    }

    /* Wait for the reset to complete (RST_RESULT bit set). */
    for (int i = 0; i < 20; i++) {
        uint8_t rst = 0;
        vTaskDelay(pdMS_TO_TICKS(5));
        if (qmi_read_reg(QMI8658_RST_RESULT, &rst) == ESP_OK &&
            (rst & QMI8658_RST_RESULT_DONE)) {
            break;
        }
    }

    ESP_LOGI(TAG, "reset done, re-initializing");
    return qmi8658_init();
}

esp_err_t qmi8658_sensor_on(void)
{
    /* init() configures ODR/scale and enables accel+gyro (CTRL7=0x43). */
    esp_err_t err = qmi8658_init();
    if (err != ESP_OK) {
        return err;
    }
    /* Re-assert sensor enable (DRDY routing kept off). */
    err = qmi_write_reg(QMI8658_CTRL7, 0x43 | QMI8658_CTRL7_DRDY_OFF);
    if (err == ESP_OK) {
        s_sensor_on = true;
        ESP_LOGI(TAG, "sensors ON");
    }
    return err;
}

esp_err_t qmi8658_sensor_off(void)
{
    if (qmi_dev() != ESP_OK) {
        return ESP_FAIL;
    }
    /* Disable accel + gyro -> sampling stops, data registers freeze. */
    esp_err_t err = qmi_write_reg(QMI8658_CTRL7, 0x00);
    if (err == ESP_OK) {
        s_sensor_on = false;
        ESP_LOGI(TAG, "sensors OFF");
    }
    return err;
}

bool qmi8658_sensor_is_on(void)
{
    return s_sensor_on;
}

esp_err_t qmi8658_read_accel_raw(int16_t *x, int16_t *y, int16_t *z)
{
    if (x == NULL || y == NULL || z == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    uint8_t b[6];
    esp_err_t err = qmi_read_regs(QMI8658_AX_L, b, sizeof(b));
    if (err != ESP_OK) {
        return err;
    }
    *x = (int16_t)((b[1] << 8) | b[0]);
    *y = (int16_t)((b[3] << 8) | b[2]);
    *z = (int16_t)((b[5] << 8) | b[4]);
    return ESP_OK;
}

esp_err_t qmi8658_read_gyro_raw(int16_t *x, int16_t *y, int16_t *z)
{
    if (x == NULL || y == NULL || z == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    uint8_t b[6];
    esp_err_t err = qmi_read_regs(QMI8658_GX_L, b, sizeof(b));
    if (err != ESP_OK) {
        return err;
    }
    *x = (int16_t)((b[1] << 8) | b[0]);
    *y = (int16_t)((b[3] << 8) | b[2]);
    *z = (int16_t)((b[5] << 8) | b[4]);
    return ESP_OK;
}

esp_err_t qmi8658_read_accel(float *x, float *y, float *z)
{
    int16_t rx, ry, rz;
    esp_err_t err = qmi8658_read_accel_raw(&rx, &ry, &rz);
    if (err != ESP_OK) {
        return err;
    }
    *x = rx * s_acc_lsb;
    *y = ry * s_acc_lsb;
    *z = rz * s_acc_lsb;
    return ESP_OK;
}

esp_err_t qmi8658_read_gyro(float *x, float *y, float *z)
{
    int16_t rx, ry, rz;
    esp_err_t err = qmi8658_read_gyro_raw(&rx, &ry, &rz);
    if (err != ESP_OK) {
        return err;
    }
    *x = rx * s_gyro_lsb;
    *y = ry * s_gyro_lsb;
    *z = rz * s_gyro_lsb;
    return ESP_OK;
}

esp_err_t qmi8658_read_temp(float *celsius)
{
    if (celsius == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    uint8_t b[2];
    esp_err_t err = qmi_read_regs(QMI8658_TEMP_L, b, sizeof(b));
    if (err != ESP_OK) {
        return err;
    }
    /* QMI8658: T(C) = TEMP_H + (TEMP_L / 256)
     * TEMP_H is the signed integer part, TEMP_L the fractional part. */
    int8_t temp_h = (int8_t)b[1];
    uint8_t temp_l = b[0];
    *celsius = (float)temp_h + (temp_l / 256.0f);
    return ESP_OK;
}

/* ------------------------------------------------------------------ */
/* Interrupt support                                                   */
/* ------------------------------------------------------------------ */

/* CAL1..CAL4 scratch registers (0x0B..0x12) are reused to pass parameters to
 * the CTRL9 motion/tap configuration commands. */
#define REG_CAL1_L 0x0B
#define REG_CAL1_H 0x0C
#define REG_CAL2_L 0x0D
#define REG_CAL2_H 0x0E
#define REG_CAL3_L 0x0F
#define REG_CAL3_H 0x10
#define REG_CAL4_L 0x11
#define REG_CAL4_H 0x12

/* Convert mg to the accelerometer threshold byte (1 LSB = 0.03125 g = 31.25 mg). */
static uint8_t mg_to_bytes(float mg)
{
    int units = (int)((mg / 1000.0f) / 0.03125f + 0.5f);
    if (units < 0) {
        units = 0;
    } else if (units > 0xFF) {
        units = 0xFF;
    }
    return (uint8_t)units;
}

/* Configure any-motion (default: 100 mg, 4-sample window) per vendor sequence. */
static esp_err_t qmi_config_any_motion(uint8_t thr, uint8_t window)
{
    esp_err_t err;
    /* Pass 1: thresholds + motion mode. */
    qmi_write_reg(REG_CAL1_L, thr);         /* any-motion X */
    qmi_write_reg(REG_CAL1_H, thr);         /* any-motion Y */
    qmi_write_reg(REG_CAL2_L, thr);         /* any-motion Z */
    qmi_write_reg(REG_CAL4_L, 0x07);        /* enable X/Y/Z any-motion */
    qmi_write_reg(REG_CAL4_H, 0x01);
    err = qmi_ctrl9_command(QMI8658_CTRL9_CONFIGURE_MOTION);
    if (err != ESP_OK) {
        return err;
    }
    /* Pass 2: window (number of samples). */
    qmi_write_reg(REG_CAL1_L, window);      /* any-motion window */
    qmi_write_reg(REG_CAL1_H, 10);          /* no-motion window (unused) */
    qmi_write_reg(REG_CAL2_L, 0);
    qmi_write_reg(REG_CAL2_H, 0);
    qmi_write_reg(REG_CAL3_L, 8);
    qmi_write_reg(REG_CAL3_H, 0);
    qmi_write_reg(REG_CAL4_H, 0x02);
    return qmi_ctrl9_command(QMI8658_CTRL9_CONFIGURE_MOTION);
}

/* Configure tap detection with default vendor parameters. */
static esp_err_t qmi_config_tap(void)
{
    esp_err_t err;
    /* Pass 1: timing windows. */
    qmi_write_reg(REG_CAL1_L, 30);          /* peak window */
    qmi_write_reg(REG_CAL1_H, 0x00);        /* priority X>Y>Z */
    qmi_write_reg(REG_CAL2_L, (uint8_t)(100 & 0xFF));      /* tap window */
    qmi_write_reg(REG_CAL2_H, (uint8_t)((100 >> 8) & 0xFF));
    qmi_write_reg(REG_CAL3_L, (uint8_t)(500 & 0xFF));      /* double tap window */
    qmi_write_reg(REG_CAL3_H, (uint8_t)((500 >> 8) & 0xFF));
    qmi_write_reg(REG_CAL4_H, 0x01);
    err = qmi_ctrl9_command(QMI8658_CTRL9_CONFIGURE_TAP);
    if (err != ESP_OK) {
        return err;
    }

    /* Pass 2: alpha/gamma + peak/quiet thresholds (g^2 -> raw). */
    const float g = 9.80665f;
    float resolution = 0.001f * g * g;
    qmi_write_reg(REG_CAL1_L, (uint8_t)(0.0625f * 128.0f)); /* alpha */
    qmi_write_reg(REG_CAL1_H, (uint8_t)(0.25f * 128.0f));   /* gamma */

    uint16_t peak_val = (uint16_t)((1.5f * g * g) / resolution);
    uint16_t quiet_val = (uint16_t)((0.5f * g * g) / resolution);
    qmi_write_reg(REG_CAL2_L, (uint8_t)(peak_val & 0xFF));
    qmi_write_reg(REG_CAL2_H, (uint8_t)((peak_val >> 8) & 0xFF));
    qmi_write_reg(REG_CAL3_L, (uint8_t)(quiet_val & 0xFF));
    qmi_write_reg(REG_CAL3_H, (uint8_t)((quiet_val >> 8) & 0xFF));
    qmi_write_reg(REG_CAL4_H, 0x02);
    return qmi_ctrl9_command(QMI8658_CTRL9_CONFIGURE_TAP);
}

esp_err_t qmi8658_config_activity(void)
{
    /* Caller must have initialized the sensor (qmi8658_init()). */
    if (qmi_dev() != ESP_OK) {
        return ESP_FAIL;
    }

    /* Program motion + tap parameters. */
    esp_err_t err = qmi_config_any_motion(mg_to_bytes(100.0f), 4);
    if (err != ESP_OK) {
        return err;
    }
    err = qmi_config_tap();
    if (err != ESP_OK) {
        return err;
    }

    /* Enable activity sources and map activity events to the INT pin. */
    uint8_t ctrl8 = QMI8658_CTRL8_TAP_EN | QMI8658_CTRL8_ANYMOT_EN |
                    QMI8658_CTRL8_ACT_INT;
    err = qmi_write_reg(QMI8658_CTRL8, ctrl8);
    if (err != ESP_OK) {
        return err;
    }

    /* Make sure data-ready routing stays off (INT only for activity). */
    uint8_t ctrl7 = 0;
    if (qmi_read_reg(QMI8658_CTRL7, &ctrl7) == ESP_OK) {
        qmi_write_reg(QMI8658_CTRL7, ctrl7 | QMI8658_CTRL7_DRDY_OFF);
    }

    ESP_LOGI(TAG, "activity detection configured (any-motion + tap)");
    return ESP_OK;
}

esp_err_t qmi8658_read_tap_status(uint8_t *tap_status)
{
    if (tap_status == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    return qmi_read_reg(QMI8658_TAP_STATUS, tap_status);
}

esp_err_t qmi8658_enable_int(bool int1, bool int2)
{
    uint8_t ctrl1;
    esp_err_t err = qmi_read_reg(QMI8658_CTRL1, &ctrl1);
    if (err != ESP_OK) {
        return err;
    }
    if (int1) {
        ctrl1 |= QMI8658_CTRL1_INT1_EN;
    } else {
        ctrl1 &= (uint8_t)~QMI8658_CTRL1_INT1_EN;
    }
    if (int2) {
        ctrl1 |= QMI8658_CTRL1_INT2_EN;
    } else {
        ctrl1 &= (uint8_t)~QMI8658_CTRL1_INT2_EN;
    }
    return qmi_write_reg(QMI8658_CTRL1, ctrl1);
}

esp_err_t qmi8658_read_status(uint8_t *status_int, uint8_t *status1)
{
    esp_err_t err;
    if (status_int != NULL) {
        err = qmi_read_reg(QMI8658_STATUSINT, status_int);
        if (err != ESP_OK) {
            return err;
        }
    }
    if (status1 != NULL) {
        err = qmi_read_reg(QMI8658_STATUS1, status1);
        if (err != ESP_OK) {
            return err;
        }
    }
    return ESP_OK;
}

/*
 * IMU interrupt poll task.
 *
 * INT1/INT2 are wired to the TCA9554PWR expander (P4/P3), not to ESP32 GPIOs,
 * so the lines cannot be used as a hardware interrupt source. The expander is
 * polled instead; when a line goes low (active-low) the corresponding QMI8658
 * status registers are read and the event is logged.
 */
void qmi8658_task(void *arg)
{
    /* Configure the two expander pins as inputs. */
    tca9554_set_mode(QMI8658_INT1_TCA_PIN, true);
    tca9554_set_mode(QMI8658_INT2_TCA_PIN, true);

    /* Bring the sensor up and configure activity detection (any-motion + tap).
     * Data-ready routing is disabled in init(), so INT only fires on activity. */
    esp_err_t err = qmi8658_init();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "init failed: %s", esp_err_to_name(err));
    }
    err = qmi8658_config_activity();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "config activity failed: %s", esp_err_to_name(err));
    }
    err = qmi8658_enable_int(true, true);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "enable INT failed: %s", esp_err_to_name(err));
    }
    s_int_enabled = (err == ESP_OK);

    /* Print the resulting IMU / interrupt state. */
    uint8_t who = 0, ctrl1 = 0, ctrl7 = 0, ctrl8 = 0, status_int = 0;
    qmi8658_whoami(&who);
    qmi_read_reg(QMI8658_CTRL1, &ctrl1);
    qmi_read_reg(QMI8658_CTRL7, &ctrl7);
    qmi_read_reg(QMI8658_CTRL8, &ctrl8);
    qmi_read_reg(QMI8658_STATUSINT, &status_int);
    ESP_LOGI(TAG, "IMU ready: WHO_AM_I=0x%02X", who);
    ESP_LOGI(TAG, "  sensors=%s  INT1=%s INT2=%s",
             s_sensor_on ? "ON" : "OFF",
             (ctrl1 & QMI8658_CTRL1_INT1_EN) ? "on" : "off",
             (ctrl1 & QMI8658_CTRL1_INT2_EN) ? "on" : "off");
    ESP_LOGI(TAG, "  CTRL7=0x%02X (DRDY %s)  CTRL8=0x%02X  STATUS_INT=0x%02X",
             ctrl7, (ctrl7 & QMI8658_CTRL7_DRDY_OFF) ? "off" : "on",
             ctrl8, status_int);
    ESP_LOGI(TAG, "  activity detection on INT1=P%d INT2=P%d (via TCA9554)",
             QMI8658_INT1_TCA_PIN, QMI8658_INT2_TCA_PIN);

    /* STATUS1 event bits are latched and may stay set for many polls, so we
     * only report the rising edge of each bit (plus a tap cooldown) instead of
     * logging on every poll. */
    uint8_t last_s1 = 0;
    uint32_t last_tap_ms = 0;
    TickType_t now_ticks = xTaskGetTickCount();

    while (1) {
        /* Nothing to do when interrupts are off or sensors are powered down. */
        if (!s_int_enabled || !s_sensor_on) {
            last_s1 = 0;
            vTaskDelay(pdMS_TO_TICKS(100));
            continue;
        }

        bool lvl1 = true, lvl2 = true;
        tca9554_get_level(QMI8658_INT1_TCA_PIN, &lvl1);
        tca9554_get_level(QMI8658_INT2_TCA_PIN, &lvl2);

        uint8_t sint = 0, s1 = 0;
        if (qmi8658_read_status(&sint, &s1) != ESP_OK) {
            vTaskDelay(pdMS_TO_TICKS(20));
            continue;
        }

        uint8_t rising = s1 & (uint8_t)~last_s1;  /* bits newly set since last poll */

        if (rising & QMI8658_EVT_TAP) {
            /* Read TAP_STATUS to both get the tap type and clear the flag.
             * IMPORTANT: only report when the type is a valid SINGLE/DOUBLE.
             * STATUS1's tap bit can re-assert spuriously while TAP_STATUS
             * reports NONE (0) — treating that as a tap caused endless
             * "tap detected" spam. */
            uint8_t tap = 0;
            uint8_t type = 0;
            if (qmi8658_read_tap_status(&tap) == ESP_OK) {
                type = tap & QMI8658_TAP_TYPE_MASK;
            }
            now_ticks = xTaskGetTickCount();
            bool cooldown = (now_ticks - last_tap_ms) < pdMS_TO_TICKS(500);
            if ((type == QMI8658_TAP_TYPE_SINGLE || type == QMI8658_TAP_TYPE_DOUBLE)
                && !cooldown) {
                ESP_LOGI(TAG, "tap: %s",
                         type == QMI8658_TAP_TYPE_DOUBLE ? "double" : "single");
                last_tap_ms = now_ticks;
            }
        }
        if (rising & QMI8658_EVT_WOM) {
            ESP_LOGI(TAG, "wake-on-motion");
        }
        if (rising & QMI8658_EVT_ANYMOT) {
            ESP_LOGI(TAG, "any-motion");
        }
        if (rising & QMI8658_EVT_NOMOT) {
            ESP_LOGI(TAG, "no-motion");
        }
        if (rising & QMI8658_EVT_SIGMOT) {
            ESP_LOGI(TAG, "significant-motion");
        }

        last_s1 = s1;

        vTaskDelay(pdMS_TO_TICKS(20));
    }
}

/* ------------------------------------------------------------------ */
/* imu <reset|whoami|accel|gyro|temp|stream|int> test command          */
/* ------------------------------------------------------------------ */
static int cmd_imu(int argc, char **argv)
{
    if (argc < 2) {
        printf("Usage: imu <cmd>\r\n");
        printf("  imu on       turn sensors on (start sampling)\r\n");
        printf("  imu off      turn sensors off (stop sampling)\r\n");
        printf("  imu activity configure any-motion + tap INT (data-ready off)\r\n");
        printf("  imu inton    enable INT1/INT2 output\r\n");
        printf("  imu intoff   disable INT1/INT2 output\r\n");
        printf("  imu reset    reset and re-initialize the sensor\r\n");
        printf("  imu whoami   read WHO_AM_I register\r\n");
        printf("  imu accel    read accelerometer (g)\r\n");
        printf("  imu gyro     read gyroscope (dps)\r\n");
        printf("  imu temp     read die temperature (C)\r\n");
        printf("  imu stream   print accel/gyro for a short time\r\n");
        return 1;
    }

    const char *sub = argv[1];
    esp_err_t err;

    if (strcmp(sub, "on") == 0) {
        err = qmi8658_sensor_on();
        if (err != ESP_OK) {
            printf("imu: on failed: %s\r\n", esp_err_to_name(err));
            return 1;
        }
        printf("imu: sensors ON\r\n");
        return 0;
    }

    if (strcmp(sub, "off") == 0) {
        err = qmi8658_sensor_off();
        if (err != ESP_OK) {
            printf("imu: off failed: %s\r\n", esp_err_to_name(err));
            return 1;
        }
        printf("imu: sensors OFF\r\n");
        return 0;
    }

    if (strcmp(sub, "inton") == 0) {
        err = qmi8658_enable_int(true, true);
        if (err != ESP_OK) {
            printf("imu: inton failed: %s\r\n", esp_err_to_name(err));
            return 1;
        }
        s_int_enabled = true;
        printf("imu: INT1/INT2 enabled\r\n");
        return 0;
    }

    if (strcmp(sub, "activity") == 0) {
        err = qmi8658_init();
        if (err == ESP_OK) {
            err = qmi8658_config_activity();
        }
        if (err != ESP_OK) {
            printf("imu: config activity failed: %s\r\n", esp_err_to_name(err));
            return 1;
        }
        printf("imu: activity detection configured (any-motion + tap), "
               "data-ready disabled\r\n");
        return 0;
    }

    if (strcmp(sub, "intoff") == 0) {
        err = qmi8658_enable_int(false, false);
        if (err != ESP_OK) {
            printf("imu: intoff failed: %s\r\n", esp_err_to_name(err));
            return 1;
        }
        s_int_enabled = false;
        printf("imu: INT1/INT2 disabled\r\n");
        return 0;
    }

    if (strcmp(sub, "reset") == 0) {
        err = qmi8658_reset();
        if (err != ESP_OK) {
            printf("imu: reset failed: %s\r\n", esp_err_to_name(err));
            return 1;
        }
        printf("imu: reset + init ok\r\n");
        return 0;
    }

    if (strcmp(sub, "whoami") == 0) {
        uint8_t id = 0;
        err = qmi8658_whoami(&id);
        if (err != ESP_OK) {
            printf("imu: whoami failed: %s\r\n", esp_err_to_name(err));
            return 1;
        }
        printf("imu: WHO_AM_I = 0x%02X\r\n", id);
        return 0;
    }

    if (strcmp(sub, "accel") == 0) {
        float x, y, z;
        err = qmi8658_read_accel(&x, &y, &z);
        if (err != ESP_OK) {
            printf("imu: accel failed: %s\r\n", esp_err_to_name(err));
            return 1;
        }
        printf("imu: accel x=%.4f g  y=%.4f g  z=%.4f g\r\n", x, y, z);
        return 0;
    }

    if (strcmp(sub, "gyro") == 0) {
        float x, y, z;
        err = qmi8658_read_gyro(&x, &y, &z);
        if (err != ESP_OK) {
            printf("imu: gyro failed: %s\r\n", esp_err_to_name(err));
            return 1;
        }
        printf("imu: gyro x=%.2f dps  y=%.2f dps  z=%.2f dps\r\n", x, y, z);
        return 0;
    }

    if (strcmp(sub, "temp") == 0) {
        float c;
        err = qmi8658_read_temp(&c);
        if (err != ESP_OK) {
            printf("imu: temp failed: %s\r\n", esp_err_to_name(err));
            return 1;
        }
        printf("imu: temp = %.2f C\r\n", c);
        return 0;
    }

    if (strcmp(sub, "stream") == 0) {
        qmi8658_init();
        for (int i = 0; i < 20; i++) {
            float ax, ay, az, gx, gy, gz;
            if (qmi8658_read_accel(&ax, &ay, &az) == ESP_OK &&
                qmi8658_read_gyro(&gx, &gy, &gz) == ESP_OK) {
                printf("acc[%.2f %.2f %.2f] g  gyro[%.2f %.2f %.2f] dps\r\n",
                       ax, ay, az, gx, gy, gz);
            }
            vTaskDelay(pdMS_TO_TICKS(100));
        }
        return 0;
    }

    printf("Unknown imu subcommand '%s' (use on|off|activity|inton|intoff|reset|whoami|accel|gyro|temp|stream)\r\n", sub);
    return 1;
}

static const cli_cmd_desc_t qmi8658_commands[] = {
    { "imu", "QMI8658 IMU: on|off|activity|inton|intoff|reset|whoami|accel|gyro|temp|stream",
      cmd_imu, NULL, 0 },
};

void qmi8658_register_commands(void)
{
    cli_register_commands(qmi8658_commands,
                          sizeof(qmi8658_commands) / sizeof(qmi8658_commands[0]));
}
