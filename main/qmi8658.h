#pragma once

#include <stdint.h>
#include "esp_err.h"

/**
 * @brief QMI8658C 6-axis IMU driver (accelerometer + gyroscope).
 *        I2C address 0x6B.
 */

/** 7-bit I2C address of the QMI8658C. */
#define QMI8658_I2C_ADDR        0x6B

/* Register map (subset) */
#define QMI8658_WHO_AM_I        0x00
#define QMI8658_REVISION_ID     0x01
#define QMI8658_CTRL1           0x02
#define QMI8658_CTRL2           0x03   /* accelerometer settings */
#define QMI8658_CTRL3           0x04   /* gyroscope settings */
#define QMI8658_CTRL5           0x06   /* low-pass filter */
#define QMI8658_CTRL7           0x08   /* sensor enable */
#define QMI8658_CTRL8           0x09   /* activity/interrupt sources */
#define QMI8658_CTRL9           0x0A   /* command register */
#define QMI8658_STATUSINT       0x2D
#define QMI8658_STATUS0         0x2E
#define QMI8658_STATUS1         0x2F
#define QMI8658_TEMP_L          0x33
#define QMI8658_TEMP_H          0x34
#define QMI8658_AX_L            0x35   /* accel x/y/z, 6 bytes */
#define QMI8658_GX_L            0x3B   /* gyro  x/y/z, 6 bytes */
#define QMI8658_COD_STATUS      0x46
#define QMI8658_TAP_STATUS      0x59   /* tap event type/axis */
#define QMI8658_RST_RESULT      0x4D   /* reset result (bit7 = done) */
#define QMI8658_RESET           0x60   /* write-only reset register */

/* Reset command and result bit */
#define QMI8658_RESET_CMD       0xB0
#define QMI8658_RST_RESULT_DONE (1 << 7)

/* CTRL1: interrupt output enable bits (route INT to physical pin). */
#define QMI8658_CTRL1_INT1_EN   (1 << 3)   /* I2C_INT1 */
#define QMI8658_CTRL1_INT2_EN   (1 << 4)   /* I2C_INT2 */

/* CTRL8: activity interrupt enable bits. */
#define QMI8658_CTRL8_TAP_EN    (1 << 0)
#define QMI8658_CTRL8_ANYMOT_EN (1 << 1)
#define QMI8658_CTRL8_NOMOT_EN  (1 << 2)
#define QMI8658_CTRL8_SIGMOT_EN (1 << 3)
#define QMI8658_CTRL8_PEDO_EN   (1 << 4)
#define QMI8658_CTRL8_ACT_INT   (1 << 6)   /* map activity events to INT pin */

/* CTRL7 bit5: 1 = disable data-ready routing to INT pin (DRDY off). */
#define QMI8658_CTRL7_DRDY_OFF  (1 << 5)

/* CTRL9 command register (0x0A) command values. */
#define QMI8658_CTRL9_CONFIGURE_MOTION  0x0E
#define QMI8658_CTRL9_CONFIGURE_TAP     0x0C
#define QMI8658_CTRL9_ACK               0x00

/* STATUS_INT (0x2D) bits */
#define QMI8658_STAT_INT_AVAIL  (1 << 0)
#define QMI8658_STAT_INT_LOCKED (1 << 1)
#define QMI8658_STAT_CTRL9_DONE (1 << 7)

/* STATUS1 (0x2F) activity event bits */
#define QMI8658_EVT_TAP         (1 << 1)
#define QMI8658_EVT_WOM         (1 << 2)
#define QMI8658_EVT_PEDO        (1 << 4)
#define QMI8658_EVT_ANYMOT      (1 << 5)
#define QMI8658_EVT_NOMOT       (1 << 6)
#define QMI8658_EVT_SIGMOT      (1 << 7)

/* TAP_STATUS (0x59) fields */
#define QMI8658_TAP_TYPE_MASK   0x03
#define QMI8658_TAP_TYPE_NONE   0x00
#define QMI8658_TAP_TYPE_SINGLE 0x01
#define QMI8658_TAP_TYPE_DOUBLE 0x02

/*
 * Wiring: the QMI8658 INT1/INT2 outputs are connected to the TCA9554PWR
 * expander inputs (not directly to ESP32 GPIOs):
 *   INT1 -> TCA9554 P4
 *   INT2 -> TCA9554 P3
 * The INT lines are active-low. Because there is no direct GPIO interrupt,
 * the lines are polled through the expander (see qmi8658_task).
 */
#define QMI8658_INT1_TCA_PIN    (4+1)
#define QMI8658_INT2_TCA_PIN    (3+1)

/** @brief Initialize the sensor: start oscillator, accel + gyro full mode. */
esp_err_t qmi8658_init(void);

/**
 * @brief Soft-reset the sensor (write RESET register) and re-initialize it.
 *        The init flag is cleared so qmi8658_init() runs again afterwards.
 */
esp_err_t qmi8658_reset(void);

/** @brief Read the WHO_AM_I / revision register. */
esp_err_t qmi8658_whoami(uint8_t *id);

/** @brief Read raw accelerometer counts (x, y, z). */
esp_err_t qmi8658_read_accel_raw(int16_t *x, int16_t *y, int16_t *z);

/** @brief Read raw gyroscope counts (x, y, z). */
esp_err_t qmi8658_read_gyro_raw(int16_t *x, int16_t *y, int16_t *z);

/** @brief Read accelerometer in g. */
esp_err_t qmi8658_read_accel(float *x, float *y, float *z);

/** @brief Read gyroscope in degrees/second. */
esp_err_t qmi8658_read_gyro(float *x, float *y, float *z);

/** @brief Read die temperature in degrees Celsius. */
esp_err_t qmi8658_read_temp(float *celsius);

/**
 * @brief Turn the sensors on (enable accel + gyro sampling).
 *        Calls qmi8658_init() first if not yet initialized.
 */
esp_err_t qmi8658_sensor_on(void);

/** @brief Turn the sensors off (power down accel + gyro, stop sampling). */
esp_err_t qmi8658_sensor_off(void);

/** @brief Whether the sensors are currently enabled. */
bool qmi8658_sensor_is_on(void);

/** @brief Register the "imu" CLI command (QMI8658 test). */
void qmi8658_register_commands(void);

/* -------------------------------------------------------------------------
 * Interrupts
 *
 * INT1/INT2 are wired to the TCA9554 expander (see QMI8658_INT1/2_TCA_PIN).
 * Because they are not on ESP32 GPIOs, the driver polls them through the
 * expander from qmi8658_task().
 * ------------------------------------------------------------------------- */

/** @brief Enable the data-ready interrupt output on INT1 and/or INT2. */
esp_err_t qmi8658_enable_int(bool int1, bool int2);

/** @brief Read STATUS1 (activity/wake events) and STATUS_INT. */
esp_err_t qmi8658_read_status(uint8_t *status_int, uint8_t *status1);

/**
 * @brief Configure activity detection (any-motion + tap) as the INT source,
 *        and disable data-ready routing to the INT pin.
 *
 * Uses default vendor parameters:
 *   - any-motion: 100 mg threshold, 4-sample window
 *   - tap: peak window 30, tap window 100, double-tap 500,
 *          peak 1.5 g^2, quiet 0.5 g^2, X>Y>Z priority
 *
 * After this, INT1/INT2 assert only on activity events; STATUS1 reports them.
 */
esp_err_t qmi8658_config_activity(void);

/** @brief Read the TAP_STATUS register (tap type in the low 2 bits). */
esp_err_t qmi8658_read_tap_status(uint8_t *tap_status);

/** Stack size (bytes) for the IMU interrupt-poll task. */
#define QMI8658_TASK_STACK_SIZE  4096
/** Priority for the IMU interrupt-poll task. */
#define QMI8658_TASK_PRIORITY    2

/**
 * @brief FreeRTOS task: polls the INT1/INT2 lines through the TCA9554 and
 *        reports data-ready / activity events on the console log.
 */
void qmi8658_task(void *arg);
