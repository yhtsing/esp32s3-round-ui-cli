#pragma once

#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"

/**
 * @brief PCF85063 RTC driver (I2C address 0x51).
 *
 * Registers (see datasheet):
 *   0x00 Control_1, 0x01 Control_2, 0x02 Offset, 0x03 RAM,
 *   0x04..0x0A  seconds, minutes, hours, days, weekday, months, years,
 *   0x0B..0x0F  alarm (sec, min, hour, day, weekday),
 *   0x10 Timer_value, 0x11 Timer_mode.
 */

/** 7-bit I2C address of the PCF85063. */
#define PCF85063_I2C_ADDR          0x51
/** GPIO connected to the PCF85063 INT (interrupt) output. */
#define PCF85063_INT_GPIO          9
/** Year base: the chip stores years 0..99, real year = 2000 + reg. */
#define PCF85063_YEAR_BASE         2000

/* Control_1 bits */
#define PCF85063_CTRL1_EXT_TEST    (1 << 7)
#define PCF85063_CTRL1_STOP        (1 << 5)
#define PCF85063_CTRL1_SR          (1 << 4)
#define PCF85063_CTRL1_CIE         (1 << 2)
#define PCF85063_CTRL1_12_24       (1 << 1)
#define PCF85063_CTRL1_CAP_SEL     (1 << 0)  /* 0=7pF, 1=12.5pF */

/* Control_2 bits */
#define PCF85063_CTRL2_AIE         (1 << 7)  /* alarm interrupt enable */
#define PCF85063_CTRL2_AF          (1 << 6)  /* alarm flag */
#define PCF85063_CTRL2_MI          (1 << 5)  /* minute interrupt enable */
#define PCF85063_CTRL2_HMI         (1 << 4)  /* half-minute interrupt enable */
#define PCF85063_CTRL2_TF          (1 << 3)  /* timer flag */
#define PCF85063_CTRL2_TIE         (1 << 1)  /* timer interrupt enable */
#define PCF85063_CTRL2_TI_TP       (1 << 0)  /* timer int mode: 0=level, 1=pulse */
#define PCF85063_CTRL2_COF         (1 << 2)  /* clock output / correction int flag */

/* Alarm control bit (AEN_x): when set, that alarm field is disabled/ignored. */
#define PCF85063_ALARM_DISABLE     (1 << 7)

/** Calendar/time value. Weekday: 0=Sunday .. 6=Saturday. */
typedef struct {
    uint16_t year;   /* full year, e.g. 2026 */
    uint8_t  month;  /* 1..12 */
    uint8_t  day;    /* 1..31 */
    uint8_t  weekday;/* 0..6 */
    uint8_t  hour;   /* 0..23 */
    uint8_t  minute; /* 0..59 */
    uint8_t  second; /* 0..59 */
} pcf85063_time_t;

/**
 * @brief Initialize the RTC: start the oscillator, 24h mode, 12.5pF cap.
 * @return ESP_OK on success.
 */
esp_err_t pcf85063_init(void);

/** @brief Get the current date/time from the RTC. */
esp_err_t pcf85063_get_time(pcf85063_time_t *t);

/** @brief Set the RTC date/time. */
esp_err_t pcf85063_set_time(const pcf85063_time_t *t);

/** @brief Check whether the RTC oscillator is running (STOP bit clear). */
bool pcf85063_is_running(void);

/**
 * @brief Configure the alarm interrupt.
 *
 * Enables the alarm interrupt (AIE) and programs the alarm match on the given
 * time fields. A field that should be ignored (wildcard) must be passed as
 * 0xFF (e.g. to alarm every hour set hour=0xFF, minute/s... set as desired).
 *
 * @return ESP_OK on success.
 */
esp_err_t pcf85063_set_alarm(const pcf85063_time_t *t);

/** @brief Read the alarm flag and interrupt-enable bits from Control_2. */
esp_err_t pcf85063_get_alarm_flag(uint8_t *ctrl2);

/** @brief Clear the alarm flag (AF) and disable the alarm interrupt. */
esp_err_t pcf85063_clear_alarm(void);

/**
 * @brief FreeRTOS task entry: configures the INT pin and reports RTC alarm
 *        events (and updates a cached clock) on the console log.
 */
void pcf85063_task(void *arg);

/** Stack size (bytes) for the RTC task. */
#define PCF85063_TASK_STACK_SIZE  4096
/** Priority for the RTC task. */
#define PCF85063_TASK_PRIORITY    2

/**
 * @brief Register the "rtc" CLI command (get/set/alarm/clear).
 *        Call after the console REPL environment has been created.
 */
void pcf85063_register_commands(void);
