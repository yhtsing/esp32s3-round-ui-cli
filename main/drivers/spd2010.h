#pragma once

#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"

/**
 * @brief SPD2010 QSPI LCD + touch driver.
 *
 * Display (QSPI):
 *   CS   : GPIO21
 *   SCK  : GPIO40
 *   SDA0 : GPIO46   (data0)
 *   SDA1 : GPIO45   (data1)
 *   SDA2 : GPIO42   (data2)
 *   SDA3 : GPIO41   (data3)
 *   TE   : GPIO18   (tearing effect, input)
 *   RST  : TCA9554 P2
 *   LEDA : 3.3V, LEDK : GPIO5 (backlight PWM)
 *
 * Touch (I2C, shares the board bus, addr 0x53):
 *   TP_SDA : GPIO11, TP_SCL : GPIO10
 *   TP_INT : GPIO4
 *   TP_RST : TCA9554 P1
 */

#define SPD2010_LCD_WIDTH        412
#define SPD2010_LCD_HEIGHT       412

/* QSPI pins */
#define SPD2010_PIN_CS           21
#define SPD2010_PIN_SCK          40
#define SPD2010_PIN_SDA0         46
#define SPD2010_PIN_SDA1         45
#define SPD2010_PIN_SDA2         42
#define SPD2010_PIN_SDA3         41
#define SPD2010_PIN_TE           18

/* Reset via TCA9554 expander pins */
#define SPD2010_LCD_RST_TCA_PIN  2
#define SPD2010_TP_RST_TCA_PIN   1

/* Backlight (LEDK) PWM */
#define SPD2010_PIN_BK_LIGHT     5

/* Touch */
#define SPD2010_TP_I2C_ADDR      0x53
#define SPD2010_TP_INT_GPIO      4

/** @brief Initialize the display: QSPI bus, panel, backlight, touch. */
esp_err_t spd2010_init(void);

/** @brief Get the underlying esp_lcd panel handle (NULL if not initialized). */
void *spd2010_get_panel(void);

/** @brief Get the underlying esp_lcd panel-IO handle (NULL if not initialized).
 *         Needed by the LVGL port to register the color-transfer-done
 *         callback (see esp_lcd_panel_io_register_event_callbacks). */
void *spd2010_get_io(void);

/** @brief Set backlight brightness (0..100). */
void spd2010_set_backlight(uint8_t percent);

/** @brief Get backlight brightness (0..100). */
uint8_t spd2010_get_backlight(void);

/**
 * @brief Fill the whole screen with a solid RGB565 color.
 */
esp_err_t spd2010_fill(uint16_t color);

/** @brief Draw a horizontal color bar test pattern. */
esp_err_t spd2010_test_pattern(void);

/**
 * @brief Read the current touch point.
 * @param x,y          coordinates (valid when return true)
 * @param point_num    number of detected points
 * @return true if a touch is present.
 */
bool spd2010_get_touch(uint16_t *x, uint16_t *y, uint8_t *point_num);

/** @brief Reset the touch controller (re-runs its state machine). */
void spd2010_touch_reset(void);

/**
 * @brief Block until the panel's TE (tearing-effect) signal has a rising edge.
 *        Call once at the start of a frame before updating GRAM to avoid
 *        tearing. Returns false on timeout (TE not connected/toggling).
 * @param timeout_ms maximum time to wait
 */
bool spd2010_wait_te(uint32_t timeout_ms);
