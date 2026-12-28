#pragma once

#include "esp_err.h"
#include <stdbool.h>
#include <stdint.h>

/**
 * @brief LVGL 8.x port for the SPD2010 QSPI panel + touch.
 *
 * Provides the glue between LVGL and the hardware:
 *   - display flush callback  -> esp_lcd_panel_draw_bitmap (SPD2010)
 *   - touch read callback     -> spd2010_get_touch()
 *   - LVGL tick via esp_timer
 *
 * Requires the display to be initialized first (spd2010_init()).
 */

/** Stack size (bytes) for the LVGL handler task.
 *  12 KiB: image decoding (lodepng / sjpg over stdio) runs in LVGL timers
 *  (i.e. on this task's stack) when the photo preview page is used. */
#define LVGL_PORT_TASK_STACK_SIZE   (12 * 1024)
/** Priority for the LVGL handler task. */
#define LVGL_PORT_TASK_PRIORITY     2


/**
 * @brief FreeRTOS task entry: initialize the LCD + LVGL at startup.
 *
 * Calls lvgl_port_init() (which spins up its own handler task) and then
 * deletes itself.
 */

/**
 * @brief Initialize LVGL and register the display + touch drivers.
 *
 * Calls spd2010_init() if needed. Starts the tick timer and a task that
 * calls lv_timer_handler() periodically.
 *
 * @return ESP_OK on success.
 */
esp_err_t lvgl_port_init(void);

/** @brief Whether the LVGL port is initialized. */
bool lvgl_port_is_ready(void);

/** @brief Set display rotation in degrees (0 / 90 / 180 / 270).
 *         Uses LVGL software rotation so touch coordinates rotate too. */
void lvgl_port_set_rotation(uint16_t deg);

/** @brief Get current display rotation in degrees (0 / 90 / 180 / 270). */
uint16_t lvgl_port_get_rotation(void);

/* -------------------------------------------------------------------------
 * LVGL is NOT thread-safe. Any code (e.g. a CLI command) that touches LVGL
 * objects outside the internal LVGL task MUST wrap its calls in
 * lvgl_port_lock()/lvgl_port_unlock().
 * ------------------------------------------------------------------------- */
/** @brief Acquire the LVGL mutex (recursive). */
void lvgl_port_lock(void);
/** @brief Release the LVGL mutex. */
void lvgl_port_unlock(void);

/**
 * @brief Run the LVGL widget demo (lv_demo_widgets) on screen.
 *        Requires CONFIG_LV_USE_DEMO_WIDGETS.
 */
void lvgl_port_show_demo(void);

/**
 * @brief Show a simple boot/home screen (title + info + a button).
 *        Used at startup so the panel shows recognizable content.
 */
void lvgl_port_show_boot(void);

