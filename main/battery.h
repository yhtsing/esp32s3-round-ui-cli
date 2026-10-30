#pragma once

#include <stdint.h>

/**
 * @brief Battery / power management.
 *
 * Power control:
 * KEY_BAT is an input (active low). If it reads 0 at startup this is a
 * battery-powered boot, so BAT_CONTROL is driven high to latch the power on.
 * KEY_BAT is then polled; if it stays low for longer than 6s the board is
 * being powered off, so BAT_CONTROL is driven low and the task ends.
 *
 * Voltage monitoring:
 * The battery voltage is sampled on BAT_ADC_GPIO via the ADC oneshot driver,
 * converted with the eFuse calibration scheme and scaled by an external
 * resistor divider (BAT_ADC_DIVIDER_RATIO).
 */

/** GPIO connected to the battery power key (input, active low). */
#define KEY_BAT_GPIO         6
/** GPIO that latches/controls the battery power (output). */
#define BAT_CONTROL_GPIO     7
/** GPIO (ADC input) used to measure the battery voltage. */
#define BAT_ADC_GPIO         8

/**
 * External resistor divider ratio: battery_voltage = adc_voltage * ratio.
 * e.g. if the ADC pin sees battery/2 (two equal resistors), set this to 2.0.
 */
#define BAT_ADC_DIVIDER_RATIO   0.003f

/** Stack size (bytes) for the battery task. */
#define BAT_TASK_STACK_SIZE  4096
/** Priority for the battery task. */
#define BAT_TASK_PRIORITY    2

/**
 * @brief FreeRTOS task entry implementing the battery power + voltage logic.
 *
 * Configures KEY_BAT as input and BAT_CONTROL as output, latches power on if
 * this is a battery boot, periodically samples the battery voltage and powers
 * off after KEY_BAT has been held low for the configured time.
 */
void battery_task(void *arg);

/**
 * @brief Read the current battery voltage in millivolts.
 *
 * Uses the ADC oneshot driver and eFuse calibration, then applies
 * BAT_ADC_DIVIDER_RATIO. Initializes the ADC on first call.
 *
 * @return battery voltage in mV, or -1 on error.
 */
int battery_read_voltage_mv(void);

/**
 * @brief Register the "bat" CLI command (vget).
 *        Call after the console REPL environment has been created.
 */
void battery_register_commands(void);
