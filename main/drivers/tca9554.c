/*
 * tca9554.c - TCA9554 I2C 转 8 路 GPIO 扩展器驱动
 * ============================================================================
 * 芯片提供 3 个关键寄存器：
 *   CONFIG：方向（某位=1 输入，0 输出）
 *   OUTPUT：输出电平
 *   INPUT ：输入电平（只读）
 *
 * 板子上的屏幕复位、触摸复位、SD 卡检测、IMU 中断等线都接在这里。
 * 本文件只提供读寄存器 / 写寄存器 / 设方向 / 设电平 / 读电平这些 API。
 * ============================================================================
 */

#include <stdio.h>
#include <string.h>

#include "esp_log.h"
#include "driver/i2c_master.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

#include "i2c_bus.h"
#include "tca9554.h"

static const char *TAG = "tca9554";

static i2c_master_dev_handle_t s_dev;   /* 本芯片在共享总线上的设备句柄 */
static portMUX_TYPE s_mutex_spinlock = portMUX_INITIALIZER_UNLOCKED;
static SemaphoreHandle_t s_tca_mutex;

static SemaphoreHandle_t tca_mutex(void)
{
    if (s_tca_mutex != NULL) {
        return s_tca_mutex;
    }
    SemaphoreHandle_t m = xSemaphoreCreateMutex();
    if (m == NULL) {
        return NULL;
    }
    portENTER_CRITICAL(&s_mutex_spinlock);
    if (s_tca_mutex == NULL) {
        s_tca_mutex = m;
        m = NULL;
    }
    portEXIT_CRITICAL(&s_mutex_spinlock);
    if (m != NULL) {
        vSemaphoreDelete(m);
    }
    return s_tca_mutex;
}

/* 懒初始化：第一次使用时在本总线上添加 TCA9554 设备句柄。 */
static esp_err_t tca_dev(void)
{
    if (s_dev != NULL) {
        return ESP_OK;
    }
    SemaphoreHandle_t mtx = tca_mutex();
    if (mtx != NULL) {
        xSemaphoreTake(mtx, portMAX_DELAY);
    }
    esp_err_t err = ESP_OK;
    if (s_dev == NULL) {
        i2c_master_bus_handle_t bus = i2c_bus_get();
        if (bus == NULL) {
            err = ESP_FAIL;
        } else {
            i2c_device_config_t cfg = {
                .dev_addr_length = I2C_ADDR_BIT_LEN_7,
                .device_address = TCA9554_I2C_ADDR,
                .scl_speed_hz = I2C_BUS_DEFAULT_SPEED,
            };
            i2c_master_dev_handle_t dev = NULL;
            err = i2c_master_bus_add_device(bus, &cfg, &dev);
            if (err == ESP_OK) {
                s_dev = dev;
            } else {
                ESP_LOGE(TAG, "add device failed: %s", esp_err_to_name(err));
            }
        }
    }
    if (mtx != NULL) {
        xSemaphoreGive(mtx);
    }
    return err;
}

/* 读一个寄存器。 */
esp_err_t tca9554_read_reg(uint8_t reg, uint8_t *val)
{
    if (val == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    if (tca_dev() != ESP_OK) {
        return ESP_FAIL;
    }
    return i2c_master_transmit_receive(s_dev, &reg, 1, val, 1, I2C_BUS_TIMEOUT_MS);
}

/* 写一个寄存器。 */
esp_err_t tca9554_write_reg(uint8_t reg, uint8_t val)
{
    if (tca_dev() != ESP_OK) {
        return ESP_FAIL;
    }
    uint8_t buf[2] = { reg, val };
    return i2c_master_transmit(s_dev, buf, sizeof(buf), I2C_BUS_TIMEOUT_MS);
}

/* 写整个方向寄存器（1=输入，0=输出）。 */
esp_err_t tca9554_set_config(uint8_t config)
{
    return tca9554_write_reg(TCA9554_REG_CONFIG, config);
}

esp_err_t tca9554_write_output(uint8_t value)
{
    return tca9554_write_reg(TCA9554_REG_OUTPUT, value);
}

/* 读整个输入寄存器。 */
esp_err_t tca9554_read_input(uint8_t *val)
{
    return tca9554_read_reg(TCA9554_REG_INPUT, val);
}

/*
 * 设置某个引脚（1..8）的方向。
 * 做法：先读当前 CONFIG，再改对应位，最后写回（加锁保护读-改-写）。
 */
esp_err_t tca9554_set_mode(uint8_t pin, bool input)
{
    if (pin < 1 || pin > 8) {
        return ESP_ERR_INVALID_ARG;
    }
    if (tca_dev() != ESP_OK) {
        return ESP_FAIL;
    }
    SemaphoreHandle_t mtx = tca_mutex();
    if (mtx != NULL) {
        xSemaphoreTake(mtx, portMAX_DELAY);
    }
    uint8_t cfg;
    esp_err_t err = tca9554_read_reg(TCA9554_REG_CONFIG, &cfg);
    if (err == ESP_OK) {
        uint8_t bit = (uint8_t)(1u << (pin - 1));
        if (input) {
            cfg |= bit;
        } else {
            cfg &= (uint8_t)~bit;
        }
        err = tca9554_set_config(cfg);
    }
    if (mtx != NULL) {
        xSemaphoreGive(mtx);
    }
    return err;
}

/* 设置某个引脚（1..8）的输出电平（加锁保护读-改-写 OUTPUT 寄存器）。 */
esp_err_t tca9554_set_level(uint8_t pin, bool level)
{
    if (pin < 1 || pin > 8) {
        return ESP_ERR_INVALID_ARG;
    }
    if (tca_dev() != ESP_OK) {
        return ESP_FAIL;
    }
    SemaphoreHandle_t mtx = tca_mutex();
    if (mtx != NULL) {
        xSemaphoreTake(mtx, portMAX_DELAY);
    }
    uint8_t out;
    esp_err_t err = tca9554_read_reg(TCA9554_REG_OUTPUT, &out);
    if (err == ESP_OK) {
        uint8_t bit = (uint8_t)(1u << (pin - 1));
        if (level) {
            out |= bit;
        } else {
            out &= (uint8_t)~bit;
        }
        err = tca9554_write_output(out);
    }
    if (mtx != NULL) {
        xSemaphoreGive(mtx);
    }
    return err;
}

/* 读某个引脚（1..8）的输入电平。 */
esp_err_t tca9554_get_level(uint8_t pin, bool *level)
{
    if (pin < 1 || pin > 8 || level == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    uint8_t in;
    esp_err_t err = tca9554_read_input(&in);
    if (err != ESP_OK) {
        return err;
    }
    *level = (in >> (pin - 1)) & 0x01;
    return ESP_OK;
}

/* 初始化：所有引脚设为输出、输出低电平。 */
esp_err_t tca9554_init(void)
{
    /* 全部引脚设为输出（CONFIG=0），输出低电平（OUTPUT=0）。 */
    esp_err_t err = tca9554_write_output(0x00);
    if (err != ESP_OK) {
        return err;
    }
    err = tca9554_set_config(0x00);
    if (err == ESP_OK) {
        ESP_LOGI(TAG, "initialized (addr 0x%02X)", TCA9554_I2C_ADDR);
    }
    return err;
}

