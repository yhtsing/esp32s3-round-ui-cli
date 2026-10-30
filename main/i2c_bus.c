#include "esp_log.h"
#include "driver/i2c_master.h"

#include "i2c_bus.h"

static const char *TAG = "i2c_bus";

static i2c_master_bus_handle_t s_bus;

i2c_master_bus_handle_t i2c_bus_get(void)
{
    if (s_bus != NULL) {
        return s_bus;
    }

    i2c_master_bus_config_t cfg = {
        .i2c_port = I2C_BUS_PORT,
        .sda_io_num = I2C_BUS_SDA_GPIO,
        .scl_io_num = I2C_BUS_SCL_GPIO,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    esp_err_t err = i2c_new_master_bus(&cfg, &s_bus);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "i2c bus init failed: %s", esp_err_to_name(err));
        s_bus = NULL;
        return NULL;
    }
    ESP_LOGI(TAG, "I2C bus ready: port=%d SDA=%d SCL=%d",
             I2C_BUS_PORT, I2C_BUS_SDA_GPIO, I2C_BUS_SCL_GPIO);
    return s_bus;
}
