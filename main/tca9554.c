#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "esp_log.h"
#include "driver/i2c_master.h"

#include "commands.h"
#include "i2c_bus.h"
#include "tca9554.h"

static const char *TAG = "tca9554";

static i2c_master_dev_handle_t s_dev;

static esp_err_t tca_dev(void)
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
        .device_address = TCA9554_I2C_ADDR,
        .scl_speed_hz = I2C_BUS_DEFAULT_SPEED,
    };
    esp_err_t err = i2c_master_bus_add_device(bus, &cfg, &s_dev);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "add device failed: %s", esp_err_to_name(err));
        s_dev = NULL;
    }
    return err;
}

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

esp_err_t tca9554_write_reg(uint8_t reg, uint8_t val)
{
    if (tca_dev() != ESP_OK) {
        return ESP_FAIL;
    }
    uint8_t buf[2] = { reg, val };
    return i2c_master_transmit(s_dev, buf, sizeof(buf), I2C_BUS_TIMEOUT_MS);
}

esp_err_t tca9554_set_config(uint8_t config)
{
    return tca9554_write_reg(TCA9554_REG_CONFIG, config);
}

esp_err_t tca9554_write_output(uint8_t value)
{
    return tca9554_write_reg(TCA9554_REG_OUTPUT, value);
}

esp_err_t tca9554_read_input(uint8_t *val)
{
    return tca9554_read_reg(TCA9554_REG_INPUT, val);
}

esp_err_t tca9554_set_mode(uint8_t pin, bool input)
{
    if (pin < 1 || pin > 8) {
        return ESP_ERR_INVALID_ARG;
    }
    uint8_t cfg;
    esp_err_t err = tca9554_read_reg(TCA9554_REG_CONFIG, &cfg);
    if (err != ESP_OK) {
        return err;
    }
    uint8_t bit = (uint8_t)(1u << (pin - 1));
    if (input) {
        cfg |= bit;
    } else {
        cfg &= (uint8_t)~bit;
    }
    return tca9554_set_config(cfg);
}

esp_err_t tca9554_set_level(uint8_t pin, bool level)
{
    if (pin < 1 || pin > 8) {
        return ESP_ERR_INVALID_ARG;
    }
    uint8_t out;
    esp_err_t err = tca9554_read_reg(TCA9554_REG_OUTPUT, &out);
    if (err != ESP_OK) {
        return err;
    }
    uint8_t bit = (uint8_t)(1u << (pin - 1));
    if (level) {
        out |= bit;
    } else {
        out &= (uint8_t)~bit;
    }
    return tca9554_write_output(out);
}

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

esp_err_t tca9554_init(void)
{
    /* All pins output, outputs low. */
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

/* ------------------------------------------------------------------ */
/* exio <init|mode|set|get|read|write|dump> ... test command           */
/* ------------------------------------------------------------------ */
static int cmd_exio(int argc, char **argv)
{
    if (argc < 2) {
        printf("Usage: exio <cmd> ...\r\n");
        printf("  exio init                    all pins output, low\r\n");
        printf("  exio mode <pin1-8> <in|out>  set pin direction\r\n");
        printf("  exio set <pin1-8> <0|1>      set output level\r\n");
        printf("  exio get <pin1-8>            read input level\r\n");
        printf("  exio read                    read input register\r\n");
        printf("  exio write <0x00-0xFF>       write output register\r\n");
        printf("  exio dump                    dump config/output/input regs\r\n");
        return 1;
    }

    const char *sub = argv[1];
    esp_err_t err;

    if (strcmp(sub, "init") == 0) {
        err = tca9554_init();
        if (err != ESP_OK) {
            printf("exio: init failed: %s\r\n", esp_err_to_name(err));
            return 1;
        }
        printf("exio: init ok\r\n");
        return 0;
    }

    if (strcmp(sub, "mode") == 0) {
        if (argc < 4) {
            printf("Usage: exio mode <pin1-8> <in|out>\r\n");
            return 1;
        }
        int pin = (int)strtol(argv[2], NULL, 0);
        bool input = (strcmp(argv[3], "in") == 0);
        err = tca9554_set_mode((uint8_t)pin, input);
        if (err != ESP_OK) {
            printf("exio: mode failed: %s\r\n", esp_err_to_name(err));
            return 1;
        }
        printf("exio: pin %d -> %s\r\n", pin, input ? "input" : "output");
        return 0;
    }

    if (strcmp(sub, "set") == 0) {
        if (argc < 4) {
            printf("Usage: exio set <pin1-8> <0|1>\r\n");
            return 1;
        }
        int pin = (int)strtol(argv[2], NULL, 0);
        bool level = (strtol(argv[3], NULL, 0) != 0);
        err = tca9554_set_level((uint8_t)pin, level);
        if (err != ESP_OK) {
            printf("exio: set failed: %s\r\n", esp_err_to_name(err));
            return 1;
        }
        printf("exio: pin %d = %d\r\n", pin, level ? 1 : 0);
        return 0;
    }

    if (strcmp(sub, "get") == 0) {
        if (argc < 3) {
            printf("Usage: exio get <pin1-8>\r\n");
            return 1;
        }
        int pin = (int)strtol(argv[2], NULL, 0);
        bool level = false;
        err = tca9554_get_level((uint8_t)pin, &level);
        if (err != ESP_OK) {
            printf("exio: get failed: %s\r\n", esp_err_to_name(err));
            return 1;
        }
        printf("exio: pin %d = %d\r\n", pin, level ? 1 : 0);
        return 0;
    }

    if (strcmp(sub, "read") == 0) {
        uint8_t v = 0;
        err = tca9554_read_input(&v);
        if (err != ESP_OK) {
            printf("exio: read failed: %s\r\n", esp_err_to_name(err));
            return 1;
        }
        printf("exio: input = 0x%02X\r\n", v);
        return 0;
    }

    if (strcmp(sub, "write") == 0) {
        if (argc < 3) {
            printf("Usage: exio write <0x00-0xFF>\r\n");
            return 1;
        }
        uint8_t v = (uint8_t)strtol(argv[2], NULL, 0);
        err = tca9554_write_output(v);
        if (err != ESP_OK) {
            printf("exio: write failed: %s\r\n", esp_err_to_name(err));
            return 1;
        }
        printf("exio: output = 0x%02X\r\n", v);
        return 0;
    }

    if (strcmp(sub, "dump") == 0) {
        uint8_t cfg = 0, out = 0, in = 0;
        if (tca9554_read_reg(TCA9554_REG_CONFIG, &cfg) != ESP_OK ||
            tca9554_read_reg(TCA9554_REG_OUTPUT, &out) != ESP_OK ||
            tca9554_read_reg(TCA9554_REG_INPUT, &in) != ESP_OK) {
            printf("exio: dump failed\r\n");
            return 1;
        }
        printf("exio: config=0x%02X output=0x%02X input=0x%02X\r\n", cfg, out, in);
        return 0;
    }

    printf("Unknown exio subcommand '%s' (use init|mode|set|get|read|write|dump)\r\n", sub);
    return 1;
}

static const cli_cmd_desc_t tca9554_commands[] = {
    { "exio", "TCA9554 expander: init|mode|set|get|read|write|dump", cmd_exio, NULL, 0 },
};

void tca9554_register_commands(void)
{
    cli_register_commands(tca9554_commands,
                          sizeof(tca9554_commands) / sizeof(tca9554_commands[0]));
}
