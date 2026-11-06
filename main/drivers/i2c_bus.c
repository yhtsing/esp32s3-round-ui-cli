#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "esp_log.h"
#include "driver/i2c_master.h"

#include "commands.h"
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

/* ------------------------------------------------------------------ */
/* i2c <scan|read|write> command                                       */
/* ------------------------------------------------------------------ */
static int ensure_i2c_bus(void)
{
    return (i2c_bus_get() != NULL) ? 0 : -1;
}

/* Add a temporary device handle for the given 7-bit address. */
static i2c_master_dev_handle_t i2c_add_dev(uint16_t addr, uint32_t speed_hz)
{
    i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = addr,
        .scl_speed_hz = speed_hz,
    };
    i2c_master_dev_handle_t dev = NULL;
    if (i2c_master_bus_add_device(s_bus, &dev_cfg, &dev) != ESP_OK) {
        return NULL;
    }
    return dev;
}

static int i2c_do_scan(void)
{
    if (ensure_i2c_bus() != 0) {
        printf("i2c bus init failed\r\n");
        return 1;
    }

    printf("Scanning I2C bus 0x08..0x77 ...\r\n");
    int found = 0;
    for (uint8_t addr = 0x08; addr < 0x78; addr++) {
        if (i2c_master_probe(s_bus, addr, I2C_BUS_TIMEOUT_MS) == ESP_OK) {
            printf("  found device at 0x%02X\r\n", addr);
            found++;
        }
    }
    printf("%d device(s) found\r\n", found);
    return 0;
}

static int i2c_do_read(int addr, int reg, int len)
{
    if (len <= 0 || len > 256) {
        printf("Invalid length: %d (1..256)\r\n", len);
        return 1;
    }
    if (ensure_i2c_bus() != 0) {
        printf("i2c bus init failed\r\n");
        return 1;
    }

    i2c_master_dev_handle_t dev = i2c_add_dev((uint16_t)addr, I2C_BUS_DEFAULT_SPEED);
    if (dev == NULL) {
        printf("Failed to add device 0x%02X\r\n", addr);
        return 1;
    }

    uint8_t buf[256];
    uint8_t reg8 = (uint8_t)reg;
    esp_err_t err = i2c_master_transmit_receive(dev, &reg8, 1, buf, len, I2C_BUS_TIMEOUT_MS);

    if (err != ESP_OK) {
        printf("i2c read failed: %s\r\n", esp_err_to_name(err));
        i2c_master_bus_rm_device(dev);
        return 1;
    }

    printf("Read %d byte(s) from 0x%02X reg 0x%02X:", len, addr, reg);
    for (int i = 0; i < len; i++) {
        printf(" %02X", buf[i]);
    }
    printf("\r\n");
    i2c_master_bus_rm_device(dev);
    return 0;
}

static int i2c_do_write(int addr, int reg, int val)
{
    if (ensure_i2c_bus() != 0) {
        printf("i2c bus init failed\r\n");
        return 1;
    }

    i2c_master_dev_handle_t dev = i2c_add_dev((uint16_t)addr, I2C_BUS_DEFAULT_SPEED);
    if (dev == NULL) {
        printf("Failed to add device 0x%02X\r\n", addr);
        return 1;
    }

    uint8_t buf[2] = { (uint8_t)reg, (uint8_t)val };
    esp_err_t err = i2c_master_transmit(dev, buf, sizeof(buf), I2C_BUS_TIMEOUT_MS);
    if (err != ESP_OK) {
        printf("i2c write failed: %s\r\n", esp_err_to_name(err));
        i2c_master_bus_rm_device(dev);
        return 1;
    }

    printf("Wrote 0x%02X to 0x%02X reg 0x%02X\r\n", (uint8_t)val, addr, (uint8_t)reg);
    i2c_master_bus_rm_device(dev);
    return 0;
}

/*
 * i2c <scan|read|write> ...
 *   i2c scan
 *   i2c read  <addr> <reg> <len>
 *   i2c write <addr> <reg> <val>
 *
 * Arguments are parsed directly from argv; addr/reg/val/len accept decimal
 * or 0x-prefixed hexadecimal.
 */
static int cmd_i2c(int argc, char **argv)
{
    if (argc < 2) {
        printf("Usage: i2c <scan|read|write> ...\r\n");
        printf("  i2c scan\r\n");
        printf("  i2c read  <addr> <reg> <len>\r\n");
        printf("  i2c write <addr> <reg> <val>\r\n");
        return 1;
    }

    const char *sub = argv[1];

    if (strcmp(sub, "scan") == 0) {
        return i2c_do_scan();
    }

    if (strcmp(sub, "read") == 0) {
        if (argc < 5) {
            printf("Usage: i2c read <addr> <reg> <len>\r\n");
            return 1;
        }
        int addr = (int)strtol(argv[2], NULL, 0);
        int reg = (int)strtol(argv[3], NULL, 0);
        int len = (int)strtol(argv[4], NULL, 0);
        return i2c_do_read(addr, reg, len);
    }

    if (strcmp(sub, "write") == 0) {
        if (argc < 5) {
            printf("Usage: i2c write <addr> <reg> <val>\r\n");
            return 1;
        }
        int addr = (int)strtol(argv[2], NULL, 0);
        int reg = (int)strtol(argv[3], NULL, 0);
        int val = (int)strtol(argv[4], NULL, 0);
        return i2c_do_write(addr, reg, val);
    }

    printf("Unknown i2c subcommand '%s' (use scan|read|write)\r\n", sub);
    return 1;
}

static const cli_cmd_desc_t i2c_commands[] = {
    { "i2c", "I2C master: scan | read <addr> <reg> <len> | write <addr> <reg> <val>",
      cmd_i2c, NULL, 0 },
};

void i2c_register_commands(void)
{
    cli_register_commands(i2c_commands, sizeof(i2c_commands) / sizeof(i2c_commands[0]));
}
