/*
 * cmd_exio.c - "exio" 串口命令（TCA9554 IO 扩展器）
 * ============================================================================
 * TCA9554 是一颗 I2C 转 8 路 GPIO 的扩展芯片；板子上的很多控制线
 * （屏幕复位、触摸复位、SD 卡检测、IMU 中断等）都接在它上面。
 *
 * 命令用法：
 *   exio init                    全部引脚设为输出、输出低
 *   exio mode <pin1-8> <in|out>  设置某个引脚方向
 *   exio set  <pin1-8> <0|1>     设置输出电平
 *   exio get  <pin1-8>           读输入电平
 *   exio read                    读整个输入寄存器
 *   exio write <0x00-0xFF>       写整个输出寄存器
 *   exio dump                    打印 config/output/input 三个寄存器
 *
 * 硬件读写在 drivers/tca9554.c，本文件只做命令解析。
 * ============================================================================
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "esp_err.h"

#include "commands.h"
#include "tca9554.h"

/* exio <init|mode|set|get|read|write|dump> ... */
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

    const char *sub = argv[1];   /* 子命令字符串 */
    esp_err_t err;               /* 存放各硬件调用的返回码 */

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

/* "exio" 命令描述表。 */
static const cli_cmd_desc_t tca9554_commands[] = {
    { "exio", "TCA9554 expander: init|mode|set|get|read|write|dump", cmd_exio, NULL, 0 },
};

/* 由 framework/cli.c 调用，注册 "exio" 命令。 */
void tca9554_register_commands(void)
{
    cli_register_commands(tca9554_commands,
                          sizeof(tca9554_commands) / sizeof(tca9554_commands[0]));
}
