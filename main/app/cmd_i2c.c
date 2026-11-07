/*
 * cmd_i2c.c - "i2c" 串口命令
 * ============================================================================
 * 作用：
 *   在串口终端里手动操作 I2C 总线，用于调试板子上的 I2C 设备
 *   （RTC、IO 扩展器、触摸芯片、IMU 等）。
 *
 * 支持子命令：
 *   i2c scan                         扫描 0x08..0x77，列出应答的设备地址
 *   i2c read  <addr> <reg> <len>     从设备读若干字节
 *   i2c write <addr> <reg> <val>     向设备某寄存器写一个字节
 *
 * 分层说明：
 *   本文件只负责“命令行解析”；真正的 I2C 收发在 drivers/i2c_bus.c 里，
 *   通过 i2c_bus_probe/read/write 这几个公共 API 调用。
 * ============================================================================
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "esp_err.h"

#include "commands.h"
#include "i2c_bus.h"

/*
 * cmd_i2c - "i2c" 命令的处理函数。
 *
 * argc/argv 是 esp_console 传进来的原始参数：argv[0] 是命令名 "i2c"，
 * argv[1] 是子命令（scan/read/write），后面是各自需要的参数。
 *
 * 返回值：0 表示成功，非 0 表示失败（会显示在终端上）。
 */
static int cmd_i2c(int argc, char **argv)
{
    /* 没有子命令：打印用法并以失败返回 */
    if (argc < 2) {
        printf("Usage: i2c <scan|read|write> ...\r\n");
        printf("  i2c scan\r\n");
        printf("  i2c read  <addr> <reg> <len>\r\n");
        printf("  i2c write <addr> <reg> <val>\r\n");
        return 1;
    }

    const char *sub = argv[1];   /* 子命令字符串 */

    /* ---- i2c scan：逐个地址探测 ---- */
    if (strcmp(sub, "scan") == 0) {
        /* 先确保总线已初始化，否则直接报错 */
        if (i2c_bus_get() == NULL) {
            printf("i2c bus init failed\r\n");
            return 1;
        }
        printf("Scanning I2C bus 0x08..0x77 ...\r\n");
        int found = 0;
        /* 0x08..0x77 是 7 位地址的常规范围，逐个探测是否有设备应答 */
        for (uint8_t addr = 0x08; addr < 0x78; addr++) {
            if (i2c_bus_probe(addr) == ESP_OK) {
                printf("  found device at 0x%02X\r\n", addr);
                found++;
            }
        }
        printf("%d device(s) found\r\n", found);
        return 0;
    }

    /* ---- i2c read <addr> <reg> <len> ---- */
    if (strcmp(sub, "read") == 0) {
        if (argc < 5) {
            printf("Usage: i2c read <addr> <reg> <len>\r\n");
            return 1;
        }
        int addr = (int)strtol(argv[2], NULL, 0);   /* 基址 0：支持 0x 十六进制 */
        int reg  = (int)strtol(argv[3], NULL, 0);
        int len  = (int)strtol(argv[4], NULL, 0);
        /* 长度限制在 1..256，避免栈上缓冲区溢出 */
        if (len <= 0 || len > 256) {
            printf("Invalid length: %d (1..256)\r\n", len);
            return 1;
        }
        uint8_t buf[256];
        esp_err_t err = i2c_bus_read((uint16_t)addr, (uint8_t)reg, buf, (size_t)len);
        if (err != ESP_OK) {
            printf("i2c read failed: %s\r\n", esp_err_to_name(err));
            return 1;
        }
        /* 以十六进制逐字节打印读取结果 */
        printf("Read %d byte(s) from 0x%02X reg 0x%02X:", len, addr, reg);
        for (int i = 0; i < len; i++) {
            printf(" %02X", buf[i]);
        }
        printf("\r\n");
        return 0;
    }

    /* ---- i2c write <addr> <reg> <val> ---- */
    if (strcmp(sub, "write") == 0) {
        if (argc < 5) {
            printf("Usage: i2c write <addr> <reg> <val>\r\n");
            return 1;
        }
        int addr = (int)strtol(argv[2], NULL, 0);
        int reg  = (int)strtol(argv[3], NULL, 0);
        int val  = (int)strtol(argv[4], NULL, 0);
        esp_err_t err = i2c_bus_write((uint16_t)addr, (uint8_t)reg, (uint8_t)val);
        if (err != ESP_OK) {
            printf("i2c write failed: %s\r\n", esp_err_to_name(err));
            return 1;
        }
        printf("Wrote 0x%02X to 0x%02X reg 0x%02X\r\n",
               (uint8_t)val, addr, (uint8_t)reg);
        return 0;
    }

    /* 子命令不认识 */
    printf("Unknown i2c subcommand '%s' (use scan|read|write)\r\n", sub);
    return 1;
}

/* 命令描述表：把 "i2c" 这个名字、帮助文本、处理函数交给 CLI 框架。
 * 本命令不使用 argtable 参数解析（直接在 cmd_i2c 里读 argv），
 * 所以 args=NULL、nargs=0。 */
static const cli_cmd_desc_t i2c_commands[] = {
    { "i2c", "I2C master: scan | read <addr> <reg> <len> | write <addr> <reg> <val>",
      cmd_i2c, NULL, 0 },
};

/* 由 framework/cli.c 调用：把上面的命令表注册到控制台。 */
void i2c_register_commands(void)
{
    cli_register_commands(i2c_commands, sizeof(i2c_commands) / sizeof(i2c_commands[0]));
}
