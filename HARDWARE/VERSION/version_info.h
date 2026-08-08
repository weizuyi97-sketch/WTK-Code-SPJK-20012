#ifndef __VERSION_INFO_H
#define __VERSION_INFO_H

#include <stdint.h>

/*
 * 系统版本/硬件版本/Boot 版本约定:
 *   - 软件版本号沿用 param_storage 的 DEFAULT_VERSION (Flash 参数区中可被运行时覆盖)
 *   - 硬件版本号: 编译期常量 (HARD_VERSION_STRING)
 *   - Boot  版本号: 由 bootloader 项目通过链接器 section 写入 Flash 固定地址
 *                  BOOT_VERSION_FLASH_ADDR (0x08001800).
 *                  本应用程序只读取该地址, 不在该位置放置任何数据.
 *                  若 bootloader 未烧录或该地址被应用代码占用, 读取函数会返回
 *                  "BOOT_INVALID" 作为警示.
 *   - 字符串长度上限 24 字节 (含结束符), 对应 Modbus 寄存器 12 个 (24 字节).
 */

#define VERSION_STR_LEN         24
#define BOARD_NAME_MAX_LEN      VERSION_STR_LEN

#define HARD_VERSION_STRING     "HW-V1.0.1-20260623"

/* Boot 版本号 Flash 锚点地址 (与 bootloader 项目约定一致, 只读) */
#define BOOT_VERSION_FLASH_ADDR 0x08001800UL

/* 获取 Boot 版本字符串:
 *   从 Flash 地址 BOOT_VERSION_FLASH_ADDR 读取最多 BOARD_NAME_MAX_LEN-1 字节,
 *   遇到 \0 / 0xFF / 不可打印字符即截断. 若 Flash 内容无效则填 "BOOT_INVALID".
 */
void version_get_boot_string(char *str, uint16_t buf_sz);

/* 获取设备序列号字符串 (基于芯片唯一 ID, 24 字符 HEX), 输出到 str(<=24 字节) */
void version_get_sn_string(char *str, uint16_t buf_sz);

#endif
