#ifndef __CHIP_ID_H
#define __CHIP_ID_H

#include <stdint.h>

/*
 * STM32F10x 96-bit 唯一设备 ID, 物理基址 0x1FFFF7E8
 *   uid[0] @ 0x1FFFF7E8
 *   uid[1] @ 0x1FFFF7EC
 *   uid[2] @ 0x1FFFF7F0
 */
#define STM32_UID_BASE   0x1FFFF7E8UL

void     chip_id_get(uint8_t *id12);                    /* 输出 12 字节原始 UID    */
void     chip_id_to_string(char *str, uint16_t buf_sz); /* 输出 24 字符 HEX 字符串 */
uint32_t chip_id_generate_device_id(void);              /* 异或折叠成 32bit 设备号 */

#endif
