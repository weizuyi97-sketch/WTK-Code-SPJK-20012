#include "chip_id.h"
#include <stdio.h>
#include <string.h>

void chip_id_get(uint8_t *id12)
{
    uint32_t *uid = (uint32_t *)STM32_UID_BASE;
    uint32_t v0 = uid[0];
    uint32_t v1 = uid[1];
    uint32_t v2 = uid[2];

    /* 大端序展开 */
    id12[0]  = (uint8_t)(v0 >> 24);
    id12[1]  = (uint8_t)(v0 >> 16);
    id12[2]  = (uint8_t)(v0 >> 8);
    id12[3]  = (uint8_t)(v0);

    id12[4]  = (uint8_t)(v1 >> 24);
    id12[5]  = (uint8_t)(v1 >> 16);
    id12[6]  = (uint8_t)(v1 >> 8);
    id12[7]  = (uint8_t)(v1);

    id12[8]  = (uint8_t)(v2 >> 24);
    id12[9]  = (uint8_t)(v2 >> 16);
    id12[10] = (uint8_t)(v2 >> 8);
    id12[11] = (uint8_t)(v2);
}

void chip_id_to_string(char *str, uint16_t buf_sz)
{
    uint8_t id[12];
    int i;
    int pos = 0;

    if (str == NULL || buf_sz == 0) {
        return;
    }
    chip_id_get(id);

    /* SN 生成长度限制为 24 字符 (12 字节 * 2hex), 最后补 '\0' */
    for (i = 0; i < 12 && (pos + 2) < (int)buf_sz; i++) {
        pos += sprintf(&str[pos], "%02X", id[i]);
    }
    if (pos < (int)buf_sz) {
        str[pos] = '\0';
    } else {
        str[buf_sz - 1] = '\0';
    }
}

uint32_t chip_id_generate_device_id(void)
{
    uint32_t *uid = (uint32_t *)STM32_UID_BASE;
    uint32_t devid = uid[0] ^ uid[1] ^ uid[2];
    if (devid == 0) {
        devid = uid[0];
    }
    return devid;
}
