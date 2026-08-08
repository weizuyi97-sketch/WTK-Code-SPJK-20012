#include "version_info.h"
#include "chip_id.h"
#include <string.h>

/**
 * @brief 从 Flash 固定地址 BOOT_VERSION_FLASH_ADDR (0x08001800) 读取 Boot 版本字符串
 * @details 该地址的内容由 bootloader 项目通过链接器 section 写入,
 *          本应用程序只做 "只读" 访问, 不在该位置放置任何数据.
 *          解析规则:
 *            - 只接受可打印 ASCII (0x20~0x7E)
 *            - 遇到 '\0' / 0xFF / 不可打印字符即截断
 *            - 若首字符不合法(说明 bootloader 未烧录或地址被应用代码占用),
 *              则返回 "BOOT_INVALID" 作为警示, 便于上位机识别异常.
 */
void version_get_boot_string(char *str, uint16_t buf_sz)
{
    const volatile char *flash_str = (const volatile char *)BOOT_VERSION_FLASH_ADDR;
    uint16_t i;
    uint16_t limit;
    char first;

    if (str == NULL || buf_sz == 0) {
        return;
    }
    memset(str, 0, buf_sz);

    first = flash_str[0];
    if (first < 0x20 || first > 0x7E) {
        /* Flash 未写入 / bootloader 未刷入 / 地址被代码占用 — 一概视为无效 */
        strncpy(str, "BOOT_INVALID", buf_sz - 1);
        return;
    }

    limit = (buf_sz - 1 < BOARD_NAME_MAX_LEN) ? (buf_sz - 1) : BOARD_NAME_MAX_LEN;
    for (i = 0; i < limit; i++) {
        char c = flash_str[i];
        if (c == '\0' || c == (char)0xFF) {
            break;
        }
        if (c < 0x20 || c > 0x7E) {
            break;
        }
        str[i] = c;
    }
    str[i] = '\0';
}

void version_get_sn_string(char *str, uint16_t buf_sz)
{
    if (str == NULL || buf_sz == 0) {
        return;
    }
    memset(str, 0, buf_sz);
    chip_id_to_string(str, buf_sz);
		
		int len = strlen(str);
		if( len > 18 )
		{
			int i;
			for( i = 0;  i< 18 ; i++)
			{
				str[i]=str[i+len-18];
			}
			str[i]=0;
		}
		
}
