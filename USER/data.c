#include "data.h"
#include "stmflash.h"
#include "delay.h"
#include <string.h>

/*
 * APP-A: 0x08002800..0x080077FF
 * APP-B: 0x08007800..0x0800C7FF
 * The three pages below are outside both YMODEM application partitions.
 */
#define SETTINGS_ADDR_1   0x0800C800U
#define SETTINGS_ADDR_2   0x0800CC00U
#define SETTINGS_ADDR_3   0x0800D000U
#define SETTINGS_MAGIC    0x4C454434U  /* "LED4" */
#define SETTINGS_VERSION  0x00010003U  /* v1.0.3: power-up outputs OFF */

typedef struct {
    uint32_t magic;
    uint32_t version;
    _SYS_DATA data;
    uint32_t checksum;
} settings_record_t;

_SYS_DATA sys_data;
_SYS_DATA sys_data_last;

static uint32_t settings_checksum(const settings_record_t *record)
{
    const uint8_t *p = (const uint8_t *)record;
    uint32_t sum = 0;
    uint32_t i;

    for (i = 0; i < sizeof(settings_record_t) - sizeof(record->checksum); i++) {
        sum = (sum << 5) - sum + p[i];
    }
    return sum;
}

static void settings_defaults(void)
{
    memset(&sys_data, 0, sizeof(sys_data));
    /* Safety default: all LED driver channels disabled at power-up. */
    sys_data.en1 = 0;
    sys_data.en2 = 0;
    sys_data.en3 = 0;
    sys_data.en4 = 0;
    sys_data.value1 = 0;
    sys_data.value2 = 0;
    sys_data.value3 = 0;
    sys_data.value4 = 0;
    memcpy(sys_data.version, "V1.0.3-SPJK", 12);
}

static void settings_clamp(void)
{
    if (sys_data.value1 > 1000U) sys_data.value1 = 1000U;
    if (sys_data.value2 > 1000U) sys_data.value2 = 1000U;
    if (sys_data.value3 > 1000U) sys_data.value3 = 1000U;
    if (sys_data.value4 > 1000U) sys_data.value4 = 1000U;
    sys_data.en1 = sys_data.en1 ? 1U : 0U;
    sys_data.en2 = sys_data.en2 ? 1U : 0U;
    sys_data.en3 = sys_data.en3 ? 1U : 0U;
    sys_data.en4 = sys_data.en4 ? 1U : 0U;
}

static uint8_t settings_read(uint32_t addr, settings_record_t *record)
{
    STMFLASH_Read(addr, (u16 *)record, (u16)(sizeof(*record) / 2U));
    return (record->magic == SETTINGS_MAGIC &&
            record->version == SETTINGS_VERSION &&
            record->checksum == settings_checksum(record));
}

static void settings_write_all(void)
{
    settings_record_t record;
    const uint32_t addrs[3] = {SETTINGS_ADDR_1, SETTINGS_ADDR_2, SETTINGS_ADDR_3};
    uint8_t i;

    memset(&record, 0, sizeof(record));
    record.magic = SETTINGS_MAGIC;
    record.version = SETTINGS_VERSION;
    record.data = sys_data;
    record.checksum = settings_checksum(&record);

    for (i = 0; i < 3U; i++) {
        STMFLASH_Write(addrs[i], (u16 *)&record, (u16)(sizeof(record) / 2U));
    }
}

void data_save_init(void)
{
    settings_record_t record;
    const uint32_t addrs[3] = {SETTINGS_ADDR_1, SETTINGS_ADDR_2, SETTINGS_ADDR_3};
    uint8_t i;
    uint8_t valid = 0;

    for (i = 0; i < 3U; i++) {
        if (settings_read(addrs[i], &record)) {
            sys_data = record.data;
            valid = 1;
            break;
        }
    }

    if (!valid) {
        settings_defaults();
        settings_write_all();
    }

    settings_clamp();
    sys_data_last = sys_data;
}

void save_data_loop(void)
{
    static uint32_t last_save = 0;
    uint32_t now = Get_Tick();

    if ((now - last_save < 2000U) && (now >= last_save)) {
        return;
    }
    last_save = now;

    settings_clamp();
    if (memcmp(&sys_data_last, &sys_data, sizeof(sys_data)) != 0) {
        settings_write_all();
        sys_data_last = sys_data;
    }
}
