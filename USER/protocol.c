#include "protocol.h"
#include "data.h"
#include "lis3dh.h"
#include "rs485.h"
#include "stm32f10x.h"
#include <string.h>

extern uint16_t g_adc_value;
extern uint16_t g_light_raw;
extern uint16_t g_temp_raw;
extern uint16_t g_adc_24v_raw;
extern uint16_t g_adc_5v_raw;
extern uint16_t g_temp_value;
extern uint16_t g_24v_mv;
extern uint16_t g_5v_mv;
extern uint16_t g_vdda_mv;
extern uint32_t g_led_flag;

typedef struct {
    char data[512];
    uint16_t len;
} json_builder_t;

static void jb_text(json_builder_t *b, const char *s)
{
    while (*s && b->len < sizeof(b->data) - 1U) {
        b->data[b->len++] = *s++;
    }
}

static void jb_uint(json_builder_t *b, uint32_t value)
{
    char digits[10];
    uint8_t count = 0;

    do {
        digits[count++] = (char)('0' + value % 10U);
        value /= 10U;
    } while (value && count < sizeof(digits));

    while (count && b->len < sizeof(b->data) - 1U) {
        b->data[b->len++] = digits[--count];
    }
}

static void jb_int(json_builder_t *b, int32_t value)
{
    if (value < 0) {
        jb_text(b, "-");
        jb_uint(b, (uint32_t)(-value));
    } else {
        jb_uint(b, (uint32_t)value);
    }
}

static void jb_field_u(json_builder_t *b, const char *name, uint32_t value)
{
    jb_text(b, ",\"");
    jb_text(b, name);
    jb_text(b, "\":");
    jb_uint(b, value);
}

static void jb_field_i(json_builder_t *b, const char *name, int32_t value)
{
    jb_text(b, ",\"");
    jb_text(b, name);
    jb_text(b, "\":");
    jb_int(b, value);
}

static void send_begin(json_builder_t *b, const char *command)
{
    b->len = 0;
    jb_text(b, "{\"command\":\"");
    jb_text(b, command);
    jb_text(b, "\"");
}

static void send_end(json_builder_t *b)
{
    jb_text(b, "}\r\n");
    b->data[b->len] = 0;
    RS485_SendData((uint8_t *)b->data, b->len);
}

static uint8_t json_get_u16(const char *json, const char *key, uint16_t *out)
{
    const char *p = strstr(json, key);
    uint32_t value = 0;

    if (!p) return 0;
    p += strlen(key);
    while (*p == ' ' || *p == '\t' || *p == '\"' || *p == ':') p++;
    if (*p < '0' || *p > '9') return 0;

    while (*p >= '0' && *p <= '9') {
        value = value * 10U + (uint32_t)(*p++ - '0');
        if (value > 65535U) value = 65535U;
    }
    *out = (uint16_t)value;
    return 1;
}

static void append_pwm(json_builder_t *b)
{
    jb_field_u(b, "value1", sys_data.value1);
    jb_field_u(b, "value2", sys_data.value2);
    jb_field_u(b, "value3", sys_data.value3);
    jb_field_u(b, "value4", sys_data.value4);
    jb_field_u(b, "en1", sys_data.en1);
    jb_field_u(b, "en2", sys_data.en2);
    jb_field_u(b, "en3", sys_data.en3);
    jb_field_u(b, "en4", sys_data.en4);
}

static void append_sensors(json_builder_t *b)
{
    lis3dh_data_t *lis = LIS3DH_GetData();

    jb_field_u(b, "illuminance", g_adc_value);
    jb_field_u(b, "light_raw", g_light_raw);
    jb_field_u(b, "temperature", g_temp_value);
    jb_field_u(b, "temp_raw", g_temp_raw);
    jb_field_u(b, "v24_mv", g_24v_mv);
    jb_field_u(b, "v5_mv", g_5v_mv);
    jb_field_u(b, "vdda_mv", g_vdda_mv);
    jb_field_u(b, "lis_online", LIS3DH_IsOnline());
    jb_field_i(b, "accel_x", lis->accel_x);
    jb_field_i(b, "accel_y", lis->accel_y);
    jb_field_i(b, "accel_z", lis->accel_z);
    jb_field_i(b, "angle_x", lis->angle_x);
    jb_field_i(b, "angle_y", lis->angle_y);
    jb_field_i(b, "angle_z", lis->angle_z);
}

void Protocol_ProcessJson(const uint8_t *json_data)
{
    const char *json = (const char *)json_data;
    json_builder_t response;
    uint16_t value;
    uint8_t reset_after_send = 0;

    g_led_flag = 1;

    if (strstr(json, "\"get_status\"")) {
        send_begin(&response, "get_status");
        append_pwm(&response);
        append_sensors(&response);
    } else if (strstr(json, "\"get_illuminance\"")) {
        send_begin(&response, "get_illuminance");
        jb_field_u(&response, "value", g_adc_value);
        jb_field_u(&response, "raw", g_light_raw);
    } else if (strstr(json, "\"get_temperature\"")) {
        send_begin(&response, "get_temperature");
        jb_field_u(&response, "value", g_temp_value);
        jb_field_u(&response, "raw", g_temp_raw);
    } else if (strstr(json, "\"get_voltage\"")) {
        send_begin(&response, "get_voltage");
        jb_field_u(&response, "v24_mv", g_24v_mv);
        jb_field_u(&response, "v5_mv", g_5v_mv);
        jb_field_u(&response, "vdda_mv", g_vdda_mv);
        jb_field_u(&response, "adc24_raw", g_adc_24v_raw);
        jb_field_u(&response, "adc5_raw", g_adc_5v_raw);
    } else if (strstr(json, "\"get_lis_value\"")) {
        send_begin(&response, "get_lis_value");
        append_sensors(&response);
    } else if (strstr(json, "\"get_pwm_value\"")) {
        send_begin(&response, "get_pwm_value");
        append_pwm(&response);
    } else if (strstr(json, "\"set_pwm_value\"") ||
               strstr(json, "\"set_pwm_save_value\"")) {
        if (json_get_u16(json, "value1", &value)) { sys_data.value1 = value > 1000U ? 1000U : value; sys_data.en1 = (sys_data.value1 >= 100U) ? 1U : 0U; }
        if (json_get_u16(json, "value2", &value)) { sys_data.value2 = value > 1000U ? 1000U : value; sys_data.en2 = (sys_data.value2 >= 100U) ? 1U : 0U; }
        if (json_get_u16(json, "value3", &value)) { sys_data.value3 = value > 1000U ? 1000U : value; sys_data.en3 = (sys_data.value3 >= 100U) ? 1U : 0U; }
        if (json_get_u16(json, "value4", &value)) { sys_data.value4 = value > 1000U ? 1000U : value; sys_data.en4 = (sys_data.value4 >= 100U) ? 1U : 0U; }
        if (json_get_u16(json, "en1", &value)) sys_data.en1 = value ? 1U : 0U;
        if (json_get_u16(json, "en2", &value)) sys_data.en2 = value ? 1U : 0U;
        if (json_get_u16(json, "en3", &value)) sys_data.en3 = value ? 1U : 0U;
        if (json_get_u16(json, "en4", &value)) sys_data.en4 = value ? 1U : 0U;
        send_begin(&response, "set_pwm_value");
        append_pwm(&response);
    } else if (strstr(json, "\"reset\"")) {
        send_begin(&response, "reset");
        reset_after_send = 1;
    } else {
        send_begin(&response, "error");
        jb_field_u(&response, "code", 1);
    }

    send_end(&response);
    if (reset_after_send) NVIC_SystemReset();
}
