#include "modbus_reg.h"
#include "rs485.h"
#include "data.h"
#include "lis3dh.h"
#include "stm32f10x.h"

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

static uint8_t g_modbus_slave_addr = MODBUS_SLAVE_ADDR_DEFAULT;

static uint16_t Modbus_CRC16(const uint8_t *buf, uint16_t len)
{
    uint16_t crc = 0xFFFF;
    uint16_t i;
    uint8_t j;

    for (i = 0; i < len; i++) {
        crc ^= buf[i];
        for (j = 0; j < 8; j++) {
            if (crc & 0x0001) {
                crc = (crc >> 1) ^ 0xA001;
            } else {
                crc >>= 1;
            }
        }
    }

    return crc;
}

static void Modbus_Send(uint8_t *buf, uint16_t len)
{
    uint16_t crc = Modbus_CRC16(buf, len);

    buf[len++] = (uint8_t)(crc & 0xFF);
    buf[len++] = (uint8_t)(crc >> 8);
    RS485_SendData(buf, len);
}

static void Modbus_SendException(uint8_t addr, uint8_t func, uint8_t code)
{
    uint8_t tx[5];

    tx[0] = addr;
    tx[1] = func | 0x80;
    tx[2] = code;
    Modbus_Send(tx, 3);
}

static uint16_t clamp1000(uint16_t value)
{
    return (value > 1000U) ? 1000U : value;
}

static void clamp_sys_data_local(void)
{
    sys_data.value1 = clamp1000((uint16_t)sys_data.value1);
    sys_data.value2 = clamp1000((uint16_t)sys_data.value2);
    sys_data.value3 = clamp1000((uint16_t)sys_data.value3);
    sys_data.value4 = clamp1000((uint16_t)sys_data.value4);
}

static uint16_t reg_read(uint16_t reg, uint8_t *ok)
{
    lis3dh_data_t *lis = LIS3DH_GetData();

    *ok = 1;

    switch (reg) {
        case REG_RESET: return 0;
        case REG_COMPAT_LIGHT: return g_adc_value;
        case REG_COMPAT_VDDA_MV: return g_vdda_mv;
        case REG_COMPAT_24V_MV: return g_24v_mv;
        case REG_COMPAT_TEMP10: return g_temp_value;

        case 0x44CDU:       return LIS3DH_IsOnline() ? (uint16_t)lis->angle_z : 0xFFFFU;
        case REG_IMU_ROLL:  return LIS3DH_IsOnline() ? (uint16_t)lis->angle_y : 0xFFFFU;
        case REG_IMU_PITCH: return LIS3DH_IsOnline() ? (uint16_t)lis->angle_x : 0xFFFFU;

        case REG_LED_VALUE1: return (uint16_t)sys_data.value1;
        case REG_LED_VALUE2: return (uint16_t)sys_data.value2;
        case REG_LED_VALUE3: return (uint16_t)sys_data.value3;
        case REG_LED_VALUE4: return (uint16_t)sys_data.value4;
        case REG_LIGHT_VALUE: return g_adc_value;
        case REG_LIGHT_RAW: return g_light_raw;
        case REG_TEMP10: return g_temp_value;
        case REG_TEMP_RAW: return g_temp_raw;
        case REG_24V_MV: return g_24v_mv;
        case REG_5V_MV: return g_5v_mv;
        case REG_VDDA_MV: return g_vdda_mv;

        case REG_LIS_ONLINE: return LIS3DH_IsOnline();
        case REG_LIS_ACCEL_X: return (uint16_t)lis->accel_x;
        case REG_LIS_ACCEL_Y: return (uint16_t)lis->accel_y;
        case REG_LIS_ACCEL_Z: return (uint16_t)lis->accel_z;
        case REG_LIS_ANGLE_X: return (uint16_t)lis->angle_x;
        case REG_LIS_ANGLE_Y: return (uint16_t)lis->angle_y;
        case REG_LIS_ANGLE_Z: return (uint16_t)lis->angle_z;
        case REG_LIS_RAW_ID:  return LIS3DH_GetLastRawId();

        default:
            *ok = 0;
            return 0;
    }
}

static uint8_t reg_write(uint16_t reg, uint16_t value)
{
    switch (reg) {
        case REG_RESET:
            if (value == 1U) {
                NVIC_SystemReset();
            }
            return 1;

        case REG_LED_VALUE1:
            sys_data.value1 = clamp1000(value);
            sys_data.en1 = (sys_data.value1 >= 100U) ? 1U : 0U;
            break;
        case REG_LED_VALUE2:
            sys_data.value2 = clamp1000(value);
            sys_data.en2 = (sys_data.value2 >= 100U) ? 1U : 0U;
            break;
        case REG_LED_VALUE3:
            sys_data.value3 = clamp1000(value);
            sys_data.en3 = (sys_data.value3 >= 100U) ? 1U : 0U;
            break;
        case REG_LED_VALUE4:
            sys_data.value4 = clamp1000(value);
            sys_data.en4 = (sys_data.value4 >= 100U) ? 1U : 0U;
            break;
        default:
            return 0;
    }

    clamp_sys_data_local();
    g_led_flag = 1;
    return 1;
}

static uint8_t Modbus_ReadRegisters(uint8_t *frame, uint16_t len)
{
    uint8_t tx[128];
    uint16_t start;
    uint16_t count;
    uint16_t i;
    uint16_t value;
    uint8_t ok;

    if (len < 8) {
        return 0;
    }

    start = ((uint16_t)frame[2] << 8) | frame[3];
    count = ((uint16_t)frame[4] << 8) | frame[5];

    if ((count == 0) || (count > 60)) {
        Modbus_SendException(frame[0], frame[1], 0x03);
        return 1;
    }

    tx[0] = frame[0];
    tx[1] = frame[1];
    tx[2] = (uint8_t)(count * 2);

    for (i = 0; i < count; i++) {
        value = reg_read(start + i, &ok);
        if (!ok) {
            Modbus_SendException(frame[0], frame[1], 0x02);
            return 1;
        }

        tx[3 + i * 2] = (uint8_t)(value >> 8);
        tx[4 + i * 2] = (uint8_t)(value & 0xFF);
    }

    Modbus_Send(tx, (uint16_t)(3 + count * 2));
    return 1;
}

static uint8_t Modbus_WriteSingle(uint8_t *frame, uint16_t len)
{
    uint16_t reg;
    uint16_t value;
    uint8_t tx[8];

    if (len < 8) {
        return 0;
    }

    reg = ((uint16_t)frame[2] << 8) | frame[3];
    value = ((uint16_t)frame[4] << 8) | frame[5];

    if (!reg_write(reg, value)) {
        Modbus_SendException(frame[0], frame[1], 0x02);
        return 1;
    }

    tx[0] = frame[0];
    tx[1] = frame[1];
    tx[2] = frame[2];
    tx[3] = frame[3];
    tx[4] = frame[4];
    tx[5] = frame[5];
    Modbus_Send(tx, 6);
    return 1;
}

static uint8_t Modbus_WriteMultiple(uint8_t *frame, uint16_t len)
{
    uint16_t start;
    uint16_t count;
    uint8_t byte_count;
    uint16_t i;
    uint16_t value;
    uint8_t tx[8];

    if (len < 9) {
        return 0;
    }

    start = ((uint16_t)frame[2] << 8) | frame[3];
    count = ((uint16_t)frame[4] << 8) | frame[5];
    byte_count = frame[6];

    if ((count == 0) || (count > 60) || (byte_count != count * 2) || (len < (uint16_t)(9 + byte_count))) {
        Modbus_SendException(frame[0], frame[1], 0x03);
        return 1;
    }

    for (i = 0; i < count; i++) {
        value = ((uint16_t)frame[7 + i * 2] << 8) | frame[8 + i * 2];
        if (!reg_write(start + i, value)) {
            Modbus_SendException(frame[0], frame[1], 0x02);
            return 1;
        }
    }

    tx[0] = frame[0];
    tx[1] = frame[1];
    tx[2] = frame[2];
    tx[3] = frame[3];
    tx[4] = frame[4];
    tx[5] = frame[5];
    Modbus_Send(tx, 6);
    return 1;
}

uint8_t Modbus_RTU_ProcessFrame(uint8_t *frame, uint16_t len)
{
    uint16_t crc_rx;
    uint16_t crc_calc;

    if ((frame == 0) || (len < 8)) {
        return 0;
    }

    if ((frame[0] != g_modbus_slave_addr) && (frame[0] != 0)) {
        return 0;
    }

    crc_rx = ((uint16_t)frame[len - 1] << 8) | frame[len - 2];
    crc_calc = Modbus_CRC16(frame, (uint16_t)(len - 2));
    if (crc_rx != crc_calc) {
        return 0;
    }

    if (frame[0] == 0) {
        if (frame[1] == 0x06) {
            Modbus_WriteSingle(frame, len);
        } else if (frame[1] == 0x10) {
            Modbus_WriteMultiple(frame, len);
        }
        return 1;
    }

    switch (frame[1]) {
        case 0x03:
        case 0x04:
            return Modbus_ReadRegisters(frame, len);
        case 0x06:
            return Modbus_WriteSingle(frame, len);
        case 0x10:
            return Modbus_WriteMultiple(frame, len);
        default:
            Modbus_SendException(frame[0], frame[1], 0x01);
            return 1;
    }
}
