#include "lis3dh.h"
#include "delay.h"
#include "string.h"
#include <math.h>

static lis3dh_data_t g_lis3dh_data;
static uint8_t g_lis3dh_online = 0;
static uint8_t g_lis3dh_last_id = 0;

#define LIS_SCK_HIGH()   GPIO_SetBits(LIS3DH_GPIO_PORT, LIS3DH_SCK_PIN)
#define LIS_SCK_LOW()    GPIO_ResetBits(LIS3DH_GPIO_PORT, LIS3DH_SCK_PIN)
#define LIS_MOSI_HIGH()  GPIO_SetBits(LIS3DH_GPIO_PORT, LIS3DH_MOSI_PIN)
#define LIS_MOSI_LOW()   GPIO_ResetBits(LIS3DH_GPIO_PORT, LIS3DH_MOSI_PIN)
#define LIS_CS_HIGH()    GPIO_SetBits(LIS3DH_GPIO_PORT, LIS3DH_CS_PIN)
#define LIS_CS_LOW()     GPIO_ResetBits(LIS3DH_GPIO_PORT, LIS3DH_CS_PIN)
#define LIS_MISO_READ()  GPIO_ReadInputDataBit(LIS3DH_GPIO_PORT, LIS3DH_MISO_PIN)

static void LIS3DH_SPI_Delay(void)
{
    delay_us(2);
}

static void LIS3DH_GPIO_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;

    RCC_APB2PeriphClockCmd(LIS3DH_GPIO_CLK, ENABLE);

    GPIO_InitStructure.GPIO_Pin = LIS3DH_SCK_PIN | LIS3DH_MOSI_PIN | LIS3DH_CS_PIN;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(LIS3DH_GPIO_PORT, &GPIO_InitStructure);

    GPIO_InitStructure.GPIO_Pin = LIS3DH_MISO_PIN;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPU;
    GPIO_Init(LIS3DH_GPIO_PORT, &GPIO_InitStructure);

    LIS_CS_HIGH();
    LIS_SCK_HIGH();
    LIS_MOSI_HIGH();
}

static uint8_t LIS3DH_SPI_Transfer(uint8_t tx)
{
    uint8_t i;
    uint8_t rx = 0;

    for (i = 0; i < 8; i++) {
        LIS_SCK_LOW();
        if (tx & 0x80) {
            LIS_MOSI_HIGH();
        } else {
            LIS_MOSI_LOW();
        }
        LIS3DH_SPI_Delay();

        rx <<= 1;
        LIS_SCK_HIGH();
        LIS3DH_SPI_Delay();
        if (LIS_MISO_READ()) {
            rx |= 0x01;
        }

        tx <<= 1;
    }

    return rx;
}

static void LIS3DH_WriteReg(uint8_t reg, uint8_t value)
{
    LIS_CS_LOW();
    LIS3DH_SPI_Delay();
    LIS3DH_SPI_Transfer(reg & 0x3F);
    LIS3DH_SPI_Transfer(value);
    LIS3DH_SPI_Delay();
    LIS_CS_HIGH();
    LIS3DH_SPI_Delay();
}

static uint8_t LIS3DH_ReadReg(uint8_t reg)
{
    uint8_t value;

    LIS_CS_LOW();
    LIS3DH_SPI_Delay();
    LIS3DH_SPI_Transfer(0x80 | (reg & 0x3F));
    value = LIS3DH_SPI_Transfer(0xFF);
    LIS3DH_SPI_Delay();
    LIS_CS_HIGH();
    LIS3DH_SPI_Delay();

    return value;
}

static void LIS3DH_ReadRegs(uint8_t reg, uint8_t *buf, uint8_t len)
{
    uint8_t i;

    LIS_CS_LOW();
    LIS3DH_SPI_Delay();
    LIS3DH_SPI_Transfer(0xC0 | (reg & 0x3F));
    for (i = 0; i < len; i++) {
        buf[i] = LIS3DH_SPI_Transfer(0xFF);
    }
    LIS3DH_SPI_Delay();
    LIS_CS_HIGH();
    LIS3DH_SPI_Delay();
}

uint8_t LIS3DH_ReadID(void)
{
    return LIS3DH_ReadReg(LIS3DH_REG_WHO_AM_I);
}

uint8_t LIS3DH_Init(void)
{
    LIS3DH_GPIO_Init();
    delay_ms(20);

    memset(&g_lis3dh_data, 0, sizeof(g_lis3dh_data));

    if (LIS3DH_ReadID() != LIS3DH_WHO_AM_I_VALUE) {
        g_lis3dh_online = 0;
        return 1;
    }

    LIS3DH_WriteReg(LIS3DH_REG_CTRL_REG1, 0x57); /* 100Hz, XYZ enable */
    LIS3DH_WriteReg(LIS3DH_REG_CTRL_REG4, 0x88); /* BDU, high resolution, +/-2g */
    LIS3DH_WriteReg(LIS3DH_REG_CTRL_REG2, 0x00);
    LIS3DH_WriteReg(LIS3DH_REG_CTRL_REG3, 0x00);
    LIS3DH_WriteReg(LIS3DH_REG_CTRL_REG5, 0x00);
    LIS3DH_WriteReg(LIS3DH_REG_CTRL_REG6, 0x00);

    delay_ms(10);
    g_lis3dh_online = (LIS3DH_ReadID() == LIS3DH_WHO_AM_I_VALUE) ? 1 : 0;

    return g_lis3dh_online ? 0 : 1;
}

uint8_t LIS3DH_IsOnline(void)
{
    return g_lis3dh_online;
}

void LIS3DH_ReadAccel(int16_t *ax, int16_t *ay, int16_t *az)
{
    uint8_t buf[6];
    int16_t x;
    int16_t y;
    int16_t z;

    LIS3DH_ReadRegs(LIS3DH_REG_OUT_X_L, buf, 6);

    x = (int16_t)(((int16_t)((buf[1] << 8) | buf[0])) >> 4);
    y = (int16_t)(((int16_t)((buf[3] << 8) | buf[2])) >> 4);
    z = (int16_t)(((int16_t)((buf[5] << 8) | buf[4])) >> 4);

    if (ax) *ax = x;
    if (ay) *ay = y;
    if (az) *az = z;
}

static void LIS3DH_CalcAngle(lis3dh_data_t *data)
{
    float ax;
    float ay;
    float az;
    float pitch;
    float roll;
    float tilt;

    if ((data->accel_x == 0) && (data->accel_y == 0) && (data->accel_z == 0)) {
        data->angle_x = 0;
        data->angle_y = 0;
        data->angle_z = 0;
        return;
    }

    ax = (float)data->accel_x;
    ay = (float)data->accel_y;
    az = (float)data->accel_z;

    pitch = atan2f(-ax, sqrtf(ay * ay + az * az)) * 57.29578f;
    roll  = atan2f(ay, az) * 57.29578f;
    tilt  = atan2f(sqrtf(ax * ax + ay * ay), az) * 57.29578f;

    data->angle_x = (int16_t)(pitch * 100.0f);
    data->angle_y = (int16_t)(roll  * 100.0f);
    data->angle_z = (int16_t)(tilt  * 100.0f);
}

void LIS3DH_Loop(void)
{
    static uint32_t last_time = 0;
    uint32_t current_time = Get_Tick();
    uint8_t status_reg;

    if ((current_time - last_time < 100U) && (current_time >= last_time)) {
        return;
    }
    last_time = current_time;

    g_lis3dh_last_id = LIS3DH_ReadID();
    if (g_lis3dh_last_id != LIS3DH_WHO_AM_I_VALUE) {
        g_lis3dh_online = 0;
        memset(&g_lis3dh_data, 0, sizeof(g_lis3dh_data));
        return;
    }

    if (g_lis3dh_online == 0) {
        LIS3DH_WriteReg(LIS3DH_REG_CTRL_REG1, 0x57);
        LIS3DH_WriteReg(LIS3DH_REG_CTRL_REG4, 0x88);
        LIS3DH_WriteReg(LIS3DH_REG_CTRL_REG2, 0x00);
        LIS3DH_WriteReg(LIS3DH_REG_CTRL_REG3, 0x00);
        LIS3DH_WriteReg(LIS3DH_REG_CTRL_REG5, 0x00);
        LIS3DH_WriteReg(LIS3DH_REG_CTRL_REG6, 0x00);
        g_lis3dh_online = 1;
        return; /* Wait one cycle for the first data sample to be ready */
    }

    status_reg = LIS3DH_ReadReg(LIS3DH_REG_STATUS_REG);
    if ((status_reg & 0x08U) == 0U) {
        return;
    }

    LIS3DH_ReadAccel(&g_lis3dh_data.accel_x, &g_lis3dh_data.accel_y, &g_lis3dh_data.accel_z);
    LIS3DH_CalcAngle(&g_lis3dh_data);
    g_lis3dh_online = 1;
}

lis3dh_data_t *LIS3DH_GetData(void)
{
    return &g_lis3dh_data;
}

uint8_t LIS3DH_GetLastRawId(void)
{
    return g_lis3dh_last_id;
}
