#ifndef __LIS3DH_H__
#define __LIS3DH_H__

#include "stm32f10x.h"
#include "stdint.h"

#define LIS3DH_SCK_PIN                 GPIO_Pin_13
#define LIS3DH_MISO_PIN                GPIO_Pin_14
#define LIS3DH_MOSI_PIN                GPIO_Pin_15
#define LIS3DH_CS_PIN                  GPIO_Pin_12
#define LIS3DH_GPIO_PORT               GPIOB
#define LIS3DH_GPIO_CLK                RCC_APB2Periph_GPIOB

#define LIS3DH_REG_WHO_AM_I            0x0F
#define LIS3DH_REG_CTRL_REG1           0x20
#define LIS3DH_REG_CTRL_REG2           0x21
#define LIS3DH_REG_CTRL_REG3           0x22
#define LIS3DH_REG_CTRL_REG4           0x23
#define LIS3DH_REG_CTRL_REG5           0x24
#define LIS3DH_REG_CTRL_REG6           0x25
#define LIS3DH_REG_STATUS_REG          0x27
#define LIS3DH_REG_OUT_X_L             0x28

#define LIS3DH_WHO_AM_I_VALUE          0x33

typedef struct {
    int16_t accel_x;
    int16_t accel_y;
    int16_t accel_z;
    int16_t angle_x;
    int16_t angle_y;
    int16_t angle_z;
} lis3dh_data_t;

uint8_t LIS3DH_Init(void);
uint8_t LIS3DH_ReadID(void);
uint8_t LIS3DH_IsOnline(void);
uint8_t LIS3DH_GetLastRawId(void);
void LIS3DH_ReadAccel(int16_t *ax, int16_t *ay, int16_t *az);
void LIS3DH_Loop(void);
lis3dh_data_t *LIS3DH_GetData(void);

#endif
