#ifndef __MODBUS_REG_H__
#define __MODBUS_REG_H__

#include "stdint.h"

#define MODBUS_SLAVE_ADDR_DEFAULT 1

#define REG_RESET                 0x4400
#define REG_COMPAT_LIGHT          0x4466
#define REG_COMPAT_VDDA_MV        0x446A
#define REG_COMPAT_24V_MV         0x446B
#define REG_COMPAT_TEMP10         0x454B

#define REG_IMU_ROLL              0x44CE
#define REG_IMU_PITCH             0x44CF

#define REG_LED_VALUE1            0x44A1
#define REG_LED_VALUE2            0x44A2
#define REG_LED_VALUE3            0x44A3
#define REG_LED_VALUE4            0x44A4

#define REG_LIGHT_VALUE           0x4600
#define REG_LIGHT_RAW             0x4601
#define REG_TEMP10                0x4602
#define REG_TEMP_RAW              0x4603
#define REG_24V_MV                0x4604
#define REG_5V_MV                 0x4605
#define REG_VDDA_MV               0x4606

#define REG_LIS_ONLINE            0x4610
#define REG_LIS_ACCEL_X           0x4611
#define REG_LIS_ACCEL_Y           0x4612
#define REG_LIS_ACCEL_Z           0x4613
#define REG_LIS_ANGLE_X           0x4614
#define REG_LIS_ANGLE_Y           0x4615
#define REG_LIS_ANGLE_Z           0x4616
#define REG_LIS_RAW_ID            0x4617

/* REG_IMU_ROLL  raw = (angle_y_0.01deg) + 18000, range 0~36000 */
/* REG_IMU_PITCH raw = (angle_x_0.01deg) + 9000,  range 0~18000 */

uint8_t Modbus_RTU_ProcessFrame(uint8_t *frame, uint16_t len);

#endif
