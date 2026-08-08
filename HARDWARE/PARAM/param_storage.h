#ifndef __PARAM_STORAGE_H
#define __PARAM_STORAGE_H
#include "sys.h"
#include <stdint.h>

// Flash存储地址定义 (使用58KB, 60KB, 62KB位置)
#define STM32_FLASH_BASE        0x08000000
#define PARAM_FLASH_ADDR_1      (STM32_FLASH_BASE + 58 * 1024)  // 58KB
#define PARAM_FLASH_ADDR_2      (STM32_FLASH_BASE + 60 * 1024)  // 60KB
#define PARAM_FLASH_ADDR_3      (STM32_FLASH_BASE + 62 * 1024)  // 62KB

#define PARAM_LINEAR_FLASH_ADDR_1      (STM32_FLASH_BASE + 52 * 1024)  // 58KB
#define PARAM_LINEAR_FLASH_ADDR_2      (STM32_FLASH_BASE + 54 * 1024)  // 60KB
#define PARAM_LINEAR_FLASH_ADDR_3      (STM32_FLASH_BASE + 56 * 1024)  // 62KB

// 参数有效性标志
#define PARAM_VALID_FLAG        0x5A5A5B5B

// 串口参数枚举
typedef enum {
    DATA_BIT_7 = 0,
    DATA_BIT_8 = 1
} data_bit_t;

typedef enum {
    STOP_BIT_1 = 0,
    STOP_BIT_2 = 1
} stop_bit_t;

typedef enum {
    PARITY_NONE = 0,
    PARITY_ODD = 1,
    PARITY_EVEN = 2
} parity_t;

#define BAUDRATE_1200     1200
#define BAUDRATE_2400     2400
#define BAUDRATE_4800     4800
#define BAUDRATE_9600     9600
#define BAUDRATE_19200    19200
#define BAUDRATE_38400    38400
#define BAUDRATE_57600    57600
#define BAUDRATE_115200   115200
#define BAUDRATE_256000   256000

// 编译时间宏 (基于编译器内置 __DATE__/__TIME__, 编译期自动计算)
#define BUILD_YEAR    ((((__DATE__[7]-'0')*10+(__DATE__[8]-'0'))*10 \
                        +(__DATE__[9]-'0'))*10+(__DATE__[10]-'0'))
#define BUILD_MONTH   (__DATE__[2]=='n' && __DATE__[1]=='a' ? 1 \
                      : __DATE__[2]=='b' ? 2 \
                      : __DATE__[2]=='r' ? (__DATE__[0]=='M' ? 3 : 4) \
                      : __DATE__[2]=='y' ? 5 \
                      : __DATE__[2]=='n' ? 6 \
                      : __DATE__[2]=='l' ? 7 \
                      : __DATE__[2]=='g' ? 8 \
                      : __DATE__[2]=='p' ? 9 \
                      : __DATE__[2]=='t' ? 10 \
                      : __DATE__[2]=='v' ? 11 : 12)
#define BUILD_DAY     ((__DATE__[4]==' ' ? 0 : __DATE__[4]-'0')*10+(__DATE__[5]-'0'))
#define BUILD_HOUR    ((__TIME__[0]==' ' ? 0 : (__TIME__[0]-'0')*10)+(__TIME__[1]-'0'))
#define BUILD_MINUTE  ((__TIME__[3]==' ' ? 0 : (__TIME__[3]-'0')*10)+(__TIME__[4]-'0'))

// 软件版本号: 前缀固定, 时间戳(YYYYMMDDHHMM)根据编译时间自动生成
// 注意: 配合 sprintf(dst, DEFAULT_VERSION) 使用, 宏展开为格式串+参数
#define DEFAULT_VERSION   "v1.0.3-%04d%02d%02d%02d%02d", \
                          BUILD_YEAR, BUILD_MONTH, BUILD_DAY, BUILD_HOUR, BUILD_MINUTE
#define DEFAULT_SN        "SN0000000001"

// Modbus数据格式
typedef enum {
    MODBUS_FORMAT_AB = 0,
    MODBUS_FORMAT_BA = 1,
    MODBUS_FORMAT_ABCD = 2,
    MODBUS_FORMAT_CDAB = 3,
    MODBUS_FORMAT_DCBA = 4,
    MODBUS_FORMAT_BADC = 5
} modbus_format_t;

// Modbus数据类型
typedef enum {
    MODBUS_TYPE_FLOAT = 0,
    MODBUS_TYPE_INT = 1,
    MODBUS_TYPE_INT10 = 2,
    MODBUS_TYPE_INT100 = 3,
    MODBUS_TYPE_INT1000 = 4
} modbus_type_t;

// Modbus功能码
typedef enum {
    MODBUS_FUNC_NONE = 0,
    MODBUS_FUNC_READ_COILS = 1,
    MODBUS_FUNC_READ_DISCRETE_INPUTS = 2,
    MODBUS_FUNC_READ_HOLDING_REGISTERS = 3,
    MODBUS_FUNC_READ_INPUT_REGISTERS = 4
} modbus_func_t;

#pragma pack(1)

// RS485通信参数结构体
typedef struct {
    uint8_t slave_id;               // 从机ID (1-247)
    modbus_func_t func_code;        // 功能码
    uint16_t reg_addr;              // 寄存器地址
    uint16_t reg_quantity;          // 寄存器数量
    
    uint32_t baudrate;              // 波特率
    data_bit_t data_bit;            // 数据位
    stop_bit_t stop_bit;            // 停止位
    parity_t parity;                // 校验位
    
    modbus_format_t format;         // 数据格式
    modbus_type_t type;             // 数据类型
    
    uint8_t reserve[16];            // 保留字段
} rs485_param_t;

// ADS1247采集参数结构体
typedef struct {
    uint8_t channel;                // 通道选择
    uint8_t pga;                    // 增益
    uint8_t data_rate;              // 采样率
    uint8_t vref_source;            // 参考源选择
    
    int32_t offset_cal;             // 偏移校准值
    int32_t gain_cal;               // 增益校准值
    
    uint8_t enable;                 // 使能标志
    uint8_t reserve[17];            // 保留字段
} ads1247_param_t;

// 系统参数结构体
typedef struct {
    char version[24];               // 软件版本号
    char hardversion[24];           // 硬件版本号
    char sn[20];                    // 序列号
    
    rs485_param_t rs485;            // RS485参数
    ads1247_param_t ads1247;        // ADS1247参数
    
    uint32_t valid_flag;            // 有效性标志
    uint16_t checksum;              // 校验和
    
    uint8_t reserve[32];            // 保留字段
} system_param_t;

// 线性参数 对应关系  y = ax+b
// 这里的数据分别对应 0-10mm 的线性关系数据，分成10段
typedef struct{
	float linear_fitting_a[11];				// fitting_a[0]对应0-1mm, fitting_a[1]对应1-2mm, ..., fitting_a[9]对应9-10mm
	float linear_fitting_b[11];				// fitting_b[0]对应0-1mm, fitting_b[1]对应1-2mm, ..., fitting_b[9]对应9-10mm
											// 第10段之后数值参考第10段(9-10mm), 第一段之前数值参考第1段(0-1mm)
    int linear_start[11];					// linear_start[0]对应0-1mm, linear_start[1]对应1-2mm, ..., linear_start[9]对应9-10mm
	
    uint32_t valid_flag;            // 有效性标志
    uint16_t checksum;              // 校验和
    uint8_t reserve[32];            // 保留字段
} system_linear_param_t;

#pragma pack()

// 函数声明
void Param_Init(void);
int Param_Load(void);
int Param_Save(void);
int Param_SaveLinear(void);
void Param_SetDefault(void);
void Param_SetDefaultLinear(void);
int Param_check(void);
system_param_t* Param_Get(void);
system_linear_param_t* Param_GetLinear(void);
uint16_t Param_CalcChecksum(uint8_t *data, uint16_t len);

// 全局变量声明
extern system_param_t g_system_param;
extern system_linear_param_t g_system_linear_param;

#endif
