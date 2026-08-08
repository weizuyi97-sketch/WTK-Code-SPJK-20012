#ifndef __MODBUS_RTU_H
#define __MODBUS_RTU_H
#include "sys.h"
#include <stdint.h>
#include "param_storage.h"

// Modbus状态机状态定义
typedef enum {
    MODBUS_STATE_IDLE = 0,
    MODBUS_STATE_ID,
    MODBUS_STATE_FUNC,
    MODBUS_STATE_LEN,
    MODBUS_STATE_DATA,
    MODBUS_STATE_CRC
} modbus_state_t;

// Modbus RTU数据缓冲区大小
#define MODBUS_RX_BUF_SIZE      256
#define MODBUS_TX_BUF_SIZE      256

// Modbus寄存器数量定义
#define MODBUS_HOLDING_REG_COUNT    100   // 保持寄存器数量
#define MODBUS_INPUT_REG_COUNT      100   // 输入寄存器数量
// 离散输入寄存器数量:
//   - 原 2048(0x800) 仅能覆盖 0x4000~0x47FF, 不含 CH 区 (0x4800+)
//   - 扩到 4096(0x1000) 后可覆盖 0x4000~0x4FFF, 完整包含 CH0~CH7 (0x0800~0x0FFF)
//   - RAM 占用: 4096 * 2 = 8KB (STM32F103RC 总 SRAM=48KB, 余量充足)
#define MODBUS_DISCRETE_INPUT_REG_COUNT  4096   // 离散输入寄存器数量

// Modbus寄存器地址定义
#define MODBUS_REG_ADS1247_DATA     0x0000  // ADS1247数据寄存器起始地址 (2个寄存器)

// Modbus异常码定义
#define MODBUS_EX_ILLEGAL_FUNCTION      0x01
#define MODBUS_EX_ILLEGAL_DATA_ADDRESS  0x02
#define MODBUS_EX_ILLEGAL_DATA_VALUE    0x03
#define MODBUS_EX_SLAVE_DEVICE_FAILURE  0x04

// Modbus数据存储区定义
// MODBUS_DISCRTE_INPUT_REG_ADDR_START 离散输入寄存器起始地址 
// 如MODBUS_PARM_REG 的参数地址实际上是 MODBUS_DISCRTE_INPUT_REG_ADDR_START + MODBUS_PARM_REG
#define MODBUS_DISCRTE_INPUT_REG_ADDR_START	0x4000		// 离散输入寄存器起始地址

#define MODBUS_PARM_REG			 			0x0000		// 参数位
#define MODBUS_RESET_REG         	        0x0400    // 复位
#define MODBUS_RESTORE_REG       	        0x0401    // 恢复出厂设置
#define MODBUS_POW_CTRL_REG				    0x0402		// 传感器开关控制
#define MODBUS_SOCKETNUM_REG    	        0x0410    // socket 通道缓存，也就是保存当前需要返回的socket 通道值
#define MODBUS_CH_DATA_REG       	        0x0501    // 数据转发

#define MODBUS_SET_SCALING_MAX              0x0420    // 标定量程最大值
#define MODBUS_SET_SCALING_MIN              0x0421    // 标定量程最小值

// ---- RS485 配置寄存器 (写入后自动落盘到 Flash; 设备断电后保持) ----
// 使用参考程序 CH0 基址 (0x4800) + 参考 offset:
//   MODBUS_CH_ID_OFFSET = 2     → 0x4802
//   MODBUS_CH_BANDRATE_OFFSET = 6 → 0x4806/0x4807 (u32 高字在前)
#define MODBUS_ID_REG                       0x0802    // 0x4802 [RW] Modbus 从机 ID (1~247)
#define MODBUS_BANDRATE_REG                 0x0806    // 0x4806/0x4807 [RW] 波特率 u32 (高字在前)
                                                      //   合法值: 1200/2400/4800/9600/19200/38400/57600/115200
                                                      //   ID  改动: 立即生效 + 落盘
                                                      //   波特率改动: 落盘后 200ms 复位生效, 防止响应丢失

// ---- 通用广播 ID (任意从机都需响应, 用于设备扫描/盲改 ID) ----
#define MODBUS_BROADCAST_ID                 0xFA

// ---- 系统监测寄存器 (只读, 由 ADC 采样模块刷新, 单位 mV / 0.1℃) ----
#define MODBUS_PTZ_INPUT_VOLTAGE_REG        0x046A    // 0x446A 芯片电压 VDDA  (mV)
#define MODBUS_PTZ_INPUT_VOLTAGE_REG1       0x046B    // 0x446B 5V  电源电压  (mV)
#define MODBUS_PTZ_INPUT_VOLTAGE_REG2       0x046C    // 0x446C 24V 电源电压  (mV)
#define MODBUS_TEMPERATURE_REG              0x054B    // 0x454B 温度 (int16, 单位 0.1℃)

// ---- 版本/SN 寄存器 (只读, 24 字节字符串 = 12 regs) ----
#define MODBUS_VERSION_STR_REG_SIZE         12        // 每个版本字段占用 12 个寄存器(24字节)
#define MODBUS_VERSION_REG                  0x0500    // 0x4500 软件版本号
#define MODBUS_HARD_VERSION_REG             0x050C    // 0x450C 硬件版本号
#define MODBUS_BOOT_VERSION_REG             0x0518    // 0x4518 Boot 版本号
#define MODBUS_SN_REG                       0x0524    // 0x4524 序列号 (由芯片唯一ID生成)

// 01 10 44 20 00 01 02 00 01 64 F4   标定最大值   10mm
// 01 10 44 21 00 01 02 00 01 65 25   标定最小值   0mm

// 通道1 转发的命令
// 复位转发命令
// 01 10 50 00 00 07 0E 00 00 01 10 44 00 00 01 02 00 01 63 94 00 B0 61
// 标定最大值
// 01 10 50 00 00 07 0E 00 00 01 10 44 20 00 01 02 00 01 64 F4 00 B0 61
// 标定最小值
// 01 10 50 00 00 07 0E 00 00 01 10 44 21 00 01 02 00 01 65 25 00 B0 61

// Modbus RTU解析结构体
typedef struct {
    modbus_state_t state;           // 当前状态
    uint8_t slave_id;               // 从机ID
    uint8_t func_code;              // 功能码
    uint16_t data_len;              // 数据长度
    uint16_t data_count;            // 数据计数
    uint8_t rx_buf[MODBUS_RX_BUF_SIZE];  // 接收缓冲区
    uint16_t rx_index;              // 接收索引
    uint8_t tx_buf[MODBUS_TX_BUF_SIZE];  // 发送缓冲区
    uint16_t tx_len;                // 发送长度
    
    // 寄存器数据buffer
    uint16_t holding_regs[MODBUS_HOLDING_REG_COUNT];  // 保持寄存器
    uint16_t input_regs[MODBUS_INPUT_REG_COUNT];      // 输入寄存器
    uint16_t discrete_inputs[MODBUS_DISCRETE_INPUT_REG_COUNT];  // 离散输入寄存器,作用是用于设置参数什么的
} modbus_rtu_t;

// 函数声明
void Modbus_Init(void);
void Modbus_Loop(void);
void Modbus_ParseStateMachine(void);
uint16_t Modbus_CRC16(uint8_t *data, uint16_t len);

// 请求处理函数
void Modbus_ProcessReadHoldingRegisters(uint8_t *rx_data, uint16_t rx_len);
void Modbus_ProcessReadInputRegisters(uint8_t *rx_data, uint16_t rx_len);
void Modbus_ProcessWriteSingleRegister(uint8_t *rx_data, uint16_t rx_len);
void Modbus_ProcessWriteMultipleRegisters(uint8_t *rx_data, uint16_t rx_len);

// 发送响应函数
void Modbus_SendResponse(uint8_t *data, uint16_t len);
void Modbus_SendException(uint8_t func_code, uint8_t exception_code);

// 寄存器操作函数
void Modbus_WriteHoldingRegister(uint16_t addr, uint16_t value);
void Modbus_WriteInputRegister(uint16_t addr, uint16_t value);
uint16_t Modbus_ReadHoldingRegister(uint16_t addr);
uint16_t Modbus_ReadInputRegister(uint16_t addr);
void Modbus_WriteDiscreteInputRegister(uint16_t addr, uint16_t value);
uint16_t Modbus_ReadDiscreteInputRegister(uint16_t addr);

// ADS1247数据写入函数
void Modbus_WriteADS1247Data(int32_t adc_value);

// 离散输入寄存器处理函数
void MOdbus_discrete_loop(void);

// 把字符串按 "高字节在前" 的 Modbus 规则写入连续的离散寄存器区
//   src_str: 源字符串 (会以 0 填充至 reg_count*2 字节)
//   start_reg_addr: 起始寄存器在 discrete_inputs 数组中的下标 (例如 MODBUS_VERSION_REG)
//   reg_count: 占用寄存器数 (字节数 = reg_count * 2)
void Modbus_WriteStringToDiscreteRegs(uint16_t start_reg_addr, const char *src_str, uint16_t reg_count);

// 全局变量声明
extern modbus_rtu_t g_modbus_rtu;

#endif
