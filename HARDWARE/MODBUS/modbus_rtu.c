#include "modbus_rtu.h"
#include "rs485.h"
#include "ads1247.h"
#include "param_storage.h"
#include <string.h>
#include "delay.h"
#include "iwdg.h"
#include "adc_sample.h"
#include "version_info.h"
#include "chip_id.h"

// 全局变量
modbus_rtu_t g_modbus_rtu;

/**
 * @brief 计算Modbus CRC16
 */
uint16_t Modbus_CRC16(uint8_t *data, uint16_t len)
{
    uint16_t crc = 0xFFFF;
    uint16_t i, j;
    
    for (i = 0; i < len; i++) {
        crc ^= data[i];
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

/**
 * @brief 初始化Modbus RTU
 */
void Modbus_Init(void)
{
    memset(&g_modbus_rtu, 0, sizeof(modbus_rtu_t));
    g_modbus_rtu.state = MODBUS_STATE_ID;
    
    // 从参数中获取从机ID
    system_param_t *param = Param_Get();
    g_modbus_rtu.slave_id = param->rs485.slave_id;
    
    // 初始化寄存器buffer为0
    memset(g_modbus_rtu.holding_regs, 0, sizeof(g_modbus_rtu.holding_regs));
    memset(g_modbus_rtu.input_regs, 0, sizeof(g_modbus_rtu.input_regs));
    
    // // 将当前参数写入到buffer中
    // Modbus_WriteHoldingRegister(0, param->rs485.slave_id);        // 从机ID
    // Modbus_WriteHoldingRegister(1, param->rs485.baudrate >> 16);  // 波特率高16位
    // Modbus_WriteHoldingRegister(2, param->rs485.baudrate & 0xFFFF); // 波特率低16位
}

/**
 * @brief 发送响应
 */
void Modbus_SendResponse(uint8_t *data, uint16_t len)
{
    uint16_t crc;
    
    if (len > MODBUS_TX_BUF_SIZE - 2) {
        return;
    }
    
    // 复制数据到发送缓冲区
    memcpy(g_modbus_rtu.tx_buf, data, len);
    
    // 计算并添加CRC
    crc = Modbus_CRC16(g_modbus_rtu.tx_buf, len);
    g_modbus_rtu.tx_buf[len] = crc & 0xFF;
    g_modbus_rtu.tx_buf[len + 1] = (crc >> 8) & 0xFF;
    
    g_modbus_rtu.tx_len = len + 2;
    
    // 发送数据
    RS485_SendData(g_modbus_rtu.tx_buf, g_modbus_rtu.tx_len);
}

/**
 * @brief 发送异常响应
 */
void Modbus_SendException(uint8_t func_code, uint8_t exception_code)
{
    uint8_t response[3];
    
    response[0] = g_modbus_rtu.slave_id;
    response[1] = func_code | 0x80;
    response[2] = exception_code;
    
    Modbus_SendResponse(response, 3);
}

/**
 * @brief 处理读保持寄存器请求(功能码0x03)
 */
void Modbus_ProcessReadHoldingRegisters(uint8_t *rx_data, uint16_t rx_len)
{
    uint16_t start_addr;
    uint16_t quantity;
    uint16_t i;
    uint8_t response[256];
    uint8_t *p_resp;
    int32_t adc_data;
    system_param_t *param = Param_Get();
    
    if (rx_len < 6) {
        Modbus_SendException(0x03, MODBUS_EX_ILLEGAL_DATA_VALUE);
        return;
    }
    
    // 解析请求
    start_addr = (rx_data[2] << 8) | rx_data[3];
    quantity = (rx_data[4] << 8) | rx_data[5];
    
    // 检查数量范围
    if (quantity < 1 || quantity > 125) {
        Modbus_SendException(0x03, MODBUS_EX_ILLEGAL_DATA_VALUE);
        return;
    }
    
    // 构建响应
    response[0] = g_modbus_rtu.slave_id;
    response[1] = 0x03;
    response[2] = quantity * 2;  // 字节数
    
    p_resp = &response[3];
    
    // 读取寄存器数据
    for (i = 0; i < quantity; i++) {
        uint16_t addr = start_addr + i;
        uint16_t value = 0;
        
        if (addr >= 0 && addr < MODBUS_HOLDING_REG_COUNT) {
            // 保持寄存器 - 从保持寄存器buffer读取
            value = Modbus_ReadHoldingRegister(addr);
        } else if (addr >= MODBUS_DISCRTE_INPUT_REG_ADDR_START && addr < MODBUS_DISCRTE_INPUT_REG_ADDR_START + MODBUS_DISCRETE_INPUT_REG_COUNT) {
            // 离散输入寄存器 - 从离散输入寄存器buffer读取
            value = Modbus_ReadDiscreteInputRegister(addr - MODBUS_DISCRTE_INPUT_REG_ADDR_START);
        }else{
            value = 0;
        }
        
        p_resp[i * 2] = (value >> 8) & 0xFF;
        p_resp[i * 2 + 1] = value & 0xFF;
    }
    
    Modbus_SendResponse(response, 3 + quantity * 2);
}

/**
 * @brief 处理读输入寄存器请求(功能码0x04)
 */
void Modbus_ProcessReadInputRegisters(uint8_t *rx_data, uint16_t rx_len)
{
    uint16_t start_addr;
    uint16_t quantity;
    uint16_t i;
    uint8_t response[256];
    uint8_t *p_resp;
    int32_t adc_data;
    
    if (rx_len < 6) {
        Modbus_SendException(0x04, MODBUS_EX_ILLEGAL_DATA_VALUE);
        return;
    }
    
    // 解析请求
    start_addr = (rx_data[2] << 8) | rx_data[3];
    quantity = (rx_data[4] << 8) | rx_data[5];
    
    // 检查数量范围
    if (quantity < 1 || quantity > 125) {
        Modbus_SendException(0x04, MODBUS_EX_ILLEGAL_DATA_VALUE);
        return;
    }
    
    // 构建响应
    response[0] = g_modbus_rtu.slave_id;
    response[1] = 0x04;
    response[2] = quantity * 2;  // 字节数
    
    p_resp = &response[3];
    
    // 读取寄存器数据
    for (i = 0; i < quantity; i++) {
        uint16_t addr = start_addr + i;
        uint16_t value = 0;
        
        if( addr >= 0 && addr < MODBUS_INPUT_REG_COUNT ){
            // 输入寄存器 - 从输入寄存器buffer读取
            value = Modbus_ReadInputRegister(addr);
        }else if(addr >= MODBUS_DISCRTE_INPUT_REG_ADDR_START && addr < MODBUS_DISCRTE_INPUT_REG_ADDR_START + MODBUS_DISCRETE_INPUT_REG_COUNT){
            // 离散输入寄存器 - 从离散输入寄存器buffer读取
            value = Modbus_ReadDiscreteInputRegister(addr - MODBUS_DISCRTE_INPUT_REG_ADDR_START);
        }else{
            value = 0;
        }
        
        p_resp[i * 2] = (value >> 8) & 0xFF;
        p_resp[i * 2 + 1] = value & 0xFF;
    }
    
    Modbus_SendResponse(response, 3 + quantity * 2);
}

/**
 * @brief 处理写单个寄存器请求(功能码0x06)
 */
void Modbus_ProcessWriteSingleRegister(uint8_t *rx_data, uint16_t rx_len)
{
    uint16_t reg_addr;
    uint16_t reg_value;
    
    if (rx_len < 6) {
        Modbus_SendException(0x06, MODBUS_EX_ILLEGAL_DATA_VALUE);
        return;
    }
    
    // 解析请求
    reg_addr = (rx_data[2] << 8) | rx_data[3];
    reg_value = (rx_data[4] << 8) | rx_data[5];
    
    // 写入寄存器
    if (reg_addr >= 0 && reg_addr < MODBUS_HOLDING_REG_COUNT) {
        // 参数寄存器 - 写入保持寄存器buffer
        Modbus_WriteHoldingRegister(reg_addr, reg_value);
    }else if(reg_addr >= MODBUS_DISCRTE_INPUT_REG_ADDR_START && reg_addr < MODBUS_DISCRTE_INPUT_REG_ADDR_START + MODBUS_DISCRETE_INPUT_REG_COUNT){
        // 离散输入寄存器 - 写入离散输入寄存器buffer
        Modbus_WriteDiscreteInputRegister(reg_addr - MODBUS_DISCRTE_INPUT_REG_ADDR_START, reg_value);
    } else {
        // 其他保持寄存器 不做处理
        // reg_value = 0;
    }

    /* 回显请求, 但强制把 ID 字段替换为本机真实 ID:
     * 兼容广播 ID 0xFA 场景, 让上位机能从响应中识别出真实从机 ID.
     */
    rx_data[0] = g_modbus_rtu.slave_id;
    Modbus_SendResponse(rx_data, rx_len);
}

/**
 * @brief 处理写多个寄存器请求(功能码0x10)
 */
void Modbus_ProcessWriteMultipleRegisters(uint8_t *rx_data, uint16_t rx_len)
{
    uint16_t start_addr;
    uint16_t quantity;
    uint8_t byte_count;
    uint8_t response[6];
    uint16_t reg_addr;
    uint16_t reg_value;
    uint8_t data_index;
    
    if (rx_len < 9) {
        Modbus_SendException(0x10, MODBUS_EX_ILLEGAL_DATA_VALUE);
        return;
    }
    
    // 解析请求
    start_addr = (rx_data[2] << 8) | rx_data[3];
    quantity = (rx_data[4] << 8) | rx_data[5];
    byte_count = rx_data[6];
    
    // 检查数量和字节数
    if (quantity < 1 || quantity > 123 || byte_count != quantity * 2) {
        Modbus_SendException(0x10, MODBUS_EX_ILLEGAL_DATA_VALUE);
        return;
    }
    
    // 检查总长度是否正确
    if (rx_len < 9 + byte_count) {
        Modbus_SendException(0x10, MODBUS_EX_ILLEGAL_DATA_VALUE);
        return;
    }
    
    // 写入多个寄存器
    data_index = 7;  // 数据从第7字节开始
    for (uint16_t i = 0; i < quantity; i++) {
        reg_addr = start_addr + i;
        reg_value = (rx_data[data_index] << 8) | rx_data[data_index + 1];
        data_index += 2;
        
        // 写入寄存器
        if (reg_addr >= 0 && reg_addr < MODBUS_HOLDING_REG_COUNT) {
            // 保持寄存器 - 写入保持寄存器buffer
            Modbus_WriteHoldingRegister(reg_addr, reg_value);
        } else if (reg_addr >= MODBUS_DISCRTE_INPUT_REG_ADDR_START && 
                   reg_addr < MODBUS_DISCRTE_INPUT_REG_ADDR_START + MODBUS_DISCRETE_INPUT_REG_COUNT) {
            // 离散输入寄存器 - 写入离散输入寄存器buffer
            Modbus_WriteDiscreteInputRegister(reg_addr - MODBUS_DISCRTE_INPUT_REG_ADDR_START, reg_value);
        } else {
            // 无效地址范围
            Modbus_SendException(0x10, MODBUS_EX_ILLEGAL_DATA_ADDRESS);
            return;
        }
    }
    
    // 构建响应
    response[0] = g_modbus_rtu.slave_id;
    response[1] = 0x10;
    response[2] = (start_addr >> 8) & 0xFF;
    response[3] = start_addr & 0xFF;
    response[4] = (quantity >> 8) & 0xFF;
    response[5] = quantity & 0xFF;
    
    Modbus_SendResponse(response, 6);
}

/**
 * @brief Modbus RTU状态机解析
 */
void Modbus_ParseStateMachine(void)
{
    uint8_t data;
    uint16_t crc_calculated, crc_received;
    uart_fifo_t *fifo = RS485_GetRxFifo();
    
    while (!RS485_FifoIsEmpty(fifo)) {
        if (!RS485_ReadByte(&data)) {
            break;
        }
        
        switch (g_modbus_rtu.state) {
            case MODBUS_STATE_ID:
                /* 接受本身 ID 或广播 ID (0xFA), 便于上位机扫描设备/盲改 ID */
                if (data == g_modbus_rtu.slave_id || data == MODBUS_BROADCAST_ID) {
                    g_modbus_rtu.rx_index = 0;
                    g_modbus_rtu.rx_buf[g_modbus_rtu.rx_index++] = data;
                    g_modbus_rtu.state = MODBUS_STATE_FUNC;
                }
                break;
                
            case MODBUS_STATE_FUNC:
                g_modbus_rtu.rx_buf[g_modbus_rtu.rx_index++] = data;
                g_modbus_rtu.func_code = data;
                
                // 根据功能码判断后续状态
                if (data == 0x03 || data == 0x04 || data == 0x06) {
                    g_modbus_rtu.data_len = 4;  // 地址2字节 + 数据2字节
                    g_modbus_rtu.data_count = 0;
                    g_modbus_rtu.state = MODBUS_STATE_DATA;
                } else if (data == 0x10) {
                    g_modbus_rtu.data_count = 0;  // 进入 LEN 前显式清零, 避免上一帧残留
                    g_modbus_rtu.state = MODBUS_STATE_LEN;
                } else {
                    // 不支持的功能码，重新开始 (同样接受广播 ID)
                    if (data == g_modbus_rtu.slave_id || data == MODBUS_BROADCAST_ID) {
                        g_modbus_rtu.rx_index = 0;
                        g_modbus_rtu.rx_buf[g_modbus_rtu.rx_index++] = data;
                        g_modbus_rtu.state = MODBUS_STATE_FUNC;
                    } else {
                        g_modbus_rtu.state = MODBUS_STATE_ID;
                    }
                }
                break;
                
            case MODBUS_STATE_LEN:
                g_modbus_rtu.rx_buf[g_modbus_rtu.rx_index++] = data;
                g_modbus_rtu.data_count++;
                
                if (g_modbus_rtu.data_count >= 5) {
                    // 已接收: 地址2字节 + 数量2字节 + 字节数1字节 (共5字节)
                    // 此时 rx_buf[rx_index-1] 正好是 byte_count (rx_buf[6])
                    uint8_t byte_count = g_modbus_rtu.rx_buf[g_modbus_rtu.rx_index - 1];
                    g_modbus_rtu.data_len = byte_count;   // DATA 段仅需再收 byte_count 个数据字节
                    g_modbus_rtu.data_count = 0;          // 为 DATA 段计数重新清零
                    g_modbus_rtu.state = MODBUS_STATE_DATA;
                }
                break;
                
            case MODBUS_STATE_DATA:
                g_modbus_rtu.rx_buf[g_modbus_rtu.rx_index++] = data;
                g_modbus_rtu.data_count++;
                
                if (g_modbus_rtu.data_count >= g_modbus_rtu.data_len) {
                    g_modbus_rtu.state = MODBUS_STATE_CRC;
                    g_modbus_rtu.data_count = 0;
                }
                break;
                
            case MODBUS_STATE_CRC:
                g_modbus_rtu.rx_buf[g_modbus_rtu.rx_index++] = data;
                g_modbus_rtu.data_count++;
                
                if (g_modbus_rtu.data_count >= 2) {
                    // 接收完成，验证CRC
                    crc_calculated = Modbus_CRC16(g_modbus_rtu.rx_buf, g_modbus_rtu.rx_index - 2);
                    crc_received = g_modbus_rtu.rx_buf[g_modbus_rtu.rx_index - 2] | 
                                  (g_modbus_rtu.rx_buf[g_modbus_rtu.rx_index - 1] << 8);
                    
                    if (crc_calculated == crc_received) {
                        // CRC校验通过，处理请求
                        switch (g_modbus_rtu.func_code) {
                            case 0x03:
                                Modbus_ProcessReadHoldingRegisters(g_modbus_rtu.rx_buf, g_modbus_rtu.rx_index);
                                break;
                            case 0x04:
                                Modbus_ProcessReadInputRegisters(g_modbus_rtu.rx_buf, g_modbus_rtu.rx_index);
                                break;
                            case 0x06:
                                Modbus_ProcessWriteSingleRegister(g_modbus_rtu.rx_buf, g_modbus_rtu.rx_index);
                                break;
                            case 0x10:
                                Modbus_ProcessWriteMultipleRegisters(g_modbus_rtu.rx_buf, g_modbus_rtu.rx_index);
                                break;
                            default:
                                Modbus_SendException(g_modbus_rtu.func_code, MODBUS_EX_ILLEGAL_FUNCTION);
                                break;
                        }
                    }
                    
                    // 重置状态机
                    g_modbus_rtu.state = MODBUS_STATE_ID;
                    g_modbus_rtu.rx_index = 0;
                    g_modbus_rtu.data_count = 0;
                }
                break;
                
            default:
                g_modbus_rtu.state = MODBUS_STATE_ID;
                break;
        }
    }
}

/**
 * @brief Modbus主循环
 */
void Modbus_Loop(void)
{
    // 解析接收到的数据
    Modbus_ParseStateMachine();
    
    // 处理离散输入寄存器命令
    MOdbus_discrete_loop();
}

/**
 * 其它离散输入寄存器循环，处理
 */
// #define MODBUS_PARM_REG			 			0x0000		// 参数位
// #define MODBUS_RESET_REG         	        0x0400    // 复位
// #define MODBUS_RESTORE_REG       	        0x0401    // 恢复出厂设置
// #define MODBUS_POW_CTRL_REG				    0x0402		// 传感器开关控制
// #define MODBUS_SOCKETNUM_REG    	            0x0410    // socket 通道缓存，也就是保存当前需要返回的socket 通道值
// #define MODBUS_CH_DATA_REG       	        0x0501    // 数据转发

/**
 * @brief 检查波特率是否在允许列表内
 */
static uint8_t modbus_is_valid_baudrate(uint32_t baud)
{
    switch (baud) {
        case BAUDRATE_1200:
        case BAUDRATE_2400:
        case BAUDRATE_4800:
        case BAUDRATE_9600:
        case BAUDRATE_19200:
        case BAUDRATE_38400:
        case BAUDRATE_57600:
        case BAUDRATE_115200:
            return 1;
        default:
            return 0;
    }
}

/**
 * @brief 把 u32 拆成两个高字在前的寄存器写到 discrete_inputs
 */
static void modbus_write_u32_be_regs(uint16_t reg_addr, uint32_t val)
{
    Modbus_WriteDiscreteInputRegister(reg_addr,     (uint16_t)((val >> 16) & 0xFFFF));
    Modbus_WriteDiscreteInputRegister(reg_addr + 1, (uint16_t)(val & 0xFFFF));
}

/**
 * @brief 从两个高字在前的寄存器读取 u32
 */
static uint32_t modbus_read_u32_be_regs(uint16_t reg_addr)
{
    uint32_t hi = Modbus_ReadDiscreteInputRegister(reg_addr);
    uint32_t lo = Modbus_ReadDiscreteInputRegister(reg_addr + 1);
    return (hi << 16) | lo;
}

void MOdbus_discrete_loop(void)
{
    static system_param_t param;
    system_param_t *param_p = Param_Get();
    static uint8_t param_reg_flag = 0;
    static uint8_t info_init_flag = 0;
    static uint32_t startTime = 0;
    static uint32_t startTime_slow = 0;     // 1.5s 慢速刷新计时器
    uint32_t curTime = 0;

    if( param_reg_flag == 0 )
    {
        param_reg_flag = 1;
        memcpy(&param, param_p, sizeof(system_param_t));
        memcpy(&g_modbus_rtu.discrete_inputs[MODBUS_PARM_REG], param_p, sizeof(system_param_t));
    }

    /* ----------------------------------------------------------
     * 只读信息区一次性初始化:
     *   软件版本(从 param 取) / 硬件版本 / Boot 版本 / 序列号(芯片UID)
     * ---------------------------------------------------------- */
    if (info_init_flag == 0)
    {
        char sn_str[32] = {0};
        char boot_str[32] = {0};
        info_init_flag = 1;

        version_get_boot_string(boot_str, sizeof(boot_str));
        version_get_sn_string(sn_str, sizeof(sn_str));

        Modbus_WriteStringToDiscreteRegs(MODBUS_VERSION_REG,
                                         param_p->version,
                                         MODBUS_VERSION_STR_REG_SIZE);
        Modbus_WriteStringToDiscreteRegs(MODBUS_HARD_VERSION_REG,
                                         param_p->hardversion,
                                         MODBUS_VERSION_STR_REG_SIZE);
        Modbus_WriteStringToDiscreteRegs(MODBUS_BOOT_VERSION_REG,
                                         boot_str,
                                         MODBUS_VERSION_STR_REG_SIZE);
        Modbus_WriteStringToDiscreteRegs(MODBUS_SN_REG,
                                         sn_str,
                                         MODBUS_VERSION_STR_REG_SIZE);

        /* 把当前 RS485 配置同步到 0x4802 / 0x4806 影子寄存器, 作为上电初值 */
        Modbus_WriteDiscreteInputRegister(MODBUS_ID_REG, (uint16_t)param_p->rs485.slave_id);
        modbus_write_u32_be_regs(MODBUS_BANDRATE_REG,  param_p->rs485.baudrate);
    }

    /* ----------------------------------------------------------
     * 1.5s 慢速刷新: 芯片电压(VDDA) / 5V / 24V / 温度, 并强制同步
     * 版本/SN 字段, 防止主站误写覆盖.
     * 同时检测 0x4802(ID) / 0x4806(波特率) 是否被主站改写, 合法即落盘.
     * ---------------------------------------------------------- */
    curTime = Get_Tick();
    if (curTime - startTime_slow > 1500 || curTime < startTime_slow)
    {
        char sn_str[32] = {0};
        char boot_str[32] = {0};
        uint16_t new_id_u16;
        uint8_t  new_id;
        uint32_t new_baud;
        uint8_t  rs485_changed = 0;
        uint8_t  baud_changed  = 0;
        startTime_slow = curTime;

        Modbus_WriteDiscreteInputRegister(MODBUS_PTZ_INPUT_VOLTAGE_REG,  ADC_Sample_GetVDDA_mV());
        Modbus_WriteDiscreteInputRegister(MODBUS_PTZ_INPUT_VOLTAGE_REG1, ADC_Sample_Get5V_mV());
        Modbus_WriteDiscreteInputRegister(MODBUS_PTZ_INPUT_VOLTAGE_REG2, ADC_Sample_Get24V_mV());
        Modbus_WriteDiscreteInputRegister(MODBUS_TEMPERATURE_REG,        (uint16_t)ADC_Sample_GetTempC10());

        /* 强制覆盖只读版本/SN 字段, 防止外部写入污染.
         * Boot 版本从 Flash 0x08001800 重读, 避免意外覆写.
         */
        version_get_boot_string(boot_str, sizeof(boot_str));
        version_get_sn_string(sn_str, sizeof(sn_str));

        Modbus_WriteStringToDiscreteRegs(MODBUS_VERSION_REG,
                                         param_p->version,
                                         MODBUS_VERSION_STR_REG_SIZE);
        Modbus_WriteStringToDiscreteRegs(MODBUS_HARD_VERSION_REG,
                                         param_p->hardversion,
                                         MODBUS_VERSION_STR_REG_SIZE);
        Modbus_WriteStringToDiscreteRegs(MODBUS_BOOT_VERSION_REG,
                                         boot_str,
                                         MODBUS_VERSION_STR_REG_SIZE);
        Modbus_WriteStringToDiscreteRegs(MODBUS_SN_REG,
                                         sn_str,
                                         MODBUS_VERSION_STR_REG_SIZE);

        /* ------- RS485 ID 变更检测 (1~247 合法; 立即生效 + 落盘) ------- */
        new_id_u16 = Modbus_ReadDiscreteInputRegister(MODBUS_ID_REG);
        new_id     = (uint8_t)(new_id_u16 & 0xFF);
        if (new_id >= 1 && new_id <= 247 && new_id != param_p->rs485.slave_id) {
            param_p->rs485.slave_id = new_id;
            g_modbus_rtu.slave_id   = new_id;   /* 接收/响应 ID 立即更新 */
            rs485_changed = 1;
        } else if (new_id_u16 != param_p->rs485.slave_id) {
            /* 非法值或回填 - 强制还原显示, 避免误导上位机 */
            Modbus_WriteDiscreteInputRegister(MODBUS_ID_REG, (uint16_t)param_p->rs485.slave_id);
        }

        /* ------- 波特率变更检测 (白名单校验; 落盘 + 复位生效) ------- */
        new_baud = modbus_read_u32_be_regs(MODBUS_BANDRATE_REG);
        if (modbus_is_valid_baudrate(new_baud) && new_baud != param_p->rs485.baudrate) {
            param_p->rs485.baudrate = new_baud;
            rs485_changed = 1;
            baud_changed  = 1;
        } else if (new_baud != param_p->rs485.baudrate) {
            /* 非法波特率 - 还原显示值 */
            modbus_write_u32_be_regs(MODBUS_BANDRATE_REG, param_p->rs485.baudrate);
        }

        /* 任一变更则落盘; 波特率变更需复位后才能让 USART 切换 */
        if (rs485_changed) {
            Param_Save();
            /* 同步参数区映射 (避免 2s 比较段被反向覆盖) */
            memcpy(&param, param_p, sizeof(system_param_t));
            memcpy(&g_modbus_rtu.discrete_inputs[MODBUS_PARM_REG], param_p, sizeof(system_param_t));
        }
        if (baud_changed) {
            /* 让最后一帧响应有机会发完, 再复位让 USART 切到新波特率 */
            delay_ms(200);
            NVIC_SystemReset();
        }
    }
    // 定时比较下 param 参数 , 2s 比较此次参数，判断是否发生变化，如果发生变化 param 和 g_modbus_rtu.discrete_inputs[MODBUS_PARM_REG] 都需要更新
    curTime = Get_Tick();
    if( curTime - startTime > 2000 || curTime < startTime )
    {
        startTime = curTime;
        if( memcmp(&param, param_p, sizeof(system_param_t)) != 0 )
        {
            memcpy(&param, param_p, sizeof(system_param_t));
            memcpy(&g_modbus_rtu.discrete_inputs[MODBUS_PARM_REG], param_p, sizeof(system_param_t));
        }
    }

    if(Modbus_ReadDiscreteInputRegister(MODBUS_RESET_REG) == 1)
    {
        // 复位 持续1秒
        delay_ms(1000);
        NVIC_SystemReset();
    }
    if(Modbus_ReadDiscreteInputRegister(MODBUS_RESTORE_REG) == 1)
    {
        // 恢复出厂设置
        Param_SetDefault();
        // 保存出厂设置
        Param_Save();
        // 持续1秒
        delay_ms(1000);
        NVIC_SystemReset();
    }
    // 设置下标定量程最大值，并且更新中间的值，单位是us ，设定量程为10 时的对应数值
    if(Modbus_ReadDiscreteInputRegister(MODBUS_SET_SCALING_MAX) == 1 )
    {
        system_linear_param_t *linear =  Param_GetLinear();
        // 2倍放大
        float x1 = 0.0f;
        float y1 = linear->linear_start[0];
        float x2 = 10000.0f;
        float y2 = 0.0f;
        
        // 采集 ADC 采集的数据，并且做平均值，赋值给y2
        int32_t adc_sum = 0;
        int32_t adc_temp = 0;
        uint16_t sample_count = 0;
        const uint16_t max_samples = 50;
        uint32_t timeout_start = Get_Tick();
        
        // 采集50个ADC数据进行平均
        for(uint16_t i = 0; i < max_samples; i++)
        {
            // 喂看门狗，防止超时复位
            IWDG_Feed();
            
            // 参考主函数的ADC采集方式，使用全局数据准备标志
            uint32_t wait_start = Get_Tick();
            while(!g_ads1247_data_ready)
            {
                delay_us(100);
                // 超时检测：3秒后跳出
                if(Get_Tick() - wait_start > 3000 || Get_Tick() < wait_start)
                {
                    break;  // 超时，跳出while循环
                }
            }
            
            // 超时检测：如果等待超时，则跳出for循环
            if(!g_ads1247_data_ready)
            {
                break;
            }
            
            // 清除数据准备标志
            g_ads1247_data_ready = 0;
            
            // 读取ADC数据（参考主函数方式）
            adc_temp = ADS1247_ReadData();
            adc_sum += adc_temp;
            sample_count++;
            
            // 等待下一个数据（大约3ms，320Hz采样率）
            delay_ms(10);
        }
        
        // 计算平均值
        if(sample_count > 0)
        {
            y2 = (float)(adc_sum / sample_count);
        }
        else
        {
            y2 = 4261230;  // 默认值
        }

        // 计算线性拟合参数 y = ax + b
        float a = (y2 - y1) / (x2 - x1);
        float b = y1 - a * x1;

        // x = (y - b) / a
        
        // 设置各段的线性拟合参数
        // fitting_a[0], fitting_b[0] 对应 0-1mm 的线性关系
        // fitting_a[1], fitting_b[1] 对应 1-2mm 的线性关系
        // ...
        // fitting_a[9], fitting_b[9] 对应 9-10mm 的线性关系
        
        // 目前由于只有两个标定点，使用全局线性关系
        for(int i = 0; i < 11; i++) {
            linear->linear_fitting_a[i] = a;  // 斜率
            linear->linear_fitting_b[i] = b;  // 截距
            linear->linear_start[i] = linear->linear_fitting_a[i]*i*1000+linear->linear_fitting_b[i];
        }
        
        // 保存线性参数到Flash
        Param_SaveLinear();

        // 清除标定标志
        Modbus_WriteDiscreteInputRegister(MODBUS_SET_SCALING_MAX,0);
    }
    
    // 设置下标定量程最小值，并且更新中间的值，单位是us,设定量程为0 时的对应数值
    if(Modbus_ReadDiscreteInputRegister(MODBUS_SET_SCALING_MIN) == 1 )
    {
        system_linear_param_t *linear =  Param_GetLinear();
        // 2倍放大
        float x1 = 0.0f;
        float y1 = 0.0f;
        float x2 = 10000.0f;
        float y2 = linear->linear_start[10];
        
        // 采集 ADC 采集的数据，并且做平均值，赋值给y1
        int32_t adc_sum = 0;
        int32_t adc_temp = 0;
        uint16_t sample_count = 0;
        const uint16_t max_samples = 50;
        uint32_t timeout_start = Get_Tick();
        
        // 采集50个ADC数据进行平均
        for(uint16_t i = 0; i < max_samples; i++)
        {
            // 喂看门狗，防止超时复位
            IWDG_Feed();
            
            // 参考主函数的ADC采集方式，使用全局数据准备标志
            uint32_t wait_start = Get_Tick();
            while(!g_ads1247_data_ready)
            {
                delay_us(100);
                // 超时检测：3秒后跳出
                if(Get_Tick() - wait_start > 3000 || Get_Tick() < wait_start)
                {
                    break;  // 超时，跳出while循环
                }
            }
            
            // 超时检测：如果等待超时，则跳出for循环
            if(!g_ads1247_data_ready)
            {
                break;
            }
            
            // 清除数据准备标志
            g_ads1247_data_ready = 0;
            
            // 读取ADC数据（参考主函数方式）
            adc_temp = ADS1247_ReadData();
            adc_sum += adc_temp;
            sample_count++;
            
            // 等待下一个数据（大约3ms，320Hz采样率）
            delay_ms(10);
        }
        
        // 计算平均值
        if(sample_count > 0)
        {
            y1 = (float)(adc_sum / sample_count);
        }
        else
        {
            y1 = 1771928;  // 默认值
        }

        // 计算线性拟合参数 y = ax + b
        float a = (y2 - y1) / (x2 - x1);
        float b = y1 - a * x1;

        // x = (y - b) / a
        
        // 设置各段的线性拟合参数
        // fitting_a[0], fitting_b[0] 对应 0-1mm 的线性关系
        // fitting_a[1], fitting_b[1] 对应 1-2mm 的线性关系
        // ...
        // fitting_a[9], fitting_b[9] 对应 9-10mm 的线性关系
        
        // 目前由于只有两个标定点，使用全局线性关系
        for(int i = 0; i < 11; i++) {
            linear->linear_fitting_a[i] = a;  // 斜率
            linear->linear_fitting_b[i] = b;  // 截距
            linear->linear_start[i] = linear->linear_fitting_a[i]*i*1000+linear->linear_fitting_b[i];
        }
        
        // 保存线性参数到Flash
        Param_SaveLinear();

        // 清除标定标志
        Modbus_WriteDiscreteInputRegister(MODBUS_SET_SCALING_MIN,0);
    }
    // 比较下 当前参数是否有发生变化，如果发生变化，则保存当前参数
    if( memcmp(&g_modbus_rtu.discrete_inputs[MODBUS_PARM_REG], &param, sizeof(system_param_t)) != 0 )
    {
        // 更新参数，并且做保存
        memcpy(param_p, &g_modbus_rtu.discrete_inputs[MODBUS_PARM_REG], sizeof(system_param_t));
        // 保存参数里头有保证参数合法性的检查，所以先保存，后拷贝出来
        Param_Save();
        
        memcpy(&param, param_p, sizeof(system_param_t));
        memcpy(&g_modbus_rtu.discrete_inputs[MODBUS_PARM_REG], param_p, sizeof(system_param_t));
    }
}


/**
 * @brief 写入保持寄存器
 */
void Modbus_WriteHoldingRegister(uint16_t addr, uint16_t value)
{
    if (addr < MODBUS_HOLDING_REG_COUNT) {
//        __disable_irq();
        g_modbus_rtu.holding_regs[addr] = value;
//        __enable_irq();
    }
}

/**
 * @brief 写入输入寄存器
 */
void Modbus_WriteInputRegister(uint16_t addr, uint16_t value)
{
    if (addr < MODBUS_INPUT_REG_COUNT) {
//        __disable_irq();
        g_modbus_rtu.input_regs[addr] = value;
//        __enable_irq();
    }
}

/**
 * @brief 写入离散输入寄存器
 */
void Modbus_WriteDiscreteInputRegister(uint16_t addr, uint16_t value)
{
    if (addr < MODBUS_DISCRETE_INPUT_REG_COUNT) {
//        __disable_irq();
        g_modbus_rtu.discrete_inputs[addr] = value;
//        __enable_irq();
    }
}

/**
 * @brief 读取保持寄存器
 */
uint16_t Modbus_ReadHoldingRegister(uint16_t addr)
{
    if (addr < MODBUS_HOLDING_REG_COUNT) {
        return g_modbus_rtu.holding_regs[addr];
    }
    return 0;
}

/**
 * @brief 读取输入寄存器
 */
uint16_t Modbus_ReadInputRegister(uint16_t addr)
{
    if (addr < MODBUS_INPUT_REG_COUNT) {
        return g_modbus_rtu.input_regs[addr];
    }
    return 0;
}
/**
 * @brief 读取离散输入寄存器
 */
uint16_t Modbus_ReadDiscreteInputRegister(uint16_t addr)
{
    if (addr < MODBUS_DISCRETE_INPUT_REG_COUNT) {
        return g_modbus_rtu.discrete_inputs[addr];
    }
    return 0;
}

/**
 * @brief 将ADS1247数据写入Modbus输入寄存器
 */
void Modbus_WriteADS1247Data(int32_t adc_value)
{
    // 将32位ADC数据写入到输入寄存器的0x0000和0x0001地址
    // 高16位写入0x0000，低16位写入0x0001
    Modbus_WriteInputRegister(0x0000, (adc_value >> 16) & 0xFFFF);
    Modbus_WriteInputRegister(0x0001, adc_value & 0xFFFF);
    // 同时写入保持寄存器
    Modbus_WriteHoldingRegister(0x0000, (adc_value >> 16) & 0xFFFF);
    Modbus_WriteHoldingRegister(0x0001, adc_value & 0xFFFF);
}

/**
 * @brief 把字符串按 "高字节在前" 写入连续的离散寄存器
 * @details Modbus 标准: 一个 16bit 寄存器在网络上以 (高字节, 低字节) 顺序发送.
 *          为让上位机按字符顺序解析, 把 src_str[i*2] 放在 reg[i] 的高字节,
 *          src_str[i*2+1] 放在 reg[i] 的低字节. 不足部分以 0 填充.
 */
void Modbus_WriteStringToDiscreteRegs(uint16_t start_reg_addr, const char *src_str, uint16_t reg_count)
{
    uint16_t i;
    uint16_t total_bytes;
    uint16_t src_len;
    uint8_t  hi, lo;

    if (src_str == NULL || reg_count == 0) {
        return;
    }
    total_bytes = reg_count * 2;
    src_len = (uint16_t)strlen(src_str);
    if (src_len > total_bytes) {
        src_len = total_bytes;
    }

    for (i = 0; i < reg_count; i++) {
        uint16_t byte_idx = i * 2;
        hi = (byte_idx     < src_len) ? (uint8_t)src_str[byte_idx]     : 0;
        lo = (byte_idx + 1 < src_len) ? (uint8_t)src_str[byte_idx + 1] : 0;
        Modbus_WriteDiscreteInputRegister(start_reg_addr + i, ((uint16_t)hi << 8) | lo);
    }
}
