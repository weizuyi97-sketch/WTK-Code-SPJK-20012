#include "param_storage.h"
#include "stmflash.h"
#include "version_info.h"
#include <string.h>
#include <stdio.h>

// 全局变量
system_param_t g_system_param;
system_param_t g_system_param_last;

system_linear_param_t g_system_linear_param;
system_linear_param_t g_system_linear_param_last;

/**
 * @brief 计算校验和
 */
uint16_t Param_CalcChecksum(uint8_t *data, uint16_t len)
{
    uint16_t sum = 0;
    uint16_t i;
    
    for (i = 0; i < len; i++) {
        sum += data[i];
    }
    
    return sum;
}

/**
 * @brief 设置默认参数
 */
void Param_SetDefault(void)
{
    // 版本信息
    sprintf(g_system_param.version, DEFAULT_VERSION);
    sprintf(g_system_param.hardversion, HARD_VERSION_STRING);
    sprintf(g_system_param.sn, DEFAULT_SN);
    
    // RS485参数默认值
    g_system_param.rs485.slave_id = 1;
    g_system_param.rs485.func_code = MODBUS_FUNC_READ_HOLDING_REGISTERS;
    g_system_param.rs485.reg_addr = 0;
    g_system_param.rs485.reg_quantity = 10;
    g_system_param.rs485.baudrate = 9600;
    g_system_param.rs485.data_bit = DATA_BIT_8;
    g_system_param.rs485.stop_bit = STOP_BIT_1;
    g_system_param.rs485.parity = PARITY_NONE;
    g_system_param.rs485.format = MODBUS_FORMAT_ABCD;
    g_system_param.rs485.type = MODBUS_TYPE_INT;
    memset(g_system_param.rs485.reserve, 0, sizeof(g_system_param.rs485.reserve));
    
    // ADS1247参数默认值
    g_system_param.ads1247.channel = 0;
    g_system_param.ads1247.pga = 1;
    g_system_param.ads1247.data_rate = 20;
    g_system_param.ads1247.vref_source = 0;
    g_system_param.ads1247.offset_cal = 0;
    g_system_param.ads1247.gain_cal = 0x400000;
    g_system_param.ads1247.enable = 1;
    memset(g_system_param.ads1247.reserve, 0, sizeof(g_system_param.ads1247.reserve));
    
    // 设置有效性标志
    g_system_param.valid_flag = PARAM_VALID_FLAG;
    
    // 清空保留字段
    memset(g_system_param.reserve, 0, sizeof(g_system_param.reserve));
    
    // 计算校验和 (不包括checksum字段本身)
    g_system_param.checksum = Param_CalcChecksum((uint8_t*)&g_system_param, 
                                                   sizeof(system_param_t) - sizeof(uint16_t)-sizeof(g_system_param.reserve));

    memcpy(&g_system_param_last, &g_system_param, sizeof(system_param_t));
    Param_Save();
}

void Param_SetDefaultLinear(void)
{
    // 一个最大值，一个最小值，计算出线性函数的系数  
    // y = ax + b
    // 采集两组数据， 进行计算  
    // -1000um      2424515
    // 10000um      6645127
    
    // 计算斜率a = (y2 - y1) / (x2 - x1)
//    float x1 = -1000.0f;    -1000.0f
//    float y1 = 846820.0f;   84058
//    float x2 = 8000.0f;	  9000.f
//    float y2 = 5156000.0f;  2059217
	
	// 一倍放大
//    float x1 = 0.0f;
//    float y1 = 874908;
//    float x2 = 10000.0f;
//    float y2 = 2119380;
	// 2倍放大
    float x1 = 0.0f;
    float y1 = 1771928;
    float x2 = 10000.0f;
    float y2 = 4261230;
	
//	// 4倍放大
//    float x1 = 0.0f;
//    float y1 = 3527793;
//    float x2 = 10000.0f;
//    float y2 = 8388607;
	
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
        g_system_linear_param.linear_fitting_a[i] = a;  // 斜率
        g_system_linear_param.linear_fitting_b[i] = b;  // 截距
        g_system_linear_param.linear_start[i] = g_system_linear_param.linear_fitting_a[i]*i*1000+g_system_linear_param.linear_fitting_b[i];
    }
    
    // 设置有效性标志
    g_system_linear_param.valid_flag = PARAM_VALID_FLAG;

    g_system_linear_param.checksum = Param_CalcChecksum((uint8_t*)&g_system_linear_param, 
                                                   sizeof(system_linear_param_t) - sizeof(uint16_t)-sizeof(g_system_linear_param.reserve));

    
    memcpy(&g_system_linear_param_last, &g_system_linear_param, sizeof(system_linear_param_t));
    Param_SaveLinear();
}

/**
 * @brief 从Flash读取参数
 */
int Param_Load(void)
{
    uint16_t checksum;
    uint32_t addr;
    uint16_t *p_src;
    uint16_t *p_dst;
    uint16_t i;
    system_param_t g_param;
    uint8_t ready = 0;
    uint8_t valid_count = 0;
    uint8_t valid_flags[3]= {0};
    
    // 依次尝试从3个地址读取参数
    uint32_t addrs[3] = {PARAM_FLASH_ADDR_1, PARAM_FLASH_ADDR_2, PARAM_FLASH_ADDR_3};
    
    for (i = 0; i < 3; i++) {
        addr = addrs[i];
        
        // 清除临时缓冲区，避免无效数据残留
        memset(&g_param, 0, sizeof(system_param_t));

        STMFLASH_Read(addr, (uint16_t *)&g_param, sizeof(system_param_t) / 2);
        
        // 检查有效性标志
        if (g_param.valid_flag != PARAM_VALID_FLAG) {
            continue;
        }
        
        // 验证校验和
        checksum = Param_CalcChecksum((uint8_t*)&g_param, 
                                      sizeof(system_param_t) - sizeof(uint16_t)-sizeof(g_param.reserve));
        
        if (checksum == g_param.checksum) {
            valid_flags[i] = 1;
            valid_count++;
            if( ready == 0 )
            {
                ready = 1;
                // 参数有效，复制到全局变量
                memcpy(&g_system_param_last, &g_param, sizeof(system_param_t));
            }
        }
    }
    // 2. 修复错误备份
    if( valid_count >= 1 )
    {
        for( i = 0; i < 3; i++ )
        {
            // 用第一个有效备份的数据覆盖错误备份
            if( !valid_flags[i] && ready == 1 )
            {
                // 参数有效，复制到全局变量
                STMFLASH_Write(addrs[i], (uint16_t *)&g_system_param_last, sizeof(system_param_t) / 2);
            }
        }
    }else{
        // 所有地址的参数都无效，使用默认参数
        Param_SetDefault();     // 设置默认参数
        Param_Save();           // 保存默认参数
    }

    // 将读取到的有效参数复制到全局变量
    if (ready) {
        memcpy(&g_system_param, &g_system_param_last, sizeof(system_param_t));
    }

    // 处理线性参数
    // 依次尝试从3个地址读取参数
    uint32_t linear_addrs[3] = {PARAM_LINEAR_FLASH_ADDR_1, PARAM_LINEAR_FLASH_ADDR_2, PARAM_LINEAR_FLASH_ADDR_3};
    uint8_t linear_ready = 0;
    uint8_t linear_valid_count = 0;
    uint8_t linear_valid_flags[3]= {0};
    system_linear_param_t linear_param;
    for(i =0; i < 3; i ++)
    {
        addr = linear_addrs[i];
        memset(&linear_param, 0, sizeof(system_linear_param_t));
        
        STMFLASH_Read(addr, (uint16_t *)&linear_param, sizeof(system_linear_param_t) / 2);
        
        // 检查有效性标志
        if (linear_param.valid_flag != PARAM_VALID_FLAG) {
            continue;
        }
        
        // 验证校验和
        checksum = Param_CalcChecksum((uint8_t*)&linear_param, 
                                      sizeof(system_linear_param_t) - sizeof(uint16_t)-sizeof(linear_param.reserve));
        
        if (checksum == linear_param.checksum) {
            linear_valid_flags[i] = 1;
            linear_valid_count++;
            if( linear_ready == 0 )
            {
                linear_ready = 1;
                // 参数有效，复制到全局变量
                memcpy(&g_system_linear_param_last, &linear_param, sizeof(system_linear_param_t));
            }
        }
    }
    // 2. 修复错误备份
    if( linear_valid_count >= 1 )
    {
        for( i = 0; i < 3; i++ )
        {
            // 用第一个有效备份的数据覆盖错误备份
            if( !linear_valid_flags[i] && linear_ready == 1 )
            {
                // 参数有效，复制到全局变量
                STMFLASH_Write(linear_addrs[i], (uint16_t *)&g_system_linear_param_last, sizeof(system_linear_param_t) / 2);
            }
        }
    }else{
        // 所有地址的参数都无效，使用默认参数
        Param_SetDefaultLinear();     // 设置默认参数
        Param_SaveLinear();           // 保存默认参数
    }

    // 将读取到的有效参数复制到全局变量
    if (linear_ready) {
        memcpy(&g_system_linear_param, &g_system_linear_param_last, sizeof(system_linear_param_t));
    }
//Param_SetDefaultLinear();
    return 0;
}

/**
 * @brief 检查参数是否合法
 */
int Param_check(void)
{
    int ret = 0;
    if( g_system_param.rs485.slave_id < 1 || g_system_param.rs485.slave_id > 10 )
    {
        g_system_param.rs485.slave_id = 1;
        ret = -1;
    }
    if( g_system_param.rs485.baudrate == BAUDRATE_2400 || g_system_param.rs485.baudrate == BAUDRATE_4800 
        || g_system_param.rs485.baudrate == BAUDRATE_9600 || g_system_param.rs485.baudrate == BAUDRATE_19200 
        || g_system_param.rs485.baudrate == BAUDRATE_38400 || g_system_param.rs485.baudrate == BAUDRATE_57600 
        || g_system_param.rs485.baudrate == BAUDRATE_115200 || g_system_param.rs485.baudrate == BAUDRATE_256000 )
    {
        // 波特率正常，不做处理
    }else{
        g_system_param.rs485.baudrate = 9600;
        ret = -1;
    }
    if( g_system_param.rs485.data_bit == DATA_BIT_7 || g_system_param.rs485.data_bit == DATA_BIT_8 )
    {
        // 数据位正常，不做处理
    }else{
        g_system_param.rs485.data_bit = DATA_BIT_8;
        ret = -1;
    }
    if( g_system_param.rs485.stop_bit == STOP_BIT_1 || g_system_param.rs485.stop_bit == STOP_BIT_2 )
    {
        // 停止位正常，不做处理
    }else{
        g_system_param.rs485.stop_bit = STOP_BIT_1;
        ret = -1;
    }
    if( g_system_param.rs485.parity == PARITY_NONE || g_system_param.rs485.parity == PARITY_ODD || g_system_param.rs485.parity == PARITY_EVEN )
    {
        // 校验位正常，不做处理
    }else{
        g_system_param.rs485.parity = PARITY_NONE;
        ret = -1;
    }
    if( g_system_param.rs485.format == MODBUS_FORMAT_AB || g_system_param.rs485.format == MODBUS_FORMAT_BA 
        || g_system_param.rs485.format == MODBUS_FORMAT_ABCD || g_system_param.rs485.format == MODBUS_FORMAT_CDAB 
        || g_system_param.rs485.format == MODBUS_FORMAT_DCBA || g_system_param.rs485.format == MODBUS_FORMAT_BADC )
    {
        // 数据格式正常，不做处理
    }else{
        g_system_param.rs485.format = MODBUS_FORMAT_AB;
        ret = -1;
    }
    if( g_system_param.rs485.type == MODBUS_TYPE_FLOAT || g_system_param.rs485.type == MODBUS_TYPE_INT 
        || g_system_param.rs485.type == MODBUS_TYPE_INT10 || g_system_param.rs485.type == MODBUS_TYPE_INT100 
        || g_system_param.rs485.type == MODBUS_TYPE_INT1000 )
    {
        // 数据类型正常，不做处理
    }else{
        g_system_param.rs485.type = MODBUS_TYPE_FLOAT;
        ret = -1;
    }
        // ADS1247参数默认值
    g_system_param.ads1247.channel = 0;
    g_system_param.ads1247.pga = 1;
    g_system_param.ads1247.data_rate = 20;
    g_system_param.ads1247.vref_source = 0;
    g_system_param.ads1247.offset_cal = 0;
    g_system_param.ads1247.gain_cal = 0x400000;
    g_system_param.ads1247.enable = 1;
    memset(g_system_param.ads1247.reserve, 0, sizeof(g_system_param.ads1247.reserve));

    if( g_system_param.valid_flag != PARAM_VALID_FLAG )
    {
        g_system_param.valid_flag = PARAM_VALID_FLAG;
        ret = -1;
    }
   if( g_system_param.version[0] == 0 )
   {
    sprintf(g_system_param.version, DEFAULT_VERSION);
    ret = -1;
   }
   if( g_system_param.sn[0] == 0 )
   {
    sprintf(g_system_param.sn, DEFAULT_SN);
    ret = -1;
   }

    return ret;
}
/**
 * @brief 保存参数到Flash
 */
int Param_Save(void)
{
    uint16_t *p_data;
    uint32_t addrs[3] = {PARAM_FLASH_ADDR_1, PARAM_FLASH_ADDR_2, PARAM_FLASH_ADDR_3};
    uint16_t i;

    system_param_t c_param={0};        // 读取参数

    // 检查参数是否合法
    Param_check();

    // 更新校验和
    g_system_param.checksum = Param_CalcChecksum((uint8_t*)&g_system_param, 
                                                   sizeof(system_param_t) - sizeof(uint16_t)-sizeof(g_system_param.reserve));

    // 设置有效性标志
    g_system_param.valid_flag = PARAM_VALID_FLAG;
    p_data = (uint16_t*)&g_system_param;
    memcpy(&g_system_param_last, &g_system_param, sizeof(system_param_t));
    
    // 写入到3个地址作为备份
    for (i = 0; i < 3; i++) {
        STMFLASH_Read(addrs[i], (uint16_t *)&c_param, sizeof(system_param_t) / 2);
        if( memcmp(&c_param, &g_system_param, sizeof(system_param_t)) == 0 )
        {
            continue;
        }
        STMFLASH_Write(addrs[i], p_data, sizeof(system_param_t) / 2);
    }
    
    return 0;
}

/**
 * @brief 保存线性参数到Flash
 */
int Param_SaveLinear(void)
{
    uint16_t *p_data;
    uint32_t addrs[3] = {PARAM_LINEAR_FLASH_ADDR_1, PARAM_LINEAR_FLASH_ADDR_2, PARAM_LINEAR_FLASH_ADDR_3};
    uint16_t i;
    system_linear_param_t c_param={0};

    // 更新校验和
    g_system_linear_param.checksum = Param_CalcChecksum((uint8_t*)&g_system_linear_param, 
                                                   sizeof(system_linear_param_t) - sizeof(uint16_t)-sizeof(g_system_linear_param.reserve));

    // 设置有效性标志
    g_system_linear_param.valid_flag = PARAM_VALID_FLAG;
    
    p_data = (uint16_t*)&g_system_linear_param;
    memcpy(&g_system_linear_param_last, &g_system_linear_param, sizeof(system_linear_param_t));
    
    // 写入到3个地址作为备份
    for (i = 0; i < 3; i++) {
        STMFLASH_Read(addrs[i], (uint16_t *)&c_param, sizeof(system_linear_param_t) / 2);
        if( memcmp(&c_param, &g_system_linear_param, sizeof(system_linear_param_t)) == 0 )
        {
            continue;
        }
        STMFLASH_Write(addrs[i], p_data, sizeof(system_linear_param_t) / 2);
    }
    return 0;
}

/**
 * @brief 初始化参数系统
 */
void Param_Init(void)
{
    // 尝试从Flash加载参数
    if (Param_Load() != 0) {
        // 加载失败，保存默认参数
        Param_Save();
    }

    // 强制刷新版本号与序列号(不受Flash旧值或主站写入影响)
    // 软件版本号: 强制使用编译时间宏 v1.0.3-YYYYMMDDHHMM
    sprintf(g_system_param.version, DEFAULT_VERSION);
    // 硬件版本号: 强制使用宏 HARD_VERSION_STRING
    sprintf(g_system_param.hardversion, HARD_VERSION_STRING);
    // 序列号: 强制使用芯片唯一ID采集的SN
    version_get_sn_string(g_system_param.sn, sizeof(g_system_param.sn));
}

/**
 * @brief 获取参数指针
 */
system_param_t* Param_Get(void)
{
    return &g_system_param;
}

system_linear_param_t* Param_GetLinear(void)
{
    return &g_system_linear_param;
}

