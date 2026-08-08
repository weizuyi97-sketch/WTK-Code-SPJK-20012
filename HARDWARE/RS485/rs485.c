#include "rs485.h"
#include "stm32f10x.h"
#include <string.h>
#include "delay.h"

// 发送忙等超时时间(ms),防止上一帧异常未完成导致永久死锁
#define RS485_TX_TIMEOUT_MS 100

// 全局变量
uart_fifo_t g_rs485_rx_fifo;
uint8_t g_rs485_rx_buf[RS485_RX_BUF_SIZE];
static uint8_t g_rs485_tx_buf[RS485_TX_BUF_SIZE];
static volatile uint8_t g_rs485_tx_busy = 0;

/**
 * @brief 初始化FIFO缓冲区
 */
void RS485_FifoInit(uart_fifo_t *fifo)
{
    fifo->head = 0;
    fifo->tail = 0;
    fifo->count = 0;
    memset(fifo->buffer, 0, sizeof(fifo->buffer));
}

/**
 * @brief 检查FIFO是否为空
 */
uint8_t RS485_FifoIsEmpty(uart_fifo_t *fifo)
{
    return (fifo->count == 0);
}

/**
 * @brief 检查FIFO是否已满
 */
uint8_t RS485_FifoIsFull(uart_fifo_t *fifo)
{
    return (fifo->count == UART_FIFO_SIZE);
}

/**
 * @brief 获取FIFO中数据个数
 */
uint16_t RS485_FifoCount(uart_fifo_t *fifo)
{
    return fifo->count;
}

/**
 * @brief 向FIFO中写入一个字节
 */
uint16_t RS485_FifoPut(uart_fifo_t *fifo, uint8_t data)
{
    if (RS485_FifoIsFull(fifo)) {
        return 0; // 缓冲区满
    }
    
    fifo->buffer[fifo->head] = data;
    fifo->head = (fifo->head + 1) % UART_FIFO_SIZE;
    __disable_irq();
    fifo->count++;
    __enable_irq();
    
    return 1;
}

/**
 * @brief 从FIFO中读取一个字节
 */
uint16_t RS485_FifoGet(uart_fifo_t *fifo, uint8_t *data)
{
    if (RS485_FifoIsEmpty(fifo)) {
        return 0; // 缓冲区空
    }
    
    *data = fifo->buffer[fifo->tail];
    fifo->tail = (fifo->tail + 1) % UART_FIFO_SIZE;
    __disable_irq();
    fifo->count--;
    __enable_irq();
    
    return 1;
}

/**
 * @brief 设置RS485方向
 * @param dir: 0=接收模式, 1=发送模式
 */
void RS485_SetDirection(uint8_t dir)
{
    if (dir) {
        GPIO_SetBits(RS485_EN_GPIO_PORT, RS485_EN_PIN);  // 发送模式
    } else {
        GPIO_ResetBits(RS485_EN_GPIO_PORT, RS485_EN_PIN); // 接收模式
    }
}

/**
 * @brief RS485初始化
 * @param baudrate: 波特率
 */
void RS485_Init(uint32_t baudrate)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    USART_InitTypeDef USART_InitStructure;
    DMA_InitTypeDef DMA_InitStructure;
    NVIC_InitTypeDef NVIC_InitStructure;
    
    // 初始化FIFO
    RS485_FifoInit(&g_rs485_rx_fifo);
    
    // 使能时钟 (USART1 位于 APB2)
    RCC_APB2PeriphClockCmd(RS485_EN_GPIO_CLK | RCC_APB2Periph_GPIOA | RCC_APB2Periph_AFIO | RS485_USART_CLK, ENABLE);
    RCC_AHBPeriphClockCmd(RS485_DMA_CLK, ENABLE);
    
    // 配置RS485使能引脚 PA8
    GPIO_InitStructure.GPIO_Pin = RS485_EN_PIN;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(RS485_EN_GPIO_PORT, &GPIO_InitStructure);
    
    // 配置USART1 TX引脚 PA9
    GPIO_InitStructure.GPIO_Pin = RS485_USART_TX_PIN;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(RS485_USART_GPIO, &GPIO_InitStructure);
    
    // 配置USART1 RX引脚 PA10
    GPIO_InitStructure.GPIO_Pin = RS485_USART_RX_PIN;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN_FLOATING;
    GPIO_Init(RS485_USART_GPIO, &GPIO_InitStructure);
    
    // 默认设置为接收模式
    RS485_SetDirection(0);
    
    // 配置USART1
    USART_InitStructure.USART_BaudRate = baudrate;
    USART_InitStructure.USART_WordLength = USART_WordLength_8b;
    USART_InitStructure.USART_StopBits = USART_StopBits_1;
    USART_InitStructure.USART_Parity = USART_Parity_No;
    USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    USART_InitStructure.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;
    USART_Init(RS485_USART, &USART_InitStructure);
    
    // 配置DMA接收
    DMA_DeInit(RS485_DMA_RX_CH);
    DMA_InitStructure.DMA_PeripheralBaseAddr = (uint32_t)&(RS485_USART->DR);
    DMA_InitStructure.DMA_MemoryBaseAddr = (uint32_t)g_rs485_rx_buf;
    DMA_InitStructure.DMA_DIR = DMA_DIR_PeripheralSRC;
    DMA_InitStructure.DMA_BufferSize = RS485_RX_BUF_SIZE;
    DMA_InitStructure.DMA_PeripheralInc = DMA_PeripheralInc_Disable;
    DMA_InitStructure.DMA_MemoryInc = DMA_MemoryInc_Enable;
    DMA_InitStructure.DMA_PeripheralDataSize = DMA_PeripheralDataSize_Byte;
    DMA_InitStructure.DMA_MemoryDataSize = DMA_MemoryDataSize_Byte;
    DMA_InitStructure.DMA_Mode = DMA_Mode_Circular;
    DMA_InitStructure.DMA_Priority = DMA_Priority_High;
    DMA_InitStructure.DMA_M2M = DMA_M2M_Disable;
    DMA_Init(RS485_DMA_RX_CH, &DMA_InitStructure);
    
    // 使能USART1空闲中断
    NVIC_InitStructure.NVIC_IRQChannel = USART1_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 1;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority = 1;
    NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&NVIC_InitStructure);
    
    // 使能DMA发送完成中断 (USART1 TX = DMA1_Channel4)
    NVIC_InitStructure.NVIC_IRQChannel = DMA1_Channel4_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 1;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority = 2;
    NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&NVIC_InitStructure);
    
    // 使能USART1的DMA接收和空闲中断
    USART_DMACmd(RS485_USART, USART_DMAReq_Rx, ENABLE);
    USART_ITConfig(RS485_USART, USART_IT_IDLE, ENABLE);
    
    // 使能DMA接收
    DMA_Cmd(RS485_DMA_RX_CH, ENABLE);
    
    // 使能USART1
    USART_Cmd(RS485_USART, ENABLE);
}

/**
 * @brief RS485发送数据(使用DMA)
 * @param data: 数据指针
 * @param len: 数据长度
 */
void RS485_SendData(uint8_t *data, uint16_t len)
{
    DMA_InitTypeDef DMA_InitStructure;
    uint32_t start_tick;
    
    if (len == 0 || len > RS485_TX_BUF_SIZE) {
        return;
    }
    
    // 等待上一次发送完成(带超时保护,防止上一帧异常导致永久死锁)
    start_tick = Get_Tick();
    while (g_rs485_tx_busy) {
        if (Get_Tick() - start_tick > RS485_TX_TIMEOUT_MS) {
            // 超时:强制复位发送状态,避免死锁
            DMA_Cmd(RS485_DMA_TX_CH, DISABLE);
            USART_DMACmd(RS485_USART, USART_DMAReq_Tx, DISABLE);
            USART_ITConfig(RS485_USART, USART_IT_TC, DISABLE);
            RS485_SetDirection(0);
            g_rs485_tx_busy = 0;
            break;
        }
    }
    
    g_rs485_tx_busy = 1;
    
    // 复制数据到发送缓冲区
    memcpy(g_rs485_tx_buf, data, len);
    
    // 切换到发送模式
    RS485_SetDirection(1);
		
		// 发送数据前增加 20us的延时
		delay_us(20);
		
    // 配置DMA发送
    DMA_DeInit(RS485_DMA_TX_CH);
    DMA_InitStructure.DMA_PeripheralBaseAddr = (uint32_t)&(RS485_USART->DR);
    DMA_InitStructure.DMA_MemoryBaseAddr = (uint32_t)g_rs485_tx_buf;
    DMA_InitStructure.DMA_DIR = DMA_DIR_PeripheralDST;
    DMA_InitStructure.DMA_BufferSize = len;
    DMA_InitStructure.DMA_PeripheralInc = DMA_PeripheralInc_Disable;
    DMA_InitStructure.DMA_MemoryInc = DMA_MemoryInc_Enable;
    DMA_InitStructure.DMA_PeripheralDataSize = DMA_PeripheralDataSize_Byte;
    DMA_InitStructure.DMA_MemoryDataSize = DMA_MemoryDataSize_Byte;
    DMA_InitStructure.DMA_Mode = DMA_Mode_Normal;
    DMA_InitStructure.DMA_Priority = DMA_Priority_High;
    DMA_InitStructure.DMA_M2M = DMA_M2M_Disable;
    DMA_Init(RS485_DMA_TX_CH, &DMA_InitStructure);
    
    // 使能DMA发送完成中断
    DMA_ITConfig(RS485_DMA_TX_CH, DMA_IT_TC, ENABLE);
    
    // 使能USART1的DMA发送
    USART_DMACmd(RS485_USART, USART_DMAReq_Tx, ENABLE);
    
    // 启动DMA发送
    DMA_Cmd(RS485_DMA_TX_CH, ENABLE);
}

/**
 * @brief 获取接收FIFO中的数据个数
 */
uint16_t RS485_GetRxFifoCount(void)
{
    return RS485_FifoCount(&g_rs485_rx_fifo);
}

/**
 * @brief 从接收FIFO读取一个字节
 */
uint8_t RS485_ReadByte(uint8_t *data)
{
    return RS485_FifoGet(&g_rs485_rx_fifo, data);
}

/**
 * @brief 获取RX FIFO指针
 */
uart_fifo_t* RS485_GetRxFifo(void)
{
    return &g_rs485_rx_fifo;
}

/**
 * @brief USART1中断服务函数 - 处理空闲中断
 */
void USART1_IRQHandler(void)
{
    uint16_t recv_len;
    uint16_t i;
    static uint16_t old_pos = 0;
    uint16_t cur_pos;
    
    if (USART_GetITStatus(RS485_USART, USART_IT_IDLE) != RESET) {
        // 清除空闲中断标志
        RS485_USART->SR;
        RS485_USART->DR;
        
        // 获取当前DMA接收位置
        cur_pos = RS485_RX_BUF_SIZE - DMA_GetCurrDataCounter(RS485_DMA_RX_CH);
        
        // 计算接收到的数据长度
        if (cur_pos >= old_pos) {
            recv_len = cur_pos - old_pos;
        } else {
            recv_len = RS485_RX_BUF_SIZE - old_pos + cur_pos;
        }
        
        // 将数据写入FIFO
        for (i = 0; i < recv_len; i++) {
            RS485_FifoPut(&g_rs485_rx_fifo, g_rs485_rx_buf[(old_pos + i) % RS485_RX_BUF_SIZE]);
        }
        
        old_pos = cur_pos;
    }
    
    // 处理发送完成(TC)中断: 最后一个字节已真正发出,切回接收模式
    if (USART_GetITStatus(RS485_USART, USART_IT_TC) != RESET) {
        USART_ClearITPendingBit(RS485_USART, USART_IT_TC);
        // 关闭TC中断,避免持续触发
        USART_ITConfig(RS485_USART, USART_IT_TC, DISABLE);
        
        // 切换到接收模式并清除发送忙标志
        RS485_SetDirection(0);
        g_rs485_tx_busy = 0;
    }
}

/**
 * @brief DMA1通道4中断服务函数 - 处理USART1 TX发送完成
 */
void DMA1_Channel4_IRQHandler(void)
{
    if (DMA_GetITStatus(DMA1_IT_TC4) != RESET) {
        // 清除DMA传输完成中断标志
        DMA_ClearITPendingBit(DMA1_IT_TC4);
        
        // 关闭DMA及其TX请求(DMA已把最后一个字节写入USART->DR)
        DMA_Cmd(RS485_DMA_TX_CH, DISABLE);
        USART_DMACmd(RS485_USART, USART_DMAReq_Tx, DISABLE);
        DMA_ITConfig(RS485_DMA_TX_CH, DMA_IT_TC, DISABLE);
        
        // 此刻移位寄存器可能仍在发送最后一个字节,
        // 改用USART发送完成(TC)中断,待最后一个字节真正发出后再切回接收,
        // 避免在中断里忙等阻塞其它中断
        USART_ClearFlag(RS485_USART, USART_FLAG_TC);
        USART_ITConfig(RS485_USART, USART_IT_TC, ENABLE);
    }
}
