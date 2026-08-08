#ifndef __RS485_H
#define __RS485_H
#include "sys.h"
#include <stdint.h>

// RS485引脚定义
#define RS485_EN_PIN        GPIO_Pin_8
#define RS485_EN_GPIO_PORT  GPIOA
#define RS485_EN_GPIO_CLK   RCC_APB2Periph_GPIOA

// UART1引脚定义 (PA9-TX, PA10-RX)
#define RS485_USART         USART1
#define RS485_USART_CLK     RCC_APB2Periph_USART1
#define RS485_USART_GPIO    GPIOA
#define RS485_USART_TX_PIN  GPIO_Pin_9
#define RS485_USART_RX_PIN  GPIO_Pin_10

// DMA定义 (USART1: TX=DMA1_Channel4, RX=DMA1_Channel5)
#define RS485_DMA_CLK       RCC_AHBPeriph_DMA1
#define RS485_DMA_TX_CH     DMA1_Channel4
#define RS485_DMA_RX_CH     DMA1_Channel5

// 缓冲区大小
#define RS485_TX_BUF_SIZE   256
#define RS485_RX_BUF_SIZE   256

// UART FIFO缓冲区结构体
#define UART_FIFO_SIZE 512
typedef struct {
    uint8_t buffer[UART_FIFO_SIZE];
    volatile uint16_t head;
    volatile uint16_t tail;
    volatile uint16_t count;
} uart_fifo_t;

// 函数声明
void RS485_Init(uint32_t baudrate);
void RS485_SendData(uint8_t *data, uint16_t len);
void RS485_SetDirection(uint8_t dir); // 0:接收, 1:发送
uint16_t RS485_GetRxFifoCount(void);
uint8_t RS485_ReadByte(uint8_t *data);

// FIFO操作函数
void RS485_FifoInit(uart_fifo_t *fifo);
uint8_t RS485_FifoIsEmpty(uart_fifo_t *fifo);
uint8_t RS485_FifoIsFull(uart_fifo_t *fifo);
uint16_t RS485_FifoCount(uart_fifo_t *fifo);
uint16_t RS485_FifoPut(uart_fifo_t *fifo, uint8_t data);
uint16_t RS485_FifoGet(uart_fifo_t *fifo, uint8_t *data);

// 获取FIFO指针
uart_fifo_t* RS485_GetRxFifo(void);

// 全局变量声明
extern uart_fifo_t g_rs485_rx_fifo;
extern uint8_t g_rs485_rx_buf[RS485_RX_BUF_SIZE];

#endif
