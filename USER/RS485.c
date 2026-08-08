#include "stm32f10x.h"
#include "string.h"
#include "delay.h"

#define ROW_SIZE 10
#define COL_SIZE 128
#define MODBUS_FRAME_IDLE_MS 5

static uint8_t buffer[ROW_SIZE][COL_SIZE];
static uint8_t buffer_len[ROW_SIZE];
static uint8_t rx_frame[COL_SIZE];

volatile uint8_t write_row = 0;
volatile uint8_t read_row = 0;
volatile uint16_t rx_frame_len = 0;
volatile uint8_t rx_json_mode = 0;
volatile uint32_t rx_last_tick = 0;

static void RS485_QueueFrame(uint8_t *data, uint16_t length)
{
    uint8_t next_row;

    if ((length == 0) || (length > COL_SIZE)) {
        return;
    }

    next_row = (write_row + 1) % ROW_SIZE;
    if (next_row == read_row) {
        return;
    }

    memcpy(buffer[write_row], data, length);
    buffer_len[write_row] = (uint8_t)length;
    write_row = next_row;
}

void RS485_DMA_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    USART_InitTypeDef USART_InitStructure;
    NVIC_InitTypeDef NVIC_InitStructure;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_USART1 | RCC_APB2Periph_GPIOA, ENABLE);
    USART_DeInit(USART1);

    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_8;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &GPIO_InitStructure);
    GPIO_ResetBits(GPIOA, GPIO_Pin_8);

    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_9;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_10;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPU;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    NVIC_InitStructure.NVIC_IRQChannel = USART1_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 3;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority = 3;
    NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&NVIC_InitStructure);

    USART_InitStructure.USART_BaudRate = 9600;
    USART_InitStructure.USART_WordLength = USART_WordLength_8b;
    USART_InitStructure.USART_StopBits = USART_StopBits_1;
    USART_InitStructure.USART_Parity = USART_Parity_No;
    USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    USART_InitStructure.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;

    USART_Init(USART1, &USART_InitStructure);
    USART_ITConfig(USART1, USART_IT_RXNE, ENABLE);
    USART_Cmd(USART1, ENABLE);
}

void USART1_IRQHandler(void)
{
    uint8_t res;

    if (USART_GetITStatus(USART1, USART_IT_RXNE) != RESET) {
        res = (uint8_t)USART_ReceiveData(USART1);

        if ((rx_frame_len == 0) && (res == '{')) {
            rx_json_mode = 1;
        }

        if (rx_frame_len < COL_SIZE) {
            rx_frame[rx_frame_len++] = res;
            rx_last_tick = Get_Tick();

            if (rx_json_mode && (res == '}')) {
                RS485_QueueFrame(rx_frame, rx_frame_len);
                rx_frame_len = 0;
                rx_json_mode = 0;
            }
        } else {
            rx_frame_len = 0;
            rx_json_mode = 0;
        }
    }
}

void RS485_SendData(uint8_t *data, uint16_t len)
{
    GPIO_SetBits(GPIOA, GPIO_Pin_8);
    delay_ms(2);

    while (len--) {
        USART_SendData(USART1, (uint8_t)*data);
        data++;
        while (USART_GetFlagStatus(USART1, USART_FLAG_TC) == RESET);
    }

    GPIO_ResetBits(GPIOA, GPIO_Pin_8);
}

uint16_t RS485_read_data(uint8_t *data, int max)
{
    uint16_t read_len = 0;
    uint32_t now = Get_Tick();

    if ((rx_frame_len > 0) && (!rx_json_mode) &&
        ((now - rx_last_tick >= MODBUS_FRAME_IDLE_MS) || (now < rx_last_tick))) {
        __disable_irq();
        RS485_QueueFrame(rx_frame, rx_frame_len);
        rx_frame_len = 0;
        rx_json_mode = 0;
        __enable_irq();
    }

    if (read_row != write_row) {
        read_len = buffer_len[read_row];
        if (read_len > (uint16_t)max) {
            read_len = (uint16_t)max;
        }

        memcpy(data, buffer[read_row], read_len);
        read_row = (read_row + 1) % ROW_SIZE;
    }

    return read_len;
}
