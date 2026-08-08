#ifndef __RS485_H__
#define __RS485_H__

#include "stdint.h"

void RS485_DMA_Init(void);
uint16_t RS485_read_data(uint8_t *data,int max);
void RS485_SendData(uint8_t *data, uint16_t len);


#endif

