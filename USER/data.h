#ifndef __DATA_H__
#define __DATA_H__

#include "stdint.h"


#define CH_EN1 1
#define CH_EN2 1
#define CH_EN3 1
#define CH_EN4 1


void data_save_init(void);

typedef struct{
	uint8_t en1;
	uint8_t en2;
	uint8_t en3;
	uint8_t en4;
	
	uint32_t value1;
	uint32_t value2;
	uint32_t value3;
	uint32_t value4;
	uint8_t version[20];
}_SYS_DATA;

extern _SYS_DATA sys_data;

void save_data_loop(void);



#endif
