#ifndef __LED_H
#define __LED_H	 
#include "sys.h"

#define LED0 PAout(1)	// PA8

void LED_Init(void);//≥ı ºªØ

void sys_led_set(uint8_t set);

void sys_toggle_led(void);

#endif
