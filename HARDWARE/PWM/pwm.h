#ifndef __PWM_H
#define __PWM_H
#include "sys.h"



void TIM1_PWM_Init(u16 arr,u16 psc);
void TIM3_PWM_Init(u16 arr,u16 psc) ;

/* TIM3 PWM: 72MHz / (0 + 1) / (3599 + 1) = 20kHz */
#define TIM3_PWM_PERIOD  3599U

// index: 0-3 means LED1-LED4, value: 0-3599
void TIM3_PWM_set(uint16_t index,uint16_t value);

#endif
