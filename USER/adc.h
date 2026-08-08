#ifndef __ADC_H__
#define __ADC_H__

#include "sys.h"

void ADC1_PA2_Init(void);
void ADC1_Sensor_Init(void);
uint16_t ADC1_Read_Channel(uint8_t adc_channel);
uint16_t ADC1_Read_Average(uint8_t adc_channel, uint8_t times);
uint16_t ADC1_Read_PA2(void);
uint16_t ADC1_Read_PA0(void);
uint16_t ADC1_Read_PA3(void);
uint16_t ADC1_Read_PA4(void);
uint16_t ADC1_GetVddaMv(void);
uint16_t ADC1_ReadVoltageMv(uint8_t adc_channel, uint16_t divider_num, uint16_t divider_den);
int16_t NTC_100K_4250_ADCToTemp10(uint16_t adc_value);


#endif

