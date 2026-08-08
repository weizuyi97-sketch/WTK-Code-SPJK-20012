#include "adc.h"
#include "stm32f10x.h"
#include "delay.h"
#include <math.h>

void ADC1_PA2_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStruct;
    ADC_InitTypeDef ADC_InitStruct;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_ADC1, ENABLE);

    GPIO_InitStruct.GPIO_Pin = GPIO_Pin_0 | GPIO_Pin_2 | GPIO_Pin_3 | GPIO_Pin_4;
    GPIO_InitStruct.GPIO_Mode = GPIO_Mode_AIN;
    GPIO_Init(GPIOA, &GPIO_InitStruct);

    RCC_ADCCLKConfig(RCC_PCLK2_Div6);

    ADC_InitStruct.ADC_Mode = ADC_Mode_Independent;
    ADC_InitStruct.ADC_ScanConvMode = DISABLE;
    ADC_InitStruct.ADC_ContinuousConvMode = DISABLE;
    ADC_InitStruct.ADC_ExternalTrigConv = ADC_ExternalTrigConv_None;
    ADC_InitStruct.ADC_DataAlign = ADC_DataAlign_Right;
    ADC_InitStruct.ADC_NbrOfChannel = 1;
    ADC_Init(ADC1, &ADC_InitStruct);

    ADC_TempSensorVrefintCmd(ENABLE);
    delay_us(20);

    ADC_Cmd(ADC1, ENABLE);
    ADC_ResetCalibration(ADC1);
    while(ADC_GetResetCalibrationStatus(ADC1));
    ADC_StartCalibration(ADC1);
    while(ADC_GetCalibrationStatus(ADC1));
}

void ADC1_Sensor_Init(void)
{
    ADC1_PA2_Init();
}

uint16_t ADC1_Read_Channel(uint8_t adc_channel)
{
    ADC_RegularChannelConfig(ADC1, adc_channel, 1, ADC_SampleTime_239Cycles5);
    ADC_SoftwareStartConvCmd(ADC1, ENABLE);
    while(!ADC_GetFlagStatus(ADC1, ADC_FLAG_EOC));

    return ADC_GetConversionValue(ADC1);
}

uint16_t ADC1_Read_Average(uint8_t adc_channel, uint8_t times)
{
    uint8_t i;
    uint32_t sum = 0;

    if (times == 0) {
        times = 1;
    }

    for (i = 0; i < times; i++) {
        sum += ADC1_Read_Channel(adc_channel);
    }

    return (uint16_t)(sum / times);
}

uint16_t ADC1_Read_PA0(void)
{
    return ADC1_Read_Channel(ADC_Channel_0);
}

uint16_t ADC1_Read_PA2(void)
{
    return ADC1_Read_Channel(ADC_Channel_2);
}

uint16_t ADC1_Read_PA3(void)
{
    return ADC1_Read_Channel(ADC_Channel_3);
}

uint16_t ADC1_Read_PA4(void)
{
    return ADC1_Read_Channel(ADC_Channel_4);
}

uint16_t ADC1_GetVddaMv(void)
{
    uint16_t vref_raw = ADC1_Read_Average(ADC_Channel_17, 8);

    if (vref_raw == 0) {
        return 3300;
    }

    return (uint16_t)(((uint32_t)1200 * 4095 + (vref_raw / 2)) / vref_raw);
}

uint16_t ADC1_ReadVoltageMv(uint8_t adc_channel, uint16_t divider_num, uint16_t divider_den)
{
    uint16_t raw;
    uint16_t vdda_mv;
    uint32_t mv;

    if (divider_den == 0) {
        divider_den = 1;
    }

    raw = ADC1_Read_Average(adc_channel, 8);
    vdda_mv = ADC1_GetVddaMv();
    mv = (uint32_t)raw * vdda_mv * divider_num;
    mv = (mv + (4095U * divider_den / 2U)) / (4095U * divider_den);

    if (mv > 65535U) {
        mv = 65535U;
    }

    return (uint16_t)mv;
}

int16_t NTC_100K_4250_ADCToTemp10(uint16_t adc_value)
{
    float r_ntc;
    float temp_k;
    float temp_c;

    if (adc_value == 0 || adc_value >= 4095) {
        return -400;
    }

    r_ntc = 100000.0f * (float)adc_value / (4095.0f - (float)adc_value);
    temp_k = 1.0f / ((1.0f / 298.15f) + (1.0f / 4250.0f) * logf(r_ntc / 100000.0f));
    temp_c = temp_k - 273.15f;

    return (int16_t)(temp_c * 10.0f);
}
