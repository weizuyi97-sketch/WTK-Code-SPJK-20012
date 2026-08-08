#include "adc_sample.h"
#include "stm32f10x.h"
#include <math.h>
#include <string.h>

/*
 * 采样顺序 (规则组):
 *   Rank 1: ADC_IN4   (PA4, NTC)
 *   Rank 2: ADC_IN6   (PA6, 24V 分压)
 *   Rank 3: ADC_IN7   (PA7, 5V  分压)
 *   Rank 4: ADC_IN17  (VREFINT)
 * DMA 以半字模式循环搬运 ADC1->DR 到 g_adc_raw[CH_COUNT][AVG_DEPTH] 的扁平缓冲.
 * ADC 端使用 12bit, 主频取 ADCCLK=12MHz (PCLK2/6, PCLK2=72MHz).
 */

#define ADC_CH_IDX_NTC      0
#define ADC_CH_IDX_24V      1
#define ADC_CH_IDX_5V       2
#define ADC_CH_IDX_VREF     3

#define ADC_TOTAL_SAMPLES   (ADC_SAMPLE_CHANNEL_COUNT * ADC_SAMPLE_AVG_DEPTH)

static volatile uint16_t g_adc_raw[ADC_TOTAL_SAMPLES];

/**
 * @brief 配置 PA4 / PA6 / PA7 为模拟输入
 */
static void adc_gpio_init(void)
{
    GPIO_InitTypeDef gpio = {0};

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);

    gpio.GPIO_Pin   = GPIO_Pin_4 | GPIO_Pin_6 | GPIO_Pin_7;
    gpio.GPIO_Mode  = GPIO_Mode_AIN;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &gpio);
}

/**
 * @brief 配置 DMA1_Channel1 把 ADC1->DR 搬运到 g_adc_raw
 */
static void adc_dma_init(void)
{
    DMA_InitTypeDef dma = {0};

    RCC_AHBPeriphClockCmd(RCC_AHBPeriph_DMA1, ENABLE);

    DMA_DeInit(DMA1_Channel1);
    dma.DMA_PeripheralBaseAddr = (uint32_t)&ADC1->DR;
    dma.DMA_MemoryBaseAddr     = (uint32_t)g_adc_raw;
    dma.DMA_DIR                = DMA_DIR_PeripheralSRC;
    dma.DMA_BufferSize         = ADC_TOTAL_SAMPLES;
    dma.DMA_PeripheralInc      = DMA_PeripheralInc_Disable;
    dma.DMA_MemoryInc          = DMA_MemoryInc_Enable;
    dma.DMA_PeripheralDataSize = DMA_PeripheralDataSize_HalfWord;
    dma.DMA_MemoryDataSize     = DMA_MemoryDataSize_HalfWord;
    dma.DMA_Mode               = DMA_Mode_Circular;
    dma.DMA_Priority           = DMA_Priority_High;
    dma.DMA_M2M                = DMA_M2M_Disable;
    DMA_Init(DMA1_Channel1, &dma);

    DMA_Cmd(DMA1_Channel1, ENABLE);
}

/**
 * @brief 配置 ADC1 规则组 4 通道扫描 + 连续转换 + DMA
 */
static void adc_periph_init(void)
{
    ADC_InitTypeDef adc = {0};

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_ADC1, ENABLE);
    /* ADCCLK = PCLK2 / 6 = 12 MHz (PCLK2 = 72MHz). 上限 14MHz. */
    RCC_ADCCLKConfig(RCC_PCLK2_Div6);

    adc.ADC_Mode               = ADC_Mode_Independent;
    adc.ADC_ScanConvMode       = ENABLE;
    adc.ADC_ContinuousConvMode = ENABLE;
    adc.ADC_ExternalTrigConv   = ADC_ExternalTrigConv_None;
    adc.ADC_DataAlign          = ADC_DataAlign_Right;
    adc.ADC_NbrOfChannel       = ADC_SAMPLE_CHANNEL_COUNT;
    ADC_Init(ADC1, &adc);

    /* 规则组采样时间设为 239.5 周期 (≈20us @12MHz), 适合大阻抗源(NTC 100k) */
    ADC_RegularChannelConfig(ADC1, ADC_Channel_4,        1, ADC_SampleTime_239Cycles5);
    ADC_RegularChannelConfig(ADC1, ADC_Channel_6,        2, ADC_SampleTime_239Cycles5);
    ADC_RegularChannelConfig(ADC1, ADC_Channel_7,        3, ADC_SampleTime_239Cycles5);
    ADC_RegularChannelConfig(ADC1, ADC_Channel_Vrefint,  4, ADC_SampleTime_239Cycles5);

    ADC_TempSensorVrefintCmd(ENABLE);    /* 使能内部 Vrefint 通道 */
    ADC_DMACmd(ADC1, ENABLE);
    ADC_Cmd(ADC1, ENABLE);

    /* 校准 */
    ADC_ResetCalibration(ADC1);
    while (ADC_GetResetCalibrationStatus(ADC1));
    ADC_StartCalibration(ADC1);
    while (ADC_GetCalibrationStatus(ADC1));

    /* 启动连续转换 */
    ADC_SoftwareStartConvCmd(ADC1, ENABLE);
}

void ADC_Sample_Init(void)
{
    memset((void *)g_adc_raw, 0, sizeof(g_adc_raw));
    adc_gpio_init();
    adc_dma_init();
    adc_periph_init();
}

/**
 * @brief 取指定通道近 AVG_DEPTH 次的均值 RAW
 */
static uint16_t adc_channel_avg_raw(uint8_t ch_idx)
{
    uint32_t sum = 0;
    uint16_t i;

    if (ch_idx >= ADC_SAMPLE_CHANNEL_COUNT) {
        return 0;
    }
    for (i = 0; i < ADC_SAMPLE_AVG_DEPTH; i++) {
        sum += g_adc_raw[i * ADC_SAMPLE_CHANNEL_COUNT + ch_idx];
    }
    return (uint16_t)(sum / ADC_SAMPLE_AVG_DEPTH);
}

uint16_t ADC_Sample_GetVDDA_mV(void)
{
    uint16_t raw_vref = adc_channel_avg_raw(ADC_CH_IDX_VREF);
    if (raw_vref == 0) {
        return 0;
    }
    /* VDDA = 4095 * Vrefint / raw_vref, 单位 mV */
    return (uint16_t)((uint32_t)4095 * ADC_VREFINT_CAL_MV / raw_vref);
}

/**
 * @brief 把 RAW 换算成相对于 VDDA 的 mV
 */
static uint16_t adc_raw_to_mv(uint16_t raw)
{
    uint16_t vdda = ADC_Sample_GetVDDA_mV();
    if (vdda == 0) {
        return 0;
    }
    return (uint16_t)((uint32_t)raw * vdda / 4095);
}

uint16_t ADC_Sample_GetChannel_mV(uint8_t idx)
{
    if (idx >= ADC_CH_IDX_VREF) {
        return 0;
    }
    return adc_raw_to_mv(adc_channel_avg_raw(idx));
}

uint16_t ADC_Sample_Get24V_mV(void)
{
    uint32_t adc_mv = adc_raw_to_mv(adc_channel_avg_raw(ADC_CH_IDX_24V));
    return (uint16_t)(adc_mv * ADC_DIVIDER_NUMERATOR / ADC_DIVIDER_DENOMINATOR);
}

uint16_t ADC_Sample_Get5V_mV(void)
{
    uint32_t adc_mv = adc_raw_to_mv(adc_channel_avg_raw(ADC_CH_IDX_5V));
    return (uint16_t)(adc_mv * ADC_DIVIDER_NUMERATOR / ADC_DIVIDER_DENOMINATOR);
}

int16_t ADC_Sample_GetTempC10(void)
{
    /*
     * Vadc = Vcc * Rntc / (Rfixed + Rntc)
     * => Rntc = Rfixed * Vadc / (Vcc - Vadc)
     * Beta 公式: 1/T = 1/T0 + (1/B) * ln(Rntc/R0)
     */
    uint16_t raw = adc_channel_avg_raw(ADC_CH_IDX_NTC);
    uint16_t vdda_mv = ADC_Sample_GetVDDA_mV();
    uint32_t vadc_mv;
    float rntc;
    float tempK;
    float tempC;

    if (raw == 0 || vdda_mv == 0) {
        return 0;
    }

    vadc_mv = (uint32_t)raw * vdda_mv / 4095;
    if (vadc_mv >= vdda_mv) {
        /* 上拉断线/短路保护: 视为极高阻 -> 极低温 */
        return -4000;
    }
    if (vadc_mv == 0) {
        /* NTC 短路: 极高温 */
        return 1500;
    }

    rntc  = (float)ADC_FIXED_RESISTOR_OHM * (float)vadc_mv / (float)(vdda_mv - vadc_mv);
    tempK = 1.0f / (1.0f / ADC_NTC_T0_K + (1.0f / ADC_NTC_B_VALUE) * logf(rntc / (float)ADC_NTC_R0_OHM));
    tempC = tempK - 273.15f;

    if (tempC >  300.0f) tempC =  300.0f;
    if (tempC < -400.0f) tempC = -400.0f;

    return (int16_t)(tempC * 10.0f);
}
