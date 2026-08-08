#ifndef __ADC_SAMPLE_H
#define __ADC_SAMPLE_H

#include "sys.h"
#include <stdint.h>

/*
 * ADC1 多通道 DMA 采集:
 *   PA4 / ADC_IN4   : 热敏电阻分压点 (HNTC0603-104F4250FB, R0=100kΩ@25℃, B=4250)
 *                      电路: 3.3V --[100kΩ]-- ADC --[NTC]-- GND
 *                      Vadc 越低代表温度越高 (NTC 阻值变小)
 *   PA6 / ADC_IN6   : 24V 输入电压采样, 分压 100k 串 10k, 比值 1/11
 *   PA7 / ADC_IN7   : 5V  输入电压采样, 分压 100k 串 10k, 比值 1/11
 *   CH17 VREFINT    : 内部 1.20V 参考, 用于反算 VDDA(芯片工作电压)
 *
 * DMA 循环搬运每个通道的 RAW 采样到内存, 上层调用时取均值并换算单位.
 */

#define ADC_SAMPLE_CHANNEL_COUNT    4       // 实际采样通道数
#define ADC_SAMPLE_AVG_DEPTH        16      // 软件平均深度 (每通道)

#define ADC_FIXED_RESISTOR_OHM      100000  // 与 NTC 串联的固定电阻 (100kΩ)
#define ADC_NTC_R0_OHM              100000  // NTC 25℃ 时的电阻 (100kΩ)
#define ADC_NTC_T0_K                298.15f // 25℃ 对应的开尔文温度
#define ADC_NTC_B_VALUE             4250.0f // B25/85

#define ADC_DIVIDER_NUMERATOR       11      // 分压恢复倍数: 110k / 10k = 11
#define ADC_DIVIDER_DENOMINATOR     1

#define ADC_VREFINT_CAL_MV          1200    // 内部参考标称电压 (mV)

void     ADC_Sample_Init(void);
uint16_t ADC_Sample_GetVDDA_mV(void);          // 芯片供电电压 (mV)
uint16_t ADC_Sample_Get5V_mV(void);            // 5V 电源实际电压 (mV)
uint16_t ADC_Sample_Get24V_mV(void);           // 24V 电源实际电压 (mV)
int16_t  ADC_Sample_GetTempC10(void);          // 温度 (0.1℃, 例如 256 => 25.6℃)

/* 获取通道原始电压 (mV), idx: 0=PA4, 1=PA6, 2=PA7 */
uint16_t ADC_Sample_GetChannel_mV(uint8_t idx);

#endif
