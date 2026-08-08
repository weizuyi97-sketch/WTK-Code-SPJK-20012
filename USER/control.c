#include "control.h"
#include "sys.h"

#include "pwm.h"
#include "delay.h"

uint32_t value_pwm[4] = {0,0,0,0};


void set_control_init(void)
{
	TIM3_PWM_set(0,0);
	TIM3_PWM_set(1,0);
	TIM3_PWM_set(2,0);
	TIM3_PWM_set(3,0);
	delay_ms(1000);			//停止等待 1s钟
}

// 调关速度， 1-100 数值越大，调光变化越快，数值越小调光越慢，
#define CONTROL_ADD_COUNT 5		//增加跨度值
#define CONTROL_DEL_COUNT 10		//减少跨度值
#define CONTROL_INTERVAL_MIN 40
#define CONTROL_INTERVAL_MAX TIM3_PWM_PERIOD

void set_control_pwm_loop(uint32_t v1,uint32_t v2,uint32_t v3,uint32_t v4)
{
	int i = 0;
	uint32_t v[4];
	// 10ms 检查一下数据
	static uint32_t startTime = 0;
	v[0] = v1;v[1] = v2;v[2] = v3;v[3] = v4;
	if( Get_Tick() - startTime >= 10 || Get_Tick() < startTime)
	{
		for( i = 0; i < 4 ; i++ )
		{
			if( v[i] < CONTROL_INTERVAL_MIN ){v[i] = 0;}else
			if( v[i] > CONTROL_INTERVAL_MAX ){v[i] = CONTROL_INTERVAL_MAX;}
			
			if( v[i] != value_pwm[i] )
			{
				if( v[i] > value_pwm[i] )
				{
					if( value_pwm[i] < CONTROL_INTERVAL_MIN ){ 	// 跳过调光值比较小的脉冲，防止控制使LED 驱动芯片逻辑出错
						
						// 以下这部分代码是 使能 LED驱动芯片进入 模拟调光模式
						TIM3_PWM_set(i,0);
						delay_us(1000);
						TIM3_PWM_set(i,CONTROL_INTERVAL_MAX);		// 进入模拟调光模式
						delay_us(1000);
						/****************************/
						
						value_pwm[i] = CONTROL_INTERVAL_MIN;
					}else{
						value_pwm[i] += CONTROL_ADD_COUNT;
						if( value_pwm[i] > v[i] )value_pwm[i] = v[i];	//调光到终点，停止调光
					}
					TIM3_PWM_set(i,value_pwm[i]);		// 进入模拟调光模式
					TIM3_PWM_set(i,value_pwm[i]);		// 进入模拟调光模式
				}else{
					if( value_pwm[i] >= CONTROL_DEL_COUNT ) value_pwm[i] -= CONTROL_DEL_COUNT;
					if( value_pwm[i] < CONTROL_INTERVAL_MIN )
					{
						value_pwm[i] = 0;
					}
					TIM3_PWM_set(i,value_pwm[i]);		// 进入模拟调光模式
				}
			}
		}
		startTime = Get_Tick();
	}
}


