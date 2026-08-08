#include "led.h"
#include "delay.h"
#include "sys.h"
#include "pwm.h"
#include "adc.h"
#include "data.h"
#include "control.h"
#include "rs485.h"
#include "iwdg.h"
#include "lis3dh.h"
#include "modbus_reg.h"
#include "protocol.h"

#define APP_VECTOR_ADDRESS  0x08002800U

uint16_t g_adc_value = 0;
uint16_t g_light_raw = 0;
uint16_t g_temp_raw = 0;
uint16_t g_adc_24v_raw = 0;
uint16_t g_adc_5v_raw = 0;
uint16_t g_temp_value = 0;
uint16_t g_24v_mv = 0;
uint16_t g_5v_mv = 0;
uint16_t g_vdda_mv = 3300;
uint8_t g_rec_command[258];
uint32_t g_led_flag = 0;

static uint16_t scale_light(uint16_t raw)
{
    uint32_t value = (uint32_t)raw * 1000U / 4095U;
    return (uint16_t)(1000U - (value > 1000U ? 1000U : value));
}

static void parse_command_loop(void)
{
    uint32_t length = RS485_read_data(g_rec_command, sizeof(g_rec_command) - 1U);

    if (length == 0U || length >= sizeof(g_rec_command) - 1U) return;

    if (g_rec_command[0] == '{') {
        g_rec_command[length] = 0;
        Protocol_ProcessJson(g_rec_command);
    } else {
        Modbus_RTU_ProcessFrame(g_rec_command, (uint16_t)length);
    }
}

static void sensor_loop(void)
{
    int16_t temp10;
    uint32_t scaled;
    static uint32_t last_sample = 0;
    uint32_t now = Get_Tick();

    if ((now - last_sample < 100U) && (now >= last_sample)) return;
    last_sample = now;

    g_light_raw = ADC1_Read_Average(ADC_Channel_2, 8);
    g_adc_value = scale_light(g_light_raw);

    g_temp_raw = ADC1_Read_Average(ADC_Channel_4, 8);
    temp10 = NTC_100K_4250_ADCToTemp10(g_temp_raw);
    if (temp10 < 0) temp10 = 0;
    if (temp10 > 1000) temp10 = 1000;
    g_temp_value = (uint16_t)temp10;

    g_adc_24v_raw = ADC1_Read_Average(ADC_Channel_0, 8);
    g_adc_5v_raw = ADC1_Read_Average(ADC_Channel_3, 8);
    g_vdda_mv = ADC1_GetVddaMv();

    /* Both dividers are 100k/10k, so input voltage is ADC voltage x 11. */
    scaled = (uint32_t)g_adc_24v_raw * g_vdda_mv * 11U;
    g_24v_mv = (uint16_t)((scaled + 2047U) / 4095U);
    scaled = (uint32_t)g_adc_5v_raw * g_vdda_mv * 11U;
    g_5v_mv = (uint16_t)((scaled + 2047U) / 4095U);
}

static void watchdog_loop(void)
{
    static uint32_t last_feed = 0;
    uint32_t now = Get_Tick();
    if ((now - last_feed >= 20U) || (now < last_feed)) {
        IWDG_Feed();
        last_feed = now;
    }
}

static void led_loop(void)
{
    static uint32_t last_led = 0;
    uint32_t now = Get_Tick();

    if ((now - last_led < 5U) && (now >= last_led)) return;
    last_led = now;

    if (g_led_flag) {
        sys_toggle_led();
        g_led_flag = 0;
    } else if ((now % 1000U) < 5U) {
        sys_toggle_led();
    }
}

/* 0..99 is OFF. 100..1000 maps to the 20kHz PWM compare range. */
static uint16_t led_brightness_to_driver(uint32_t brightness)
{
    if (brightness < 100U) return 0U;
    if (brightness > 1000U) brightness = 1000U;
    return (uint16_t)((brightness * TIM3_PWM_PERIOD + 500U) / 1000U);
}

int main(void)
{
    /* Required when started by the 20012 YMODEM bootloader. */
    SCB->VTOR = APP_VECTOR_ADDRESS;

    delay_init();
    TIM2_Init(999, 48 - 1);       /* 48 MHz system clock -> 1 ms tick */
    data_save_init();
    LED_Init();
    TIM3_PWM_Init(TIM3_PWM_PERIOD, 0);
    ADC1_Sensor_Init();
    RS485_DMA_Init();             /* USART1: PA9/PA10, PA8 direction */
    set_control_init();
    LIS3DH_Init();                /* Software SPI: PB12..PB15 */
    IWDG_Init(IWDG_Prescaler_32, 1000);

    while (1) {
        led_loop();
        set_control_pwm_loop(sys_data.en1 ? led_brightness_to_driver(sys_data.value1) : 0U,
                             sys_data.en2 ? led_brightness_to_driver(sys_data.value2) : 0U,
                             sys_data.en3 ? led_brightness_to_driver(sys_data.value3) : 0U,
                             sys_data.en4 ? led_brightness_to_driver(sys_data.value4) : 0U);
        save_data_loop();
        sensor_loop();
        LIS3DH_Loop();
        parse_command_loop();
        watchdog_loop();
    }
}
