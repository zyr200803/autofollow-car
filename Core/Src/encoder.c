#include"encoder.h"
#include "main.h"
#include "stm32f4xx_hal.h"
#include "stm32f4xx_hal_gpio.h"
#include <stdint.h>
#include <sys/_intsup.h>
#include "stm32f4xx_hal_tim.h"
#include "tim.h"   


static int16_t  last_cnt[2]  = {0, 0};   /* 上次读数 */
static uint32_t last_tick[2] = {0, 0};   /* 上次时间 */


void Encoder_Init(void)
{
    GPIO_InitTypeDef gpio = {0};

    /* 给编码器 A/B 相补内部上拉：开漏输出没有上拉时线会浮空，读不到跳变。
     * 写在本文件而不是 tim.c，CubeMX 重新生成也不会被覆盖掉。 */
    gpio.Mode     = GPIO_MODE_AF_PP;
    gpio.Pull     = GPIO_PULLUP;
    gpio.Speed    = GPIO_SPEED_FREQ_LOW;

    gpio.Pin      = GPIO_PIN_6 | GPIO_PIN_7;     /* PA6/PA7 → TIM3_CH1/CH2 */
    gpio.Alternate = GPIO_AF2_TIM3;
    HAL_GPIO_Init(GPIOA, &gpio);

    gpio.Pin      = GPIO_PIN_12 | GPIO_PIN_13;   /* PD12/PD13 → TIM4_CH1/CH2 */
    gpio.Alternate = GPIO_AF2_TIM4;
    HAL_GPIO_Init(GPIOD, &gpio);

    HAL_TIM_Encoder_Start(&htim3, TIM_CHANNEL_ALL);
    HAL_TIM_Encoder_Start(&htim4, TIM_CHANNEL_ALL);
}

int16_t Encoder_Read(uint8_t which)     
{
    if (which == left_encode) 
    {
        return (int16_t)__HAL_TIM_GET_COUNTER(&htim3);
    }
    else                     
    {
        return (int16_t)__HAL_TIM_GET_COUNTER(&htim4);
    }
}

float Encoder_GetSpeed(uint8_t which)       //求轮子一秒转多少圈，求车轮转速
{
    uint32_t now  = HAL_GetTick();
    int16_t  cnt  = Encoder_Read(which);
    int16_t  diff = cnt - last_cnt[which];      //求Δcnt
    uint32_t dt   = now - last_tick[which];     //求Δt 

    last_cnt[which]  = cnt;     /* 本次 - 上次 = 这期间转了多少脉冲 */
    last_tick[which] = now;     /* 经过了多少毫秒 */
    if (dt == 0u) return 0.0f;  

    return (float)diff / (float)dt * 1000.0f / ENCODER_COUNTS_PER_REV;      /* 脉冲/秒 → 转/秒 */
}

float Encoder_GetDistance(uint8_t which)
{
    int16_t cnt = Encoder_Read(which);
    return (float)cnt / ENCODER_COUNTS_PER_REV * WHEEL_CIRCUMFERENCE_CM;
}

void Encoder_Reset(uint8_t which)
{
    if (which == left_encode)
    {
         __HAL_TIM_SET_COUNTER(&htim3, 0);
    }
    else                       
    {
        __HAL_TIM_SET_COUNTER(&htim4, 0);
    }

    last_cnt[which]  = 0;
    last_tick[which] = HAL_GetTick();
}
