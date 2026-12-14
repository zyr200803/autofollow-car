#ifndef __TB6612_H__
#define __TB6612_H__

#include "main.h"
#include "stm32f4xx_hal.h"
#include "stm32f4xx_hal_gpio.h"
#include <stdint.h>

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin);
void STBY_change (void);
void left_zhengzhuan(void);
void left_fanzhuan(void);
void left_stop(void);
void right_zhengzhuan(void);
void right_fanzhuan(void);
void right_stop(void);
void set_left_speed(TIM_HandleTypeDef *htim, uint32_t channel, uint8_t duty);
void set_right_speed(TIM_HandleTypeDef *htim, uint32_t channel, uint8_t duty);






#endif 
