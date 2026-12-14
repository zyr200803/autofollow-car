#ifndef __ENCODER_H__
#define __ENCODER_H__

#include "main.h"
#include "stm32f4xx_hal.h"
#include "stm32f4xx_hal_gpio.h"
#include <stdint.h>

#define left_encode     0
#define right_encode    1
#define ENCODER_COUNTS_PER_REV      1456.0f     //转一圈编码器的计数值，即N，N=4*PPR*减速比，cnt/N才得到车轮转了多少圈;PPR=13 减速比=28            
#define WHEEL_CIRCUMFERENCE_CM      20.4f       //车轮周长:20.4cm

void Encoder_Init(void);
int16_t Encoder_Read(uint8_t which);
float Encoder_GetSpeed(uint8_t which);
float Encoder_GetDistance(uint8_t which);   /* 路程，单位 cm */
void Encoder_Reset(uint8_t which);




#endif