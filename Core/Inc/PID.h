#ifndef PID_H
#define PID_H

#define SPEED_PI_MAX 1200

#include "main.h"
#include "stm32f4xx_hal.h"
#include "stm32f4xx_hal_gpio.h"
#include <stdint.h>





extern volatile int Aim_Speed;  // 基础速度，单位为每 20 ms 的编码器计数
extern volatile int Aim_Speed_Offset;  // 左轮加、右轮减的目标速度差量
void Speed_SetTarget(int speed, int offset);
extern volatile int LC_Speed;   // 左轮实际速度，同单位
extern volatile int RC_Speed;   // 右轮实际速度，同单位

float Dir_PID(float error);
void Dir_PD_Reset(void);

int Velocity_L(int target, int measured);
int Velocity_R(int target, int measured);
void Speed_PI_Reset(void);



#endif
