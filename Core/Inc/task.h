#ifndef task_H
#define task_H

#include <stdint.h>

// 调参只在电机待机时进行。变量初值与实车已跑通的参数相同。
typedef struct
{
    float straight_speed;     // 直线速度，编码器计数 / 20 ms
    float curve_speed;        // 弯道基础速度，同上
    float max_speed_offset;   // 满右舵时左轮加、右轮减的计数
    float right_pulse_us;     // 满右舵脉宽，微秒
    float min_right_percent;  // 最左端压线时最低右转量，百分比
} TaskTuning;

extern TaskTuning Task_Tuning;
extern float car_x_cm;
extern float car_y_cm;
void Task_Stop(void);
void Task_EnterStandby(void);  // 强制电机待机并清掉任务和控制历史


void Question_Update(uint32_t mode, uint8_t enable, uint32_t wheel_counts);
void Task3_Update(uint32_t mode, uint8_t enable, uint32_t wheel_counts);


#endif