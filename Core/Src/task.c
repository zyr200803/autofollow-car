#include "task.h"
#include "encoder.h"
#include "gray_sensor.h"
#include "mpu6050.h"
#include "PID.h"
#include "tim.h"


#define TASK1_SPEED             100
#define TASK1_MIN_DISTANCE_CM   30.0f
#define TASK1_MAX_DISTANCE_CM   300.0f
#define SERVO_CENTER_US         1500u
#define TASK2_RIGHT_PULSE_US    950u    // 任务二满右舵时的脉宽
#define TASK2_MIN_RIGHT_RATIO  0.30f   // 右弯循迹最少给 30% 的右转量
#define TASK2_CURVE_SPEED      50      // 右弯基础速度，单位为计数 / 20 ms
#define TASK2_MAX_SPEED_OFFSET 10      // 满右舵时左轮加 10，右轮减 10
#define TASK2_RETURN_MIN_DISTANCE_CM 70.0f
#define SERVO_MAX_OFFSET_US     210.0f
#define SERVO_SIGN              1.0f
//循迹
#define LINE_KP          60.0f  // 试调起点，单位 µs/格
#define LINE_SERVO_SIGN  -1.0f   // 试调起点，正负号取决于舵机安装方向

uint8_t task_state = 0;  // 任务状态机：0=等待开始，1=执行任务，2=任务完成
static uint8_t was_enable = 0;  // 上一次的使能信号状态
static uint8_t running = 0;  // 任务运行标志：0=未运行，1=正在运行
static float start_yaw = 0.0f;  // 任务开始时的偏航角
static uint32_t start_counts = 0;  // 任务开始时的轮子
static uint32_t last_update_ms = 0;  // 上一次更新任务状态的时间戳
static uint32_t beep_start_ms;
static uint32_t beep_duration_ms;

typedef enum
{
    TASK2_STRAIGHT,         // A → B
    TASK2_RIGHT_CURVE,      // B → C
    TASK2_RETURN_STRAIGHT,  // C → D
    TASK2_RETURN_CURVE      // D → A
} Task2Step;


static Task2Step task2_step;
static uint32_t active_mode;        //发车时选择的模式
static uint32_t task2_last_line_ms;
static void Task2_Update(uint32_t wheel_counts);



static void Buzzer_Start(uint32_t duration_ms)      // 开始蜂鸣器，持续指定的毫秒数
{
    beep_start_ms = HAL_GetTick();
    beep_duration_ms = duration_ms;
    HAL_GPIO_WritePin(fengming_GPIO_Port, fengming_Pin, GPIO_PIN_SET);
}

static void Buzzer_Update(void)
{
    if (beep_duration_ms != 0u &&
        HAL_GetTick() - beep_start_ms >= beep_duration_ms)
    {
        HAL_GPIO_WritePin(fengming_GPIO_Port, fengming_Pin, GPIO_PIN_RESET);
        beep_duration_ms = 0u;
    }
}

void Task1_Stop(void)
{
    Speed_SetTarget(0, 0);  // 停车并清除差速
    running = 0;       // 重置任务开始标志
    __HAL_TIM_SET_COMPARE(&htim10, TIM_CHANNEL_1, SERVO_CENTER_US);
}

static void Drive_Straight(int speed,float target_yaw)       // 让小车沿着初始偏航角方向直行，速度单位为每 20 ms 的编码器计数
{
    float error = target_yaw - MPU_GetYaw(); // 计算偏航角误差

    // 让误差保持在 -180° 到 +180° 的范围内，避免出现大角度跳变
    if(error > 180.0f){
        error -= 360.0f;
    }
    if(error < -180.0f){
        error += 360.0f;
    }

    float offset = SERVO_SIGN * Dir_PID(error);  // 计算舵机偏移量
    if(offset > SERVO_MAX_OFFSET_US){       // 限制舵机偏移量在最大范围内
        offset = SERVO_MAX_OFFSET_US;
    }else if(offset < -SERVO_MAX_OFFSET_US){
        offset = -SERVO_MAX_OFFSET_US;
    }

    uint32_t servo_us = (uint32_t)(SERVO_CENTER_US - offset);  // 计算舵机占空比
    __HAL_TIM_SET_COMPARE(&htim10, TIM_CHANNEL_1, servo_us);  // 设置舵机占空比
    Speed_SetTarget(speed, 0);
}

void Question_Update(uint32_t mode, uint8_t enable,uint32_t wheel_counts){
    Buzzer_Update();
    uint8_t start = (enable&& !was_enable);  // 检测到使能信号的上升沿，表示任务开始
    was_enable = enable;  // 更新上一次的使能信号状态

    if(!enable || (mode != 1u && mode != 2u) ||(running && mode != active_mode)){               //发车后切换题目会停车
        Task1_Stop();
        return;
    }
    uint32_t now = HAL_GetTick();
    if(start){
        start_yaw = MPU_GetYaw();
        start_counts=wheel_counts;
        active_mode = mode;
        task2_step = TASK2_STRAIGHT;
        last_update_ms=now;
        Dir_PD_Reset();
        running = 1;  // 设置任务运行标志
        Buzzer_Start(300u);
    }

    if(!running||now - last_update_ms < 20u){       //没在跑或上次执行完不足20ms就返回
        return;
    }last_update_ms = now;


    if(mode == 2u){         //任务二
        Task2_Update(wheel_counts);
        return;
    }


    int32_t delta = (int32_t)(wheel_counts - start_counts);     //计算轮子转过的编码器计数差值
    float distance_cm = delta * WHEEL_CIRCUMFERENCE_CM/ (2.0f * ENCODER_COUNTS_PER_REV);
    if (distance_cm >= TASK1_MAX_DISTANCE_CM ||
        (distance_cm >= TASK1_MIN_DISTANCE_CM && Gray_ReadBits() != 0u)){   //走过最大距离或走过最小距离且识别到黑线时停车
        Task1_Stop();
        Buzzer_Start(400u);
        return;
    }

    Drive_Straight(TASK1_SPEED, start_yaw);  //保持直行

}

static uint8_t Task2_FollowLine(int *speed_offset){
    GraySample_t gray;
    Gray_Sample(&gray);

    uint8_t found = (gray.bits != 0u);
    float right_ratio = 1.0f;       //丢线时用最大右转角度

    if (found)      //检测到黑线时通过黑线位置换算右转角度
    {
        // 第 1 路在左端、第 8 路在右端。
        right_ratio = (gray.pos - 1.0f) / 7.0f;
        right_ratio = right_ratio * (2.0f - right_ratio);
        if (right_ratio < TASK2_MIN_RIGHT_RATIO)
            right_ratio = TASK2_MIN_RIGHT_RATIO;
    }

    float offset = ((float)TASK2_RIGHT_PULSE_US - SERVO_CENTER_US) * right_ratio;
    uint32_t servo_us = (uint32_t)(SERVO_CENTER_US + offset);

    __HAL_TIM_SET_COMPARE(&htim10, TIM_CHANNEL_1, servo_us);
    *speed_offset = (int)(right_ratio * TASK2_MAX_SPEED_OFFSET + 0.5f);
    return found;

    // if(gray.bits == 0u){  // 没有检测到黑线，停止任务
    //     return 0u;
    // }

    // float offset = LINE_SERVO_SIGN * LINE_KP * gray.err;  // 计算舵机偏移量
    // if(offset > SERVO_MAX_OFFSET_US){       // 限制舵机偏移量在最大范围内
    //     offset = SERVO_MAX_OFFSET_US;
    // }else if(offset < -SERVO_MAX_OFFSET_US){
    //     offset = -SERVO_MAX_OFFSET_US;
    // }

    // uint32_t servo_us = (uint32_t)(SERVO_CENTER_US + offset);
    // __HAL_TIM_SET_COMPARE(&htim10, TIM_CHANNEL_1, servo_us);        // 设置舵机占空比

    // return 1u;
}

void Task2_Update(uint32_t wheel_counts){
    uint32_t now = HAL_GetTick();

    float reverse_yaw;
    if (start_yaw >= 0.0f)
    {
        reverse_yaw = start_yaw - 180.0f;
    }
    else
    {
        reverse_yaw = start_yaw + 180.0f;
    }

    uint8_t returning;
    float target_yaw;

    if (task2_step == TASK2_RETURN_STRAIGHT ||
    task2_step == TASK2_RETURN_CURVE)
    {
        returning = 1;             // C→D 或 D→A
        target_yaw = reverse_yaw;
    }
    else
    {
        returning = 0;             // A→B 或 B→C
        target_yaw = start_yaw;
    }


    if(task2_step == TASK2_STRAIGHT || task2_step == TASK2_RETURN_STRAIGHT){
        int32_t delta = (int32_t)(wheel_counts - start_counts);     //计算轮子转过的编码器计数差值
        float distance_cm = delta * WHEEL_CIRCUMFERENCE_CM/ (2.0f * ENCODER_COUNTS_PER_REV);

        float min_distance_cm = TASK1_MIN_DISTANCE_CM;
        if (returning == 1)
        {
            min_distance_cm = TASK2_RETURN_MIN_DISTANCE_CM;
        }

        if (distance_cm >= min_distance_cm && Gray_ReadBits() != 0u){   //走过最小距离且识别到黑线时进弯
            if (returning == 1){
                task2_step = TASK2_RETURN_CURVE;  // 到 D，进第二个弯
            }
            else{
                task2_step = TASK2_RIGHT_CURVE;   // 到 B，进第一个弯
            }
            task2_last_line_ms = now;
            Speed_SetTarget(TASK2_CURVE_SPEED, 0);
            Buzzer_Start(400u);
            return;
        }
    if (distance_cm >= TASK1_MAX_DISTANCE_CM)
        {
            Task1_Stop();  // 直线走到上限还没找到弯道
            return;
        }

    Drive_Straight(TASK1_SPEED, target_yaw);
    return;
    }
    int speed_offset;
    if (Task2_FollowLine(&speed_offset))
    {
        task2_last_line_ms = now;
    }
    else
    {
        if (now - task2_last_line_ms >= 1000u)
        {
            Task1_Stop();  // 连续丢线超时
            return;
        }

        // 丢线且接近发车反向时，判定半圈完成。
        float turn = MPU_GetYaw() - target_yaw;
        if (turn > 180.0f)
            turn -= 360.0f;
        else if (turn < -180.0f)
            turn += 360.0f;

        if (turn >= 150.0f || turn <= -150.0f)
        {
            if (task2_step == TASK2_RIGHT_CURVE){
                task2_step = TASK2_RETURN_STRAIGHT;  // 到 C，切到返程直行
                start_counts = wheel_counts;        // 从 C 重新计里程
                Dir_PD_Reset();
                Drive_Straight(TASK1_SPEED, reverse_yaw);
            }
            else{
                Task1_Stop();  // 第二个弯结束，到 A 停车
            }
            Buzzer_Start(400u);
            return;
        }
    }

    Speed_SetTarget(TASK2_CURVE_SPEED, speed_offset);

}
