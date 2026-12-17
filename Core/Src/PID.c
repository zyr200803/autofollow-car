#include "main.h"
#include "PID.h"

float dir_kp = 4.0;                 //比例系数
float dir_kd = 1.0;                //微分系数
float last_error = 0.0;             //上一次误差值

float Dir_PID(float error)
{
    float result = dir_kp * error + dir_kd * (error - last_error);              //比例环节 + 微分环节
    last_error = error;             //更新上一次误差值
    return result;
}

void Dir_PD_Reset(void)
{
    last_error = 0.0;             //清零上一次误差值
}



volatile int Aim_Speed = 0;         // 基础速度
volatile int Aim_Speed_Offset = 0;  // 左轮加、右轮减
volatile int LC_Speed = 0;          // 左轮当前速度
volatile int RC_Speed = 0;          // 右轮当前速度

void Speed_SetTarget(int speed, int offset)
{
    // 两个目标参数一起更新，避免 TIM6 读到一新一旧。
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    Aim_Speed = speed;
    Aim_Speed_Offset = offset;
    __set_PRIMASK(primask);
}

float Velocity_Klp = 2.5;float Velocity_Krp = 2.5;              //比例系数
float Velocity_Kli = 1.0;float Velocity_Kri = 1.0;              //积分系数 1.0

static int left_pwm = 0;         // 左轮上一轮的 PI 输出
static int left_last_bias = 0;   // 左轮上一轮的速度误差
static int right_pwm = 0;        // 右轮上一轮的 PI 输出
static int right_last_bias = 0;  // 右轮上一轮的速度误差

void Speed_PI_Reset(void)
{
    left_pwm = 0;
    left_last_bias = 0;
    right_pwm = 0;
    right_last_bias = 0;
}

int Velocity_L(int target, int measured)
{
    int bias = target - measured;  // 目标速度减去实测速度

    // 在上一轮的输出上增加本轮 PI 算出的调整量。
    left_pwm += Velocity_Klp * (bias - left_last_bias)
              + Velocity_Kli * bias;

    left_last_bias = bias;  // 把本轮误差留给下一轮使用

    if (left_pwm > SPEED_PI_MAX)
    {
        left_pwm = SPEED_PI_MAX;
    }
    else if (left_pwm < 0)
    {
        left_pwm = 0;
    }

    return left_pwm;
}

int Velocity_R(int target, int measured)
{
    int bias = target - measured;

    right_pwm += Velocity_Krp * (bias - right_last_bias)
               + Velocity_Kri * bias;

    right_last_bias = bias;

    if (right_pwm > SPEED_PI_MAX)
    {
        right_pwm = SPEED_PI_MAX;
    }
    else if (right_pwm < 0)
    {
        right_pwm = 0;
    }

    return right_pwm;
}