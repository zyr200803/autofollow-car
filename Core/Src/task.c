#include "task.h"
#include "encoder.h"
#include "gray_sensor.h"
#include "mpu6050.h"
#include "PID.h"
#include "stm32f4xx_hal_gpio.h"
#include "tim.h"
#include <math.h>


#define TASK1_SPEED                     100
#define TASK1_MIN_DISTANCE_CM           30.0f
#define TASK1_MAX_DISTANCE_CM           300.0f
#define SERVO_CENTER_US                 1500u
#define SERVO_SETTLE_MS                 400u  // 回中后留出机械动作时间，使用主循环计时
#define TASK2_RIGHT_PULSE_US            950u    // 任务二满右舵时的脉宽
#define TASK2_MIN_RIGHT_RATIO           0.30f   // 右弯循迹最少给 30% 的右转量
#define TASK2_CURVE_SPEED               50      // 右弯基础速度，单位为计数 / 20 ms
#define TASK2_MAX_SPEED_OFFSET          10      // 满右舵时左轮加 10，右轮减 10
#define TASK2_RETURN_MIN_DISTANCE_CM    80.0f
#define SERVO_MAX_OFFSET_US             210.0f

// 返程目标比正反向小 5°，试车时让车辆略向赛道外侧靠。
#define TASK2_RETURN_YAW_DEG        175.0f
#define TASK2_EXIT_WINDOW_DEG       170.0f  // 第一弯丢线后允许切入返程的角度下限
#define TASK2_EXIT_APPROACH_DEG     160.0f  // 接近出弯时，丢线搜索改用较小右舵
#define TASK2_EXIT_SEARCH_RATIO     0.35f
#define TASK2_EXIT_SETTLE_MS        200u   // 返程开始后短时间内限制继续右转
#define TASK2_EXIT_RIGHT_US         12.0f   // 相对中位的最大向右脉宽变化


TaskTuning Task_Tuning = {
    .straight_speed = TASK1_SPEED,
    .curve_speed = TASK2_CURVE_SPEED,
    .max_speed_offset = TASK2_MAX_SPEED_OFFSET,
    .right_pulse_us = TASK2_RIGHT_PULSE_US,
    .min_right_percent = TASK2_MIN_RIGHT_RATIO * 100.0f
};

uint8_t task_state = 0;  // 任务状态机：0=等待开始，1=执行任务，2=任务完成
static uint8_t was_enable = 0;  // 上一次的使能信号状态
static uint8_t servo_enabled = 0;  // 仅在任务发车后开启舵机 PWM
static uint8_t running = 0;  // 任务运行标志：0=未运行，1=正在运行
static uint8_t starting;  // 等待前轮回中，期间保持零速度
static uint8_t center_pending;
static uint32_t center_started_ms;
static uint32_t starting_ms;
static uint32_t previous_mode;  // 上电为 T0，不自动发回中脉冲
static float start_yaw = 0.0f;  // 任务开始时的偏航角
static uint32_t start_counts = 0;  // 任务开始时的轮子
static uint32_t last_update_ms = 0;  // 上一次更新任务状态的时间戳
//相对发车时坐标；x正：相对发车时向前、y正：相对发车时向右
float car_x_cm = 0.0f;
float car_y_cm = 0.0f;

// 上一次用于位置计算的左右轮累计计数之和
static uint32_t position_last_counts = 0;

// 上一次相对发车方向的航向角，单位：度
static float position_last_angle = 0.0f;

static uint32_t beep_start_ms;
static uint32_t beep_duration_ms;
static uint32_t led_start_ms;
static uint32_t led_duration_ms;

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
static uint32_t task2_return_started_ms;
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


static void LED_Start(uint32_t duration_ms)     
{
    led_start_ms = HAL_GetTick();
    led_duration_ms = duration_ms;
    HAL_GPIO_WritePin(LED1R_GPIO_Port, LED1R_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_5, GPIO_PIN_RESET);

}
static void LED_Update(void)
{
    if (led_duration_ms != 0u &&
        HAL_GetTick() - led_start_ms >= led_duration_ms)
    {
        HAL_GPIO_WritePin(LED1R_GPIO_Port, LED1R_Pin, GPIO_PIN_SET);
        HAL_GPIO_WritePin(GPIOC, GPIO_PIN_5, GPIO_PIN_SET);
        led_duration_ms = 0u;
    }
}


void Task_Stop(void)
{
    Speed_SetTarget(0, 0);  // 停车并清除差速
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 0u);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, 0u);
    starting = 0u;
    running = 0;       // 重置任务开始标志
    if (servo_enabled)
        __HAL_TIM_SET_COMPARE(&htim10, TIM_CHANNEL_1, SERVO_CENTER_US);
}

void Task_EnterStandby(void)
{
    HAL_GPIO_WritePin(STBY_GPIO_Port, STBY_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(LED1B_GPIO_Port, LED1B_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(LED2B_GPIO_Port, LED2B_Pin, GPIO_PIN_SET);
    Task_Stop();
    was_enable = 0u;
    Dir_PD_Reset();
    Speed_PI_Reset();
    if (servo_enabled)
        HAL_TIM_PWM_Stop(&htim10, TIM_CHANNEL_1);
    servo_enabled = 0u;
    center_pending = 0u;
}

// 重启 PWM 前先装入中位值并重置计数，避免延续上次转弯的脉冲或半个周期
static void Servo_CenterStart(void)
{
    if (servo_enabled)
        HAL_TIM_PWM_Stop(&htim10, TIM_CHANNEL_1);
    __HAL_TIM_SET_COMPARE(&htim10, TIM_CHANNEL_1, SERVO_CENTER_US);
    __HAL_TIM_SET_COUNTER(&htim10, 0u);
    HAL_TIM_GenerateEvent(&htim10, TIM_EVENTSOURCE_UPDATE);
    HAL_TIM_PWM_Start(&htim10, TIM_CHANNEL_1);
    servo_enabled = 1u;
}

//估计小车大概位置
static void Position_Reset(uint32_t wheel_counts)
{
    // 把当前发车位置作为坐标原点
    car_x_cm = 0.0f;
    car_y_cm = 0.0f;

    // 从当前累计计数开始计算，之前转过的轮子不算
    position_last_counts = wheel_counts;

    // 发车方向就是相对角度 0°
    position_last_angle = 0.0f;
}

static void Position_Update(uint32_t wheel_counts)
{
    // wheel_counts 本身一直累加，这里通过相减得到本次增量
    int32_t count_delta =(int32_t)(wheel_counts - position_last_counts);

    position_last_counts = wheel_counts;

    //左右轮计数之和除以 2，得到两轮平均行驶距离
    float distance_cm =(float)count_delta * WHEEL_CIRCUMFERENCE_CM/ (2.0f * ENCODER_COUNTS_PER_REV);

    // MPU_GetYaw 已统一为右转角度增大，和赛道坐标的 y 正方向一致。
    float current_angle = MPU_GetYaw() - start_yaw;

    // 将相对角度限制到 -180°～180°
    if (current_angle > 180.0f)
        current_angle -= 360.0f;
    else if (current_angle < -180.0f)
        current_angle += 360.0f;

    //计算这一小段转过的角度
    float angle_change = current_angle - position_last_angle;

    // 处理 +179° 与 -179° 之间的跨界
    if (angle_change > 180.0f)
        angle_change -= 360.0f;
    else if (angle_change < -180.0f)
        angle_change += 360.0f;

    //使用这一小段运动的平均朝向
    float middle_angle =position_last_angle + angle_change * 0.5f;

    // sinf、cosf 把角度转成弧度输入
    float angle_rad = middle_angle * 3.1415926f / 180.0f;

    // 6. 将行驶距离分解为前后方向和左右方向，累计位置。
    car_x_cm += distance_cm * cosf(angle_rad);
    car_y_cm += distance_cm * sinf(angle_rad);

    // 保存本次角度，下一次继续计算
    position_last_angle = current_angle;
}

// 沿目标航向直行，速度单位为每 20 ms 的编码器计数。
static void Drive_Straight(int speed, float target_yaw, float max_right_us)
{
    float error = target_yaw - MPU_GetYaw(); // 计算偏航角误差

    // 让误差保持在 -180° 到 +180° 的范围内，避免出现大角度跳变
    if(error > 180.0f){
        error -= 360.0f;
    }
    if(error < -180.0f){
        error += 360.0f;
    }

    float offset = Dir_PID(error);  // 正输出要求右转，负输出要求左转。
    if(offset > max_right_us){             // 出弯时可以单独限制向右的修正
        offset = max_right_us;
    }else if(offset < -SERVO_MAX_OFFSET_US){
        offset = -SERVO_MAX_OFFSET_US;
    }

    // 本车脉宽小于中位时右转，大于中位时左转。
    uint32_t servo_us = (uint32_t)(SERVO_CENTER_US - offset);
    __HAL_TIM_SET_COMPARE(&htim10, TIM_CHANNEL_1, servo_us);
    Speed_SetTarget(speed, 0);
}

static void Drive_ReturnStraight(uint32_t now)
{
    float target_yaw = start_yaw + TASK2_RETURN_YAW_DEG;
    if (target_yaw > 180.0f)
        target_yaw -= 360.0f;

    // 刚出弯只限制向内打舵，向外修正仍按原航向 PD 计算。
    float max_right_us = SERVO_MAX_OFFSET_US;
    if (now - task2_return_started_ms < TASK2_EXIT_SETTLE_MS)
        max_right_us = TASK2_EXIT_RIGHT_US;

    // C→D 和 A→B 共用直线速度，可以通过蓝牙 speed 一起调整。
    Drive_Straight((int)Task_Tuning.straight_speed, target_yaw, max_right_us);
}

void Question_Update(uint32_t mode, uint8_t enable,uint32_t wheel_counts){
    Buzzer_Update();
    LED_Update();
    uint32_t now = HAL_GetTick();
    if (mode != previous_mode)
    {
        previous_mode = mode;
        Task_EnterStandby();  // 切换题目立即停车，之后需要重新按 KEY2 发车
        Servo_CenterStart();
        center_pending = 1u;
        center_started_ms = now;
        return;
    }
    if (center_pending && now - center_started_ms >= SERVO_SETTLE_MS)
        center_pending = 0u;
    uint8_t start = (enable&& !was_enable);  // 检测到使能信号的上升沿，表示任务开始
    was_enable = enable;  // 更新上一次的使能信号状态

    if (!enable || (mode != 1u && mode != 2u) ||
        (running && mode != active_mode))
    {
        if (running || starting)
            Task_Stop();
        if (servo_enabled && !center_pending)
        {
            // 进入待机时关闭 PWM，仅执行一次，随后保持无舵机控制脉冲。
            HAL_TIM_PWM_Stop(&htim10, TIM_CHANNEL_1);
            servo_enabled = 0;
        }
        if (mode == 0u && beep_duration_ms != 0u)
        {
            HAL_GPIO_WritePin(fengming_GPIO_Port, fengming_Pin, GPIO_PIN_RESET);
            beep_duration_ms = 0u;
        }
        return;
    }
    if(start){
        Task_Stop();
        Speed_PI_Reset();
        Dir_PD_Reset();
        Servo_CenterStart();
        center_pending = 0u;
        starting = 1u;
        starting_ms = now;
        active_mode = mode;
    }

    if (starting)
    {
        Speed_SetTarget(0, 0);
        if (now - starting_ms < SERVO_SETTLE_MS)
            return;
        starting = 0u;
        // 前轮回中之后才确定发车方向，避免把回中期间的晃动作为航向误差。
        start_yaw = MPU_GetYaw();
        start_counts=wheel_counts;

        Position_Reset(wheel_counts);       // 重置位置，从坐标原点开始
        active_mode = mode;
        task2_step = TASK2_STRAIGHT;
        last_update_ms=now;
        Dir_PD_Reset();
        running = 1;  // 设置任务运行标志
        Buzzer_Start(300u);
        LED_Start(300);
    }

    if(!running||now - last_update_ms < 20u){       //没在跑或上次执行完不足20ms就返回
        return;
    }last_update_ms = now;

    Position_Update(wheel_counts);          //任务更新时计算当前位置

    if(mode == 2u){         //任务二
        Task2_Update(wheel_counts);
        return;
    }


    int32_t delta = (int32_t)(wheel_counts - start_counts);     //计算轮子转过的编码器计数差值
    float distance_cm = delta * WHEEL_CIRCUMFERENCE_CM/ (2.0f * ENCODER_COUNTS_PER_REV);
    if (distance_cm >= TASK1_MAX_DISTANCE_CM ||
        (distance_cm >= TASK1_MIN_DISTANCE_CM && Gray_ReadBits() != 0u)){   //走过最大距离或走过最小距离且识别到黑线时停车
        Task_Stop();
        Buzzer_Start(400u);
        LED_Start(400);
        return;
    }

    Drive_Straight((int)Task_Tuning.straight_speed, start_yaw, SERVO_MAX_OFFSET_US);

}

static void Task2_FollowLine(uint8_t line_bits, float max_right_ratio)
{
    // 复用案例的右转优先顺序：8、7、6、1～3、5，其余情况满右舵。
    // Gray_ReadBits 把第 1 路放在最高位、第 8 路放在最低位。
    float right_ratio = 1.0f;
    if (line_bits & 0x01u)
        right_ratio = 1.0f;
    else if (line_bits & 0x02u)
        right_ratio = 155.0f / 165.0f;
    else if (line_bits & 0x04u)
        right_ratio = 95.0f / 165.0f;
    else if (line_bits & 0xE0u)
        right_ratio = 35.0f / 165.0f;
    else if (line_bits & 0x08u)
        right_ratio = 115.0f / 165.0f;

    // 将案例的转向比例换成本车调好的脉宽与轮速差。
    float min_ratio = Task_Tuning.min_right_percent / 100.0f;
    if (right_ratio < min_ratio)
        right_ratio = min_ratio;
    if (right_ratio > max_right_ratio)
        right_ratio = max_right_ratio;

    float offset = (Task_Tuning.right_pulse_us - SERVO_CENTER_US) * right_ratio;
    uint32_t servo_us = (uint32_t)(SERVO_CENTER_US + offset);
    int speed_offset = (int)(right_ratio * Task_Tuning.max_speed_offset + 0.5f);

    __HAL_TIM_SET_COMPARE(&htim10, TIM_CHANNEL_1, servo_us);
    Speed_SetTarget((int)Task_Tuning.curve_speed, speed_offset);
}

static void Task2_Update(uint32_t wheel_counts)
{
    uint32_t now = HAL_GetTick();
    uint8_t line_bits = Gray_ReadBits();

    if (task2_step == TASK2_STRAIGHT || task2_step == TASK2_RETURN_STRAIGHT)
    {
        uint8_t returning = task2_step == TASK2_RETURN_STRAIGHT;
        int32_t delta = (int32_t)(wheel_counts - start_counts);
        float distance_cm = delta * WHEEL_CIRCUMFERENCE_CM / (2.0f * ENCODER_COUNTS_PER_REV);
        float min_distance_cm = returning ? TASK2_RETURN_MIN_DISTANCE_CM : TASK1_MIN_DISTANCE_CM;

        if (distance_cm >= min_distance_cm && line_bits != 0u)
        {
            task2_step = returning ? TASK2_RETURN_CURVE : TASK2_RIGHT_CURVE;
            task2_last_line_ms = now;
            Task2_FollowLine(line_bits, 1.0f);
            Buzzer_Start(400u);
            LED_Start(400u);
            return;
        }

        if (distance_cm >= TASK1_MAX_DISTANCE_CM)
        {
            Task_Stop();
            return;
        }

        if (returning)
            Drive_ReturnStraight(now);
        else
            Drive_Straight((int)Task_Tuning.straight_speed, start_yaw, SERVO_MAX_OFFSET_US);
        return;
    }

    if (line_bits != 0u)
    {
        task2_last_line_ms = now;
    }
    else
    {
        if (now - task2_last_line_ms >= 1000u)
        {
            Task_Stop();
            return;
        }

        // 将航向换成相对发车方向的 0～360°，再按案例的角度窗口判断出弯。
        float turn = MPU_GetYaw() - start_yaw;
        if (turn < 0.0f)
            turn += 360.0f;
        else if (turn >= 360.0f)
            turn -= 360.0f;

        if (task2_step == TASK2_RIGHT_CURVE && turn > TASK2_EXIT_WINDOW_DEG && turn < 250.0f)
        {
            task2_step = TASK2_RETURN_STRAIGHT;
            task2_return_started_ms = now;
            start_counts = wheel_counts;
            Dir_PD_Reset();
            Drive_ReturnStraight(now);
            Buzzer_Start(400u);
            LED_Start(400);
            return;
        }

        if (task2_step == TASK2_RETURN_CURVE && (turn > 330.0f || turn < 90.0f))
        {
            Task_Stop();
            Buzzer_Start(400u);
            LED_Start(400);
            return;
        }

        if (task2_step == TASK2_RIGHT_CURVE &&
            turn >= TASK2_EXIT_APPROACH_DEG && turn <= TASK2_EXIT_WINDOW_DEG)
        {
            Task2_FollowLine(line_bits, TASK2_EXIT_SEARCH_RATIO);
            return;
        }
    }

    Task2_FollowLine(line_bits, 1.0f);
}

//============================================================================= 


#define TASK3_BD_YAW_OFFSET_DEG   150.0f  // B→D 斜线相对发车朝向要转的角度
#define TASK3_CB_EXIT_DEG         135.0f  // C→B 弧出弯角   累计转动的角度turn
#define TASK3_DA_EXIT_DEG         320.0f  // D→A 弧出弯角（回到 A 附近）
#define TASK3_MIN_DISTANCE_CM     40.0f   // 斜线至少走这么远才认黑线
#define TASK3_MAX_DISTANCE_CM     300.0f  // 斜线保护距离
#define TASK3_LOST_TIMEOUT_MS     1600u   // 丢线超时停车
#define TASK3_EXIT_SEARCH_RATIO   0.8f    // 丢黑线时舵机慢慢转动的转向比例


typedef enum
{
    T3_AC_DIAGONAL,   // 第 1 段：A→C 斜线
    T3_CB_CURVE,      // 第 2 段：C→B 弧线
    T3_BD_DIAGONAL,   // 第 3 段：B→D 斜线
    T3_DA_CURVE       // 第 4 段：D→A 弧线
} Task3Step;


static Task3Step t3_step;
static uint8_t  t3_previous_mode;
static uint8_t  t3_was_enable;
static uint8_t  t3_running;
static uint8_t  t3_starting;
static uint8_t  t3_center_pending;
static uint32_t t3_center_ms;
static uint32_t t3_start_ms;
static uint32_t t3_last_tick_ms;
static uint32_t t3_last_line_ms;
static float    t3_start_yaw;
static uint32_t t3_start_counts;

//双向循迹：dir=+1 右转优先，dir=-1 左转优先（位镜像）
//处理两个数据：舵机转动的角度和车轮速度差
//灰度哪一路→ratio权重：转动的剧烈程度/速度差
//舵机中位到满右多少脉冲差full，full*ratio=要转动的角度；速度差max_speed_offset*ratio
static void Task3_FollowLine(uint8_t bits, int8_t dir, float max_ratio)     //ratio舵机转动力度
{
    float ratio = 1.0f;
    float min_ratio = Task_Tuning.min_right_percent / 100.0f;   //把最小转向转化成百分比0~1

    if (dir > 0)    //根据黑线在哪一路来判断舵机转向的快慢
    {
        if      (bits & 0x01u)    ratio = 1.0f;              // 路 8
        else if (bits & 0x02u)    ratio = 155.0f / 165.0f;   // 路 7
        else if (bits & 0x04u)    ratio = 95.0f / 165.0f;    // 路 6
        else if (bits & 0xE0u)    ratio = 35.0f / 165.0f;    // 路 1~3
        else if (bits & 0x08u)    ratio = 115.0f / 165.0f;   // 路 5
    }
    else
    {
        if      (bits & 0x80u)    ratio = 1.0f;              // 路 1
        else if (bits & 0x40u)    ratio = 155.0f / 165.0f;   // 路 2
        else if (bits & 0x20u)    ratio = 95.0f / 165.0f;    // 路 3
        else if (bits & 0x07u)    ratio = 35.0f / 165.0f;    // 路 6~8
        else if (bits & 0x10u)    ratio = 115.0f / 165.0f;   // 路 4
    }
    if (ratio < min_ratio) ratio = min_ratio;       //防止权重太小转太慢冲出弯道
    if (ratio > max_ratio) ratio = max_ratio;       //防止权重太大转太快冲出弯道

    float full = (float)Task_Tuning.right_pulse_us - SERVO_CENTER_US;   //负数，满右舵相对中位的脉宽差
    float offset = (dir > 0) ? (full * ratio) : (-full * ratio);        
    uint32_t servo_us = (uint32_t)(SERVO_CENTER_US + offset);
    int speed_offset = (int)(ratio * Task_Tuning.max_speed_offset * 1.8+ 0.5f);  //max_speed_offset：左加右减→右转
    if (dir < 0) speed_offset = -speed_offset;

    __HAL_TIM_SET_COMPARE(&htim10, TIM_CHANNEL_1, servo_us);
    Speed_SetTarget((int)Task_Tuning.curve_speed, speed_offset);    //速度   速度差
}


//分段：斜线段和弧线段

static void T3_StepProcess(uint32_t wheel_counts, uint32_t now)
{
    uint8_t bits = Gray_ReadBits();

    //斜线段：A→C 或 B→D
    if (t3_step == T3_AC_DIAGONAL || t3_step == T3_BD_DIAGONAL)
    {
        int32_t delta = (int32_t)(wheel_counts - t3_start_counts);      
        float dist = delta * WHEEL_CIRCUMFERENCE_CM / (2.0f * ENCODER_COUNTS_PER_REV);

        if (dist >= TASK3_MIN_DISTANCE_CM && bits != 0u)    //到达C/D点
        {
            if (t3_step == T3_AC_DIAGONAL)
            {
                t3_step = T3_CB_CURVE;
                Task3_FollowLine(bits, -1, 1.0f);   // C→B 左转弧
            }
            else
            {
                t3_step = T3_DA_CURVE;
                Task3_FollowLine(bits, +1, 1.0f);   // D→A 右转弧
            }
            t3_last_line_ms = now;
            Buzzer_Start(400u);
            LED_Start(400u);
            return;
        }

        if (dist >= TASK3_MAX_DISTANCE_CM)
        {
            Task_Stop();
            t3_running = 0u;
            return;
        }

        float target = t3_start_yaw;
        if (t3_step == T3_BD_DIAGONAL)  target += TASK3_BD_YAW_OFFSET_DEG;
        if (target > 180.0f)  target -= 360.0f;
        if (target < -180.0f) target += 360.0f;
        Drive_Straight((int)Task_Tuning.straight_speed, target, SERVO_MAX_OFFSET_US);
        return;
    }

    //弧线段：C→B 或 D→A
    if (bits != 0u)     t3_last_line_ms = now;
    else if (now - t3_last_line_ms >= TASK3_LOST_TIMEOUT_MS)    //脱离黑线一定时间TASK3_LOST_TIMEOUT_MS就停车
    {
        Task_Stop();
        t3_running = 0u;
        return;
    }

    int8_t dir = (t3_step == T3_CB_CURVE) ? -1 : +1;

    float turn = MPU_GetYaw() - t3_start_yaw;
    if (turn < 0.0f)         turn += 360.0f;
    else if (turn >= 360.0f) turn -= 360.0f;

    if (t3_step == T3_CB_CURVE && turn > TASK3_CB_EXIT_DEG && turn < 280.0f)
    {
        t3_step = T3_BD_DIAGONAL;
        t3_start_counts = wheel_counts;
        Dir_PD_Reset();
        Buzzer_Start(400u);
        LED_Start(400u);
        float target = t3_start_yaw + TASK3_BD_YAW_OFFSET_DEG;
        if (target > 180.0f)  target -= 360.0f;
        if (target < -180.0f) target += 360.0f;
        Drive_Straight((int)Task_Tuning.straight_speed, target, SERVO_MAX_OFFSET_US);
        return;
    }

    if (t3_step == T3_DA_CURVE && (turn > TASK3_DA_EXIT_DEG || turn < 20.0f))
    {
        Task_Stop();
        t3_running = 0u;
        Buzzer_Start(400u);
        LED_Start(400u);
        return;
    }

    if (bits == 0u && turn > (TASK3_CB_EXIT_DEG - 15.0f) && turn <= TASK3_CB_EXIT_DEG)
    {
        Task3_FollowLine(bits, dir, TASK3_EXIT_SEARCH_RATIO);
        return;
    }

    Task3_FollowLine(bits, dir, 1.0f);
}

/* 任务三入口：替代 main.c 里的 Question_Update 调用即可 */
void Task3_Update(uint32_t mode, uint8_t enable, uint32_t wheel_counts)
{
    if (mode != 3u)
    {
        Question_Update(mode, enable, wheel_counts);
        return;
    }

    Buzzer_Update();
    LED_Update();
    uint32_t now = HAL_GetTick();

    if (mode != t3_previous_mode)
    {
        t3_previous_mode = mode;
        Task_EnterStandby();
        Servo_CenterStart();
        t3_center_pending = 1u;
        t3_center_ms = now;
        return;
    }
    if (t3_center_pending && now - t3_center_ms >= SERVO_SETTLE_MS)
        t3_center_pending = 0u;

    uint8_t start = (enable && !t3_was_enable);
    t3_was_enable = enable;

    if (!enable || (running && mode != active_mode))
    {
        if (t3_running || t3_starting) Task_Stop();
        if (servo_enabled && !t3_center_pending)
        {
            HAL_TIM_PWM_Stop(&htim10, TIM_CHANNEL_1);
            servo_enabled = 0u;
        }
        t3_running = 0u;
        return;
    }

    if (start)
    {
        Task_Stop();
        Speed_PI_Reset();
        Dir_PD_Reset();
        Servo_CenterStart();
        t3_center_pending = 0u;
        t3_starting = 1u;
        t3_start_ms = now;
        active_mode = mode;
    }

    if (t3_starting)
    {
        Speed_SetTarget(0, 0);
        if (now - t3_start_ms < SERVO_SETTLE_MS) return;
        t3_starting = 0u;
        t3_start_yaw = MPU_GetYaw();
        t3_start_counts = wheel_counts;
        t3_step = T3_AC_DIAGONAL;
        t3_last_tick_ms = now;
        t3_last_line_ms = now;
        running = 1u;
        t3_running = 1u;
        Buzzer_Start(300u);
        LED_Start(300);
    }

    if (!t3_running || now - t3_last_tick_ms < 20u) return;
    t3_last_tick_ms = now;
    T3_StepProcess(wheel_counts, now);
}