#include "bluetooth_console.h"
#include "bluetooth_serial.h"
#include "gray_sensor.h"
#include "mpu6050.h"
#include "PID.h"
#include "task.h"
#include "tim.h"

#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#define COMMAND_SIZE 64u
#define REPLY_SIZE 1024u

static char command[COMMAND_SIZE];
static uint16_t command_length;
static uint8_t discard_command;
static char replies[REPLY_SIZE];
static uint16_t reply_head, reply_tail;
static uint8_t gray_stream, status_stream;
static uint32_t last_gray_ms, last_status_ms;

// 参数表同时给出名字、实际变量地址和允许范围，方便以后添加参数。
typedef struct
{
    const char *name;
    float *value;
    float minimum;
    float maximum;
    float default_value;  // 本次实车已调好的默认值，reset 命令恢复到这里。
} ConsoleParameter;

static const ConsoleParameter parameters[] = {
    {"speed", &Task_Tuning.straight_speed, 1.0f, 300.0f, 100.0f},
    {"curve", &Task_Tuning.curve_speed, 1.0f, 300.0f, 50.0f},
    {"diff", &Task_Tuning.max_speed_offset, 0.0f, 100.0f, 10.0f},
    {"right", &Task_Tuning.right_pulse_us, 500.0f, 1499.0f, 950.0f},
    {"min", &Task_Tuning.min_right_percent, 0.0f, 100.0f, 30.0f},
    {"kp", &dir_kp, 0.0f, 100.0f, 4.0f},
    {"kd", &dir_kd, 0.0f, 100.0f, 1.0f},
    {"lkp", &Velocity_Klp, 0.0f, 100.0f, 2.5f},
    {"lki", &Velocity_Kli, 0.0f, 50.0f, 1.0f},
    {"rkp", &Velocity_Krp, 0.0f, 100.0f, 2.5f},
    {"rki", &Velocity_Kri, 0.0f, 50.0f, 1.0f}
};

static uint16_t NextReplyIndex(uint16_t index)
{
    ++index;
    if (index == REPLY_SIZE)
        return 0u;
    return index;
}

// 先把整条回复排进队列，再逐字节交给串口，较长的参数列表也能发完整。
static void Reply(const char *format, ...)
{
    char text[192];
    va_list args;
    va_start(args, format);
    int length = vsnprintf(text, sizeof(text), format, args);
    va_end(args);
    if (length <= 0 || length >= (int)sizeof(text))
        return;

    uint16_t free_bytes;
    if (reply_head >= reply_tail)
        free_bytes = REPLY_SIZE - 1u - (reply_head - reply_tail);
    else
        free_bytes = reply_tail - reply_head - 1u;
    if ((unsigned int)length > free_bytes)
        return;

    for (int i = 0; i < length; ++i)
    {
        replies[reply_head] = text[i];
        reply_head = NextReplyIndex(reply_head);
    }
}

static void FlushReplies(void)
{
    while (reply_tail != reply_head)
    {
        if (!BluetoothSerial_Write((uint8_t)replies[reply_tail]))
            return;
        reply_tail = NextReplyIndex(reply_tail);
    }
}

// 每 20 ms 的目标/实测计数对应速度环，PWM 是舵机当前脉宽，单位微秒。
static void PrintStatus(uint32_t mode)
{
    GraySample_t gray;
    char bits[9];
    Gray_Sample(&gray);
    Gray_BitsToString(gray.bits, bits);

    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    int left_target = Aim_Speed + Aim_Speed_Offset;
    int right_target = Aim_Speed - Aim_Speed_Offset;
    int left_measured = LC_Speed;
    int right_measured = RC_Speed;
    __set_PRIMASK(primask);

    Reply("T%lu EN%d target=%d,%d speed=%d,%d yaw=%.1f bias=%.3f pwm=%lu gray=%s\r\n",
          (unsigned long)mode,
          HAL_GPIO_ReadPin(STBY_GPIO_Port, STBY_Pin) == GPIO_PIN_SET,
          left_target, right_target, left_measured, right_measured,
          MPU_GetYaw(), MPU_GetBias(),
          (unsigned long)__HAL_TIM_GET_COMPARE(&htim10, TIM_CHANNEL_1), bits);
    Reply("pos x=%.1f cm, y=%.1f cm\r\n",car_x_cm, car_y_cm);
}

static void PrintParameters(void)
{
    for (unsigned int i = 0; i < sizeof(parameters) / sizeof(parameters[0]); ++i)
        Reply("%s=%.2f\r\n", parameters[i].name, *parameters[i].value);
}

// 电机待机时恢复本次确定的默认参数，并清掉上次控制留下的历史值。
static void RestoreDefaults(void)
{
    if (HAL_GPIO_ReadPin(STBY_GPIO_Port, STBY_Pin) != GPIO_PIN_RESET)
    {
        Reply("ERR stop motors first\r\n");
        return;
    }

    Task1_Stop();
    for (unsigned int i = 0; i < sizeof(parameters) / sizeof(parameters[0]); ++i)
        *parameters[i].value = parameters[i].default_value;

    Dir_PD_Reset();
    Speed_PI_Reset();
    Reply("OK defaults restored\r\n");
    PrintParameters();
}
static void SetParameter(const char *arguments)
{
    char name[20], extra;
    float value;
    // 多出来的字符、无穷大和 NaN 都不接受，避免错误值进入电机控制。
    if (sscanf(arguments, "%19s %f %c", name, &value, &extra) != 2 || !isfinite(value))
    {
        Reply("ERR use: set name value\r\n");
        return;
    }
    if (HAL_GPIO_ReadPin(STBY_GPIO_Port, STBY_Pin) != GPIO_PIN_RESET)
    {
        Reply("ERR stop motors first\r\n");
        return;
    }

    for (unsigned int i = 0; i < sizeof(parameters) / sizeof(parameters[0]); ++i)
    {
        const ConsoleParameter *parameter = &parameters[i];
        if (strcmp(name, parameter->name) != 0)
            continue;
        if (value < parameter->minimum || value > parameter->maximum)
        {
            Reply("ERR range %.2f..%.2f\r\n", parameter->minimum, parameter->maximum);
            return;
        }
        // 轮速目标和脉宽最终都写成整数，这四项只接受整数。
        if ((parameter->value == &Task_Tuning.straight_speed ||
             parameter->value == &Task_Tuning.curve_speed ||
             parameter->value == &Task_Tuning.max_speed_offset ||
             parameter->value == &Task_Tuning.right_pulse_us) &&
            value != (float)(int)value)
        {
            Reply("ERR integer value required\r\n");
            return;
        }
        // 内轮保持正向目标，调曲线速度与差速时一起核对两者的大小。
        if ((strcmp(name, "diff") == 0 && value >= Task_Tuning.curve_speed) ||
            (strcmp(name, "curve") == 0 && value <= Task_Tuning.max_speed_offset))
        {
            Reply("ERR diff must be smaller than curve\r\n");
            return;
        }
        *parameter->value = value;
        Reply("OK %s=%.2f (RAM)\r\n", name, value);
        return;
    }
    Reply("ERR unknown parameter; send get\r\n");
}

static void ExecuteCommand(char *line, uint32_t mode)
{
    while (*line == ' ' || *line == '\t')
        ++line;
    size_t length = strlen(line);
    while (length > 0u && (line[length - 1u] == ' ' || line[length - 1u] == '\t'))
        line[--length] = '\0';
    if (length == 0u)
        return;

    if (strcmp(line, "stop") == 0)
    {
        HAL_GPIO_WritePin(STBY_GPIO_Port, STBY_Pin, GPIO_PIN_RESET);
        Task1_Stop();
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 0u);
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, 0u);
        Reply("OK stopped\r\n");
    }
    else if (strcmp(line, "help") == 0 || strcmp(line, "?") == 0)
    {
        Reply("help | status | get | reset | watch on/off | stop | yawzero\r\n");
        Reply("set NAME VALUE (motors disabled):\r\n");
        Reply("speed curve diff right min kp kd lkp lki rkp rki\r\n");
        Reply("speed/curve/diff: counts/20ms; right: us; min: percent\r\n");
        Reply("1/0: gray on/off; settings lost on power cycle\r\n");
    }
    else if (strcmp(line, "status") == 0)
        PrintStatus(mode);
    else if (strcmp(line, "get") == 0)
        PrintParameters();
    else if (strcmp(line, "reset") == 0)
        RestoreDefaults();
    else if (strncmp(line, "set ", 4u) == 0)
        SetParameter(line + 4);
    else if (strcmp(line, "watch on") == 0)
    {
        status_stream = 1u;
        last_status_ms = HAL_GetTick();
        Reply("OK watch on\r\n");
    }
    else if (strcmp(line, "watch off") == 0)
    {
        status_stream = 0u;
        Reply("OK watch off\r\n");
    }
    else if (strcmp(line, "yawzero") == 0)
    {
        if (HAL_GPIO_ReadPin(STBY_GPIO_Port, STBY_Pin) == GPIO_PIN_RESET)
        {
            MPU_ResetYaw();
            Reply("OK yaw zero\r\n");
        }
        else
            Reply("ERR stop motors first\r\n");
    }
    else
        Reply("ERR unknown command; send help\r\n");
}

void BluetoothConsole_Update(uint32_t mode)
{
    FlushReplies();
    uint8_t byte;
    // 每轮最多处理 32 字节，把时间留给按键、航向和任务状态更新。
    for (unsigned int i = 0; i < 32u && BluetoothSerial_TryRead(&byte); ++i)
    {
        // 保留以前直接发单字符 1/0 的用法，set 后面的数字正常进入命令行。
        if (command_length == 0u && !discard_command && (byte == '1' || byte == '0'))
        {
            gray_stream = byte == '1';
            last_gray_ms = HAL_GetTick();
            Reply(gray_stream ? "on\r\n" : "off\r\n");
        }
        else if (byte == '\r' || byte == '\n')
        {
            if (discard_command)
                Reply("ERR command too long\r\n");
            else
            {
                command[command_length] = '\0';
                ExecuteCommand(command, mode);
            }
            command_length = 0u;
            discard_command = 0u;
        }
        else if ((byte == '\b' || byte == 127u) && !discard_command)
        {
            if (command_length > 0u)
                --command_length;
        }
        else if (!discard_command)
        {
            if (command_length < COMMAND_SIZE - 1u)
                command[command_length++] = (char)byte;
            else
                discard_command = 1u;
        }
    }

    uint32_t now = HAL_GetTick();
    // 优先发完命令回复。定时数据只在回复队列空闲时生成。
    if (reply_head == reply_tail)
    {
        if (status_stream && now - last_status_ms >= 500u)
        {
            last_status_ms = now;
            PrintStatus(mode);
        }
        else if (gray_stream && now - last_gray_ms >= 1000u)
        {
            GraySample_t gray;
            char bits[9];
            last_gray_ms = now;
            Gray_Sample(&gray);
            Gray_BitsToString(gray.bits, bits);
            Reply("%s, pos=%.2f, err=%.2f\r\n", bits, gray.pos, gray.err);
        }
    }
    FlushReplies();
}