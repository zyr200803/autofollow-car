#include "TB6612.h"
#include "main.h"
#include "stm32f4xx_hal.h"
#include "stm32f4xx_hal_gpio.h"
#include <stdint.h>

uint16_t  STBY_state=0;
uint16_t  KEY2_state=0;
uint16_t  KEY2_lastbit=1;
uint16_t  KEY2_nowbit=1;   /* 全局变量不能调用函数初始化，改成常量，进中断时再读 */


//外部中断回调函数，消抖后改变按键状态机0→1，不做耗时操作
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    static uint32_t KEY2_last=0;      /* 上次触发时刻，必须用 static 才记得住 */
    uint32_t now=HAL_GetTick();       /* HAL_GetTick() 返回 uint32_t，别用 uint16_t 截断 */

    if(GPIO_Pin!=KEY2_Pin)            /* 不是 KEY2，不处理 */
    {
        return;
    }
    if((now-KEY2_last)<10)            /* 10ms 内的重复触发是抖动，丢掉 */
    {
        return;
    }
    KEY2_last=now;                    /* 记下这次时刻 */

    KEY2_nowbit=HAL_GPIO_ReadPin(KEY2_GPIO_Port, KEY2_Pin);  /* 实时读引脚电平 */
    if(KEY2_nowbit==0)                /* 确实是按下（低电平） */
    {
        KEY2_state=1;                 /* 通知主循环：有一次有效按键 */
    }
}


//LED低电平发光；按键控制STBY的高低电平，STBY高→LED亮，STBY低→LED灭
void STBY_change (void)
{
    if(KEY2_state==1)
    {
        if(HAL_GPIO_ReadPin(KEY2_GPIO_Port, KEY2_Pin)==0)   /* 再确认一次确实按下 */
        {
            HAL_GPIO_TogglePin(STBY_GPIO_Port, STBY_Pin);
            KEY2_state=0;

            /* 同步状态变量，方便别处读取 */
            STBY_state=(HAL_GPIO_ReadPin(STBY_GPIO_Port, STBY_Pin)==GPIO_PIN_SET) ? 1 : 0;

            if(HAL_GPIO_ReadPin(STBY_GPIO_Port, STBY_Pin)==1)
            {
                HAL_GPIO_WritePin(LED1B_GPIO_Port,LED1B_Pin,GPIO_PIN_RESET);  /* 低电平点亮 */
                HAL_GPIO_WritePin(LED2B_GPIO_Port,LED2B_Pin,GPIO_PIN_RESET);  /* 低电平点亮 */

            }
            else if(HAL_GPIO_ReadPin(STBY_GPIO_Port, STBY_Pin)==0)
            {
                HAL_GPIO_WritePin(LED1B_GPIO_Port,LED1B_Pin,GPIO_PIN_SET);    /* 高电平熄灭 */
                HAL_GPIO_WritePin(LED2B_GPIO_Port,LED2B_Pin,GPIO_PIN_SET);  /* 低电平点亮 */

            }
        }
    }
}



//左轮正转
void left_zhengzhuan(void)
{
    HAL_GPIO_WritePin(AIN1_GPIO_Port, AIN1_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(AIN2_GPIO_Port, AIN2_Pin, GPIO_PIN_RESET);
}


//左轮反转
void left_fanzhuan(void)
{
    HAL_GPIO_WritePin(AIN1_GPIO_Port, AIN1_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(AIN2_GPIO_Port, AIN2_Pin, GPIO_PIN_SET);

}

//左轮停止
void left_stop(void)
{
    HAL_GPIO_WritePin(AIN1_GPIO_Port, AIN1_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(AIN2_GPIO_Port, AIN2_Pin, GPIO_PIN_SET);

}

//设置左轮占空比duty
void set_left_speed(TIM_HandleTypeDef *htim, uint32_t channel, uint8_t duty)
{
    uint32_t ccr = (uint32_t)(65535u * duty / 100u);   /* ARR=65535，百分比换算成 CCR */
    __HAL_TIM_SET_COMPARE(htim, channel, ccr);

}


//右轮正转
void right_zhengzhuan(void)
{
    HAL_GPIO_WritePin(BIN1_GPIO_Port, BIN1_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(BIN2_GPIO_Port, BIN2_Pin, GPIO_PIN_SET);

}

//右轮反转
void right_fanzhuan(void)
{
    HAL_GPIO_WritePin(BIN1_GPIO_Port, BIN1_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(BIN2_GPIO_Port, BIN2_Pin, GPIO_PIN_RESET);
    
}

//右轮停止
void right_stop(void)
{
    HAL_GPIO_WritePin(BIN1_GPIO_Port, BIN1_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(BIN2_GPIO_Port, BIN2_Pin, GPIO_PIN_SET);
   
}

//设置右轮速度
void set_right_speed(TIM_HandleTypeDef *htim, uint32_t channel, uint8_t duty)
{
    uint32_t ccr = (uint32_t)(65535u * duty / 100u);   /* ARR=65535，百分比换算成 CCR */
    __HAL_TIM_SET_COMPARE(htim, channel, ccr);

}

