#include "key.h"
#include "main.h"
#include "stm32f4xx_hal.h"
#include "stm32f4xx_hal_gpio.h"
#include <stdint.h>

#define task_wait           0
#define task_1              1
#define task_2              2
#define task_3              3
#define KEY_LONG_MS         1000   //长按
#define KEY_DEBOUNCE_MS     20     //消抖


static uint8_t  s_task     = 0;     
static uint8_t  s_key_down = 0;    //标志帧
static uint32_t s_press_ms = 0;    // 按下时的时间戳


uint32_t task_change(void)
{
    uint8_t   pin  = HAL_GPIO_ReadPin(KEY1_GPIO_Port, KEY1_Pin);
    uint8_t   down = (pin == GPIO_PIN_RESET) ? 0 : 1;   
    uint32_t  now = HAL_GetTick();

    if ((down == 0) && (s_key_down == 0))   //刚按下 
    {
        s_press_ms = now;
        s_key_down = 1;
    }
    else if ((down == 1) && (s_key_down == 1))  //刚松开
    {
        uint32_t hold = now - s_press_ms;
        s_key_down = 0;
        if (hold < KEY_DEBOUNCE_MS) 
        {
            return s_task;       
        }       
        else if (hold >= KEY_LONG_MS)                   
        {
            s_task = (s_task == 0) ? 3 : (s_task - 1);
        }   
        else
        {
            s_task = (s_task == 3) ? 0 : (s_task + 1);
        }                                         
            
    }
    return s_task;
}

