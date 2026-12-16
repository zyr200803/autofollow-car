/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "gray_sensor.h"
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "OLED.h"
#include "mpu6050.h"
#include "TB6612.h"
#include "encoder.h"
#include "key.h"

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */

  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_TIM4_Init();
  MX_USART1_UART_Init();
  MX_USART2_UART_Init();
  MX_USART3_UART_Init();
  MX_USART6_UART_Init();
  MX_TIM1_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();
  MX_TIM10_Init();
  /* USER CODE BEGIN 2 */
  uint8_t  ch;
  uint32_t on    = 0;                      /* 串口开关：1=每秒打印灰度 */
  uint32_t last  = 0;                      /* 上一次打印的时间戳 */
  uint32_t now;                             /* 当前时间戳 */
  uint32_t oled_last = 0;                   /* 上一次刷新 OLED 的时间戳 */
  float    yaw;                             /* 当前偏航角，单位 ° */
  char     oled_buf[17];                    /* OLED 显示缓冲，一行最多 16 字符 */
  uint32_t encoder_time=0;                  /* 上一次刷新编码器（测速）的时间戳 */
  float v_left=0, v_right=0;                /* 左右轮转速，转/秒；100ms 算一次，供 OLED 显示 */
  float s_left=0, s_right=0;                /* 左右轮路程，cm；同上 */
  uint32_t task_state;


  OLED_Init();
  OLED_ShowString(2, 1, "WAIT...   ");      /* 补齐空格，避免换内容时残留旧字符 */
  OLED_ShowChar(3,1,'S');
  OLED_ShowChar(4,1,'V');


/* 静止标定约 1 秒，期间不要晃动小车；结束后当前朝向自动记为 0° */
MPU_CalibBias(200, 5);


//上电默认灯灭，TB6612为待机状态
  HAL_GPIO_WritePin(LED1B_GPIO_Port, LED1B_Pin, GPIO_PIN_SET);  
  HAL_GPIO_WritePin(LED2B_GPIO_Port, LED2B_Pin, GPIO_PIN_SET);  
  HAL_GPIO_WritePin(STBY_GPIO_Port, STBY_Pin, GPIO_PIN_RESET); 


//启动两路PWM
//TIM1/TIM8为高级定时器，需要调用这个函数，使能MOE位
HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);

//启动编码器，发车前清零从 0 开始算路程
Encoder_Init();
Encoder_Reset(left_encode);
Encoder_Reset(right_encode);


  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    now = HAL_GetTick();

    /* 一个字节一个字节收，攒到回车再判断 */
    if (HAL_UART_Receive(&huart2, &ch, 1, 0) == HAL_OK)
    {
      if (ch == '1')                    /* 收到字符 1 */
      {
        on   = 1;
        last = HAL_GetTick();
        printf("on\r\n");
      }
      else if (ch == '0')               /* 收到字符 0 */
      {
        on   = 0;
        printf("off\r\n");
      }
    }
    if ((on == 1) && ((now - last) >= 1000))
    {
      last = now;
      Gray_PrintLine();
    }


    /* KEY2 中断：检测按键标志，翻转 STBY 并控制 LED1 */
    STBY_change();

    /* KEY1 轮询：短按下一个模式、长按上一个模式 */
    task_state = task_change();


    /* MPU6050：积分角度并刷新第二行 */
    MPU_Task();                            /* 每 10ms 积分一次角速度 */

    /* OLED 每 100ms 刷新一次即可 */
    if ((now - oled_last) >= 100u)
    {
      oled_last = now;
      yaw = MPU_GetYaw();

      /* 接近 0° 时显示 +000.0，避免 +/- 跳动 */
      if ((yaw > -0.05f) && (yaw < 0.05f))
      {
        yaw = 0.0f;
      }

      /* 第二行：左转为负、右转为正，例如 YAW -012.3 / YAW +000.0 */
      sprintf(oled_buf, "YAW %+06.1f", yaw);
      OLED_ShowString(2, 1, oled_buf);

      /* 第一行：当前模式（KEY1 短按+1 / 长按-1），方便验证按键 */
      sprintf(oled_buf, "TASK %d       ", (signed int)task_state);
      OLED_ShowString(1, 1, oled_buf);
    }


//启动电机并设置占空比
    left_zhengzhuan();
    set_left_speed(&htim1, TIM_CHANNEL_1, 50);
    right_zhengzhuan();
    set_right_speed(&htim1, TIM_CHANNEL_2, 50);


//编码器：每 100ms 刷新一次路程和速度
    if((now - encoder_time) >= 100u)
    {
      encoder_time = now;

      v_left  = Encoder_GetSpeed(left_encode);    /* 左轮转速，转/秒 */
      v_right = Encoder_GetSpeed(right_encode);   /* 右轮转速，转/秒 */
      s_left  = Encoder_GetDistance(left_encode);  /* 左轮路程，cm */
      s_right = Encoder_GetDistance(right_encode); /* 右轮路程，cm */

      if (s_left  < 0.0f) s_left  = -s_left;
      if (s_right < 0.0f) s_right = -s_right;
      if (v_left  < 0.0f) v_left  = -v_left;
      if (v_right < 0.0f) v_right = -v_right;

      OLED_ShowNum(3, 4, (uint32_t)(s_left  * 10.0f), 3);
      OLED_ShowNum(3, 8, (uint32_t)(s_right * 10.0f), 3);
      OLED_ShowNum(4, 4, (uint32_t)(v_left  * 10.0f), 3);
      OLED_ShowNum(4, 8, (uint32_t)(v_right * 10.0f), 3);
    }

  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 8;
  RCC_OscInitStruct.PLL.PLLN = 336;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 4;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
