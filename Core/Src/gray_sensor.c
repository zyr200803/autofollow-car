#include "gray_sensor.h"
#include <stdio.h>
#include <string.h>

#define GRAY_CH_NUM      8
#define GRAY_LOST        0
#define GRAY_CENTER      (((float)GRAY_CH_NUM + 1.0f) / 2.0f)


static const uint16_t s_gray_pins[GRAY_CH_NUM] =
{
  GPIO_PIN_0, GPIO_PIN_1, GPIO_PIN_2, GPIO_PIN_3,
  GPIO_PIN_4, GPIO_PIN_5, GPIO_PIN_6, GPIO_PIN_7
};

//读取灰度传感器的8个引脚的电平，遇黑线低电平，输出1，遇白线高电平，输出0
//返回值是八个引脚的位图
uint8_t Gray_ReadBits(void)
{
  uint8_t bits = 0;
  uint8_t i;

  for (i = 0; i < GRAY_CH_NUM; i++)
  {
    if (HAL_GPIO_ReadPin(GPIOE, s_gray_pins[i]) == GPIO_PIN_RESET)
    {
      bits |= (uint8_t)(1u << (7-i));
    }
  }

  return bits;
}


//获取位图的遇黑线的中间位置
float Gray_Position(uint8_t bits)
{
  float   sum_w = 0.0f;   /* 压线通道个数（权重和） */
  float   sum_x = 0.0f;   /* 压线通道序号之和 */
  uint8_t i;

  for (i = 0; i < GRAY_CH_NUM; i++)
  {
    if ((bits & (uint8_t)(1u << (7-i))) != 0)//历遍位图为1时
    {
      sum_w += 1.0f;
      sum_x += (float)(i+1);
    }
  }
  //全白即全0,返回0
  if (sum_w < 0.5f)
  {
    return GRAY_LOST;
  }

  return sum_x / sum_w;
}


//采集灰度样本
void Gray_Sample(GraySample_t *s)
{
  if (s == 0)
  {
    return;
  }

  s->bits = Gray_ReadBits();
  s->pos  = Gray_Position(s->bits);
  s->err  = (s->pos == 0.0f) ? 0.0f : (s->pos - GRAY_CENTER);
}


//位图转字符串
void Gray_BitsToString(uint8_t bits, char *out)
{
  uint8_t i;

  if (out == 0)
  {
    return;
  }

  //把位图每位上的数字变为字符
  for (i = 0; i < GRAY_CH_NUM; i++)
  {
    out[i] = ((bits & (uint8_t)(1u << (7-i))) != 0u) ? '1' : '0';
  }

  out[GRAY_CH_NUM] = '\0';        //字符串结尾标志“\0”
}


//串口打印
void Gray_PrintLine(void)
{
  GraySample_t s;
  char  str[9];
  Gray_Sample(&s);
  Gray_BitsToString(s.bits, str);     //把位图转换成字符串，把s结构体里的位图转换成字符串储存在str中

  printf("%s, pos=%.2f, err=%.2f\r\n", str, s.pos, s.err);
}