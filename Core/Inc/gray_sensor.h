
#ifndef __GRAY_SENSOR_H__
#define __GRAY_SENSOR_H__


#include "main.h" 
#include <stdint.h>

#define GRAY_CH_NUM      8
#define GRAY_LOST        0
#define GRAY_CENTER      (((float)GRAY_CH_NUM + 1.0f) / 2.0f)

/* 灰度采样数据结构体（原来定义在 .c 里，头文件声明函数时需要它） */
typedef struct GraySample_t
{
  uint8_t bits;
  float   pos;
  float   err;
} GraySample_t;

uint8_t Gray_ReadBits(void);
float Gray_Position(uint8_t bits);
void Gray_Sample(GraySample_t *s);
void Gray_BitsToString(uint8_t bits, char *out);
void Gray_PrintLine(void);


#endif
