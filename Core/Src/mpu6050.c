#include "mpu6050.h"

#define MPU_SAMPLE_INTERVAL_MS  10u
#define MPU_MAX_SAMPLE_GAP_MS   200u
#define MPU_STILL_TIME_MS       500u
#define MPU_STILL_RATE_DPS      1.0f
#define MPU_BIAS_TIME_CONST_S   2.0f

static float    s_bias    = 0.0f;   /* 静止时的陀螺零偏，单位 °/s */
static float    s_yaw     = 0.0f;   /* 积分得到的偏航角，单位 ° */
static uint32_t s_last_ms = 0u;     /* 上一次积分的时刻，单位 ms */
static uint32_t s_still_ms = 0u;    /* 连续满足静止判据的采样时间 */
static uint8_t  s_configured = 0u;


/* ================= 底层软件 I2C ================= */

//GPIO 操作宏：开漏输出下，写 1 = 释放总线，写 0 = 拉低
#define MPU_SCL_PORT   GPIOB
#define MPU_SCL_PIN    GPIO_PIN_6
#define MPU_SDA_PORT   GPIOB
#define MPU_SDA_PIN    GPIO_PIN_7

#define SCL_H()       HAL_GPIO_WritePin(MPU_SCL_PORT, MPU_SCL_PIN, GPIO_PIN_SET)
#define SCL_L()       HAL_GPIO_WritePin(MPU_SCL_PORT, MPU_SCL_PIN, GPIO_PIN_RESET)
#define SDA_H()       HAL_GPIO_WritePin(MPU_SDA_PORT, MPU_SDA_PIN, GPIO_PIN_SET)
#define SDA_L()       HAL_GPIO_WritePin(MPU_SDA_PORT, MPU_SDA_PIN, GPIO_PIN_RESET)
#define SDA_READ()    HAL_GPIO_ReadPin(MPU_SDA_PORT, MPU_SDA_PIN)


//把 PB6/PB7 配成开漏输出 + 上拉，空闲时两根线都是高电平
static void MPU_I2C_GPIO_Init(void)
{
  __HAL_RCC_GPIOB_CLK_ENABLE();

  GPIO_InitTypeDef GPIO_InitStruct = {0};
  GPIO_InitStruct.Pin   = MPU_SCL_PIN | MPU_SDA_PIN;
  GPIO_InitStruct.Mode  = GPIO_MODE_OUTPUT_OD;
  GPIO_InitStruct.Pull  = GPIO_PULLUP;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;

  HAL_GPIO_Init(MPU_SCL_PORT, &GPIO_InitStruct);
  HAL_GPIO_Init(MPU_SDA_PORT, &GPIO_InitStruct);

  //空闲状态
  SCL_H();
  SDA_H();
}



//I2C 电平保持时间。循环次数不用精确，只是为了让电平稳一会儿
static void I2C_Delay(void)
{
  volatile uint32_t i;
  for (i = 0u; i < 80u; i++)
  {

  }
}

//起始信号：SCL为高电平，SDA产生下降沿
static void I2C_Start(void)
{
  SDA_H();
  SCL_H();
  I2C_Delay();
  SDA_L();
  I2C_Delay();
  SCL_L();
  I2C_Delay();
}


//停止信号：SCL为高电平，SDA产生上升沿
static void I2C_Stop(void)
{
  SDA_L();
  I2C_Delay();
  SCL_H();
  I2C_Delay();
  SDA_H();
  I2C_Delay();
}


//写一个字节：从最高位开始发 8 位，第 9 个脉冲读 ACK
//0x80：1000 0000
static uint8_t I2C_WriteByte(uint8_t dat)
{
  uint8_t i;
  uint8_t ack;

  for (i = 0; i < 8; i++)
  {
    if ((dat & 0x80u) != 0u)
    {
      SDA_H();
    }
    else
    {
      SDA_L();
    }
    I2C_Delay();
    SCL_H();
    I2C_Delay();
    SCL_L();
    I2C_Delay();
    dat = (uint8_t)(dat << 1);   //相当于去掉dat的高位
  }

  SDA_H();
  I2C_Delay();
  SCL_H();
  I2C_Delay();
  ack = (SDA_READ() == GPIO_PIN_RESET) ? 1 : 0;
  SCL_L();
  I2C_Delay();

  return ack;
}


//读一个字节：ack=1 表示还要继续读，ack=0 表示读完这次就结束
static uint8_t I2C_ReadByte(uint8_t ack)
{
  uint8_t i;
  uint8_t dat = 0;

  SDA_H();          //释放给MPU
  for (i = 0; i < 8; i++)
  {
    SCL_H();
    I2C_Delay();
    dat = (uint8_t)((dat << 1) | ((SDA_READ() == GPIO_PIN_SET) ? 1 : 0));
    SCL_L();
    I2C_Delay();
  }

  if (ack != 0)
  {
    SDA_L();
  }
  else
  {
    SDA_H();
  }
  I2C_Delay();
  SCL_H();
  I2C_Delay();
  SCL_L();
  I2C_Delay();

  return dat;
}


//往 MPU 的某个寄存器写一个字节
static uint8_t MPU_WriteReg(uint8_t reg, uint8_t val)
{
  I2C_Start();
  uint8_t ok = I2C_WriteByte(MPU_ADDR_W) && I2C_WriteByte(reg) && I2C_WriteByte(val);
  I2C_Stop();
  return ok;
}


//从 MPU 的某个寄存器开始连续读 len 个字节，返回 1 = 收到应答
static uint8_t MPU_ReadRegs(uint8_t reg, uint8_t *buf, uint8_t len)
{
  uint8_t i;

  if ((buf == 0) || (len == 0u))
  {
    return 0u;
  }

  I2C_Start();
  if (!I2C_WriteByte(MPU_ADDR_W) || !I2C_WriteByte(reg))
  {
    I2C_Stop();
    return 0u;
  }

  I2C_Start();
  if (!I2C_WriteByte(MPU_ADDR_R))
  {
    I2C_Stop();
    return 0u;
  }

  for (i = 0u; i < len; i++)
  {
    buf[i] = I2C_ReadByte((i < (uint8_t)(len - 1u)) ? 1u : 0u);
  }
  I2C_Stop();

  return 1u;
}


/* ================= 对外接口 ================= */

//初始化：复位、唤醒、设定采样率、带宽和量程
void MPU_Init(void)
{
  s_configured = 0u;
  MPU_I2C_GPIO_Init();
  HAL_Delay(50);                    /* 等待模块上电稳定 */

  if (!MPU_WriteReg(0x6Bu, 0x80u))   /* 复位 */
  {
    return;
  }
  HAL_Delay(200);                   /* 复位后重启较慢，留足时间 */

  if (!MPU_WriteReg(0x6Bu, 0x01u))   /* 唤醒，时钟源用陀螺 X 轴 PLL */
  {
    return;
  }
  HAL_Delay(20);

  s_configured = MPU_WriteReg(0x19u, 0x09u) && /* 采样率 = 1kHz/(9+1) = 100 Hz */
                 MPU_WriteReg(0x1Au, 0x03u) && /* 陀螺仪低通滤波约 42 Hz */
                 MPU_WriteReg(0x1Bu, 0x00u);   /* 陀螺量程 ±250 °/s，131 LSB/(°/s) */
}


//读 Z 轴角速度原始值并换算成 °/s
static uint8_t MPU_TryReadGyroZ(float *rate)
{
  uint8_t buf[2];
  int16_t raw;

  if (!s_configured || !MPU_ReadRegs(0x47u, buf, 2u))
  {
    return 0u;
  }

  /* 寄存器是 2 个字节：高字节在前，低字节在后，拼成 int16_t */
  raw = (int16_t)(((uint16_t)buf[0] << 8) | (uint16_t)buf[1]);

  *rate = (float)raw / MPU_GYRO_LSB;
  return 1u;
}

float MPU_ReadGyroZ(void)
{
  float rate;
  return MPU_TryReadGyroZ(&rate) ? rate : s_bias;
}

//静止零偏标定：求一段时间内角速度的平均值，之后积分时减掉它
void MPU_CalibBias(uint16_t samples, uint16_t interval_ms)
{
  float sum = 0.0f;
  uint16_t i;
  uint16_t valid = 0u;

  if (samples == 0 || !s_configured)
  {
    return;
  }

  for (i = 0; i < samples; i++)
  {
    float rate;
    if (MPU_TryReadGyroZ(&rate))
    {
      sum += rate;
      valid++;
    }
    HAL_Delay(interval_ms);         /* 只在初始化阶段用延时 */
  }

  if (valid > 0u)
  {
    s_bias = sum / (float)valid;
    MPU_ResetYaw();                 /* 标定结束时当前朝向记为 0° */
  }
}


float MPU_GetBias(void)
{
  return s_bias;
}


//手动把当前朝向设为 0°
void MPU_ResetYaw(void)
{
  s_yaw     = 0.0f;
  s_last_ms = HAL_GetTick();        /* 同时重置时间基准，防止下次积分跳变 */
  s_still_ms = 0u;
}


//主循环里反复调用：按时间间隔把角速度积分成角度
void MPU_Task(uint8_t allow_bias_tracking)
{
  uint32_t now = HAL_GetTick();
  float rate;

  if (s_last_ms == 0)             /* 还没标定过，先建立时间基准 */
  {
    s_last_ms = now;
    return;
  }

  uint32_t elapsed_ms = now - s_last_ms;
  if (elapsed_ms < MPU_SAMPLE_INTERVAL_MS)
  {
    return;
  }
  s_last_ms = now;

  if (!MPU_TryReadGyroZ(&rate))
  {
    s_still_ms = 0u;
    return;
  }

  if (elapsed_ms > MPU_MAX_SAMPLE_GAP_MS)
  {
    s_still_ms = 0u;
    elapsed_ms = MPU_MAX_SAMPLE_GAP_MS;
  }
  float dt = (float)elapsed_ms / 1000.0f;
  float w = rate - s_bias;

  /* 仅在驱动待机、轮速为零且角速度持续很小时，用静止读数缓慢更新零偏。 */
  if (allow_bias_tracking && w > -MPU_STILL_RATE_DPS && w < MPU_STILL_RATE_DPS)
  {
    if (s_still_ms < MPU_STILL_TIME_MS)
    {
      s_still_ms += elapsed_ms;
    }
    if (s_still_ms >= MPU_STILL_TIME_MS)
    {
      s_bias += (dt / (MPU_BIAS_TIME_CONST_S + dt)) * w;
      return;                       /* 车停稳后，保留当前航向 */
    }
  }
  else
  {
    s_still_ms = 0u;
  }

  /* 死区滤波：残差小于 ±0.3°/s 时视为静止，不积分，抑制零漂 */
  if ((w > -0.3f) && (w < 0.3f))
  {
    w = 0.0f;
  }

  s_yaw += MPU_YAW_SIGN * w * dt;           /* 角速度 × 时间 = 转过的角度 */


  //把角度限制在 -180° ~ +180° 
  while (s_yaw > 180.0f)
  {
    s_yaw -= 360.0f;
  }
  while (s_yaw < -180.0f)
  {
    s_yaw += 360.0f;
  }

}


float MPU_GetYaw(void)
{
  return s_yaw;
}
