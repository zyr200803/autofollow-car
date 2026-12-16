#ifndef __MPU6050_H__
#define __MPU6050_H__

#include "main.h"
#include <stdint.h>


#define MPU_ADDR_W     0xD0u
#define MPU_ADDR_R     0xD1u
#define MPU_ADDR_W_69  0xD2u
#define MPU_ADDR_R_69  0xD3u
#define MPU_GYRO_LSB   131.0f
#define MPU_YAW_SIGN   (-1.0f)
#define MPU_ID_6050    0x68u
#define MPU_ID_6500    0x70u
#define MPU_OK         0
#define MPU_ERR        1



void MPU_Init(void);
uint8_t MPU_WhoAmI(void);
float MPU_ReadGyroZ(void);
void MPU_CalibBias(uint16_t samples, uint16_t interval_ms);
float MPU_GetBias(void);
void MPU_Task(uint8_t allow_bias_tracking);
float MPU_GetYaw(void);
void MPU_ResetYaw(void);
uint8_t MPU_IsCommOK(void);
extern uint8_t MPU_LastID;


#endif 
