#ifndef BLUETOOTH_SERIAL_H
#define BLUETOOTH_SERIAL_H

#include <stdbool.h>
#include <stdint.h>

// 1 使用软件串口（PA2 接收，PA3 发送），0 使用原来的硬件 USART2。
#ifndef BLUETOOTH_USE_SOFT_UART
#define BLUETOOTH_USE_SOFT_UART 1
#endif

// 软件串口的波特率，要和蓝牙模块的 UART 设置一致。
#ifndef BLUETOOTH_SOFT_UART_BAUD
#define BLUETOOTH_SOFT_UART_BAUD 9600u
#endif

#if BLUETOOTH_USE_SOFT_UART
void BluetoothSerial_Init(void);
void BluetoothSerial_TimerTick(void);  // 由 TIM5 的 HAL 定时器回调调用
#endif

bool BluetoothSerial_TryRead(uint8_t *byte);
bool BluetoothSerial_Write(uint8_t byte);

#endif