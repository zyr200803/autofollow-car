#ifndef BLUETOOTH_CONSOLE_H
#define BLUETOOTH_CONSOLE_H

#include <stdint.h>

// 主循环调用，接收命令、发送回复和定期输出数据。
void BluetoothConsole_Update(uint32_t mode);

#endif