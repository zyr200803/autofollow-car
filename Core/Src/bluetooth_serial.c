#include "bluetooth_serial.h"
#include "usart.h"

#if BLUETOOTH_USE_SOFT_UART

#define BT_RX_PIN GPIO_PIN_2
#define BT_TX_PIN GPIO_PIN_3
#define UART_TICKS_PER_BIT 4u
#define UART_DATA_BITS 8u
#define UART_FRAME_BITS 10u
#define UART_BUFFER_SIZE 128u

static TIM_HandleTypeDef bluetooth_timer;

// 接收缓冲区由 TIM5 中断写入，主循环取出。
// 发送缓冲区由主循环写入，TIM5 中断取出。
// head 指向下一次写入的位置，tail 指向下一次读出的位置。
static volatile uint8_t rx_buffer[UART_BUFFER_SIZE];
static volatile uint8_t tx_buffer[UART_BUFFER_SIZE];
static volatile uint8_t rx_head, rx_tail;
static volatile uint8_t tx_head, tx_tail;

// 接收状态。rx_ticks 为 0 时等待起始位，否则表示还要等几个节拍再采样。
static bool rx_previous_high = true;
static uint8_t rx_ticks;
static uint8_t rx_bit;
static uint8_t rx_byte;

// 发送状态。tx_bit 等于一帧的长度时，可以从缓冲区取下一个字节。
static uint8_t tx_ticks;
static uint8_t tx_bit = UART_FRAME_BITS;
static uint8_t tx_byte;

// 下标走到最后一格后回到第 0 格，把数组当作环形队列使用。
static uint8_t NextIndex(uint8_t index)
{
    ++index;
    if (index == UART_BUFFER_SIZE)
        return 0u;
    return index;
}

// 每个 TIM5 节拍检查一次接收引脚。只在预定的时间点采样数据位。
static void ReceiveTick(void)
{
    bool high = HAL_GPIO_ReadPin(GPIOA, BT_RX_PIN) == GPIO_PIN_SET;
    bool falling_edge = rx_previous_high && !high;
    rx_previous_high = high;

    if (rx_ticks == 0u)
    {
        if (falling_edge)
        {
            // 空闲线从高变低，可能收到了起始位。等半位后再确认。
            rx_bit = 0u;
            rx_byte = 0u;
            rx_ticks = UART_TICKS_PER_BIT / 2u;
        }
        return;
    }

    --rx_ticks;
    if (rx_ticks != 0u)
        return;

    if (rx_bit == 0u)
    {
        // 半位后仍是低电平，才认作起始位。再等一整位读第一位数据。
        if (!high)
        {
            rx_bit = 1u;
            rx_ticks = UART_TICKS_PER_BIT;
        }
    }
    else if (rx_bit <= UART_DATA_BITS)
    {
        // UART 从最低位发起。读到高电平就把对应的数据位置 1。
        // 例如读到第 3 个数据位时，1 左移 2 位，定位到这个数据位。
        if (high)
            rx_byte |= (uint8_t)(1u << (rx_bit - 1u));

        ++rx_bit;
        rx_ticks = UART_TICKS_PER_BIT;
    }
    else if (high)
    {
        // 八个数据位之后应读到高电平的停止位。完整字节才放入队列。
        uint8_t next = NextIndex(rx_head);
        if (next != rx_tail)
        {
            rx_buffer[rx_head] = rx_byte;
            rx_head = next;
        }
    }
}

// 每个 TIM5 节拍推进发送。每一位的电平保持 4 个节拍。
static void TransmitTick(void)
{
    if (tx_ticks > 0u)
    {
        --tx_ticks;
        if (tx_ticks > 0u)
            return;
    }

    if (tx_bit == UART_FRAME_BITS)
    {
        // 上一帧已发送完。发送缓冲区为空时，线路保持空闲高电平。
        if (tx_tail == tx_head)
            return;

        tx_byte = tx_buffer[tx_tail];
        tx_tail = NextIndex(tx_tail);
        tx_bit = 0u;
    }

    GPIO_PinState pin_state = GPIO_PIN_SET;
    if (tx_bit == 0u)
    {
        // 起始位是低电平。
        pin_state = GPIO_PIN_RESET;
    }
    else if (tx_bit <= UART_DATA_BITS)
    {
        // 除以 2 的余数就是当前最低位。发完后除以 2，准备发下一位。
        pin_state = (tx_byte % 2u == 0u) ? GPIO_PIN_RESET : GPIO_PIN_SET;
        tx_byte /= 2u;
    }
    // 最后一位是停止位，继续使用默认的高电平。

    HAL_GPIO_WritePin(GPIOA, BT_TX_PIN, pin_state);
    ++tx_bit;
    tx_ticks = UART_TICKS_PER_BIT;
}

// 上电时准备 PA2 接收、PA3 发送，并启动软件串口的 TIM5 节拍。
void BluetoothSerial_Init(void)
{
    GPIO_InitTypeDef gpio = {0};

    __HAL_RCC_GPIOA_CLK_ENABLE();
    gpio.Pin = BT_RX_PIN;
    gpio.Mode = GPIO_MODE_INPUT;
    gpio.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(GPIOA, &gpio);

    // 先把输出值设为高，再切到输出模式，避免初始化时出现低脉冲。
    HAL_GPIO_WritePin(GPIOA, BT_TX_PIN, GPIO_PIN_SET);
    gpio.Pin = BT_TX_PIN;
    gpio.Mode = GPIO_MODE_OUTPUT_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOA, &gpio);

    // 9600 波特时，一位约 104 微秒。每位取 4 个节拍，周期约 26 微秒。
    // STM32F407 的 APB1 分频大于 1 时，TIM5 的时钟是 APB1 时钟的两倍。
    RCC_ClkInitTypeDef clock_config = {0};
    uint32_t flash_latency;
    HAL_RCC_GetClockConfig(&clock_config, &flash_latency);

    uint32_t timer_clock = HAL_RCC_GetPCLK1Freq();
    if (clock_config.APB1CLKDivider != RCC_HCLK_DIV1)
        timer_clock *= 2u;

    uint32_t tick_frequency = BLUETOOTH_SOFT_UART_BAUD * UART_TICKS_PER_BIT;
    uint32_t timer_period = (timer_clock + tick_frequency / 2u) / tick_frequency;

    __HAL_RCC_TIM5_CLK_ENABLE();
    bluetooth_timer.Instance = TIM5;
    bluetooth_timer.Init.Prescaler = 0u;
    bluetooth_timer.Init.CounterMode = TIM_COUNTERMODE_UP;
    bluetooth_timer.Init.Period = timer_period - 1u;  // 计数从 0 开始。
    bluetooth_timer.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    bluetooth_timer.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
    if (HAL_TIM_Base_Init(&bluetooth_timer) != HAL_OK)
        Error_Handler();

    // 初始化本身可能留下更新标志。清掉后，再开始接收周期中断。
    __HAL_TIM_CLEAR_FLAG(&bluetooth_timer, TIM_FLAG_UPDATE);
    HAL_NVIC_SetPriority(TIM5_IRQn, 1u, 0u);
    HAL_NVIC_EnableIRQ(TIM5_IRQn);
    if (HAL_TIM_Base_Start_IT(&bluetooth_timer) != HAL_OK)
        Error_Handler();
}

// TIM5 的中断入口交给 HAL 检查和清除标志，再调用定时器回调。
void TIM5_IRQHandler(void)
{
    HAL_TIM_IRQHandler(&bluetooth_timer);
}

// main.c 的定时器回调收到 TIM5 事件时调用这里，收发各走一个节拍。
void BluetoothSerial_TimerTick(void)
{
    ReceiveTick();
    TransmitTick();
}

// 主循环尝试取一个字节。队列为空时立即返回 false，主循环继续执行。
bool BluetoothSerial_TryRead(uint8_t *byte)
{
    uint8_t tail = rx_tail;
    if (tail == rx_head)
        return false;

    *byte = rx_buffer[tail];
    rx_tail = NextIndex(tail);
    return true;
}

// 主循环把字节交给发送队列。队列满时返回 false，避免阻塞小车控制。
bool BluetoothSerial_Write(uint8_t byte)
{
    uint8_t head = tx_head;
    uint8_t next = NextIndex(head);
    if (next == tx_tail)
        return false;

    tx_buffer[head] = byte;
    tx_head = next;
    return true;
}

#else

// 关闭软件串口时，从原来的硬件 USART2 尝试读一个字节，等待时间为 0。
bool BluetoothSerial_TryRead(uint8_t *byte)
{
    return HAL_UART_Receive(&huart2, byte, 1u, 0u) == HAL_OK;
}

// 硬件 USART2 模式下，交给 HAL 发送一个字节并等到发送完成。
bool BluetoothSerial_Write(uint8_t byte)
{
    return HAL_UART_Transmit(&huart2, &byte, 1u, HAL_MAX_DELAY) == HAL_OK;
}

#endif