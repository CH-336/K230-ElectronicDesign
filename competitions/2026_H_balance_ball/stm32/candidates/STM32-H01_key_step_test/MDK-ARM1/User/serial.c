#include "main.h"
#include "serial.h"
#include <stdio.h>
#include <stdarg.h>
#include <string.h>

// 外部声明：在 main.c 或 stm32f1xx_hal_conf.h 中定义的 UART 句柄
// 假设你在 CubeMX 中已配置 USART2，句柄名为 huart2
extern UART_HandleTypeDef huart2;

char BuleSerial_RxPacket[100];
uint8_t BuleSerial_RxFlag;

// 发送缓冲区（用于中断/DMA发送，若需要）
uint8_t TxBuffer[100];


/**
 * @brief 发送单个字节
 */
void BuleSerial_SendByte(uint8_t Byte)
{
    HAL_UART_Transmit(&huart2, &Byte, 1, HAL_MAX_DELAY);
}

/**
 * @brief 发送数组
 */
void BuleSerial_SendArray(uint8_t *Array, uint16_t Length)
{
    HAL_UART_Transmit(&huart2, Array, Length, HAL_MAX_DELAY);
}

/**
 * @brief 发送字符串
 */
void BuleSerial_SendString(char *String)
{
    HAL_UART_Transmit(&huart2, (uint8_t *)String, strlen(String), HAL_MAX_DELAY);
}

/**
 * @brief 幂运算（辅助函数）
 */
uint32_t BuleSerial_Pow(uint32_t X, uint32_t Y)
{
    uint32_t Result = 1;
    while (Y--)
    {
        Result *= X;
    }
    return Result;
}

/**
 * @brief 发送数字（指定长度）
 */
void BuleSerial_SendNumber(uint32_t Number, uint8_t Length)
{
    uint8_t i;
    for (i = 0; i < Length; i++)
    {
        BuleSerial_SendByte(Number / BuleSerial_Pow(10, Length - i - 1) % 10 + '0');
    }
}

/**
 * @brief 重定向 printf 到串口（使用 HAL）
 * @note  需要在 Keil/IAR 中勾选 "Use MicroLIB"，或在 GCC 中配置 _write
 */
#ifdef __GNUC__
  #define PUTCHAR_PROTOTYPE int __io_putchar(int ch)
#else
  #define PUTCHAR_PROTOTYPE int fputc(int ch, FILE *f)
#endif

PUTCHAR_PROTOTYPE
{
    HAL_UART_Transmit(&huart2, (uint8_t *)&ch, 1, HAL_MAX_DELAY);
    return ch;
}

/**
 * @brief 格式化输出到串口
 */
void BuleSerial_Printf(char *format, ...)
{
    char String[100];
    va_list arg;
    va_start(arg, format);
    vsprintf(String, format, arg);
    va_end(arg);
    BuleSerial_SendString(String);
}

/* ==================== 接收相关 ==================== */

// 接收状态机变量
static uint8_t RxState = 0;
static uint8_t pRxPacket = 0;
static uint8_t RxData;

/**
 * @brief 启动接收（在 main 中调用一次即可）
 */
void BuleSerial_StartRx(void)
{
    RxState = 0;
    pRxPacket = 0;
    BuleSerial_RxFlag = 0;
    HAL_UART_Receive_IT(&huart2, &RxData, 1);  // 启动中断接收，每次接收1字节
}

/**
 * @brief 获取接收标志并清零
 */
uint8_t BuleSerial_GetRxFlag(void)
{
    if (BuleSerial_RxFlag == 1)
    {
        BuleSerial_RxFlag = 0;
        return 1;
    }
    return 0;
}

/**
 * @brief UART 中断回调函数（HAL 标准回调）
 * @note  在 stm32f1xx_it.c 的 USART2_IRQHandler 中会自动调用 HAL_UART_IRQHandler，
 *        然后 HAL 会调用此回调
 */
void BlueSerial_RxHandler(uint8_t byte)
{
    // 状态机解析：以 '[' 开头，以 ']' 结尾
    if(RxState == 0) {
        if(byte == '[' && BuleSerial_RxFlag == 0) {
            RxState = 1;
            pRxPacket = 0;
        }
    }
    else if(RxState == 1) {
        if(byte == ']') {
            RxState = 0;
            BuleSerial_RxPacket[pRxPacket] = '\0';
            BuleSerial_RxFlag = 1;
        }
        else {
            if(pRxPacket < sizeof(BuleSerial_RxPacket) - 1) {
                BuleSerial_RxPacket[pRxPacket] = byte;
                pRxPacket++;
            }
            else {
                RxState = 0;
                pRxPacket = 0;
            }
        }
    }
}

/**
 * @brief UART 错误回调（可选）
 */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART2)
    {
        // 错误处理：可以在这里添加错误恢复逻辑
        __HAL_UART_CLEAR_PEFLAG(huart);
        __HAL_UART_CLEAR_FEFLAG(huart);
        __HAL_UART_CLEAR_NEFLAG(huart);
        __HAL_UART_CLEAR_OREFLAG(huart);
        __HAL_UART_CLEAR_IDLEFLAG(huart);
        
        // 重新启动接收
        HAL_UART_Receive_IT(&huart2, &RxData, 1);
    }
}
