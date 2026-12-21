/* DMA 发送期间保持帧缓存不变。忙或超长则丢弃整帧，绝不阻塞控制中断。 */
#include "bsp_usart1.h"
#include "usart.h"
#include <stdarg.h>
#include <stdio.h>

void Usart1Printf(const char *format, ...)
{
    static char frame[320];
    int length;
    va_list args;
    if (huart1.gState != HAL_UART_STATE_READY)
    {
        return;
    }
    va_start(args, format);
    length = vsnprintf(frame, sizeof(frame), format, args);
    va_end(args);
    if (length > 0 && (size_t)length < sizeof(frame))
    {
        (void)HAL_UART_Transmit_DMA(&huart1, (uint8_t *)frame, (uint16_t)length);
    }
}
