/* USART1 只发送 FireWater 数据，主循环为唯一生产者。 */
#ifndef BSP_USART1_H
#define BSP_USART1_H

void Usart1Printf(const char *format, ...);

#endif
