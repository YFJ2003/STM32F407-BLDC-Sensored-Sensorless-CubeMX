#ifndef __BSP_USART1_H
#define __BSP_USART1_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32f4xx_hal.h"
#include <stdint.h>

/* DMA receive buffer size. */
#define USART1_RX_DMA_SIZE       128U

/* UART transmit queue size. */
#define USART1_TX_DMA_SIZE       1024U

/* Software receive queue size. */
#define USART1_RX_QUEUE_SIZE     512U

/*
 * target_val limits.
 * Default range is suitable for a signed duty command.
 * Change these limits if target_val represents RPM instead.
 */
#define USART1_TARGET_MIN        (-90.0f)
#define USART1_TARGET_MAX        (90.0f)

/* Command increment steps. */
#define USART1_TARGET_STEP       (0.01f)

/* Public interfaces. */
void BSP_USART1_Init(void);
void USART1_Receive_Data_Proc(void);
void Usart1Printf(const char *format, ...);

#ifdef __cplusplus
}
#endif

#endif

