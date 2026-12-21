/**
 ******************************************************************************
 * @file    bsp_key_led.h
 * @author  猴子爱编程
 * @version V1.1.0 (Industrial Non-Blocking Edition)
 * @date    2026-11-16
 * @brief   ATK-DMF407开发板板载按键(KEY0~KEY2)非阻塞状态机消抖与LED(LED0~LED1)驱动头文件
 ******************************************************************************
 * @attention
 *
 * 【模块功能说明】
 * 1. 硬件引脚映射（GPIOE端口）：
 *    - LED0 (红灯 DS0) : PE0 (低电平点亮，高电平熄灭)
 *    - LED1 (绿灯 DS1) : PE1 (低电平点亮，高电平熄灭)
 *    - KEY0 (按键 0)   : PE2 (低电平按下，内部上拉)
 *    - KEY1 (按键 1)   : PE3 (低电平按下，内部上拉)
 *    - KEY2 (按键 2)   : PE4 (低电平按下，内部上拉)
 * 2. 工业级非阻塞按键消抖机制（默认启用）：
 *    - 在 TIM6 1ms 周期中断中调用 BSP_KeyScan1msIsr()，通过三段式有限状态机完成
 *      20ms 硬件消抖并锁存单次按键事件；
 *    - 主循环调用 BSP_KeyGetEvent() 原子读取并消费按键事件，全程零 HAL_Delay 阻塞。
 *
 ******************************************************************************
 */

#ifndef BSP_KEY_LED_H
#define BSP_KEY_LED_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include <stdint.h>
#include <stdbool.h>

/* ============================ LED 硬件端口与引脚宏定义 ==================== */
#define BSP_LED_PORT                GPIOE
#define BSP_LED0_PIN                GPIO_PIN_0      /*!< PE0: LED0 红灯 (低电平点亮) */
#define BSP_LED1_PIN                GPIO_PIN_1      /*!< PE1: LED1 绿灯 (低电平点亮) */
#define BSP_LED_ALL_PINS            (BSP_LED0_PIN | BSP_LED1_PIN)

/* BSRR原子操作宏：高16位清零引脚(点亮LED)，低16位置位引脚(熄灭LED) */
#define BSP_LED0_ON()               (BSP_LED_PORT->BSRR = ((uint32_t)BSP_LED0_PIN << 16U))
#define BSP_LED0_OFF()              (BSP_LED_PORT->BSRR = (uint32_t)BSP_LED0_PIN)
#define BSP_LED0_TOGGLE()           (BSP_LED_PORT->ODR ^= BSP_LED0_PIN)

#define BSP_LED1_ON()               (BSP_LED_PORT->BSRR = ((uint32_t)BSP_LED1_PIN << 16U))
#define BSP_LED1_OFF()              (BSP_LED_PORT->BSRR = (uint32_t)BSP_LED1_PIN)
#define BSP_LED1_TOGGLE()           (BSP_LED_PORT->ODR ^= BSP_LED1_PIN)

/* ============================ KEY 硬件端口与引脚宏定义 ==================== */
#define BSP_KEY_PORT                GPIOE
#define BSP_KEY0_PIN                GPIO_PIN_2      /*!< PE2: KEY0 (低电平有效) */
#define BSP_KEY1_PIN                GPIO_PIN_3      /*!< PE3: KEY1 (低电平有效) */
#define BSP_KEY2_PIN                GPIO_PIN_4      /*!< PE4: KEY2 (低电平有效) */
#define BSP_KEY_ALL_PINS            (BSP_KEY0_PIN | BSP_KEY1_PIN | BSP_KEY2_PIN)

/* 消抖滤波与指示灯配置参数宏 */
#define BSP_KEY_DEBOUNCE_MS         20U             /*!< 按键状态机消抖确认时间：20ms */
#define BSP_LED_HEARTBEAT_MS        500U            /*!< 系统心跳灯(LED1)闪烁半周期：500ms */
#define BSP_LED1_HEARTBEAT_ENABLE   0U              /*!< 0: 关闭LED1心跳(避免与Set_Mode模式灯冲突); 1: 开启LED1心跳 */

/* ============================ LED 与按键枚举类型定义 ====================== */
/**
 * @brief 板载LED编号枚举
 */
typedef enum {
    BSP_LED_0 = 0U,                                 /*!< LED0 (PE0 红灯) */
    BSP_LED_1 = 1U                                  /*!< LED1 (PE1 绿灯) */
} BspLedId_e;

/**
 * @brief 板载按键事件键值枚举
 */
typedef enum {
    BSP_KEY_NONE  = 0U,                             /*!< 无按键事件 */
    BSP_KEY0_PRES = 1U,                             /*!< KEY0 按下有效 (PE2: 循环切换控制模式) */
    BSP_KEY1_PRES = 2U,                             /*!< KEY1 按下有效 (PE3: 当前模式给定值正向递增) */
    BSP_KEY2_PRES = 3U                              /*!< KEY2 按下有效 (PE4: 当前模式给定值负向递减) */
} BspKeyVal_e;

/**
 * @brief 轮询扫描模式枚举（保留兼容接口）
 */
typedef enum {
    BSP_KEY_MODE_SINGLE = 0U,                       /*!< 单次触发模式 (松手后再次按下才有效) */
    BSP_KEY_MODE_REPEAT = 1U                        /*!< 连续触发模式 (长按持续返回键值) */
} BspKeyScanMode_e;

/* ============================ 工业规范化对外接口声明 ====================== */
void        BSP_KeyLedInit(void);
void        BSP_LedSetState(BspLedId_e eLedId, bool bOn);
void        BSP_LedToggle(BspLedId_e eLedId);
void        BSP_Led01_Set(bool led0, bool led1);
void        BSP_Led_Task_Display(uint8_t delay_time);

void        BSP_KeyScan1msIsr(void);
BspKeyVal_e BSP_KeyGetEvent(void);
BspKeyVal_e BSP_KeyScanPolling(BspKeyScanMode_e eMode);

#ifdef __cplusplus
}
#endif

#endif /* BSP_KEY_LED_H */


