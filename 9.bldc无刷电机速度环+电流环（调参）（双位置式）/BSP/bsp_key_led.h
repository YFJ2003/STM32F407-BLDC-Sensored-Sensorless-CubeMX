/**
 ******************************************************************************
 * @file    bsp_key_led.h
 * @author  猴子爱编程
 * @version V1.0.0 (Industrial Standard Edition)
 * @date    2026-11-12
 * @brief   ATK-DMF407开发板板载按键(KEY0~KEY2)状态机消抖与LED(LED0~LED1)驱动头文件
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
 * 2. 工业级双模按键消抖机制：
 *    - 模式A（推荐，零阻塞）：在 TIM6 1ms 中断中调用 BSP_KeyScan1msIsr()，通过
 *      20ms 状态机消抖自动锁存按键事件，主循环调用 BSP_KeyGetEvent() 即可读取。
 *    - 模式B（传统轮询）：在主循环直接调用 BSP_KeyScanPolling()，支持单次触发与连按。
 * 3. LED 原子级控制：采用 GPIOE->BSRR 与 ODR 寄存器实现单指令点亮、熄灭与翻转。
 *
 * 【模块运行流程】
 * 1. 初始化阶段：调用 BSP_KeyLedInit() 自动使能 GPIOE 时钟并完成引脚自愈配置，
 *    初始状态默认关闭 LED0 与 LED1。
 * 2. 扫描阶段：由 TIM6 1ms 中断或主循环周期检测 PE2~PE4 电平，完成 20ms 硬件消抖。
 * 3. 执行阶段：解析按键键值（如 KEY0 加速 +10%、KEY1 减速 -10%、KEY2 正反转切换），
 *    并通过 LED0 指示电机运行/停止状态，LED1 作为系统 500ms 心跳灯闪烁。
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

/* 消抖滤波时间参数宏 */
#define BSP_KEY_DEBOUNCE_MS         20U             /*!< 按键状态机消抖确认时间：20ms */
#define BSP_LED_HEARTBEAT_MS        500U            /*!< 系统心跳灯(LED1)闪烁半周期：500ms */

/* ============================ LED 与按键枚举类型定义 ====================== */
/**
 * @brief 板载LED编号枚举
 */
typedef enum {
    BSP_LED_0 = 0U,                                 /*!< LED0 (PE0 红灯：常用于运行/故障指示) */
    BSP_LED_1 = 1U                                  /*!< LED1 (PE1 绿灯：常用于系统心跳指示) */
} BspLedId_e;

/**
 * @brief 板载按键事件键值枚举
 */
typedef enum {
    BSP_KEY_NONE  = 0U,                             /*!< 无按键按下 */
    BSP_KEY0_PRES = 1U,                             /*!< KEY0 按下有效 (PE2: 占空比 +10%) */
    BSP_KEY1_PRES = 2U,                             /*!< KEY1 按下有效 (PE3: 占空比 -10%) */
    BSP_KEY2_PRES = 3U                              /*!< KEY2 按下有效 (PE4: 切换正反转方向) */
} BspKeyVal_e;

/**
 * @brief 轮询扫描模式枚举
 */
typedef enum {
    BSP_KEY_MODE_SINGLE = 0U,                       /*!< 单次触发模式 (松手后再次按下才有效) */
    BSP_KEY_MODE_REPEAT = 1U                        /*!< 连续触发模式 (长按持续返回键值) */
} BspKeyScanMode_e;

/* ============================ 工业规范化对外接口声明 ====================== */
void        BSP_KeyLedInit(void);
void        BSP_LedSetState(BspLedId_e eLedId, bool bOn);
void        BSP_LedToggle(BspLedId_e eLedId);
void        BSP_KeyScan1msIsr(void);

void        BSP_Led_Task_Display(uint8_t delay_time);//程序正常和模式切换
void        BSP_Led01_Set(bool led0, bool led1);//led0 led1状态设置(快速设置)


BspKeyVal_e BSP_KeyGetEvent(void);
BspKeyVal_e BSP_KeyScanPolling(BspKeyScanMode_e eMode);

#ifdef __cplusplus
}
#endif

#endif /* BSP_KEY_LED_H */




