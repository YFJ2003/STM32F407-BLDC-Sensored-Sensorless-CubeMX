/**
 ******************************************************************************
 * @file    my_bldc_control.h
 * @author  猴子爱编程 / Antigravity
 * @version V6.0.0 (Sensorless BEMF ZC & 15us Deadtime Edition)
 * @date    2026-11-30
 * @brief   基于差量按需换相、15us死区与无感反电动势过零检测的BLDC六步换相驱动头文件
 * @note    编码格式：UTF-8（需配合CubeMX中TIM1 CH1~3 Output compare preload = Disable）
 ******************************************************************************
 */

#ifndef MY_BLDC_CONTROL_H
#define MY_BLDC_CONTROL_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include "My_Sensorless.h"
#include "get_adc.h"
#include <stdint.h>
#include <stdbool.h>

/* ============================ 下桥臂与驱动使能引脚宏 ====================== */
#define BLDC_LOW_PORT               GPIOB           /*!< 三相功率下桥臂MOS管栅极驱动所在的GPIO端口：GPIOB */
#define BLDC_LOW_U_PIN              GPIO_PIN_13     /*!< PB13引脚：U相下桥臂高电平导通控制脚 (UL) */
#define BLDC_LOW_V_PIN              GPIO_PIN_14     /*!< PB14引脚：V相下桥臂控制脚 (VL) */
#define BLDC_LOW_W_PIN              GPIO_PIN_15     /*!< PB15引脚：W相下桥臂控制脚 (WL) */
#define BLDC_LOW_ALL_PINS           (BLDC_LOW_U_PIN | BLDC_LOW_V_PIN | BLDC_LOW_W_PIN)
#define BLDC_BSRR_LOW_ALL_OFF       ((uint32_t)BLDC_LOW_ALL_PINS << 16U)

#define BLDC_SD_PORT                GPIOF           /*!< 半桥栅极驱动芯片使能端口：GPIOF */
#define BLDC_SD_PIN                 GPIO_PIN_10     /*!< PF10引脚：IR2110芯片SD使能及硬件过流保护锁存复位引脚 */

/* ============================ 换相保护与PWM限幅参数宏 ===================== */
#define BLDC_DEADTIME_US            15U             /*!< 换相单侧桥臂切换硬件死区时间：15us */
#define BLDC_MAX_DUTY_LIMIT         100U            /*!< 最大允许PWM占空比上限：100% */
#define BLDC_CLOSED_LOOP_SLEW_CCR   12U             /*!< 闭环切入及调速每1ms最大CCR斜坡步进量（平滑衔接无电流与转矩突变） */

/* ============================ 旋转方向与运行状态枚举 ====================== */
typedef enum
{
    BLDC_DIR_CCW = 1U, /*!< 逆时针反转方向枚举值 (与SL_DIR_CCW一致) */
    BLDC_DIR_CW  = 2U  /*!< 顺时针正转方向枚举值 (与SL_DIR_CW一致) */
} BldcDir_e;

typedef enum
{
    BLDC_STOP = 0U, /*!< 电机安全停机状态枚举值 */
    BLDC_RUN  = 1U  /*!< 电机正常运行状态枚举值 */
} BldcRunFlag_e;

/* ============================ 外部定时器句柄声明 ========================== */
extern TIM_HandleTypeDef htim1; /* TIM1高级定时器句柄（输出CH1~CH3上桥臂PWM并提供20kHz无感采样时基） */
extern TIM_HandleTypeDef htim6; /* TIM6基本定时器句柄（提供1ms斜坡调速与停转看门狗时基） */

/* ============================ 对外精简接口声明 ============================ */
void      BLDC_CtrlInit(void);
void      BLDC_CtrlStart(BldcDir_e eDir, uint8_t u8TargetDutyPercent);
void      BLDC_CtrlStop(void);
void      BLDC_CtrlSetDutyPercent(uint8_t u8TargetDutyPercent);
void      BLDC_CtrlSetCcrPercent(uint16_t u16TargetCcr);
void      BLDC_CtrlSetDirection(BldcDir_e eDir);
void      BLDC_CtrlOnTim1UpdateIsr(void);
void      BLDC_CtrlOnTim6UpdateIsr(void);
bool      BLDC_CtrlIsRunning(void);
int32_t   BLDC_CtrlGetSpeedRpm(void);
SlState_e BLDC_CtrlGetSensorlessState(void);
SlFault_e BLDC_CtrlGetFault(void);

#ifdef __cplusplus
}
#endif

#endif /* MY_BLDC_CONTROL_H */
