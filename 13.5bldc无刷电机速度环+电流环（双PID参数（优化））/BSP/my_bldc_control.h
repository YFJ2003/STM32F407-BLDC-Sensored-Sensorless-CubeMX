/**
 ******************************************************************************
 * @file    my_bldc_control.h
 * @author  猴子爱编程
 * @version V6.5.0 (Single-Channel Valley-Symmetric & Cascaded Loop Support Edition)
 * @date    2026-12-01
 * @brief   适配TIM1_CH4(OC4REF, CCR4=60)单通道波谷中心对称采样的BLDC六步换相驱动头文件
 * @note    编码格式：UTF-8（CCR立即生效；主换相由TIM5负责；TIM6仅做停转看门狗与ADC2更新）
 ******************************************************************************
 */

#ifndef MY_BLDC_CONTROL_H
#define MY_BLDC_CONTROL_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include "my_get_hall.h"
#include "get_adc.h"
#include <stdint.h>
#include <stdbool.h>

/* ============================ 下桥臂与驱动使能引脚宏 ====================== */
#define BLDC_LOW_PORT                GPIOB           /*!< 三相功率下桥臂MOS管栅极驱动所在GPIO端口 */
#define BLDC_LOW_U_PIN               GPIO_PIN_13     /*!< PB13引脚：U相下桥臂高电平导通控制脚 (UL) */
#define BLDC_LOW_V_PIN               GPIO_PIN_14     /*!< PB14引脚：V相下桥臂高电平导通控制脚 (VL) */
#define BLDC_LOW_W_PIN               GPIO_PIN_15     /*!< PB15引脚：W相下桥臂高电平导通控制脚 (WL) */
#define BLDC_LOW_ALL_PINS            (BLDC_LOW_U_PIN | BLDC_LOW_V_PIN | BLDC_LOW_W_PIN) /*!< 三路下桥臂引脚位掩码组合 */
#define BLDC_BSRR_LOW_ALL_OFF        ((uint32_t)BLDC_LOW_ALL_PINS << 16U) /*!< 置位BSRR高16位，单指令原子拉低三路下桥臂 */

#define BLDC_SD_PORT                 GPIOF           /*!< 半桥栅极驱动芯片使能端口 */
#define BLDC_SD_PIN                  GPIO_PIN_10     /*!< PF10引脚：IR2110芯片SD使能及硬件过流保护锁存复位引脚 */

/* ============================ 定时器与波谷对称采样参数宏 ================== */
#define BLDC_PWM_ARR                 4199UL          /*!< 与CubeMX中TIM1 Counter Period保持一致 (20kHz中心对齐) */
#define BLDC_PWM_PERIOD_TICKS        (BLDC_PWM_ARR + 1UL) /*!< 完整PWM计数值 4200 */
#define BLDC_DEADTIME_US             3U              /*!< 换相单侧桥臂切换硬件死区时间：3us */
#define BLDC_MAX_DUTY_LIMIT          100U            /*!< 最大允许PWM占空比上限：100% */
#define BLDC_ADC_TRIG_SYMMETRIC_CCR4 60U             /*!< 主动单通道波谷对称采样触发点：1通道(3 Cycles)总转换120 ticks的一半 */
#define BLDC_ADC_TRIG_SAFE_MIN_CCR   80U             /*!< 导通脉冲完整覆盖单通道对称采样窗口的最小CCR阈值 (60 + 20 ticks裕量) */
#define BLDC_ADC_TRIG_SCAN3_CCR4     180U            /*!< 被动/停机三通道扫描波谷对称触发点：3通道总转换360 ticks的一半 */

/* ============================ 旋转方向与运行状态枚举 ====================== */
typedef enum
{
    BLDC_DIR_CCW = 1U, /*!< 逆时针反转方向枚举值 */
    BLDC_DIR_CW  = 2U  /*!< 顺时针正转方向枚举值 */
} BldcDir_e;

typedef enum
{
    BLDC_STOP = 0U, /*!< 电机安全停机状态枚举值 */
    BLDC_RUN  = 1U  /*!< 电机正常运行状态枚举值 */
} BldcRunFlag_e;

/* ============================ 外部定时器句柄声明 ========================== */
extern TIM_HandleTypeDef htim1; /* TIM1高级定时器句柄 */
extern TIM_HandleTypeDef htim6; /* TIM6基本定时器句柄 */
extern TIM_HandleTypeDef htim7; /* TIM7基本定时器句柄 */

/* ============================ 对外精简接口声明 ============================ */
void     BLDC_CtrlInit(void);                                         /* 初始化BLDC控制状态、霍尔与ADC驱动并启动TIM1/TIM6/TIM7 */
void     BLDC_CtrlStart(BldcDir_e eDir, uint8_t u8TargetDutyPercent); /* 复位驱动锁存、执行2ms自举预充电并按设定占空比启动电机 */
void     BLDC_CtrlStop(void);                                         /* 紧急停机，零延迟关断全部6个功率MOS管并拉低PF10 */
void     BLDC_CtrlSetCcr(uint16_t u16TargetCcr);                      /* 设置TIM1比较值CCR(0~4200)，立即写入硬件并生效 */
void     BLDC_CtrlSetDutyPercent(uint8_t u8TargetDutyPercent);        /* 按百分比(0~100%)设置占空比并立即生效 */
void     BLDC_CtrlSetDirection(BldcDir_e eDir);                       /* 安全切换电机正反转方向（先全关断死区再按新方向换相） */
void     BLDC_CtrlOnHallEdgeIsr(void);                                /* TIM5输入捕获中断处理：响应霍尔跳变并执行差量安全换相 */
void     BLDC_CtrlOnTim6UpdateIsr(void);                              /* TIM6 1ms中断处理：停转看门狗与ADC2常规采样 */
uint8_t  BLDC_CtrlGetActiveStep(void);                                /* 获取当前正在导通的换相步序编号 (1 ~ 6，0表示全关断) */
uint16_t BLDC_CtrlGetActiveCcr(void);                                 /* 获取当前硬件实际生效的PWM比较值CCR (0 ~ 4200) */
bool     BLDC_CtrlIsRunning(void);                                    /* 查询电机当前是否处于功率输出运行状态 */

/* 兼容旧接口名称的内联别名，防止外部调用报错 */
static inline void BLDC_CtrlSetCcrPercent(uint16_t u16TargetCcr)
{
    BLDC_CtrlSetCcr(u16TargetCcr);
}

#ifdef __cplusplus
}
#endif

#endif /* MY_BLDC_CONTROL_H */

