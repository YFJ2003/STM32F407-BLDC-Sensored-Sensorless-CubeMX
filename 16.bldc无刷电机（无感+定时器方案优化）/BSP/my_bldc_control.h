/**
 ******************************************************************************
 * @file    my_bldc_control.h
 * @author  猴子爱编程 / Antigravity
 * @version V7.1.0 (TIM1 Pure PWM + Valley Trigger & TIM5 20us OC Edition)
 * @date    2026-12-01
 * @brief   基于差量按需换相、15us硬件死区与无感反电动势过零检测的BLDC驱动头文件
 * @note    编码格式：UTF-8
 *          硬件与CubeMX配置依赖：
 *          1. TIM1：CH1~CH3 输出20kHz中心对齐PWM（关闭输出比较预装载），
 *             CH4 设为 PWM Generation No Output（Pulse=10，TRGO=OC4REF）在波谷触发ADC采样，
 *             关闭 TIM1 更新中断。
 *          2. TIM5：1MHz(1us) 32位自由计数测速 + CH1 Output Compare No Output
 *             每 20us(50kHz) 触发最高抢占优先级(0)中断执行过零检测与六步换相。
 *          3. TIM6：1kHz(1ms) 更新中断（抢占优先级1）执行闭环占空比斜坡与停转看门狗。
 ******************************************************************************
 */

#ifndef MY_BLDC_CONTROL_H /* 防止头文件被多次重复包含 */
#define MY_BLDC_CONTROL_H

#ifdef __cplusplus        /* 兼容C++编译器按C语言符号规则链接 */
extern "C" {
#endif

#include "main.h"          /* 引入HAL库核心头文件及芯片寄存器定义 (stm32f4xx_hal.h) */
#include "My_Sensorless.h" /* 引入无感算法状态枚举 (SlState_e) 与故障枚举 (SlFault_e) */
#include <stdint.h>        /* 引入标准固定宽度整型定义 (uint8_t, uint16_t, int32_t等) */
#include <stdbool.h>       /* 引入标准布尔类型定义 (bool, true, false) */

/* ============================ 功率桥臂与驱动使能引脚定义 ==================== */
#define BLDC_LOW_PORT               GPIOB           /*!< 三相下桥臂MOS栅极驱动所在的GPIO端口 */
#define BLDC_LOW_U_PIN              GPIO_PIN_13     /*!< PB13：U相下桥臂控制脚 (UL，高电平导通下管) */
#define BLDC_LOW_V_PIN              GPIO_PIN_14     /*!< PB14：V相下桥臂控制脚 (VL，高电平导通下管) */
#define BLDC_LOW_W_PIN              GPIO_PIN_15     /*!< PB15：W相下桥臂控制脚 (WL，高电平导通下管) */
#define BLDC_LOW_ALL_PINS           (BLDC_LOW_U_PIN | BLDC_LOW_V_PIN | BLDC_LOW_W_PIN) /*!< 三相下桥臂引脚位掩码组合 */
#define BLDC_BSRR_LOW_ALL_OFF       ((uint32_t)BLDC_LOW_ALL_PINS << 16U) /*!< 写入GPIOB->BSRR高16位，单指令原子清零全部下桥臂 */

#define BLDC_SD_PORT                GPIOF           /*!< 半桥栅极驱动芯片(IR2110)使能控制端口 */
#define BLDC_SD_PIN                 GPIO_PIN_10     /*!< PF10：IR2110 SD使能及驱动板硬件过流锁存复位脚（高电平使能） */

/* ============================ 换相保护、PWM触发与调速斜坡宏 ================= */
#define BLDC_DEADTIME_US            15U             /*!< 换相单侧桥臂切换硬件死区时间 [单位: us]，防止上下管直通炸管 */
#define BLDC_MAX_DUTY_LIMIT         100U            /*!< 系统允许的最大PWM占空比上限 [单位: %] */
#define BLDC_CLOSED_LOOP_SLEW_CCR   12U             /*!< 闭环调速每1ms最大CCR斜坡步进量（约0.28%/ms，防电流冲击失步） */
#define BLDC_VALLEY_ADC_TRIG_CCR    10UL            /*!< TIM1 CH4 波谷对称电流采样触发点CCR（近CNT=0波谷正中心） */

/* ============================ 电机方向与运行状态枚举 ======================== */
/**
 * @brief 电机旋转方向枚举定义（数值与无感模块 SlDir_e 保持一致，便于直接类型转换）
 */
typedef enum
{
    BLDC_DIR_CCW = 1U, /*!< 逆时针反转 (Counter-Clockwise) */
    BLDC_DIR_CW  = 2U  /*!< 顺时针正转 (Clockwise) */
} BldcDir_e;

/**
 * @brief 电机功率输出运行状态标志枚举
 */
typedef enum
{
    BLDC_STOP = 0U, /*!< 停机状态：所有上下桥臂全关断，栅极驱动芯片禁能 */
    BLDC_RUN  = 1U  /*!< 运行状态：处于预定位、开环强拖或闭环过零换相运行中 */
} BldcRunFlag_e;

/* ============================ 外部定时器句柄声明 ============================ */
extern TIM_HandleTypeDef htim1; /*!< 声明CubeMX生成的TIM1句柄（CH1~3输出上桥臂PWM，CH4波谷触发ADC） */
extern TIM_HandleTypeDef htim5; /*!< 声明CubeMX生成的TIM5句柄（1us自由计数 + CH1 20us最高优先级换相中断） */
extern TIM_HandleTypeDef htim6; /*!< 声明CubeMX生成的TIM6句柄（1ms闭环占空比斜坡与停转看门狗中断） */

/* ============================ 对外控制与状态查询接口 ======================== */
void      BLDC_CtrlInit(void);                                    /* 初始化解耦后的三定时器时基与功率驱动 */
void      BLDC_CtrlStart(BldcDir_e eDir, uint8_t u8TargetDutyPercent); /* 驱动复位、自举预充电并启动三段式无感运行 */
void      BLDC_CtrlStop(void);                                    /* 紧急停机，关断全部功率桥臂与IR2110驱动芯片 */
void      BLDC_CtrlSetDutyPercent(uint8_t u8TargetDutyPercent);   /* 按百分比(0~100%)设置闭环目标占空比 */
void      BLDC_CtrlSetCcrPercent(uint16_t u16TargetCcr);          /* 直接按CCR计数值(0~4200)设置闭环目标占空比 */
void      BLDC_CtrlSetDirection(BldcDir_e eDir);                  /* 安全切换旋转方向（运行中先滑行停稳再重启动） */
void      BLDC_CtrlOnTim5OcIsr(void);                             /* TIM5 CH1 20us输出比较中断回调入口（最高抢占优先级0） */
void      BLDC_CtrlOnTim6UpdateIsr(void);                         /* TIM6 1ms更新中断回调入口（闭环斜坡调速与看门狗） */
bool      BLDC_CtrlIsRunning(void);                               /* 查询电机当前是否处于运行状态 */
int32_t   BLDC_CtrlGetSpeedRpm(void);                             /* 获取当前平滑滤波后的电机机械转速 [RPM] */
SlState_e BLDC_CtrlGetSensorlessState(void);                      /* 获取当前无感状态机所处阶段 */
SlFault_e BLDC_CtrlGetFault(void);                                /* 获取无感控制最近一次记录的故障码 */

#ifdef __cplusplus
}
#endif

#endif /* MY_BLDC_CONTROL_H */

