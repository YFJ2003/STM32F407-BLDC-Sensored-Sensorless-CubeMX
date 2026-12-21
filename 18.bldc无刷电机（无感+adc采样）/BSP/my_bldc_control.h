/**
 ******************************************************************************
 * @file    my_bldc_control.h
 * @author  猴子爱编程
 * @version V7.3.0 (Pure Motor Rotation Control Edition)
 * @date    2026-12-01
 * @brief   基于差量按需换相、15us硬件死区与双定时器调度的BLDC电机转动控制头文件
 * @note    编码格式：UTF-8（ARM Compiler 5 严格零警告版本）
 *          模块职责：纯电机转动与功率桥臂驱动层，仅负责电机启停、方向切换、PWM占空比/CCR
 *          斜坡调节及六步差量换相执行（所有无感状态、故障与转速查询接口均已剥离至 My_Sensorless.h）。
 *          CubeMX已完成的硬件前置配置（本模块不再重复初始化）：
 *          1. GPIO (gpio.c -> MX_GPIO_Init)：下桥臂 PB13~PB15 与驱动使能 PF10 已配为
 *             推挽下拉输出且默认低电平。
 *          2. TIM1 (tim.c -> MX_TIM1_Init)：20kHz中心对齐(PSC=0, ARR=4199)，CH1~3关闭
 *             OC Preload；CH4设为 PWM Generation No Output (Pulse=10) 且 TRGO=OC4REF
 *             用于波谷硬件触发ADC采样；TIM1更新中断已在NVIC中禁用。
 *          3. TIM5 (tim.c -> MX_TIM5_Init & HAL_TIM_Base_MspInit)：1MHz/1us自由计数，
 *             CH1设为 Output Compare No Output (Timing, Pulse=20)，NVIC抢占优先级已设为0。
 *          4. TIM6 (tim.c -> MX_TIM6_Init & HAL_TIM_Base_MspInit)：1kHz/1ms(PSC=83, ARR=999)，
 *             NVIC抢占优先级已设为1。
 ******************************************************************************
 */

#ifndef MY_BLDC_CONTROL_H /* 防止头文件被多次重复包含 */
#define MY_BLDC_CONTROL_H

#ifdef __cplusplus        /* 兼容C++编译器按C语言符号规则链接 */
extern "C" {
#endif

#include "main.h"          /* 引入HAL库核心头文件及芯片寄存器定义 (stm32f4xx_hal.h) */
#include "My_Sensorless.h" /* 引入无感控制动作指令与状态枚举 */
#include <stdint.h>        /* 引入标准固定宽度整型定义 (uint8_t, uint16_t, int32_t等) */
#include <stdbool.h>       /* 引入标准布尔类型定义 (bool, true, false) */

/* ============================ 功率桥臂与驱动使能引脚定义 ==================== */
#define BLDC_LOW_PORT               GPIOB           /*!< 三相下桥臂MOS栅极驱动所在的GPIO端口 (gpio.c已配置) */
#define BLDC_LOW_U_PIN              GPIO_PIN_13     /*!< PB13：U相下桥臂控制脚 (UL，高电平导通下管) */
#define BLDC_LOW_V_PIN              GPIO_PIN_14     /*!< PB14：V相下桥臂控制脚 (VL，高电平导通下管) */
#define BLDC_LOW_W_PIN              GPIO_PIN_15     /*!< PB15：W相下桥臂控制脚 (WL，高电平导通下管) */
#define BLDC_LOW_ALL_PINS           (BLDC_LOW_U_PIN | BLDC_LOW_V_PIN | BLDC_LOW_W_PIN) /*!< 三相下桥臂引脚位掩码组合 */
#define BLDC_BSRR_LOW_ALL_OFF       ((uint32_t)BLDC_LOW_ALL_PINS << 16U) /*!< 写入GPIOB->BSRR高16位，单指令原子清零全部下桥臂 */

#define BLDC_SD_PORT                GPIOF           /*!< 半桥栅极驱动芯片(IR2110)使能控制端口 (gpio.c已配置) */
#define BLDC_SD_PIN                 GPIO_PIN_10     /*!< PF10：IR2110 SD使能及驱动板硬件过流锁存复位脚（高电平使能） */

/* ============================ 换相保护与调速斜坡参数宏 ====================== */
#define BLDC_DEADTIME_US            15U             /*!< 换相单侧桥臂切换硬件死区时间 [单位: us]，防止上下管直通炸管 */
#define BLDC_MAX_DUTY_LIMIT         100U            /*!< 系统允许的最大PWM占空比上限 [单位: %] */
#define BLDC_CLOSED_LOOP_SLEW_CCR   12U             /*!< 闭环调速每1ms最大CCR斜坡步进量（约0.28%/ms，防电流冲击失步） */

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
extern TIM_HandleTypeDef htim1; /*!< 引用CubeMX在tim.c中定义的TIM1句柄（CH1~3输出PWM，CH4波谷触发ADC） */
extern TIM_HandleTypeDef htim5; /*!< 引用CubeMX在tim.c中定义的TIM5句柄（1us自由计数 + CH1 20us比较中断） */
extern TIM_HandleTypeDef htim6; /*!< 引用CubeMX在tim.c中定义的TIM6句柄（1ms闭环斜坡与停转看门狗中断） */

/* ============================ 对外电机转动控制接口声明 ====================== */
void    BLDC_CtrlInit(void);                                    /* 启动CubeMX配置好的TIM1/TIM5/TIM6定时器外设 */
void    BLDC_CtrlStart(BldcDir_e eDir, uint8_t u8TargetDutyPercent); /* 驱动复位、自举预充电并启动三段式无感运行 */
void    BLDC_CtrlStop(void);                                    /* 紧急停机，关断全部功率桥臂与IR2110驱动芯片 */
void    BLDC_CtrlSetDutyPercent(uint8_t u8TargetDutyPercent);   /* 按百分比(0~100%)设置闭环目标占空比 */
void    BLDC_CtrlSetCcrPercent(uint16_t u16TargetCcr);          /* 直接按CCR计数值(0~4200)设置闭环目标占空比 */
void    BLDC_CtrlSetDirection(BldcDir_e eDir);                  /* 安全切换旋转方向（运行中先滑行停稳再重启动） */
void    BLDC_CtrlOnTim5OcIsr(void);                             /* TIM5 CH1 20us输出比较中断回调入口（执行换相） */
void    BLDC_CtrlOnTim6UpdateIsr(void);                         /* TIM6 1ms更新中断回调入口（闭环斜坡调速与看门狗） */
bool    BLDC_CtrlIsRunning(void);                               /* 查询电机当前是否处于功率输出运行状态 */
float   BLDC_CtrlGetActiveDutyPercent(void);                    /* 获取当前硬件实际生效的PWM占空比百分比 [%, float] */
uint8_t BLDC_CtrlGetActiveStep(void);                           /* 获取当前正在导通的换相步序 (1 ~ 6，0表示全关断) */

#ifdef __cplusplus
}
#endif

#endif /* MY_BLDC_CONTROL_H */


