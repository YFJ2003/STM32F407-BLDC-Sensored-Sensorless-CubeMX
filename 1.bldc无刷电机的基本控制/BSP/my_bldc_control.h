/**
 ******************************************************************************
 * @file    my_bldc_control.h
 * @author  猴子爱编程
 * @version V5.6.0 (Immediate Duty/CCR Update & Decoupled TIM6 Edition)
 * @date    2026-11-14
 * @brief   基于差量按需换相、15us死区与即时占空比/CCR更新的BLDC六步换相驱动头文件
 * @note    编码格式：UTF-8（需配合CubeMX中TIM1 CH1~3 Output compare preload = Disable）
 ******************************************************************************
 */

#ifndef MY_BLDC_CONTROL_H /* 头文件防重复包含条件编译宏开始 */
#define MY_BLDC_CONTROL_H /* 定义头文件唯一标识宏 */

#ifdef __cplusplus /* 判断当前是否为C++编译环境 */
extern "C" {       /* 强制按C语言符号规则链接，防止函数名修饰导致链接失败 */
#endif

#include "main.h"        /* 引入STM32 HAL库及全局外设定义 */
#include "my_get_hall.h" /* 引入霍尔扇区读取、边沿检测与测速看门狗接口 */
#include "get_adc.h"     /* 引入ADC初始化与1ms周期采样任务接口 */
#include <stdint.h>      /* 引入标准定宽整型定义 (uint8_t, uint16_t, uint32_t 等) */
#include <stdbool.h>     /* 引入标准布尔类型定义 (bool, true, false) */

/* ============================ 下桥臂与驱动使能引脚宏 ====================== */
#define BLDC_LOW_PORT               GPIOB           /*!< 三相功率下桥臂MOS管栅极驱动所在的GPIO端口：GPIOB */
#define BLDC_LOW_U_PIN              GPIO_PIN_13     /*!< PB13引脚：U相下桥臂高电平导通控制脚 (UL) */
#define BLDC_LOW_V_PIN              GPIO_PIN_14     /*!< PB14引脚：V相下桥臂控制脚 (VL) */
#define BLDC_LOW_W_PIN              GPIO_PIN_15     /*!< PB15引脚：W相下桥臂控制脚 (WL) */
#define BLDC_LOW_ALL_PINS           (BLDC_LOW_U_PIN | BLDC_LOW_V_PIN | BLDC_LOW_W_PIN) /*!< 三路下桥臂引脚位掩码按位或组合 */
#define BLDC_BSRR_LOW_ALL_OFF       ((uint32_t)BLDC_LOW_ALL_PINS << 16U) /*!< 置位BSRR寄存器高16位(BR13~15)，单指令原子拉低三路下桥臂 */

#define BLDC_SD_PORT                GPIOF           /*!< 半桥栅极驱动芯片使能端口：GPIOF */
#define BLDC_SD_PIN                 GPIO_PIN_10     /*!< PF10引脚：IR2110芯片SD使能及硬件过流保护锁存复位引脚 */

/* ============================ 换相保护与PWM限幅参数宏 ===================== */
#define BLDC_DEADTIME_US            15U             /*!< 换相单侧桥臂切换硬件死区时间：15us (防止光耦与MOS管关断延迟引起直通) */
#define BLDC_MAX_DUTY_LIMIT         100U            /*!< 最大允许PWM占空比上限：100% (IR2110高侧自举驱动建议实际运行不超过95%) */

/* ============================ 旋转方向与运行状态枚举 ====================== */
typedef enum
{
    BLDC_DIR_CCW = 1U, /*!< 逆时针反转方向枚举值 (Counter-Clockwise) */
    BLDC_DIR_CW  = 2U  /*!< 顺时针正转方向枚举值 (Clockwise) */
} BldcDir_e;

typedef enum
{
    BLDC_STOP = 0U, /*!< 电机安全停机状态枚举值 */
    BLDC_RUN  = 1U  /*!< 电机正常运行状态枚举值 */
} BldcRunFlag_e;

/* ============================ 外部定时器句柄声明 ========================== */
extern TIM_HandleTypeDef htim1; /* 声明外部由CubeMX生成的TIM1高级定时器句柄（输出CH1~CH3上桥臂PWM） */
extern TIM_HandleTypeDef htim6; /* 声明外部由CubeMX生成的TIM6基本定时器句柄（提供1ms保护与后台采样时基） */

/* ============================ 对外精简接口声明 ============================ */
void BLDC_CtrlInit(void);                                         /* 初始化BLDC控制状态、霍尔驱动并启动TIM1/TIM6 */
void BLDC_CtrlStart(BldcDir_e eDir, uint8_t u8TargetDutyPercent); /* 复位驱动锁存、执行2ms自举预充电并按设定占空比启动电机 */
void BLDC_CtrlStop(void);                                         /* 紧急停机，关断全部6个功率MOS管并拉低PF10禁用驱动芯片 */
void BLDC_CtrlSetDutyPercent(uint8_t u8TargetDutyPercent);        /* 按百分比(0~100%)立即换算并刷新当前导通相PWM输出 */
void BLDC_CtrlSetCcrPercent(uint16_t u16TargetCcr);               /* 直接设置TIM1比较值CCR(0~4200)并立即刷新当前导通相PWM输出 */
void BLDC_CtrlSetDirection(BldcDir_e eDir);                       /* 安全切换电机正反转方向（先全关断死区再按新方向换相） */
void BLDC_CtrlOnHallEdgeIsr(void);                                /* TIM5输入捕获中断处理：响应霍尔跳变并执行差量安全换相（主换相） */
void BLDC_CtrlOnTim6UpdateIsr(void);                              /* TIM6 1ms中断处理：仅执行兜底防堵转换相、停转看门狗与ADC2常规采样 */

#ifdef __cplusplus
}
#endif

#endif /* MY_BLDC_CONTROL_H */

