/**
 ******************************************************************************
 * @file    my_bldc_control.h
 * @author  猴子爱编程
 * @version V8.7.0 (Explicit Cascaded Loop Dataflow Edition)
 * @date    2026-12-01
 * @brief   基于差量按需换相、15us硬件死区与TIM7双闭环(200us速度外环+50us电流内环)的BLDC驱动头文件
 * @note    编码格式：UTF-8（ARM Compiler 5 严格零警告版本）
 *          模块职责：功率桥臂驱动与双闭环辅助支撑层：
 *          1. TIM1 (20kHz 中心对齐)：CH1~3输出上桥臂PWM，CH4(Pulse=60)波谷触发ADC1对称电流采样；
 *          2. TIM5 (1MHz / CH1 20us, 优先级0)：调度无感过零状态机与六步差量换相；
 *          3. TIM6 (1kHz / 1ms, 优先级1)：停转看门狗与ADC2规则组母线电压/NTC温度解算；
 *          4. TIM7 (20kHz / 50us, 优先级3)：提供闭环准入无扰预装、双环上下文访问及CCR原子输出接口，
 *             由 main.c 的 HAL_TIM_PeriodElapsedCallback() 显式调度速度外环与电流内环级联运算。
 ******************************************************************************
 */

#ifndef MY_BLDC_CONTROL_H /* 防止头文件被多次重复包含 */
#define MY_BLDC_CONTROL_H

#ifdef __cplusplus        /* 兼容C++编译器按C语言符号规则链接 */
extern "C" {
#endif

#include "main.h"            /* 引入HAL库核心头文件及芯片寄存器定义 (stm32f4xx_hal.h) */
#include "My_Sensorless.h"   /* 引入无感控制动作指令、状态枚举及速度查询接口 */
#include "My_Current_Loop.h" /* 引入单向母线回路电流闭环控制模块接口与参数定义 */
#include "My_Speed_Loop.h"   /* 引入无感转速外环闭环控制模块接口与参数定义 */
#include <stdint.h>          /* 引入标准固定宽度整型定义 (uint8_t, uint16_t, int32_t等) */
#include <stdbool.h>         /* 引入标准布尔类型定义 (bool, true, false) */

/* ============================ 功率桥臂与驱动使能引脚定义 ==================== */
#define BLDC_LOW_PORT                   GPIOB           /*!< 三相下桥臂MOS栅极驱动所在的GPIO端口 (gpio.c已配置) */
#define BLDC_LOW_U_PIN                  GPIO_PIN_13     /*!< PB13：U相下桥臂控制脚 (UL，高电平导通下管) */
#define BLDC_LOW_V_PIN                  GPIO_PIN_14     /*!< PB14：V相下桥臂控制脚 (VL，高电平导通下管) */
#define BLDC_LOW_W_PIN                  GPIO_PIN_15     /*!< PB15：W相下桥臂控制脚 (WL，高电平导通下管) */
#define BLDC_LOW_ALL_PINS               (BLDC_LOW_U_PIN | BLDC_LOW_V_PIN | BLDC_LOW_W_PIN) /*!< 三相下桥臂引脚位掩码组合 */
#define BLDC_BSRR_LOW_ALL_OFF           ((uint32_t)BLDC_LOW_ALL_PINS << 16U) /*!< 写入GPIOB->BSRR高16位，单指令原子清零全部下桥臂 */

#define BLDC_SD_PORT                    GPIOF           /*!< 半桥栅极驱动芯片(IR2110)使能控制端口 (gpio.c已配置) */
#define BLDC_SD_PIN                     GPIO_PIN_10     /*!< PF10：IR2110 SD使能及驱动板硬件过流锁存复位脚（高电平使能） */

/* ============================ 换相保护与双闭环控制参数宏 ==================== */
#define BLDC_DEADTIME_US                15U             /*!< 换相单侧桥臂切换硬件死区时间 [单位: us]，防止上下管直通炸管 */
#define BLDC_CURR_LOOP_DT_SEC           0.00005f        /*!< 电流内环执行周期：50us (20kHz，与TIM7周期一致) */
#define BLDC_SPEED_LOOP_DT_SEC          0.00020f        /*!< 速度外环执行周期：200us (5kHz，TIM7 4分频执行) */
#define BLDC_CURR_MAX_TARGET_MA         3000.0f         /*!< 允许输出的最大目标母线回路电流上限 [单位: mA] */
#define BLDC_SPEED_MAX_TARGET_RPM       4500.0f         /*!< 允许设定的最大目标机械转速上限 [单位: RPM] */
#define BLDC_CURR_HIGH_SPD_ENTER_RPM    2000.0f         /*!< 电流内环切换至第2套高速PI参数的转速进入阈值 [RPM] */
#define BLDC_CURR_HIGH_SPD_EXIT_RPM     1800.0f         /*!< 电流内环回退至第1套标准PI参数的转速退出阈值（200RPM滞回） [RPM] */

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
    BLDC_STOP = 0U, /*!< 停机状态：所有上下桥臂全关断，栅极驱动芯片禁能，双环复位 */
    BLDC_RUN  = 1U  /*!< 运行状态：处于预定位、开环强拖或闭环双环控制运行中 */
} BldcRunFlag_e;

/* ============================ 外部定时器句柄声明 ============================ */
extern TIM_HandleTypeDef htim1; /*!< 引用CubeMX在tim.c中定义的TIM1句柄（CH1~3输出PWM，CH4波谷触发ADC） */
extern TIM_HandleTypeDef htim5; /*!< 引用CubeMX在tim.c中定义的TIM5句柄（1us自由计数 + CH1 20us比较中断） */
extern TIM_HandleTypeDef htim6; /*!< 引用CubeMX在tim.c中定义的TIM6句柄（1ms停转看门狗与ADC2规则组解算） */
extern TIM_HandleTypeDef htim7; /*!< 引用CubeMX在tim.c中定义的TIM7句柄（50us电流内环 + 200us速度外环） */

/* ============================ 对外电机转动与双闭环接口声明 ================== */
void               BLDC_CtrlInit(void);                                    /* 启动TIM1/TIM5/TIM6/TIM7并初始化速度/电流双环 */
void               BLDC_CtrlStart(BldcDir_e eDir, float fTargetSpeedRpm);  /* 驱动复位、自举预充电、设定目标转速并启动三段式运行 */
void               BLDC_CtrlStop(void);                                    /* 紧急停机，关断全部功率桥臂、禁能IR2110并复位双环 */
void               BLDC_CtrlSetTargetSpeedRpm(float fTargetSpeedRpm);      /* 在线设置闭环目标机械转速 [单位: RPM] */
void               BLDC_CtrlSetCcr(uint16_t u16TargetCcr);                 /* 临界区安全刷新生效PWM比较值CCR (0 ~ 4200) */
void               BLDC_CtrlSetDirection(BldcDir_e eDir);                  /* 安全切换旋转方向（运行中先滑行停稳再重启动） */
void               BLDC_CtrlClearFaults(void);                             /* 清除速度环超速与电流环过流软件故障锁存 */
void               BLDC_CtrlOnTim5OcIsr(void);                             /* TIM5 CH1 20us输出比较中断回调入口（执行六步换相） */
void               BLDC_CtrlOnTim6UpdateIsr(void);                         /* TIM6 1ms更新中断回调入口（停转看门狗与ADC2背景解算） */
bool               BLDC_CtrlPrepareClosedLoop(void);                       /* 校验闭环就绪状态并在首次切入闭环时完成双环无扰预装 */
void               BLDC_CtrlScheduleCurrentLoopGain(float fSpeedRpm);      /* 根据实时转速自适应无扰切换电流环高低速PI参数组 */
SpeedLoop_Ctx_t   *BLDC_CtrlGetSpeedLoopCtx(void);                         /* 获取速度外环控制器上下文指针 */
CurrentLoop_Ctx_t *BLDC_CtrlGetCurrentLoopCtx(void);                       /* 获取电流内环控制器上下文指针 */
bool               BLDC_CtrlIsRunning(void);                               /* 查询电机当前是否处于功率输出运行状态 */
bool               BLDC_CtrlIsOverCurrentFault(void);                      /* 查询电流环是否触发了软件过流保护锁存 */
bool               BLDC_CtrlIsOverSpeedFault(void);                        /* 查询速度环是否触发了软件超速保护锁存 */
float              BLDC_CtrlGetTargetSpeedRpm(void);                       /* 获取用户设定的目标机械转速 [单位: RPM, float] */
float              BLDC_CtrlGetRampedSpeedRpm(void);                       /* 获取经速度斜坡平滑后的当前期望转速 [单位: RPM, float] */
float              BLDC_CtrlGetTargetCurrentMa(void);                      /* 获取速度外环输出的期望母线电流 [单位: mA, float] */
float              BLDC_CtrlGetActiveDutyPercent(void);                    /* 获取当前硬件实际生效的PWM占空比百分比 [%, float] */
uint8_t            BLDC_CtrlGetActiveStep(void);                           /* 获取当前正在导通的换相步序 (1 ~ 6，0表示全关断) */

#ifdef __cplusplus
}
#endif

#endif /* MY_BLDC_CONTROL_H */


