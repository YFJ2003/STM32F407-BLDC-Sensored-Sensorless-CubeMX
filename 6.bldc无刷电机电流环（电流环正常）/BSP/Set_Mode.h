// /**
//  ******************************************************************************
//  * @file    Set_Mode.h
//  * @author  猴子爱编程
//  * @version V1.1.0 (Dual-Mode Edition)
//  * @date    2026-11-17
//  * @brief   BLDC双模式(开环CCR/电流单闭环)切换与按键调参管理头文件
//  ******************************************************************************
//  * @attention
//  *
//  * 【模块功能说明】
//  * 1. 系统控制模式与板载LED状态映射：
//  *    - 模式1 (CTRL_MODE_OPEN_LOOP)    : 开环CCR调速（LED0灭，LED1亮）
//  *    - 模式2 (CTRL_MODE_CURRENT_LOOP) : 电流单闭环（LED0亮，LED1灭）
//  * 2. 板载独立按键交互逻辑：
//  *    - KEY0 : 安全切断电流环与功率级 -> 停机延时300ms -> 循环切换模式1/模式2
//  *    - KEY1 : 当前模式给定值正向递增（>0 顺时针正转 CW）
//  *    - KEY2 : 当前模式给定值负向递减（<0 逆时针反转 CCW）
//  *
//  ******************************************************************************
//  */

// #ifndef SET_MODE_H
// #define SET_MODE_H

// #ifdef __cplusplus
// extern "C" {
// #endif

// #include "main.h"
// #include <stdint.h>
// #include <stdbool.h>
// #include "bsp_key_led.h"
// #include "my_bldc_control.h"
// #include "My_Current_Loop.h"

// /* ============================ 系统运行控制模式枚举 ======================== */

// /**
//  * @brief BLDC系统运行控制模式枚举
//  */
// typedef enum
// {
//     CTRL_MODE_OPEN_LOOP    = 0U, /*!< 模式1-开环模式：按键直接调节有符号PWM比较值 CCR（LED0灭，LED1亮） */
//     CTRL_MODE_CURRENT_LOOP = 1U, /*!< 模式2-电流环模式：按键调节有符号目标电流 mA，TIM7闭环输出CCR（LED0亮，LED1灭） */
//     CTRL_MODE_MAX                /*!< 模式总数边界值 */
// } CtrlMode_e;

// /* ============================ 双模式核心参数配置宏 ======================== */

// /* 开环模式参数宏 */
// #define OPEN_LOOP_MAX_CCR           4200L    /*!< 开环模式最大PWM比较值幅值（对应100%占空比） */
// #define OPEN_LOOP_CCR_STEP          210L     /*!< 开环模式 KEY1/KEY2 每次增减的CCR步进值（5%占空比） */

// /* 电流闭环模式参数宏（控制周期与 TIM7 中断周期严格一致，用于 PID 物理时间积分换算） */
// #define CURR_LOOP_PERIOD_SEC        0.00005f /*!< 电流内环物理控制周期：50us (0.00005s，与TIM7中断周期严格一致) */
// #define CURR_LOOP_MAX_TARGET_MA     1500.0f  /*!< 电流环允许设定的最大目标电流幅值：1500mA (1.5A) */
// #define CURR_LOOP_KEY_STEP_MA       100.0f   /*!< 电流环模式 KEY1/KEY2 每次增减的目标电流步进值：100mA */
// #define CURR_LOOP_RAMP_50US_MA      0.5f     /*!< 50us周期下的目标电流斜坡步长：0.5mA/拍（等效 10A/s 平滑爬升） */

// /* 模式切换停机安全缓冲时间 */
// #define MODE_SWITCH_STOP_DELAY_MS   300U     /*!< 切模前切断功率桥臂后的停机等待延时：300ms */

// /* ============================ 工业规范化对外接口声明 ====================== */

// void       SetMode_Init(CurrentLoop_Ctx_t *ptCurrLoop);
// void       SetMode_SwitchTo(CtrlMode_e eNewMode, bool bWaitMotorStop);
// void       SetMode_SwitchNext(void);
// void       SetMode_TaskProcess(void);

// CtrlMode_e SetMode_GetCurrentMode(void);
// BldcDir_e  SetMode_GetMotorDir(void);
// void       SetMode_GetVofaTargets(int32_t *pi32TargetRpm, float *pfTargetCurrMa);

// #ifdef __cplusplus
// }
// #endif

// #endif /* SET_MODE_H */

