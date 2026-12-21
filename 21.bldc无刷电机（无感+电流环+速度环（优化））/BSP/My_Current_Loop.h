/**
 ******************************************************************************
 * @file    My_Current_Loop.h
 * @author  猴子爱编程
 * @version V1.5.2 (Smooth Handoff Current Edition)
 * @date    2026-12-01
 * @brief   BLDC电机单向母线回路电流闭环控制模块头文件（集中管理所有电流限幅、钳位与保护参数）
 * @note    编码格式：UTF-8（ARM Compiler 5 严格零警告版本）
 *          模块职责：定义 50us(20kHz) 电流内环的量程上限、开环切闭环偏置钳位区间、
 *          软件过流保护阈值、高低速双套 PI 增益调度参数以及控制上下文结构体。
 ******************************************************************************
 */

#ifndef MY_CURRENT_LOOP_H
#define MY_CURRENT_LOOP_H

#ifdef __cplusplus
extern "C" {
#endif

#include "PID.h"
#include <stdint.h>
#include <stdbool.h>

/* ============================ 电流量程、保护与调度阈值宏 ==================== */
#define CURR_LOOP_DEFAULT_MAX_CCR       4200U    /*!< 默认最大输出 PWM CCR 上限（对应 TIM1->ARR + 1） */
#define CURR_LOOP_DEFAULT_MAX_TARGET_MA 3000.0f  /*!< 允许输出的最大目标母线回路电流上限 [单位: mA] */
#define CURR_LOOP_HANDOFF_MIN_MA        650.0f   /*!< 开环切闭环瞬间预装进速度外环的最小维持电流 [mA]，防止切闭环失矩掉速 */
#define CURR_LOOP_HANDOFF_MAX_MA        950.0f   /*!< 开环切闭环瞬间预装进速度外环的最大初始偏置电流 [mA]，防止启动过冲 */
#define CURR_LOOP_DEFAULT_OC_FAULT_MA   8500.0f  /*!< 软件过流保护触发阈值 [单位: mA] */
#define CURR_LOOP_OC_DEBOUNCE_TICKS     20U      /*!< 软件过流连续确认拍数 (20 * 50us = 1ms) */

#define CURR_LOOP_HIGH_SPD_ENTER_RPM    2000.0f  /*!< 电流内环切换至第2套高速PI参数的转速进入阈值 [RPM] */
#define CURR_LOOP_HIGH_SPD_EXIT_RPM     1800.0f  /*!< 电流内环回退至第1套标准PI参数的转速退出阈值（200RPM滞回） [RPM] */

/* ============================ 电流环双套 PI 参数配置宏 ==================== */
/* 第 1 套 PI 参数：标准/低速段 (目标转速 < 2000 RPM 或电流单环模式) */
#define CURR_LOOP_DEFAULT_KP            0.035f   /*!< 第1套比例系数 Kp (CCR/mA) */
#define CURR_LOOP_DEFAULT_KI            28.0f    /*!< 第1套积分系数 Ki (CCR/(mA·s)) */
#define CURR_LOOP_DEFAULT_KD            0.0f     /*!< 微分系数 Kd (电流环固定为 0.0f，避免放大采样噪声) */

/* 第 2 套 PI 参数：高速段 (目标转速 >= 2000 RPM，高带宽支撑高速反电势与负载突加补流) */
#define CURR_LOOP_HIGH_SPD_KP           0.055f   /*!< 第2套比例系数 Kp (适度提升高速比例带宽且不引起PWM抖动) */
#define CURR_LOOP_HIGH_SPD_KI           35.0f    /*!< 第2套积分系数 Ki (高于低速段，快速克服反电势与突加负载补流) */

#define CURR_LOOP_DEFAULT_RAMP_MA_TICK  20.0f    /*!< 电流给定斜坡步进：20 mA/拍（20kHz下等效 400 A/s，不限制外环抗扰带宽） */
#define CURR_LOOP_DEFAULT_LPF_ALPHA     1.0f     /*!< 默认反馈电流低通滤波系数 (1.0 表示直通，由波谷对称采样保证信噪比) */

/* ============================ 电流环 PI 参数组结构体 ====================== */
typedef struct
{
    float fKp; /*!< 比例系数 Kp */
    float fKi; /*!< 积分系数 Ki */
} CurrentLoop_PiParam_t;

/* ============================ 电流环运行上下文结构体 ====================== */
typedef struct
{
    PID_Controller        tPid;                /*!< 底层位置式 PI 控制器实例 */

    CurrentLoop_PiParam_t tParamSet1;          /*!< 第1套标准/低速 PI 参数组 */
    CurrentLoop_PiParam_t tParamSet2;          /*!< 第2套高速高带宽 PI 参数组 */
    uint8_t               u8ActiveParamSet;    /*!< 当前激活的参数组编号：1 或 2 */

    bool                  bEnabled;            /*!< 电流闭环使能标志 */
    bool                  bOverCurrentFault;   /*!< 软件过流保护锁存标志 */
    uint8_t               u8OcDebounceCnt;     /*!< 软件过流连续确认计数器 */

    float                 fTargetCurrentMa;    /*!< 外部设定的目标母线电流 [mA] */
    float                 fRampedTargetMa;     /*!< 经斜坡规划后的当前期望电流 [mA] */
    float                 fMaxTargetCurrentMa; /*!< 允许设定的最大目标电流上限 [mA] */
    float                 fOverCurrentLimitMa; /*!< 软件过流保护触发阈值 [mA] */
    float                 fRampStepMaPerTick;  /*!< 每拍(50us)允许变化的最大电流斜坡步长 [mA/tick] */

    float                 fLpfAlpha;           /*!< 反馈电流一阶 IIR 低通滤波系数 (0.05 ~ 1.0) */
    float                 fFilteredCurrMa;     /*!< 滤波后的实测母线回路电流 [mA] */
    uint16_t              u16MaxOutputCcr;     /*!< 允许输出的最大 PWM 比较值 CCR 上限 */
    uint16_t              u16OutputCcr;        /*!< 当前计算输出的 PWM 比较值 CCR */
} CurrentLoop_Ctx_t;

/* ============================ 对外控制接口声明 ============================ */
void     CurrentLoop_Init(CurrentLoop_Ctx_t *ptCtx, float fDtSec, uint16_t u16MaxCcr, float fMaxTargetMa);
void     CurrentLoop_SetEnable(CurrentLoop_Ctx_t *ptCtx, bool bEnable);
void     CurrentLoop_SetTargetMa(CurrentLoop_Ctx_t *ptCtx, float fTargetMa);
void     CurrentLoop_SetTunings(CurrentLoop_Ctx_t *ptCtx, float fKp, float fKi);
void     CurrentLoop_SetHighSpeedTunings(CurrentLoop_Ctx_t *ptCtx, float fKp, float fKi);
void     CurrentLoop_SelectParamSet(CurrentLoop_Ctx_t *ptCtx, uint8_t u8SetIndex);
void     CurrentLoop_ConfigFilterAndRamp(CurrentLoop_Ctx_t *ptCtx, float fRampStepMaTick, float fLpfAlpha);
void     CurrentLoop_SetOverCurrentLimit(CurrentLoop_Ctx_t *ptCtx, float fFaultLimitMa);
void     CurrentLoop_ClearFault(CurrentLoop_Ctx_t *ptCtx);
uint16_t CurrentLoop_Update(CurrentLoop_Ctx_t *ptCtx, float fFeedbackCurrentMa);

/* ============================ 只读状态查询接口声明 ======================== */
uint8_t  CurrentLoop_GetActiveParamSet(const CurrentLoop_Ctx_t *ptCtx);
uint16_t CurrentLoop_GetOutputCcr(const CurrentLoop_Ctx_t *ptCtx);
float    CurrentLoop_GetRampedTargetMa(const CurrentLoop_Ctx_t *ptCtx);
float    CurrentLoop_GetFilteredCurrMa(const CurrentLoop_Ctx_t *ptCtx);
float    CurrentLoop_GetErrorMa(const CurrentLoop_Ctx_t *ptCtx);
bool     CurrentLoop_IsEnabled(const CurrentLoop_Ctx_t *ptCtx);
bool     CurrentLoop_IsFault(const CurrentLoop_Ctx_t *ptCtx);

#ifdef __cplusplus
}
#endif

#endif /* MY_CURRENT_LOOP_H */


