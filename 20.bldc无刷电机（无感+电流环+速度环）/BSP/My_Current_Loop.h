/**
 ******************************************************************************
 * @file    My_Current_Loop.h
 * @author  猴子爱编程
 * @version V1.5.0
 * @date    2026-11-28
 * @brief   BLDC电机单向母线回路电流闭环控制模块头文件（高速段高带宽抗扰响应）
 * @note    编码格式：UTF-8（ARM Compiler 5 严格零警告版本）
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

/* ============================ 默认参数配置宏 ============================== */
/* 第 1 套 PI 参数：标准/低速段 (目标转速 < 2000 RPM 或电流单环模式) */
#define CURR_LOOP_DEFAULT_KP            0.035f   /*!< 第1套比例系数 Kp (CCR/mA) */
#define CURR_LOOP_DEFAULT_KI            28.0f    /*!< 第1套积分系数 Ki (CCR/(mA·s)) */
#define CURR_LOOP_DEFAULT_KD            0.0f     /*!< 微分系数 Kd (固定为 0.0f) */

/* 第 2 套 PI 参数：高速段 (目标转速 >= 2000 RPM，高带宽支撑高速反电势与负载突加补流) */
#define CURR_LOOP_HIGH_SPD_KP           0.055f   /*!< 第2套比例系数 Kp (适度提升高速比例带宽且不引起PWM抖动) */
#define CURR_LOOP_HIGH_SPD_KI           35.0f    /*!< 第2套积分系数 Ki (高于低速段，快速克服反电势与突加负载补流) */

#define CURR_LOOP_DEFAULT_MAX_CCR       4200U    /*!< 默认最大输出 PWM CCR 上限 */
#define CURR_LOOP_DEFAULT_MAX_TARGET_MA 5000.0f  /*!< 默认最大目标电流限幅 (mA) */
#define CURR_LOOP_DEFAULT_OC_FAULT_MA   8500.0f  /*!< 默认软件过流保护阈值 (mA) */
#define CURR_LOOP_OC_DEBOUNCE_TICKS     20U      /*!< 软件过流连续确认拍数 */

#define CURR_LOOP_DEFAULT_RAMP_MA_TICK  20.0f    /*!< 放宽电流斜坡，避免双闭环级联时限制速度环抗扰响应 */
#define CURR_LOOP_DEFAULT_LPF_ALPHA     1.0f     /*!< 默认反馈电流低通滤波系数 (1.0 表示直通) */

/* ============================ 电流环 PI 参数组结构体 ====================== */
typedef struct
{
    float fKp;
    float fKi;
} CurrentLoop_PiParam_t;

/* ============================ 电流环运行上下文结构体 ====================== */
typedef struct
{
    PID_Controller        tPid;

    CurrentLoop_PiParam_t tParamSet1;
    CurrentLoop_PiParam_t tParamSet2;
    uint8_t               u8ActiveParamSet;

    bool                  bEnabled;
    bool                  bOverCurrentFault;
    uint8_t               u8OcDebounceCnt;

    float                 fTargetCurrentMa;
    float                 fRampedTargetMa;
    float                 fMaxTargetCurrentMa;
    float                 fOverCurrentLimitMa;
    float                 fRampStepMaPerTick;

    float                 fLpfAlpha;
    float                 fFilteredCurrMa;
    uint16_t              u16MaxOutputCcr;
    uint16_t              u16OutputCcr;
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

