/**
 * @file    My_Current_Loop.h
 * @brief   位置式电流内环 PI 控制器接口（反馈为导通相电流幅值 [mA]，输出为 TIM1 CCR）
 */
#ifndef MY_CURRENT_LOOP_H
#define MY_CURRENT_LOOP_H

#ifdef __cplusplus
extern "C" {
#endif

#include "PID.h"
#include "config.h"
#include <stdbool.h>
#include <stdint.h>

typedef struct
{
    float fKp; /*!< 比例系数 Kp [CCR/mA] */
    float fKi; /*!< 积分系数 Ki [CCR/(mA·s)] */
} CurrentLoop_PiParam_t;

typedef struct
{
    PID_Controller tPid;              /*!< 底层位置式 PI 控制器 */
    CurrentLoop_PiParam_t tParamSet1; /*!< 低速档 PI 参数组 */
    CurrentLoop_PiParam_t tParamSet2; /*!< 高速档 PI 参数组 */
    uint8_t u8ActiveParamSet;         /*!< 当前激活参数组编号 (1 或 2) */

    bool bEnabled;                    /*!< 电流闭环使能标志 */
    bool bOverCurrentFault;           /*!< 滤波过流保护锁存标志 */
    uint8_t u8OcDebounceCnt;          /*!< 过流连续确认计数器 */

    float fTargetCurrentMa;           /*!< 外部设定的目标电流 [mA] */
    float fRampedTargetMa;            /*!< 斜坡规划后的期望电流 [mA] */
    float fMaxTargetCurrentMa;        /*!< 允许设定的最大目标电流上限 [mA]（可动态调节负载转矩） */
    float fOverCurrentLimitMa;        /*!< 软件过流保护触发阈值 [mA] */
    float fRampStepMaPerTick;         /*!< 每拍最大电流斜坡步长 [mA/tick] */

    float fLpfAlpha;                  /*!< 反馈电流低通滤波系数 */
    float fFilteredCurrMa;            /*!< 滤波后的实测电流幅值 [mA] */
    uint16_t u16MaxOutputCcr;         /*!< 最大 PWM 比较值 CCR 上限 */
    uint16_t u16OutputCcr;            /*!< 当前输出 PWM 比较值 CCR */
} CurrentLoop_Ctx_t;

void CurrentLoop_Init(CurrentLoop_Ctx_t *ptCtx, float fDtSec, uint16_t u16MaxCcr, float fMaxTargetMa);
void CurrentLoop_SetEnable(CurrentLoop_Ctx_t *ptCtx, bool bEnable);
void CurrentLoop_PresetOutputCcr(CurrentLoop_Ctx_t *ptCtx, uint16_t u16Ccr, float fCurrentMa);
void CurrentLoop_SetTargetMa(CurrentLoop_Ctx_t *ptCtx, float fTargetMa);
void CurrentLoop_SetMaxTargetMa(CurrentLoop_Ctx_t *ptCtx, float fMaxTargetMa);
void CurrentLoop_SetTunings(CurrentLoop_Ctx_t *ptCtx, float fKp, float fKi);
void CurrentLoop_SetHighSpeedTunings(CurrentLoop_Ctx_t *ptCtx, float fKp, float fKi);
void CurrentLoop_SelectParamSet(CurrentLoop_Ctx_t *ptCtx, uint8_t u8SetIndex);
void CurrentLoop_ConfigFilterAndRamp(CurrentLoop_Ctx_t *ptCtx, float fRampStepMaTick, float fLpfAlpha);
void CurrentLoop_SetOverCurrentLimit(CurrentLoop_Ctx_t *ptCtx, float fFaultLimitMa);
void CurrentLoop_ClearFault(CurrentLoop_Ctx_t *ptCtx);
uint16_t CurrentLoop_Update(CurrentLoop_Ctx_t *ptCtx, float fFeedbackCurrentMa);

uint8_t CurrentLoop_GetActiveParamSet(const CurrentLoop_Ctx_t *ptCtx);
uint16_t CurrentLoop_GetOutputCcr(const CurrentLoop_Ctx_t *ptCtx);
float CurrentLoop_GetRampedTargetMa(const CurrentLoop_Ctx_t *ptCtx);
float CurrentLoop_GetFilteredCurrMa(const CurrentLoop_Ctx_t *ptCtx);
float CurrentLoop_GetErrorMa(const CurrentLoop_Ctx_t *ptCtx);
bool CurrentLoop_IsEnabled(const CurrentLoop_Ctx_t *ptCtx);
bool CurrentLoop_IsFault(const CurrentLoop_Ctx_t *ptCtx);

#ifdef __cplusplus
}
#endif

#endif /* MY_CURRENT_LOOP_H */


