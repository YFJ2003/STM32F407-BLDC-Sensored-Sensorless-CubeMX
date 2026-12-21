/**
 * @file    My_Speed_Loop.h
 * @brief   增量式速度外环控制器接口（比例先行 I-P 结构，输出目标电流 [mA]）
 */
#ifndef MY_SPEED_LOOP_H
#define MY_SPEED_LOOP_H

#ifdef __cplusplus
extern "C" {
#endif

#include "PID.h"
#include "config.h"
#include <stdbool.h>
#include <stdint.h>

typedef struct
{
    float fKp;                /*!< 比例系数 Kp [mA/RPM] */
    float fKi;                /*!< 积分系数 Ki [mA/(RPM·s)] */
    float fKd;                /*!< 微分系数 Kd */
    uint8_t u8POnMeasurement; /*!< 1: 比例作用于反馈 (I-P，防目标阶跃超调); 0: 标准 PI */
    float fRampStepRpmTick;   /*!< 转速斜坡步长 [RPM/tick] */
    float fLpfAlpha;          /*!< 实测转速一阶低通滤波系数 */
} SpeedLoop_PidParam_t;

typedef struct
{
    PID_Controller tPid;                /*!< 底层增量式控制器实例 */
    SpeedLoop_PidParam_t tParamLowSpd;  /*!< 低速段增益组 */
    SpeedLoop_PidParam_t tParamHighSpd; /*!< 高速段增益组 */
    float fGainSwitchRpm;               /*!< 高/低速增益切换转速阈值 [RPM] */
    uint8_t u8ActiveParamSet;           /*!< 当前激活增益组 (1 或 2) */

    bool bEnabled;                      /*!< 速度闭环使能标志 */
    bool bOverSpeedFault;               /*!< 超速保护锁存标志 */
    uint8_t u8OsDebounceCnt;            /*!< 超速确认计数器 */

    float fTargetSpeedRpm;              /*!< 外部设定目标转速 [RPM] */
    float fRampedTargetRpm;             /*!< 斜坡规划后的当前期望转速 [RPM] */
    float fMaxTargetSpeedRpm;           /*!< 允许设定的最高目标转速 [RPM] */
    float fOverSpeedLimitRpm;           /*!< 飞车超速保護阈值 [RPM] */
    float fRampStepRpmPerTick;          /*!< 当前生效的斜坡步长 [RPM/tick] */

    float fLpfAlpha;                    /*!< 当前生效的测速滤波系数 */
    float fFilteredSpeedRpm;            /*!< 滤波后的实测机械转速 [RPM] */
    float fMaxOutputCurrentMa;          /*!< 速度环输出最大目标电流限幅 [mA]（可动态调节） */
    float fOutputCurrentMa;             /*!< 当前输出给电流内环的目标电流 [mA] */
} SpeedLoop_Ctx_t;

void SpeedLoop_Init(SpeedLoop_Ctx_t *ptCtx, float fDtSec, float fMaxTargetRpm, float fMaxOutCurrentMa);
void SpeedLoop_SetEnable(SpeedLoop_Ctx_t *ptCtx, bool bEnable);
void SpeedLoop_SetTargetRpm(SpeedLoop_Ctx_t *ptCtx, float fTargetRpm);
void SpeedLoop_SetMaxOutputCurrentMa(SpeedLoop_Ctx_t *ptCtx, float fMaxOutCurrentMa);
void SpeedLoop_SetTunings(SpeedLoop_Ctx_t *ptCtx, float fKp, float fKi, float fKd);
void SpeedLoop_SetHighSpeedTunings(SpeedLoop_Ctx_t *ptCtx, float fKp, float fKi, float fKd, float fSwitchRpm);
void SpeedLoop_ConfigFilterAndRamp(SpeedLoop_Ctx_t *ptCtx, float fRampStepRpmTick, float fLpfAlpha);
void SpeedLoop_SetIntegralSeparation(SpeedLoop_Ctx_t *ptCtx, float fSepThreshold);
void SpeedLoop_SetFeedforward(SpeedLoop_Ctx_t *ptCtx, float fKff);
void SpeedLoop_SetOverSpeedLimit(SpeedLoop_Ctx_t *ptCtx, float fFaultLimitRpm);
void SpeedLoop_ClearFault(SpeedLoop_Ctx_t *ptCtx);
float SpeedLoop_Update(SpeedLoop_Ctx_t *ptCtx, float fFeedbackSpeedRpm);

float SpeedLoop_GetTargetRpm(const SpeedLoop_Ctx_t *ptCtx);
uint8_t SpeedLoop_GetActiveParamSet(const SpeedLoop_Ctx_t *ptCtx);
float SpeedLoop_GetOutputCurrentMa(const SpeedLoop_Ctx_t *ptCtx);
float SpeedLoop_GetRampedTargetRpm(const SpeedLoop_Ctx_t *ptCtx);
float SpeedLoop_GetFilteredSpeedRpm(const SpeedLoop_Ctx_t *ptCtx);
float SpeedLoop_GetErrorRpm(const SpeedLoop_Ctx_t *ptCtx);
bool SpeedLoop_IsEnabled(const SpeedLoop_Ctx_t *ptCtx);
bool SpeedLoop_IsFault(const SpeedLoop_Ctx_t *ptCtx);

#ifdef __cplusplus
}
#endif

#endif /* MY_SPEED_LOOP_H */


