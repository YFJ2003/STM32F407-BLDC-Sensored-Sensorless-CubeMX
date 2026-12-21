/**
 * @file    My_Speed_Loop.c
 * @brief   增量式速度外环控制器实现（I-P 抗超调结构 + 高低速增益调度 + 动态负载限幅）
 */
#include "My_Speed_Loop.h"
#include <stddef.h>
#include <string.h>

static inline float ClampF(float val, float minVal, float maxVal)
{
    return (val > maxVal) ? maxVal : ((val < minVal) ? minVal : val);
}

/** @brief 按斜坡规划转速自动切换低速/高速增益组 */
static void UpdateGainSchedule(SpeedLoop_Ctx_t *ptCtx)
{
    uint8_t targetSet = (ptCtx->fRampedTargetRpm >= ptCtx->fGainSwitchRpm) ? 2U : 1U;
    if (ptCtx->u8ActiveParamSet != targetSet)
    {
        ptCtx->u8ActiveParamSet = targetSet;
        const SpeedLoop_PidParam_t *p = (targetSet == 2U) ? &ptCtx->tParamHighSpd : &ptCtx->tParamLowSpd;
        PID_SetTunings(&ptCtx->tPid, p->fKp, p->fKi, p->fKd);
        PID_SetPOnMeasurement(&ptCtx->tPid, p->u8POnMeasurement);
        ptCtx->fRampStepRpmPerTick = p->fRampStepRpmTick;
        ptCtx->fLpfAlpha           = p->fLpfAlpha;
    }
}

void SpeedLoop_Init(SpeedLoop_Ctx_t *ptCtx, float fDtSec, float fMaxTargetRpm, float fMaxOutCurrentMa)
{
    if ((ptCtx == NULL) || (fDtSec <= 0.0f))
    {
        return;
    }

    memset(ptCtx, 0, sizeof(SpeedLoop_Ctx_t));

    ptCtx->fMaxTargetSpeedRpm  = (fMaxTargetRpm > 0.0f) ? fMaxTargetRpm : SPEED_LOOP_DEFAULT_MAX_RPM;
    ptCtx->fMaxOutputCurrentMa = (fMaxOutCurrentMa > 0.0f) ? fMaxOutCurrentMa : 0.0f;
    ptCtx->fOverSpeedLimitRpm  = SPEED_LOOP_DEFAULT_OS_FAULT_RPM;

    ptCtx->tParamLowSpd.fKp              = SPEED_LOOP_DEFAULT_KP;
    ptCtx->tParamLowSpd.fKi              = SPEED_LOOP_DEFAULT_KI;
    ptCtx->tParamLowSpd.fKd              = 0.0f;
    ptCtx->tParamLowSpd.u8POnMeasurement = 1U;
    ptCtx->tParamLowSpd.fRampStepRpmTick = SPEED_LOOP_DEFAULT_RAMP_RPM_TICK;
    ptCtx->tParamLowSpd.fLpfAlpha        = SPEED_LOOP_LPF_ALPHA;

    ptCtx->tParamHighSpd.fKp              = SPEED_LOOP_HIGH_SPD_KP;
    ptCtx->tParamHighSpd.fKi              = SPEED_LOOP_HIGH_SPD_KI;
    ptCtx->tParamHighSpd.fKd              = 0.0f;
    ptCtx->tParamHighSpd.u8POnMeasurement = 1U;
    ptCtx->tParamHighSpd.fRampStepRpmTick = SPEED_LOOP_HIGH_SPD_RAMP_RPM_TICK;
    ptCtx->tParamHighSpd.fLpfAlpha        = SPEED_LOOP_LPF_ALPHA;

    ptCtx->fGainSwitchRpm      = SPEED_LOOP_HIGH_SPD_THRESHOLD_RPM;
    ptCtx->u8ActiveParamSet    = 1U;
    ptCtx->fRampStepRpmPerTick = ptCtx->tParamLowSpd.fRampStepRpmTick;
    ptCtx->fLpfAlpha           = ptCtx->tParamLowSpd.fLpfAlpha;

    PID_Init(&ptCtx->tPid, ptCtx->tParamLowSpd.fKp, ptCtx->tParamLowSpd.fKi, ptCtx->tParamLowSpd.fKd,
             ptCtx->fMaxOutputCurrentMa, 0.0f, ptCtx->fMaxOutputCurrentMa);
    PID_SetMode(&ptCtx->tPid, PID_MODE_INCREMENTAL);
    PID_SetPOnMeasurement(&ptCtx->tPid, ptCtx->tParamLowSpd.u8POnMeasurement);
    PID_SetSampleTime(&ptCtx->tPid, fDtSec);
    PID_SetIntegralSeparation(&ptCtx->tPid, SPEED_LOOP_INT_SEP_RPM);
}

void SpeedLoop_SetEnable(SpeedLoop_Ctx_t *ptCtx, bool bEnable)
{
    if ((ptCtx == NULL) || (bEnable && ptCtx->bOverSpeedFault))
    {
        return;
    }

    if (ptCtx->bEnabled != bEnable)
    {
        ptCtx->fRampedTargetRpm  = 0.0f;
        ptCtx->fFilteredSpeedRpm = 0.0f;
        ptCtx->u8OsDebounceCnt   = 0U;
        ptCtx->fOutputCurrentMa  = 0.0f;
        UpdateGainSchedule(ptCtx);
        PID_Reset(&ptCtx->tPid);

        if (!bEnable)
        {
            ptCtx->bEnabled        = false;
            ptCtx->fTargetSpeedRpm = 0.0f;
        }
        else
        {
            ptCtx->bEnabled = true;
        }
    }
}

void SpeedLoop_SetTargetRpm(SpeedLoop_Ctx_t *ptCtx, float fTargetRpm)
{
    if (ptCtx != NULL)
    {
        ptCtx->fTargetSpeedRpm = ClampF(fTargetRpm, 0.0f, ptCtx->fMaxTargetSpeedRpm);
    }
}

/** @brief 运行中动态同步速度环输出电流上限（负载能力调节） */
void SpeedLoop_SetMaxOutputCurrentMa(SpeedLoop_Ctx_t *ptCtx, float fMaxOutCurrentMa)
{
    if ((ptCtx != NULL) && (fMaxOutCurrentMa > 0.0f))
    {
        ptCtx->fMaxOutputCurrentMa = fMaxOutCurrentMa;
        ptCtx->tPid.output_max     = fMaxOutCurrentMa;
        ptCtx->tPid.integral_limit = fMaxOutCurrentMa;
        if (ptCtx->tPid.accumulated > fMaxOutCurrentMa)
        {
            ptCtx->tPid.accumulated = fMaxOutCurrentMa;
        }
    }
}

void SpeedLoop_SetTunings(SpeedLoop_Ctx_t *ptCtx, float fKp, float fKi, float fKd)
{
    if (ptCtx == NULL)
    {
        return;
    }
    ptCtx->tParamLowSpd.fKp = (fKp >= 0.0f) ? fKp : 0.0f;
    ptCtx->tParamLowSpd.fKi = (fKi >= 0.0f) ? fKi : 0.0f;
    ptCtx->tParamLowSpd.fKd = (fKd >= 0.0f) ? fKd : 0.0f;
    if (ptCtx->u8ActiveParamSet == 1U)
    {
        PID_SetTunings(&ptCtx->tPid, ptCtx->tParamLowSpd.fKp, ptCtx->tParamLowSpd.fKi, ptCtx->tParamLowSpd.fKd);
    }
}

void SpeedLoop_SetHighSpeedTunings(SpeedLoop_Ctx_t *ptCtx, float fKp, float fKi, float fKd, float fSwitchRpm)
{
    if (ptCtx == NULL)
    {
        return;
    }
    ptCtx->tParamHighSpd.fKp = (fKp >= 0.0f) ? fKp : 0.0f;
    ptCtx->tParamHighSpd.fKi = (fKi >= 0.0f) ? fKi : 0.0f;
    ptCtx->tParamHighSpd.fKd = (fKd >= 0.0f) ? fKd : 0.0f;
    if (fSwitchRpm > 0.0f)
    {
        ptCtx->fGainSwitchRpm = fSwitchRpm;
    }
    if (ptCtx->u8ActiveParamSet == 2U)
    {
        PID_SetTunings(&ptCtx->tPid, ptCtx->tParamHighSpd.fKp, ptCtx->tParamHighSpd.fKi, ptCtx->tParamHighSpd.fKd);
    }
}

void SpeedLoop_ConfigFilterAndRamp(SpeedLoop_Ctx_t *ptCtx, float fRampStepRpmTick, float fLpfAlpha)
{
    if (ptCtx != NULL)
    {
        float safeRamp                        = (fRampStepRpmTick > 0.0f) ? fRampStepRpmTick : 0.0f;
        float safeAlpha                       = ClampF(fLpfAlpha, 0.05f, 1.0f);
        ptCtx->tParamLowSpd.fRampStepRpmTick  = safeRamp;
        ptCtx->tParamLowSpd.fLpfAlpha         = safeAlpha;
        ptCtx->tParamHighSpd.fRampStepRpmTick = safeRamp;
        ptCtx->tParamHighSpd.fLpfAlpha        = safeAlpha;
        ptCtx->fRampStepRpmPerTick            = safeRamp;
        ptCtx->fLpfAlpha                      = safeAlpha;
    }
}

void SpeedLoop_SetIntegralSeparation(SpeedLoop_Ctx_t *ptCtx, float fSepThreshold)
{
    if (ptCtx != NULL)
    {
        PID_SetIntegralSeparation(&ptCtx->tPid, fSepThreshold);
    }
}

void SpeedLoop_SetFeedforward(SpeedLoop_Ctx_t *ptCtx, float fKff)
{
    if (ptCtx != NULL)
    {
        PID_SetFeedforward(&ptCtx->tPid, (fKff >= 0.0f) ? fKff : 0.0f);
    }
}

void SpeedLoop_SetOverSpeedLimit(SpeedLoop_Ctx_t *ptCtx, float fFaultLimitRpm)
{
    if ((ptCtx != NULL) && (fFaultLimitRpm > 0.0f))
    {
        ptCtx->fOverSpeedLimitRpm = fFaultLimitRpm;
    }
}

void SpeedLoop_ClearFault(SpeedLoop_Ctx_t *ptCtx)
{
    if (ptCtx == NULL)
    {
        return;
    }
    ptCtx->bEnabled          = false;
    ptCtx->bOverSpeedFault   = false;
    ptCtx->u8OsDebounceCnt   = 0U;
    ptCtx->fTargetSpeedRpm   = 0.0f;
    ptCtx->fRampedTargetRpm  = 0.0f;
    ptCtx->fFilteredSpeedRpm = 0.0f;
    ptCtx->fOutputCurrentMa  = 0.0f;
    UpdateGainSchedule(ptCtx);
    PID_Reset(&ptCtx->tPid);
}

float SpeedLoop_Update(SpeedLoop_Ctx_t *ptCtx, float fFeedbackSpeedRpm)
{
    if (ptCtx == NULL)
    {
        return 0.0f;
    }

    float cleanMeasRpm = (fFeedbackSpeedRpm > 0.0f) ? fFeedbackSpeedRpm : 0.0f;

    /* 1. 实测转速一阶低通滤波 */
    if ((ptCtx->fLpfAlpha >= 0.999f) || ((ptCtx->fFilteredSpeedRpm <= 0.0f) && (cleanMeasRpm > 0.0f)))
    {
        ptCtx->fFilteredSpeedRpm = cleanMeasRpm;
    }
    else
    {
        ptCtx->fFilteredSpeedRpm += ptCtx->fLpfAlpha * (cleanMeasRpm - ptCtx->fFilteredSpeedRpm);
        if ((cleanMeasRpm <= 0.0f) && (ptCtx->fFilteredSpeedRpm < 0.5f))
        {
            ptCtx->fFilteredSpeedRpm = 0.0f;
        }
    }

    if ((!ptCtx->bEnabled) || ptCtx->bOverSpeedFault)
    {
        ptCtx->fOutputCurrentMa = 0.0f;
        return 0.0f;
    }

    /* 2. 软件超速保护检查 */
    if (ptCtx->fFilteredSpeedRpm >= ptCtx->fOverSpeedLimitRpm)
    {
        if (++ptCtx->u8OsDebounceCnt >= SPEED_LOOP_OS_DEBOUNCE_TICKS)
        {
            ptCtx->bEnabled         = false;
            ptCtx->bOverSpeedFault  = true;
            ptCtx->fTargetSpeedRpm  = 0.0f;
            ptCtx->fRampedTargetRpm = 0.0f;
            ptCtx->fOutputCurrentMa = 0.0f;
            UpdateGainSchedule(ptCtx);
            PID_Reset(&ptCtx->tPid);
            return 0.0f;
        }
    }
    else
    {
        ptCtx->u8OsDebounceCnt = 0U;
    }

    /* 3. 按当前斜坡转速调度参数组 */
    UpdateGainSchedule(ptCtx);

    /* 4. 目标转速斜坡加减速规划 */
    if (ptCtx->fRampStepRpmPerTick <= 0.0f)
    {
        ptCtx->fRampedTargetRpm = ptCtx->fTargetSpeedRpm;
    }
    else
    {
        float diff = ptCtx->fTargetSpeedRpm - ptCtx->fRampedTargetRpm;
        if (diff > ptCtx->fRampStepRpmPerTick)
        {
            ptCtx->fRampedTargetRpm += ptCtx->fRampStepRpmPerTick;
        }
        else if (diff < -ptCtx->fRampStepRpmPerTick)
        {
            ptCtx->fRampedTargetRpm -= ptCtx->fRampStepRpmPerTick;
        }
        else
        {
            ptCtx->fRampedTargetRpm = ptCtx->fTargetSpeedRpm;
        }
    }

    if ((ptCtx->fTargetSpeedRpm <= 0.0f) && (ptCtx->fRampedTargetRpm <= 0.0f))
    {
        PID_Reset(&ptCtx->tPid);
        ptCtx->fOutputCurrentMa = 0.0f;
        return 0.0f;
    }

    /* 5. 增量式 I-P 解算与输出限幅 */
    float rawOutCurrentMa   = PID_Compute(&ptCtx->tPid, ptCtx->fRampedTargetRpm, ptCtx->fFilteredSpeedRpm);
    ptCtx->fOutputCurrentMa = ClampF(rawOutCurrentMa, 0.0f, ptCtx->fMaxOutputCurrentMa);

    return ptCtx->fOutputCurrentMa;
}

float SpeedLoop_GetTargetRpm(const SpeedLoop_Ctx_t *ptCtx)          { return (ptCtx != NULL) ? ptCtx->fTargetSpeedRpm : 0.0f; }
uint8_t SpeedLoop_GetActiveParamSet(const SpeedLoop_Ctx_t *ptCtx)   { return (ptCtx != NULL) ? ptCtx->u8ActiveParamSet : 1U; }
float SpeedLoop_GetOutputCurrentMa(const SpeedLoop_Ctx_t *ptCtx)    { return (ptCtx != NULL) ? ptCtx->fOutputCurrentMa : 0.0f; }
float SpeedLoop_GetRampedTargetRpm(const SpeedLoop_Ctx_t *ptCtx)    { return (ptCtx != NULL) ? ptCtx->fRampedTargetRpm : 0.0f; }
float SpeedLoop_GetFilteredSpeedRpm(const SpeedLoop_Ctx_t *ptCtx)   { return (ptCtx != NULL) ? ptCtx->fFilteredSpeedRpm : 0.0f; }
float SpeedLoop_GetErrorRpm(const SpeedLoop_Ctx_t *ptCtx)           { return (ptCtx != NULL) ? PID_GetError(&ptCtx->tPid) : 0.0f; }
bool SpeedLoop_IsEnabled(const SpeedLoop_Ctx_t *ptCtx)              { return (ptCtx != NULL) ? ptCtx->bEnabled : false; }
bool SpeedLoop_IsFault(const SpeedLoop_Ctx_t *ptCtx)                { return (ptCtx != NULL) ? ptCtx->bOverSpeedFault : false; }


