/**
 * @file    My_Current_Loop.c
 * @brief   位置式电流内环 PI 控制器实现（支持无扰参数切换、动态抗饱和与在线负载电流限幅调节）
 */
#include "My_Current_Loop.h"
#include <stddef.h>
#include <string.h>

static inline float ClampF(float val, float minVal, float maxVal)
{
    return (val > maxVal) ? maxVal : ((val < minVal) ? minVal : val);
}

static inline float CalcIntegralLimit(uint16_t maxCcr, float ki)
{
    return (ki > 1e-6f) ? ((float)maxCcr / ki) : (float)maxCcr;
}

/** @brief 无扰切换位置式 PI 增益：反推积分项使切换瞬间 P+I 输出连续无跳变 */
static void ApplyPiBumpless(CurrentLoop_Ctx_t *ptCtx, float newKp, float newKi)
{
    float safeKp = (newKp >= 0.0f) ? newKp : 0.0f;
    float safeKi = (newKi >= 0.0f) ? newKi : 0.0f;
    float oldKi  = ptCtx->tPid.Ki;

    if ((safeKi > 1e-6f) && (oldKi > 1e-6f))
    {
        float oldPi          = ptCtx->tPid.integral * oldKi + ptCtx->tPid.Kp * ptCtx->tPid.error;
        ptCtx->tPid.integral = (oldPi - safeKp * ptCtx->tPid.error) / safeKi;
    }

    PID_SetTunings(&ptCtx->tPid, safeKp, safeKi, 0.0f);

    float newIntLimit          = CalcIntegralLimit(ptCtx->u16MaxOutputCcr, safeKi);
    ptCtx->tPid.integral_limit = newIntLimit;
    ptCtx->tPid.integral       = ClampF(ptCtx->tPid.integral, 0.0f, newIntLimit);
}

void CurrentLoop_Init(CurrentLoop_Ctx_t *ptCtx, float fDtSec, uint16_t u16MaxCcr, float fMaxTargetMa)
{
    if ((ptCtx == NULL) || (fDtSec <= 0.0f) || (u16MaxCcr == 0U))
    {
        return;
    }

    memset(ptCtx, 0, sizeof(CurrentLoop_Ctx_t));

    ptCtx->u16MaxOutputCcr     = u16MaxCcr;
    ptCtx->fMaxTargetCurrentMa = (fMaxTargetMa > 0.0f) ? fMaxTargetMa : CURR_LOOP_DEFAULT_MAX_TARGET_MA;
    ptCtx->fOverCurrentLimitMa = CURR_LOOP_DEFAULT_OC_FAULT_MA;
    ptCtx->fRampStepMaPerTick  = CURR_LOOP_DEFAULT_RAMP_MA_TICK;
    ptCtx->fLpfAlpha           = CURR_LOOP_DEFAULT_LPF_ALPHA;

    ptCtx->tParamSet1.fKp   = CURR_LOOP_DEFAULT_KP;
    ptCtx->tParamSet1.fKi   = CURR_LOOP_DEFAULT_KI;
    ptCtx->tParamSet2.fKp   = CURR_LOOP_HIGH_SPD_KP;
    ptCtx->tParamSet2.fKi   = CURR_LOOP_HIGH_SPD_KI;
    ptCtx->u8ActiveParamSet = 1U;

    float outMax   = (float)ptCtx->u16MaxOutputCcr;
    float intLimit = CalcIntegralLimit(ptCtx->u16MaxOutputCcr, ptCtx->tParamSet1.fKi);

    PID_Init(&ptCtx->tPid, ptCtx->tParamSet1.fKp, ptCtx->tParamSet1.fKi, 0.0f, outMax, 0.0f, intLimit);
    PID_SetMode(&ptCtx->tPid, PID_MODE_POSITIONAL);
    PID_SetSampleTime(&ptCtx->tPid, fDtSec);
}

void CurrentLoop_SetEnable(CurrentLoop_Ctx_t *ptCtx, bool bEnable)
{
    if ((ptCtx == NULL) || (bEnable && ptCtx->bOverCurrentFault))
    {
        return;
    }

    if (ptCtx->bEnabled != bEnable)
    {
        ptCtx->fRampedTargetMa = 0.0f;
        ptCtx->fFilteredCurrMa = 0.0f;
        ptCtx->u8OcDebounceCnt = 0U;
        ptCtx->u16OutputCcr    = 0U;
        PID_Reset(&ptCtx->tPid);

        if (!bEnable)
        {
            ptCtx->bEnabled         = false;
            ptCtx->fTargetCurrentMa = 0.0f;
            CurrentLoop_SelectParamSet(ptCtx, 1U);
        }
        else
        {
            ptCtx->bEnabled = true;
        }
    }
}

void CurrentLoop_PresetOutputCcr(CurrentLoop_Ctx_t *ptCtx, uint16_t u16Ccr, float fCurrentMa)
{
    if (ptCtx == NULL)
    {
        return;
    }

    uint16_t safeCcr = (u16Ccr > ptCtx->u16MaxOutputCcr) ? ptCtx->u16MaxOutputCcr : u16Ccr;
    float safeMa     = ClampF(fCurrentMa, 0.0f, ptCtx->fMaxTargetCurrentMa);

    ptCtx->u16OutputCcr     = safeCcr;
    ptCtx->fTargetCurrentMa = safeMa;
    ptCtx->fRampedTargetMa  = safeMa;
    ptCtx->fFilteredCurrMa  = safeMa;
    ptCtx->tPid.error       = 0.0f;

    if (ptCtx->tPid.Ki > 1e-6f)
    {
        ptCtx->tPid.integral = ClampF((float)safeCcr / ptCtx->tPid.Ki, 0.0f, ptCtx->tPid.integral_limit);
    }
}

void CurrentLoop_SetTargetMa(CurrentLoop_Ctx_t *ptCtx, float fTargetMa)
{
    if (ptCtx != NULL)
    {
        ptCtx->fTargetCurrentMa = ClampF(fTargetMa, 0.0f, ptCtx->fMaxTargetCurrentMa);
    }
}

/** @brief 运行中动态调整允许的最大输出电流（即动态调节负载能力） */
void CurrentLoop_SetMaxTargetMa(CurrentLoop_Ctx_t *ptCtx, float fMaxTargetMa)
{
    if ((ptCtx != NULL) && (fMaxTargetMa > 0.0f))
    {
        float safeMax = (fMaxTargetMa < ptCtx->fOverCurrentLimitMa)
                            ? fMaxTargetMa
                            : (ptCtx->fOverCurrentLimitMa - 100.0f);
        ptCtx->fMaxTargetCurrentMa = safeMax;
        if (ptCtx->fTargetCurrentMa > safeMax)
        {
            ptCtx->fTargetCurrentMa = safeMax;
        }
    }
}

void CurrentLoop_SetTunings(CurrentLoop_Ctx_t *ptCtx, float fKp, float fKi)
{
    if (ptCtx == NULL)
    {
        return;
    }
    ptCtx->tParamSet1.fKp = (fKp >= 0.0f) ? fKp : 0.0f;
    ptCtx->tParamSet1.fKi = (fKi >= 0.0f) ? fKi : 0.0f;
    if (ptCtx->u8ActiveParamSet == 1U)
    {
        ApplyPiBumpless(ptCtx, ptCtx->tParamSet1.fKp, ptCtx->tParamSet1.fKi);
    }
}

void CurrentLoop_SetHighSpeedTunings(CurrentLoop_Ctx_t *ptCtx, float fKp, float fKi)
{
    if (ptCtx == NULL)
    {
        return;
    }
    ptCtx->tParamSet2.fKp = (fKp >= 0.0f) ? fKp : 0.0f;
    ptCtx->tParamSet2.fKi = (fKi >= 0.0f) ? fKi : 0.0f;
    if (ptCtx->u8ActiveParamSet == 2U)
    {
        ApplyPiBumpless(ptCtx, ptCtx->tParamSet2.fKp, ptCtx->tParamSet2.fKi);
    }
}

void CurrentLoop_SelectParamSet(CurrentLoop_Ctx_t *ptCtx, uint8_t u8SetIndex)
{
    if (ptCtx == NULL)
    {
        return;
    }
    uint8_t safeSet = (u8SetIndex == 2U) ? 2U : 1U;
    if (ptCtx->u8ActiveParamSet != safeSet)
    {
        ptCtx->u8ActiveParamSet = safeSet;
        if (safeSet == 2U)
        {
            ApplyPiBumpless(ptCtx, ptCtx->tParamSet2.fKp, ptCtx->tParamSet2.fKi);
        }
        else
        {
            ApplyPiBumpless(ptCtx, ptCtx->tParamSet1.fKp, ptCtx->tParamSet1.fKi);
        }
    }
}

void CurrentLoop_ConfigFilterAndRamp(CurrentLoop_Ctx_t *ptCtx, float fRampStepMaTick, float fLpfAlpha)
{
    if (ptCtx != NULL)
    {
        ptCtx->fRampStepMaPerTick = (fRampStepMaTick > 0.0f) ? fRampStepMaTick : 0.0f;
        ptCtx->fLpfAlpha          = ClampF(fLpfAlpha, 0.05f, 1.0f);
    }
}

void CurrentLoop_SetOverCurrentLimit(CurrentLoop_Ctx_t *ptCtx, float fFaultLimitMa)
{
    if ((ptCtx != NULL) && (fFaultLimitMa > 0.0f))
    {
        ptCtx->fOverCurrentLimitMa = fFaultLimitMa;
    }
}

void CurrentLoop_ClearFault(CurrentLoop_Ctx_t *ptCtx)
{
    if (ptCtx == NULL)
    {
        return;
    }
    ptCtx->bEnabled          = false;
    ptCtx->bOverCurrentFault = false;
    ptCtx->u8OcDebounceCnt   = 0U;
    ptCtx->fTargetCurrentMa  = 0.0f;
    ptCtx->fRampedTargetMa   = 0.0f;
    ptCtx->fFilteredCurrMa   = 0.0f;
    ptCtx->u16OutputCcr      = 0U;
    CurrentLoop_SelectParamSet(ptCtx, 1U);
    PID_Reset(&ptCtx->tPid);
}

uint16_t CurrentLoop_Update(CurrentLoop_Ctx_t *ptCtx, float fFeedbackCurrentMa)
{
    if (ptCtx == NULL)
    {
        return 0U;
    }

    float cleanMeasMa = (fFeedbackCurrentMa > 0.0f) ? fFeedbackCurrentMa : 0.0f;

    /* 1. 反馈低通滤波 */
    if ((ptCtx->fLpfAlpha >= 0.999f) || ((ptCtx->fFilteredCurrMa <= 0.0f) && (cleanMeasMa > 0.0f)))
    {
        ptCtx->fFilteredCurrMa = cleanMeasMa;
    }
    else
    {
        ptCtx->fFilteredCurrMa += ptCtx->fLpfAlpha * (cleanMeasMa - ptCtx->fFilteredCurrMa);
        if ((cleanMeasMa <= 0.0f) && (ptCtx->fFilteredCurrMa < 1.0f))
        {
            ptCtx->fFilteredCurrMa = 0.0f;
        }
    }

    if ((!ptCtx->bEnabled) || ptCtx->bOverCurrentFault)
    {
        ptCtx->u16OutputCcr = 0U;
        return 0U;
    }

    /* 2. 滤波后过流保护检测 */
    if (ptCtx->fFilteredCurrMa >= ptCtx->fOverCurrentLimitMa)
    {
        if (++ptCtx->u8OcDebounceCnt >= CURR_LOOP_OC_DEBOUNCE_TICKS)
        {
            ptCtx->bEnabled          = false;
            ptCtx->bOverCurrentFault = true;
            ptCtx->fTargetCurrentMa  = 0.0f;
            ptCtx->fRampedTargetMa   = 0.0f;
            ptCtx->u16OutputCcr      = 0U;
            CurrentLoop_SelectParamSet(ptCtx, 1U);
            PID_Reset(&ptCtx->tPid);
            return 0U;
        }
    }
    else
    {
        ptCtx->u8OcDebounceCnt = 0U;
    }

    /* 3. 目标电流斜坡规划 */
    if (ptCtx->fRampStepMaPerTick <= 0.0f)
    {
        ptCtx->fRampedTargetMa = ptCtx->fTargetCurrentMa;
    }
    else
    {
        float diff = ptCtx->fTargetCurrentMa - ptCtx->fRampedTargetMa;
        if (diff > ptCtx->fRampStepMaPerTick)
        {
            ptCtx->fRampedTargetMa += ptCtx->fRampStepMaPerTick;
        }
        else if (diff < -ptCtx->fRampStepMaPerTick)
        {
            ptCtx->fRampedTargetMa -= ptCtx->fRampStepMaPerTick;
        }
        else
        {
            ptCtx->fRampedTargetMa = ptCtx->fTargetCurrentMa;
        }
    }

    if (ptCtx->fRampedTargetMa <= 0.0f)
    {
        PID_Reset(&ptCtx->tPid);
        ptCtx->u16OutputCcr = 0U;
        return 0U;
    }

    /* 4. 位置式 PI 解算与动态抗饱和钳位 */
    float rawOutCcr = PID_Compute(&ptCtx->tPid, ptCtx->fRampedTargetMa, ptCtx->fFilteredCurrMa);

    if (ptCtx->tPid.Ki > 1e-6f)
    {
        if (rawOutCcr > ptCtx->tPid.output_max)
        {
            float maxInt = (ptCtx->tPid.output_max - ptCtx->tPid.Kp * ptCtx->tPid.error) / ptCtx->tPid.Ki;
            if (maxInt < 0.0f)
            {
                maxInt = 0.0f;
            }
            if (ptCtx->tPid.integral > maxInt)
            {
                ptCtx->tPid.integral = maxInt;
            }
        }
        else if ((rawOutCcr < 0.0f) && (ptCtx->tPid.integral < 0.0f))
        {
            ptCtx->tPid.integral = 0.0f;
        }
    }

    float clampedCcr    = ClampF(rawOutCcr, 0.0f, ptCtx->tPid.output_max);
    ptCtx->u16OutputCcr = (uint16_t)(clampedCcr + 0.5f);

    return ptCtx->u16OutputCcr;
}

uint8_t CurrentLoop_GetActiveParamSet(const CurrentLoop_Ctx_t *ptCtx)   { return (ptCtx != NULL) ? ptCtx->u8ActiveParamSet : 1U; }
uint16_t CurrentLoop_GetOutputCcr(const CurrentLoop_Ctx_t *ptCtx)       { return (ptCtx != NULL) ? ptCtx->u16OutputCcr : 0U; }
float CurrentLoop_GetRampedTargetMa(const CurrentLoop_Ctx_t *ptCtx)     { return (ptCtx != NULL) ? ptCtx->fRampedTargetMa : 0.0f; }
float CurrentLoop_GetFilteredCurrMa(const CurrentLoop_Ctx_t *ptCtx)     { return (ptCtx != NULL) ? ptCtx->fFilteredCurrMa : 0.0f; }
float CurrentLoop_GetErrorMa(const CurrentLoop_Ctx_t *ptCtx)            { return (ptCtx != NULL) ? PID_GetError(&ptCtx->tPid) : 0.0f; }
bool CurrentLoop_IsEnabled(const CurrentLoop_Ctx_t *ptCtx)              { return (ptCtx != NULL) ? ptCtx->bEnabled : false; }
bool CurrentLoop_IsFault(const CurrentLoop_Ctx_t *ptCtx)                { return (ptCtx != NULL) ? ptCtx->bOverCurrentFault : false; }



