/**
 ******************************************************************************
 * @file    My_Current_Loop.c
 * @author  猴子爱编程
 * @version V1.5.0
 * @date    2026-11-28
 * @brief   BLDC电机单向母线回路电流闭环控制模块源文件（电流内环：双参数组无扰位置式PI）
 * @note    编码格式：UTF-8（ARM Compiler 5 严格零警告版本；不直接依赖任何外设头文件）
 ******************************************************************************
 */

#include "My_Current_Loop.h"
#include <stddef.h>
#include <string.h>

/* ======================== 内部私有辅助函数 ================================ */

static inline float CurrentLoop_PrvClampF(float fVal, float fMin, float fMax)
{
    if (fVal > fMax)
    {
        return fMax;
    }
    if (fVal < fMin)
    {
        return fMin;
    }
    return fVal;
}

static float CurrentLoop_PrvCalcIntegralLimit(uint16_t u16MaxCcr, float fKi)
{
    float fMaxOut = (float)u16MaxCcr;
    if (fKi > 1e-6f)
    {
        return (fMaxOut / fKi);
    }
    return fMaxOut;
}

/**
 * @brief  无扰动切换位置式 PI 参数（按比例缩放历史积分状态，保证 Ki * integral 连续无跳变）
 */
static void CurrentLoop_PrvApplyPiBumpless(CurrentLoop_Ctx_t *ptCtx, float fNewKp, float fNewKi)
{
    float fSafeKp = (fNewKp >= 0.0f) ? fNewKp : 0.0f;
    float fSafeKi = (fNewKi >= 0.0f) ? fNewKi : 0.0f;
    float fOldKi  = ptCtx->tPid.Ki;

    if ((fSafeKi > 1e-6f) && (fOldKi > 1e-6f))
    {
        ptCtx->tPid.integral = ptCtx->tPid.integral * (fOldKi / fSafeKi);
    }

    PID_SetTunings(&ptCtx->tPid, fSafeKp, fSafeKi, 0.0f);

    float fNewIntLimit         = CurrentLoop_PrvCalcIntegralLimit(ptCtx->u16MaxOutputCcr, fSafeKi);
    ptCtx->tPid.integral_limit = fNewIntLimit;
    ptCtx->tPid.integral       = CurrentLoop_PrvClampF(ptCtx->tPid.integral, -fNewIntLimit, fNewIntLimit);
}

/* ======================== 对外控制接口实现 ================================ */

void CurrentLoop_Init(CurrentLoop_Ctx_t *ptCtx, float fDtSec, uint16_t u16MaxCcr, float fMaxTargetMa)
{
    if ((ptCtx == NULL) || (fDtSec <= 0.0f))
    {
        return;
    }

    memset(ptCtx, 0, sizeof(CurrentLoop_Ctx_t));

    ptCtx->u16MaxOutputCcr     = (u16MaxCcr > 0U) ? u16MaxCcr : CURR_LOOP_DEFAULT_MAX_CCR;
    ptCtx->fMaxTargetCurrentMa = (fMaxTargetMa > 0.0f) ? fMaxTargetMa : CURR_LOOP_DEFAULT_MAX_TARGET_MA;
    ptCtx->fOverCurrentLimitMa = CURR_LOOP_DEFAULT_OC_FAULT_MA;
    ptCtx->fRampStepMaPerTick  = CURR_LOOP_DEFAULT_RAMP_MA_TICK;
    ptCtx->fLpfAlpha           = CURR_LOOP_DEFAULT_LPF_ALPHA;

    ptCtx->tParamSet1.fKp      = CURR_LOOP_DEFAULT_KP;
    ptCtx->tParamSet1.fKi      = CURR_LOOP_DEFAULT_KI;
    ptCtx->tParamSet2.fKp      = CURR_LOOP_HIGH_SPD_KP;
    ptCtx->tParamSet2.fKi      = CURR_LOOP_HIGH_SPD_KI;
    ptCtx->u8ActiveParamSet    = 1U;

    float fOutMax   = (float)ptCtx->u16MaxOutputCcr;
    float fIntLimit = CurrentLoop_PrvCalcIntegralLimit(ptCtx->u16MaxOutputCcr, ptCtx->tParamSet1.fKi);

    PID_Init(&ptCtx->tPid,
             ptCtx->tParamSet1.fKp,
             ptCtx->tParamSet1.fKi,
             0.0f,
             fOutMax,
             0.0f,
             fIntLimit);

    PID_SetMode(&ptCtx->tPid, PID_MODE_POSITIONAL);
    PID_SetSampleTime(&ptCtx->tPid, fDtSec);
}

void CurrentLoop_SetEnable(CurrentLoop_Ctx_t *ptCtx, bool bEnable)
{
    if (ptCtx == NULL)
    {
        return;
    }

    if (bEnable && ptCtx->bOverCurrentFault)
    {
        return;
    }

    if (ptCtx->bEnabled != bEnable)
    {
        if (!bEnable)
        {
            ptCtx->bEnabled         = false;
            ptCtx->fTargetCurrentMa = 0.0f;
            ptCtx->fRampedTargetMa  = 0.0f;
            ptCtx->fFilteredCurrMa  = 0.0f;
            ptCtx->u8OcDebounceCnt  = 0U;
            ptCtx->u16OutputCcr     = 0U;
            CurrentLoop_SelectParamSet(ptCtx, 1U);
            PID_Reset(&ptCtx->tPid);
        }
        else
        {
            ptCtx->fRampedTargetMa = 0.0f;
            ptCtx->fFilteredCurrMa = 0.0f;
            ptCtx->u8OcDebounceCnt = 0U;
            ptCtx->u16OutputCcr    = 0U;
            PID_Reset(&ptCtx->tPid);
            ptCtx->bEnabled        = true;
        }
    }
}

void CurrentLoop_SetTargetMa(CurrentLoop_Ctx_t *ptCtx, float fTargetMa)
{
    if (ptCtx == NULL)
    {
        return;
    }

    ptCtx->fTargetCurrentMa = CurrentLoop_PrvClampF(fTargetMa, 0.0f, ptCtx->fMaxTargetCurrentMa);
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
        CurrentLoop_PrvApplyPiBumpless(ptCtx, ptCtx->tParamSet1.fKp, ptCtx->tParamSet1.fKi);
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
        CurrentLoop_PrvApplyPiBumpless(ptCtx, ptCtx->tParamSet2.fKp, ptCtx->tParamSet2.fKi);
    }
}

void CurrentLoop_SelectParamSet(CurrentLoop_Ctx_t *ptCtx, uint8_t u8SetIndex)
{
    if (ptCtx == NULL)
    {
        return;
    }

    uint8_t u8SafeSet = (u8SetIndex == 2U) ? 2U : 1U;
    if (ptCtx->u8ActiveParamSet != u8SafeSet)
    {
        ptCtx->u8ActiveParamSet = u8SafeSet;
        if (u8SafeSet == 2U)
        {
            CurrentLoop_PrvApplyPiBumpless(ptCtx, ptCtx->tParamSet2.fKp, ptCtx->tParamSet2.fKi);
        }
        else
        {
            CurrentLoop_PrvApplyPiBumpless(ptCtx, ptCtx->tParamSet1.fKp, ptCtx->tParamSet1.fKi);
        }
    }
}

void CurrentLoop_ConfigFilterAndRamp(CurrentLoop_Ctx_t *ptCtx, float fRampStepMaTick, float fLpfAlpha)
{
    if (ptCtx == NULL)
    {
        return;
    }

    ptCtx->fRampStepMaPerTick = (fRampStepMaTick > 0.0f) ? fRampStepMaTick : 0.0f;
    ptCtx->fLpfAlpha          = CurrentLoop_PrvClampF(fLpfAlpha, 0.05f, 1.0f);
}

void CurrentLoop_SetOverCurrentLimit(CurrentLoop_Ctx_t *ptCtx, float fFaultLimitMa)
{
    if ((ptCtx == NULL) || (fFaultLimitMa <= 0.0f))
    {
        return;
    }
    ptCtx->fOverCurrentLimitMa = fFaultLimitMa;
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

    float fCleanMeasMa = (fFeedbackCurrentMa > 0.0f) ? fFeedbackCurrentMa : 0.0f;

    if ((ptCtx->fLpfAlpha >= 0.999f) || ((ptCtx->fFilteredCurrMa <= 0.0f) && (fCleanMeasMa > 0.0f)))
    {
        ptCtx->fFilteredCurrMa = fCleanMeasMa;
    }
    else
    {
        ptCtx->fFilteredCurrMa += ptCtx->fLpfAlpha * (fCleanMeasMa - ptCtx->fFilteredCurrMa);
        if ((fCleanMeasMa <= 0.0f) && (ptCtx->fFilteredCurrMa < 1.0f))
        {
            ptCtx->fFilteredCurrMa = 0.0f;
        }
    }

    if ((!ptCtx->bEnabled) || ptCtx->bOverCurrentFault)
    {
        ptCtx->u16OutputCcr = 0U;
        return 0U;
    }

    if (ptCtx->fFilteredCurrMa >= ptCtx->fOverCurrentLimitMa)
    {
        ptCtx->u8OcDebounceCnt++;
        if (ptCtx->u8OcDebounceCnt >= CURR_LOOP_OC_DEBOUNCE_TICKS)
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

    if (ptCtx->fRampStepMaPerTick <= 0.0f)
    {
        ptCtx->fRampedTargetMa = ptCtx->fTargetCurrentMa;
    }
    else
    {
        float fDiff = ptCtx->fTargetCurrentMa - ptCtx->fRampedTargetMa;
        if (fDiff > ptCtx->fRampStepMaPerTick)
        {
            ptCtx->fRampedTargetMa += ptCtx->fRampStepMaPerTick;
        }
        else if (fDiff < -ptCtx->fRampStepMaPerTick)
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

    float fRawOutCcr = PID_Compute(&ptCtx->tPid, ptCtx->fRampedTargetMa, ptCtx->fFilteredCurrMa);

    float fClampedCcr = CurrentLoop_PrvClampF(fRawOutCcr, 0.0f, (float)ptCtx->u16MaxOutputCcr);
    float fPrevCcrF   = (float)ptCtx->u16OutputCcr;
    if ((fClampedCcr > (fPrevCcrF + 0.75f)) || (fClampedCcr < (fPrevCcrF - 0.75f)))
    {
        ptCtx->u16OutputCcr = (uint16_t)(fClampedCcr + 0.5f);
    }

    return ptCtx->u16OutputCcr;
}

/* ======================== 只读状态查询接口实现 ============================ */

uint8_t CurrentLoop_GetActiveParamSet(const CurrentLoop_Ctx_t *ptCtx)
{
    return (ptCtx != NULL) ? ptCtx->u8ActiveParamSet : 1U;
}

uint16_t CurrentLoop_GetOutputCcr(const CurrentLoop_Ctx_t *ptCtx)
{
    return (ptCtx != NULL) ? ptCtx->u16OutputCcr : 0U;
}

float CurrentLoop_GetRampedTargetMa(const CurrentLoop_Ctx_t *ptCtx)
{
    return (ptCtx != NULL) ? ptCtx->fRampedTargetMa : 0.0f;
}

float CurrentLoop_GetFilteredCurrMa(const CurrentLoop_Ctx_t *ptCtx)
{
    return (ptCtx != NULL) ? ptCtx->fFilteredCurrMa : 0.0f;
}

float CurrentLoop_GetErrorMa(const CurrentLoop_Ctx_t *ptCtx)
{
    return (ptCtx != NULL) ? PID_GetError(&ptCtx->tPid) : 0.0f;
}

bool CurrentLoop_IsEnabled(const CurrentLoop_Ctx_t *ptCtx)
{
    return (ptCtx != NULL) ? ptCtx->bEnabled : false;
}

bool CurrentLoop_IsFault(const CurrentLoop_Ctx_t *ptCtx)
{
    return (ptCtx != NULL) ? ptCtx->bOverCurrentFault : false;
}

