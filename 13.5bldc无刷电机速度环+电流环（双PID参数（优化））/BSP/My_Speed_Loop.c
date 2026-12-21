/**
 ******************************************************************************
 * @file    My_Speed_Loop.c
 * @author  猴子爱编程
 * @version V1.7.0 (Zero-Overshoot I-P Damped & Bumpless Mode-Switch Edition)
 * @date    2026-12-01
 * @brief   BLDC电机转速闭环控制模块源文件（全速段比例先行I-P防过冲 + 高速>=2000RPM强抗扰）
 * @note    编码格式：UTF-8（ARM Compiler 5 严格零警告版本）
 ******************************************************************************
 */

#include "My_Speed_Loop.h"
#include <stddef.h>
#include <string.h>

/* ======================== 内部私有辅助函数 ================================ */

static inline float SpeedLoop_PrvClampF(float fVal, float fMin, float fMax)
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

/**
 * @brief  在 TIM7 调度周期内单点实时切换第1套/第2套参数（含增益、I-P模式、斜坡与滤波系数）
 */
static void SpeedLoop_PrvUpdateGainSchedule(SpeedLoop_Ctx_t *ptCtx)
{
    uint8_t u8TargetSet = (ptCtx->fTargetSpeedRpm >= ptCtx->fGainSwitchRpm) ? 2U : 1U;

    if (ptCtx->u8ActiveParamSet != u8TargetSet)
    {
        ptCtx->u8ActiveParamSet = u8TargetSet;
        if (u8TargetSet == 2U)
        {
            PID_SetTunings(&ptCtx->tPid,
                           ptCtx->tParamHighSpd.fKp,
                           ptCtx->tParamHighSpd.fKi,
                           ptCtx->tParamHighSpd.fKd);
            PID_SetPOnMeasurement(&ptCtx->tPid, ptCtx->tParamHighSpd.u8POnMeasurement);
            ptCtx->fRampStepRpmPerTick = ptCtx->tParamHighSpd.fRampStepRpmTick;
            ptCtx->fLpfAlpha           = ptCtx->tParamHighSpd.fLpfAlpha;
        }
        else
        {
            PID_SetTunings(&ptCtx->tPid,
                           ptCtx->tParamLowSpd.fKp,
                           ptCtx->tParamLowSpd.fKi,
                           ptCtx->tParamLowSpd.fKd);
            PID_SetPOnMeasurement(&ptCtx->tPid, ptCtx->tParamLowSpd.u8POnMeasurement);
            ptCtx->fRampStepRpmPerTick = ptCtx->tParamLowSpd.fRampStepRpmTick;
            ptCtx->fLpfAlpha           = ptCtx->tParamLowSpd.fLpfAlpha;
        }
    }
}

/* ======================== 对外控制接口实现 ================================ */

void SpeedLoop_Init(SpeedLoop_Ctx_t *ptCtx, float fDtSec, float fMaxTargetRpm, float fMaxOutCurrentMa)
{
    if ((ptCtx == NULL) || (fDtSec <= 0.0f))
    {
        return;
    }

    memset(ptCtx, 0, sizeof(SpeedLoop_Ctx_t));

    ptCtx->fMaxTargetSpeedRpm  = (fMaxTargetRpm > 0.0f) ? fMaxTargetRpm : SPEED_LOOP_DEFAULT_MAX_RPM;
    ptCtx->fMaxOutputCurrentMa = (fMaxOutCurrentMa > 0.0f) ? fMaxOutCurrentMa : SPEED_LOOP_DEFAULT_MAX_CURR_MA;
    ptCtx->fOverSpeedLimitRpm  = SPEED_LOOP_DEFAULT_OS_FAULT_RPM;

    /* 第1套参数（< 2000 RPM）：比例先行 I-P 强阻尼防过冲 */
    ptCtx->tParamLowSpd.fKp              = SPEED_LOOP_DEFAULT_KP;
    ptCtx->tParamLowSpd.fKi              = SPEED_LOOP_DEFAULT_KI;
    ptCtx->tParamLowSpd.fKd              = SPEED_LOOP_DEFAULT_KD;
    ptCtx->tParamLowSpd.u8POnMeasurement = SPEED_LOOP_LOW_SPD_P_ON_MEAS;
    ptCtx->tParamLowSpd.fRampStepRpmTick = SPEED_LOOP_DEFAULT_RAMP_RPM_TICK;
    ptCtx->tParamLowSpd.fLpfAlpha        = SPEED_LOOP_DEFAULT_LPF_ALPHA;

    /* 第2套参数（>= 2000 RPM）：快响应强抗扰比例先行 I-P */
    ptCtx->tParamHighSpd.fKp              = SPEED_LOOP_HIGH_SPD_KP;
    ptCtx->tParamHighSpd.fKi              = SPEED_LOOP_HIGH_SPD_KI;
    ptCtx->tParamHighSpd.fKd              = SPEED_LOOP_HIGH_SPD_KD;
    ptCtx->tParamHighSpd.u8POnMeasurement = SPEED_LOOP_HIGH_SPD_P_ON_MEAS;
    ptCtx->tParamHighSpd.fRampStepRpmTick = SPEED_LOOP_HIGH_SPD_RAMP_RPM_TICK;
    ptCtx->tParamHighSpd.fLpfAlpha        = SPEED_LOOP_HIGH_SPD_LPF_ALPHA;

    ptCtx->fGainSwitchRpm      = SPEED_LOOP_HIGH_SPD_THRESHOLD_RPM;
    ptCtx->u8ActiveParamSet    = 1U;
    ptCtx->fRampStepRpmPerTick = ptCtx->tParamLowSpd.fRampStepRpmTick;
    ptCtx->fLpfAlpha           = ptCtx->tParamLowSpd.fLpfAlpha;

    PID_Init(&ptCtx->tPid,
             ptCtx->tParamLowSpd.fKp,
             ptCtx->tParamLowSpd.fKi,
             ptCtx->tParamLowSpd.fKd,
             ptCtx->fMaxOutputCurrentMa,
             0.0f,
             ptCtx->fMaxOutputCurrentMa);

    PID_SetMode(&ptCtx->tPid, PID_MODE_INCREMENTAL);
    PID_SetPOnMeasurement(&ptCtx->tPid, ptCtx->tParamLowSpd.u8POnMeasurement);
    PID_SetSampleTime(&ptCtx->tPid, fDtSec);
    PID_SetIntegralSeparation(&ptCtx->tPid, 0.0f);
}

void SpeedLoop_SetEnable(SpeedLoop_Ctx_t *ptCtx, bool bEnable)
{
    if (ptCtx == NULL)
    {
        return;
    }

    if (bEnable && ptCtx->bOverSpeedFault)
    {
        return;
    }

    if (ptCtx->bEnabled != bEnable)
    {
        if (!bEnable)
        {
            ptCtx->bEnabled          = false;
            ptCtx->fTargetSpeedRpm   = 0.0f;
            ptCtx->fRampedTargetRpm  = 0.0f;
            ptCtx->fFilteredSpeedRpm = 0.0f;
            ptCtx->u8OsDebounceCnt   = 0U;
            ptCtx->fOutputCurrentMa  = 0.0f;
            SpeedLoop_PrvUpdateGainSchedule(ptCtx);
            PID_Reset(&ptCtx->tPid);
        }
        else
        {
            ptCtx->fRampedTargetRpm  = 0.0f;
            ptCtx->fFilteredSpeedRpm = 0.0f;
            ptCtx->u8OsDebounceCnt   = 0U;
            ptCtx->fOutputCurrentMa  = 0.0f;
            SpeedLoop_PrvUpdateGainSchedule(ptCtx);
            PID_Reset(&ptCtx->tPid);
            ptCtx->bEnabled          = true;
        }
    }
}

void SpeedLoop_SetTargetRpm(SpeedLoop_Ctx_t *ptCtx, float fTargetRpm)
{
    if (ptCtx == NULL)
    {
        return;
    }

    /* 仅执行单次原子浮点写，下一拍 200us TIM7 中断立即完成参数切换，杜绝主循环/中断竞态 */
    ptCtx->fTargetSpeedRpm = SpeedLoop_PrvClampF(fTargetRpm, 0.0f, ptCtx->fMaxTargetSpeedRpm);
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
        PID_SetTunings(&ptCtx->tPid,
                       ptCtx->tParamLowSpd.fKp,
                       ptCtx->tParamLowSpd.fKi,
                       ptCtx->tParamLowSpd.fKd);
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
        PID_SetTunings(&ptCtx->tPid,
                       ptCtx->tParamHighSpd.fKp,
                       ptCtx->tParamHighSpd.fKi,
                       ptCtx->tParamHighSpd.fKd);
    }
}

void SpeedLoop_ConfigFilterAndRamp(SpeedLoop_Ctx_t *ptCtx, float fRampStepRpmTick, float fLpfAlpha)
{
    if (ptCtx == NULL)
    {
        return;
    }

    float fSafeRamp  = (fRampStepRpmTick > 0.0f) ? fRampStepRpmTick : 0.0f;
    float fSafeAlpha = SpeedLoop_PrvClampF(fLpfAlpha, 0.05f, 1.0f);

    ptCtx->tParamLowSpd.fRampStepRpmTick  = fSafeRamp;
    ptCtx->tParamLowSpd.fLpfAlpha         = fSafeAlpha;
    ptCtx->tParamHighSpd.fRampStepRpmTick = fSafeRamp;
    ptCtx->tParamHighSpd.fLpfAlpha        = fSafeAlpha;
    ptCtx->fRampStepRpmPerTick            = fSafeRamp;
    ptCtx->fLpfAlpha                      = fSafeAlpha;
}

void SpeedLoop_SetIntegralSeparation(SpeedLoop_Ctx_t *ptCtx, float fSepThreshold)
{
    (void)fSepThreshold;
    if (ptCtx == NULL)
    {
        return;
    }
    PID_SetIntegralSeparation(&ptCtx->tPid, 0.0f);
}

void SpeedLoop_SetFeedforward(SpeedLoop_Ctx_t *ptCtx, float fKff)
{
    if (ptCtx == NULL)
    {
        return;
    }
    float fSafeKff = (fKff >= 0.0f) ? fKff : 0.0f;
    PID_SetFeedforward(&ptCtx->tPid, fSafeKff);
}

void SpeedLoop_SetOverSpeedLimit(SpeedLoop_Ctx_t *ptCtx, float fFaultLimitRpm)
{
    if ((ptCtx == NULL) || (fFaultLimitRpm <= 0.0f))
    {
        return;
    }
    ptCtx->fOverSpeedLimitRpm = fFaultLimitRpm;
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
    SpeedLoop_PrvUpdateGainSchedule(ptCtx);
    PID_Reset(&ptCtx->tPid);
}

float SpeedLoop_Update(SpeedLoop_Ctx_t *ptCtx, float fFeedbackSpeedRpm)
{
    if (ptCtx == NULL)
    {
        return 0.0f;
    }

    /* 第 1 步：规范化反馈转速幅值 */
    float fCleanMeasRpm = (fFeedbackSpeedRpm > 0.0f) ? fFeedbackSpeedRpm : 0.0f;

    /* 第 2 步：实测转速一阶 IIR 低通滤波 */
    if ((ptCtx->fLpfAlpha >= 0.999f) || ((ptCtx->fFilteredSpeedRpm <= 0.0f) && (fCleanMeasRpm > 0.0f)))
    {
        ptCtx->fFilteredSpeedRpm = fCleanMeasRpm;
    }
    else
    {
        ptCtx->fFilteredSpeedRpm += ptCtx->fLpfAlpha * (fCleanMeasRpm - ptCtx->fFilteredSpeedRpm);
        if ((fCleanMeasRpm <= 0.0f) && (ptCtx->fFilteredSpeedRpm < 0.5f))
        {
            ptCtx->fFilteredSpeedRpm = 0.0f;
        }
    }

    /* 第 3 步：闭环使能与软件超速锁存门控检查 */
    if ((!ptCtx->bEnabled) || ptCtx->bOverSpeedFault)
    {
        ptCtx->fOutputCurrentMa = 0.0f;
        return 0.0f;
    }

    /* 第 3.5 步：若从开环/电流环带速热切入速度闭环（首拍且当前已旋转），无扰对齐斜坡起点与安全初始偏置 */
    if ((ptCtx->tPid.initialized == 0U) && (fCleanMeasRpm > 50.0f) && (ptCtx->fTargetSpeedRpm > 0.0f))
    {
        float fSafeAlignRpm       = SpeedLoop_PrvClampF(fCleanMeasRpm, 0.0f, ptCtx->fMaxTargetSpeedRpm);
        ptCtx->fRampedTargetRpm   = fSafeAlignRpm;
        ptCtx->tPid.accumulated   = SpeedLoop_PrvClampF(SPEED_LOOP_HOT_SWITCH_MAX_CURR_MA, 0.0f, ptCtx->fMaxOutputCurrentMa);
    }

    /* 第 4 步：软件超速保护检测 */
    if (ptCtx->fFilteredSpeedRpm >= ptCtx->fOverSpeedLimitRpm)
    {
        ptCtx->u8OsDebounceCnt++;
        if (ptCtx->u8OsDebounceCnt >= SPEED_LOOP_OS_DEBOUNCE_TICKS)
        {
            ptCtx->bEnabled         = false;
            ptCtx->bOverSpeedFault  = true;
            ptCtx->fTargetSpeedRpm  = 0.0f;
            ptCtx->fRampedTargetRpm = 0.0f;
            ptCtx->fOutputCurrentMa = 0.0f;
            SpeedLoop_PrvUpdateGainSchedule(ptCtx);
            PID_Reset(&ptCtx->tPid);
            return 0.0f;
        }
    }
    else
    {
        ptCtx->u8OsDebounceCnt = 0U;
    }

    /* 第 5 步：实时参数调度（目标转速 >= 2000 RPM 立即切入第2套快响应强抗扰 I-P 参数） */
    SpeedLoop_PrvUpdateGainSchedule(ptCtx);

    /* 第 6 步：目标转速斜坡加减速规划 */
    if (ptCtx->fRampStepRpmPerTick <= 0.0f)
    {
        ptCtx->fRampedTargetRpm = ptCtx->fTargetSpeedRpm;
    }
    else
    {
        float fDiff = ptCtx->fTargetSpeedRpm - ptCtx->fRampedTargetRpm;
        if (fDiff > ptCtx->fRampStepRpmPerTick)
        {
            ptCtx->fRampedTargetRpm += ptCtx->fRampStepRpmPerTick;
        }
        else if (fDiff < -ptCtx->fRampStepRpmPerTick)
        {
            ptCtx->fRampedTargetRpm -= ptCtx->fRampStepRpmPerTick;
        }
        else
        {
            ptCtx->fRampedTargetRpm = ptCtx->fTargetSpeedRpm;
        }
    }

    /* 第 7 步：零目标转速快速停机处理 */
    if ((ptCtx->fTargetSpeedRpm <= 0.0f) && (ptCtx->fRampedTargetRpm <= 0.0f))
    {
        PID_Reset(&ptCtx->tPid);
        ptCtx->fOutputCurrentMa = 0.0f;
        return 0.0f;
    }

    /* 第 8 步：调用底层控制器执行闭环解算并钳位输出 */
    float fRawOutCurrentMa = PID_Compute(&ptCtx->tPid, ptCtx->fRampedTargetRpm, ptCtx->fFilteredSpeedRpm);
    ptCtx->fOutputCurrentMa = SpeedLoop_PrvClampF(fRawOutCurrentMa, 0.0f, ptCtx->fMaxOutputCurrentMa);

    return ptCtx->fOutputCurrentMa;
}

/* ======================== 只读状态查询接口实现 ============================ */

float SpeedLoop_GetTargetRpm(const SpeedLoop_Ctx_t *ptCtx)
{
    return (ptCtx != NULL) ? ptCtx->fTargetSpeedRpm : 0.0f;
}

uint8_t SpeedLoop_GetActiveParamSet(const SpeedLoop_Ctx_t *ptCtx)
{
    return (ptCtx != NULL) ? ptCtx->u8ActiveParamSet : 1U;
}

float SpeedLoop_GetOutputCurrentMa(const SpeedLoop_Ctx_t *ptCtx)
{
    return (ptCtx != NULL) ? ptCtx->fOutputCurrentMa : 0.0f;
}

float SpeedLoop_GetRampedTargetRpm(const SpeedLoop_Ctx_t *ptCtx)
{
    return (ptCtx != NULL) ? ptCtx->fRampedTargetRpm : 0.0f;
}

float SpeedLoop_GetFilteredSpeedRpm(const SpeedLoop_Ctx_t *ptCtx)
{
    return (ptCtx != NULL) ? ptCtx->fFilteredSpeedRpm : 0.0f;
}

float SpeedLoop_GetErrorRpm(const SpeedLoop_Ctx_t *ptCtx)
{
    return (ptCtx != NULL) ? PID_GetError(&ptCtx->tPid) : 0.0f;
}

bool SpeedLoop_IsEnabled(const SpeedLoop_Ctx_t *ptCtx)
{
    return (ptCtx != NULL) ? ptCtx->bEnabled : false;
}

bool SpeedLoop_IsFault(const SpeedLoop_Ctx_t *ptCtx)
{
    return (ptCtx != NULL) ? ptCtx->bOverSpeedFault : false;
}

