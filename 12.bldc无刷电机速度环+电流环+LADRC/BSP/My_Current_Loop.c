/**
 ******************************************************************************
 * @file    My_Current_Loop.c
 * @author  猴子爱编程
 * @version V2.0.0 (Positional PI + Vbus/Back-EMF/Resistance Feedforward Edition)
 * @date    2026-11-26
 * @brief   BLDC电机单向母线回路电流闭环控制模块源文件（电流内环：复合前馈+位置式PI，输出PWM CCR）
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

/* ======================== 对外控制接口实现 ================================ */

/**
 * @brief  初始化电流闭环控制器上下文、物理前馈参数及底层位置式PI参数
 */
void CurrentLoop_Init(CurrentLoop_Ctx_t *ptCtx, float fDtSec, uint16_t u16MaxCcr, float fMaxTargetMa)
{
    if ((ptCtx == NULL) || (fDtSec <= 0.0f))
    {
        return;
    }

    /* 第 1 步：整体清零上下文结构体 */
    memset(ptCtx, 0, sizeof(CurrentLoop_Ctx_t));

    /* 第 2 步：装载量程参数、默认保护配置与物理前馈参数 */
    ptCtx->u16MaxOutputCcr     = (u16MaxCcr > 0U) ? u16MaxCcr : CURR_LOOP_DEFAULT_MAX_CCR;
    ptCtx->fMaxTargetCurrentMa = (fMaxTargetMa > 0.0f) ? fMaxTargetMa : CURR_LOOP_DEFAULT_MAX_TARGET_MA;
    ptCtx->fOverCurrentLimitMa = CURR_LOOP_DEFAULT_OC_FAULT_MA;
    ptCtx->fRampStepMaPerTick  = CURR_LOOP_DEFAULT_RAMP_MA_TICK;
    ptCtx->fLpfAlpha           = CURR_LOOP_DEFAULT_LPF_ALPHA;

    ptCtx->bFeedforwardEn      = true;
    ptCtx->fKeMvPerRpm         = CURR_LOOP_DEFAULT_KE_MV_RPM;
    ptCtx->fPhaseRes2xOhm      = CURR_LOOP_DEFAULT_2RS_OHM;
    ptCtx->fNominalVbusMv      = CURR_LOOP_DEFAULT_VBUS_MV;

    /* 第 3 步：初始化底层位置式 PI 控制器 */
    float fOutMax   = (float)ptCtx->u16MaxOutputCcr;
    float fIntLimit = CurrentLoop_PrvCalcIntegralLimit(ptCtx->u16MaxOutputCcr, CURR_LOOP_DEFAULT_KI);

    PID_Init(&ptCtx->tPid,
             CURR_LOOP_DEFAULT_KP,
             CURR_LOOP_DEFAULT_KI,
             0.0f,
             fOutMax,
             0.0f,
             fIntLimit);

    /* 第 4 步：显式配置为位置式模式并设置物理控制周期 dt */
    PID_SetMode(&ptCtx->tPid, PID_MODE_POSITIONAL);
    PID_SetSampleTime(&ptCtx->tPid, fDtSec);
}

/**
 * @brief  使能或关闭电流闭环控制（状态翻转时自动复位位置式积分器，实现无冲击启停）
 */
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

/**
 * @brief  设定目标母线回路电流 (单位：mA)
 */
void CurrentLoop_SetTargetMa(CurrentLoop_Ctx_t *ptCtx, float fTargetMa)
{
    if (ptCtx == NULL)
    {
        return;
    }

    ptCtx->fTargetCurrentMa = CurrentLoop_PrvClampF(fTargetMa, 0.0f, ptCtx->fMaxTargetCurrentMa);
}

/**
 * @brief  在线调整电流环位置式 PI 参数
 */
void CurrentLoop_SetTunings(CurrentLoop_Ctx_t *ptCtx, float fKp, float fKi)
{
    if (ptCtx == NULL)
    {
        return;
    }

    float fSafeKp = (fKp >= 0.0f) ? fKp : 0.0f;
    float fSafeKi = (fKi >= 0.0f) ? fKi : 0.0f;

    PID_SetTunings(&ptCtx->tPid, fSafeKp, fSafeKi, 0.0f);

    float fNewIntLimit         = CurrentLoop_PrvCalcIntegralLimit(ptCtx->u16MaxOutputCcr, fSafeKi);
    ptCtx->tPid.integral_limit = fNewIntLimit;
    ptCtx->tPid.integral       = CurrentLoop_PrvClampF(ptCtx->tPid.integral, -fNewIntLimit, fNewIntLimit);
}

/**
 * @brief  配置母线电压与反电动势物理前馈参数
 * @param  ptCtx:       电流环上下文结构体指针
 * @param  fKeMvPerRpm: 线反电动势常数 Ke (单位：mV / RPM，>= 0)
 * @param  f2RsOhm:     两相串联绕组电阻 2*Rs (单位：Ω，>= 0)
 * @param  bEnable:     true-使能物理前馈；false-关闭前馈退化为纯位置式PI
 * @retval 无
 */
void CurrentLoop_SetFeedforwardParams(CurrentLoop_Ctx_t *ptCtx, float fKeMvPerRpm, float f2RsOhm, bool bEnable)
{
    if (ptCtx == NULL)
    {
        return;
    }

    ptCtx->fKeMvPerRpm    = (fKeMvPerRpm >= 0.0f) ? fKeMvPerRpm : 0.0f;
    ptCtx->fPhaseRes2xOhm = (f2RsOhm >= 0.0f) ? f2RsOhm : 0.0f;
    ptCtx->bFeedforwardEn = bEnable;
}

/**
 * @brief  配置目标电流斜坡变化速率与反馈电流一阶低通滤波系数
 */
void CurrentLoop_ConfigFilterAndRamp(CurrentLoop_Ctx_t *ptCtx, float fRampStepMaTick, float fLpfAlpha)
{
    if (ptCtx == NULL)
    {
        return;
    }

    ptCtx->fRampStepMaPerTick = (fRampStepMaTick > 0.0f) ? fRampStepMaTick : 0.0f;
    ptCtx->fLpfAlpha          = CurrentLoop_PrvClampF(fLpfAlpha, 0.05f, 1.0f);
}

/**
 * @brief  配置软件过流保护触发阈值
 */
void CurrentLoop_SetOverCurrentLimit(CurrentLoop_Ctx_t *ptCtx, float fFaultLimitMa)
{
    if ((ptCtx == NULL) || (fFaultLimitMa <= 0.0f))
    {
        return;
    }
    ptCtx->fOverCurrentLimitMa = fFaultLimitMa;
}

/**
 * @brief  清除软件过流保护锁存标志并复位控制器全部状态
 */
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
    PID_Reset(&ptCtx->tPid);
}

/**
 * @brief  执行单次电流闭环【物理前馈 + 位置式PI】复合控制解算
 * @param  ptCtx:              电流环运行上下文结构体指针
 * @param  fFeedbackCurrentMa: 当前实测等效母线回路电流 Ic（单位：mA）
 * @param  fBusVoltageMv:      当前实测直流母线电压 Vbus（单位：mV）
 * @param  fSpeedRpm:          当前实测机械转速（单位：RPM）
 * @retval uint16_t            计算得到的目标 PWM 比较值 CCR（范围：0 ~ u16MaxOutputCcr）
 */
uint16_t CurrentLoop_Update(CurrentLoop_Ctx_t *ptCtx, float fFeedbackCurrentMa, float fBusVoltageMv, float fSpeedRpm)
{
    if (ptCtx == NULL)
    {
        return 0U;
    }

    /* 第 1 步：规范化反馈电流幅值 */
    float fCleanMeasMa = (fFeedbackCurrentMa > 0.0f) ? fFeedbackCurrentMa : 0.0f;

    /* 第 2 步：可选反馈电流一阶 IIR 低通滤波 */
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

    /* 第 3 步：闭环使能与软件过流锁存门控检查 */
    if ((!ptCtx->bEnabled) || ptCtx->bOverCurrentFault)
    {
        ptCtx->u16OutputCcr = 0U;
        return 0U;
    }

    /* 第 4 步：软件过流保护检测 */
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
            PID_Reset(&ptCtx->tPid);
            return 0U;
        }
    }
    else
    {
        ptCtx->u8OcDebounceCnt = 0U;
    }

    /* 第 5 步：目标电流斜坡限速规划（串级模式下由 SetMode_SwitchTo 关闭斜坡消除滞后） */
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

    /* 第 6 步：零目标电流快速关断与防负积分积累处理 */
    if (ptCtx->fRampedTargetMa <= 0.0f)
    {
        PID_Reset(&ptCtx->tPid);
        ptCtx->u16OutputCcr = 0U;
        return 0U;
    }

    /* 第 7 步：计算【反电动势 + 电阻压降 + 母线电压归一化】物理前馈 CCR，并与位置式 PI 叠加 */
    float fMaxCcrF = (float)ptCtx->u16MaxOutputCcr;
    float fFfCcr   = 0.0f;

    if (ptCtx->bFeedforwardEn)
    {
        float fSafeVbusMv = (fBusVoltageMv >= CURR_LOOP_MIN_VALID_VBUS_MV)
                            ? fBusVoltageMv
                            : ptCtx->fNominalVbusMv;
        float fCleanRpm   = (fSpeedRpm > 0.0f) ? fSpeedRpm : 0.0f;
        float fBemfMv     = ptCtx->fKeMvPerRpm * fCleanRpm;
        float fResistMv   = ptCtx->fPhaseRes2xOhm * ptCtx->fRampedTargetMa;

        fFfCcr = ((fBemfMv + fResistMv) / fSafeVbusMv) * fMaxCcrF;
        fFfCcr = CurrentLoop_PrvClampF(fFfCcr, 0.0f, fMaxCcrF);
    }

    float fPiCcr     = PID_Compute(&ptCtx->tPid, ptCtx->fRampedTargetMa, ptCtx->fFilteredCurrMa);
    float fRawOutCcr = fFfCcr + fPiCcr;

    /* 第 8 步：输出安全钳位与带 ±0.25f 滞回死区的四舍五入定点化 */
    float fClampedCcr = CurrentLoop_PrvClampF(fRawOutCcr, 0.0f, fMaxCcrF);
    float fPrevCcrF   = (float)ptCtx->u16OutputCcr;
    if ((fClampedCcr > (fPrevCcrF + 0.75f)) || (fClampedCcr < (fPrevCcrF - 0.75f)))
    {
        ptCtx->u16OutputCcr = (uint16_t)(fClampedCcr + 0.5f);
    }

    return ptCtx->u16OutputCcr;
}

/* ======================== 只读状态查询接口实现 ============================ */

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

