/**
 ******************************************************************************
 * @file    My_Speed_Loop.c
 * @author  猴子爱编程
 * @version V2.0.0 (1st-Order LADRC Speed Outer Loop Edition)
 * @date    2026-11-26
 * @brief   BLDC电机转速闭环控制模块源文件（速度外环：一阶LADRC自抗扰控制，输出目标电流mA）
 * @note    编码格式：UTF-8（ARM Compiler 5 严格零警告版本；不直接依赖任何外设头文件）
 ******************************************************************************
 */

#include "My_Speed_Loop.h"
#include "LADRC.h"
#include <stddef.h>
#include <string.h>

/* ======================== 内部私有辅助函数 ================================ */

/**
 * @brief  单精度浮点数区间钳位辅助函数
 */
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

/* ======================== 对外控制接口实现 ================================ */

/**
 * @brief  初始化速度闭环控制器上下文及底层一阶 LADRC 参数
 */
void SpeedLoop_Init(SpeedLoop_Ctx_t *ptCtx, float fDtSec, float fMaxTargetRpm, float fMaxOutCurrentMa)
{
    if ((ptCtx == NULL) || (fDtSec <= 0.0f))
    {
        return;
    }

    /* 第 1 步：将整个上下文结构体内存清零 */
    memset(ptCtx, 0, sizeof(SpeedLoop_Ctx_t));

    /* 第 2 步：装载量程参数与默认保护配置 */
    ptCtx->fMaxTargetSpeedRpm  = (fMaxTargetRpm > 0.0f) ? fMaxTargetRpm : SPEED_LOOP_DEFAULT_MAX_RPM;
    ptCtx->fMaxOutputCurrentMa = (fMaxOutCurrentMa > 0.0f) ? fMaxOutCurrentMa : SPEED_LOOP_DEFAULT_MAX_CURR_MA;
    ptCtx->fOverSpeedLimitRpm  = SPEED_LOOP_DEFAULT_OS_FAULT_RPM;
    ptCtx->fRampStepRpmPerTick = SPEED_LOOP_DEFAULT_RAMP_RPM_TICK;
    ptCtx->fLpfAlpha           = SPEED_LOOP_DEFAULT_LPF_ALPHA;

    /* 第 3 步：初始化底层一阶 LADRC 控制器参数与输出限幅 */
    LADRC_Init(&ptCtx->tLadrc,
               SPEED_LOOP_DEFAULT_WC,
               SPEED_LOOP_DEFAULT_WO,
               SPEED_LOOP_DEFAULT_B0,
               ptCtx->fMaxOutputCurrentMa,
               0.0f);

    /* 第 4 步：设置物理控制周期 dt（秒） */
    LADRC_SetSampleTime(&ptCtx->tLadrc, fDtSec);
}

/**
 * @brief  使能或关闭速度闭环控制（状态翻转时自动复位 LESO 观测器状态，实现无冲击启停）
 */
void SpeedLoop_SetEnable(SpeedLoop_Ctx_t *ptCtx, bool bEnable)
{
    if (ptCtx == NULL)
    {
        return;
    }

    /* 安全互锁：若当前已触发软件超速保护锁存，禁止直接重新使能 */
    if (bEnable && ptCtx->bOverSpeedFault)
    {
        return;
    }

    if (ptCtx->bEnabled != bEnable)
    {
        if (!bEnable)
        {
            /* 关闭闭环：先置 false 阻止高频定时器中断更新，再复位观测器 */
            ptCtx->bEnabled          = false;
            ptCtx->fTargetSpeedRpm   = 0.0f;
            ptCtx->fRampedTargetRpm  = 0.0f;
            ptCtx->fFilteredSpeedRpm = 0.0f;
            ptCtx->fErrorRpm         = 0.0f;
            ptCtx->u8OsDebounceCnt   = 0U;
            ptCtx->fOutputCurrentMa  = 0.0f;
            LADRC_Reset(&ptCtx->tLadrc);
        }
        else
        {
            /* 开启闭环：先清零状态与观测器，最后再置位 bEnabled = true */
            ptCtx->fRampedTargetRpm  = 0.0f;
            ptCtx->fFilteredSpeedRpm = 0.0f;
            ptCtx->fErrorRpm         = 0.0f;
            ptCtx->u8OsDebounceCnt   = 0U;
            ptCtx->fOutputCurrentMa  = 0.0f;
            LADRC_Reset(&ptCtx->tLadrc);
            ptCtx->bEnabled          = true;
        }
    }
}

/**
 * @brief  设定目标机械转速 (单位：RPM)
 */
void SpeedLoop_SetTargetRpm(SpeedLoop_Ctx_t *ptCtx, float fTargetRpm)
{
    if (ptCtx == NULL)
    {
        return;
    }

    ptCtx->fTargetSpeedRpm = SpeedLoop_PrvClampF(fTargetRpm, 0.0f, ptCtx->fMaxTargetSpeedRpm);
}

/**
 * @brief  在线调整速度外环一阶 LADRC 核心参数 (wc, wo, b0)
 * @param  ptCtx: 速度环上下文结构体指针
 * @param  fWc:   控制器带宽 wc (rad/s，> 0)
 * @param  fWo:   观测器带宽 wo (rad/s，> 0，建议 3~5 倍 wc)
 * @param  fB0:   控制增益标称值 b0 (RPM / (s·mA)，> 0)
 * @retval 无
 */
void SpeedLoop_SetLadrcParams(SpeedLoop_Ctx_t *ptCtx, float fWc, float fWo, float fB0)
{
    if (ptCtx == NULL)
    {
        return;
    }
    LADRC_SetTunings(&ptCtx->tLadrc, fWc, fWo, fB0);
}

/**
 * @brief  兼容原 PID 调参接口（将 fKp 映射为 wc，fKi 映射为 wo，若 fKd > 0 则映射为 b0）
 */
void SpeedLoop_SetTunings(SpeedLoop_Ctx_t *ptCtx, float fKp, float fKi, float fKd)
{
    if (ptCtx == NULL)
    {
        return;
    }
    float fNewWc = (fKp > 0.1f) ? fKp : ptCtx->tLadrc.fWc;
    float fNewWo = (fKi > 0.1f) ? fKi : ptCtx->tLadrc.fWo;
    float fNewB0 = (fKd > 1e-4f) ? fKd : ptCtx->tLadrc.fB0;
    LADRC_SetTunings(&ptCtx->tLadrc, fNewWc, fNewWo, fNewB0);
}

/**
 * @brief  配置目标转速斜坡加减速速率与反馈转速一阶低通滤波系数
 */
void SpeedLoop_ConfigFilterAndRamp(SpeedLoop_Ctx_t *ptCtx, float fRampStepRpmTick, float fLpfAlpha)
{
    if (ptCtx == NULL)
    {
        return;
    }

    ptCtx->fRampStepRpmPerTick = (fRampStepRpmTick > 0.0f) ? fRampStepRpmTick : 0.0f;
    ptCtx->fLpfAlpha           = SpeedLoop_PrvClampF(fLpfAlpha, 0.05f, 1.0f);
}

/**
 * @brief  兼容原积分分离接口（LADRC 天然无积分器，保留接口兼容性）
 */
void SpeedLoop_SetIntegralSeparation(SpeedLoop_Ctx_t *ptCtx, float fSepThreshold)
{
    (void)ptCtx;
    (void)fSepThreshold;
}

/**
 * @brief  兼容原速度前馈接口（LADRC 内部 LESO 已实时估计总扰动，保留接口兼容性）
 */
void SpeedLoop_SetFeedforward(SpeedLoop_Ctx_t *ptCtx, float fKff)
{
    (void)ptCtx;
    (void)fKff;
}

/**
 * @brief  配置软件超速保护触发阈值
 */
void SpeedLoop_SetOverSpeedLimit(SpeedLoop_Ctx_t *ptCtx, float fFaultLimitRpm)
{
    if ((ptCtx == NULL) || (fFaultLimitRpm <= 0.0f))
    {
        return;
    }
    ptCtx->fOverSpeedLimitRpm = fFaultLimitRpm;
}

/**
 * @brief  清除软件超速保护锁存标志并复位控制器全部状态
 */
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
    ptCtx->fErrorRpm         = 0.0f;
    ptCtx->fOutputCurrentMa  = 0.0f;
    LADRC_Reset(&ptCtx->tLadrc);
}

/**
 * @brief  执行单次速度闭环一阶 LADRC 控制解算（核心周期调度函数）
 * @param  ptCtx:             速度环运行上下文结构体指针
 * @param  fFeedbackSpeedRpm: 当前霍尔测速模块返回的实时转速（单位：RPM）
 * @retval float              计算得到的目标母线回路电流（单位：mA，范围：0.0f ~ fMaxOutputCurrentMa）
 */
float SpeedLoop_Update(SpeedLoop_Ctx_t *ptCtx, float fFeedbackSpeedRpm)
{
    if (ptCtx == NULL)
    {
        return 0.0f;
    }

    /* 第 1 步：规范化反馈转速幅值（单向调速下剔除异常负值） */
    float fCleanMeasRpm = (fFeedbackSpeedRpm > 0.0f) ? fFeedbackSpeedRpm : 0.0f;

    /* 第 2 步：霍尔实测转速轻度一阶 IIR 滤波（起步首次测得有效转速时直通防滞后） */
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
        ptCtx->fErrorRpm        = 0.0f;
        ptCtx->fOutputCurrentMa = 0.0f;
        return 0.0f;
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
            ptCtx->fErrorRpm        = 0.0f;
            ptCtx->fOutputCurrentMa = 0.0f;
            LADRC_Reset(&ptCtx->tLadrc);
            return 0.0f;
        }
    }
    else
    {
        ptCtx->u8OsDebounceCnt = 0U;
    }

    /* 第 5 步：目标转速斜坡加减速规划 */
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

    /* 第 6 步：零目标转速快速停机处理（清零 LESO 状态防止滑行阶段残留正输出） */
    if ((ptCtx->fTargetSpeedRpm <= 0.0f) && (ptCtx->fRampedTargetRpm <= 0.0f))
    {
        LADRC_Reset(&ptCtx->tLadrc);
        ptCtx->fErrorRpm        = 0.0f;
        ptCtx->fOutputCurrentMa = 0.0f;
        return 0.0f;
    }

    /* 第 7 步：记录跟踪误差并调用底层【一阶 LADRC】执行闭环解算 */
    ptCtx->fErrorRpm       = ptCtx->fRampedTargetRpm - ptCtx->fFilteredSpeedRpm;
    float fRawOutCurrentMa = LADRC_Compute(&ptCtx->tLadrc, ptCtx->fRampedTargetRpm, ptCtx->fFilteredSpeedRpm);

    /* 第 8 步：输出安全钳位，作为电流内环的目标电流给定 */
    ptCtx->fOutputCurrentMa = SpeedLoop_PrvClampF(fRawOutCurrentMa, 0.0f, ptCtx->fMaxOutputCurrentMa);

    return ptCtx->fOutputCurrentMa;
}

/* ======================== 只读状态查询接口实现 ============================ */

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

float SpeedLoop_GetEstimatedSpeedRpm(const SpeedLoop_Ctx_t *ptCtx)
{
    return (ptCtx != NULL) ? LADRC_GetTrackedState(&ptCtx->tLadrc) : 0.0f;
}

float SpeedLoop_GetDisturbance(const SpeedLoop_Ctx_t *ptCtx)
{
    return (ptCtx != NULL) ? LADRC_GetTotalDisturbance(&ptCtx->tLadrc) : 0.0f;
}

float SpeedLoop_GetErrorRpm(const SpeedLoop_Ctx_t *ptCtx)
{
    return (ptCtx != NULL) ? ptCtx->fErrorRpm : 0.0f;
}

bool SpeedLoop_IsEnabled(const SpeedLoop_Ctx_t *ptCtx)
{
    return (ptCtx != NULL) ? ptCtx->bEnabled : false;
}

bool SpeedLoop_IsFault(const SpeedLoop_Ctx_t *ptCtx)
{
    return (ptCtx != NULL) ? ptCtx->bOverSpeedFault : false;
}

