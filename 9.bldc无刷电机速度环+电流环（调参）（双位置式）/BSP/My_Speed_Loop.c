/**
 ******************************************************************************
 * @file    My_Speed_Loop.c
 * @author  猴子爱编程
 * @version V1.0.1
 * @date    2026-11-16
 * @brief   BLDC电机转速闭环控制模块源文件（低耦合硬件无关设计，输出目标电流mA）
 * @details
 * ============================================================================
 * 【速度闭环核心控制流程说明】
 * ============================================================================
 * 1. 参数与状态初始化 (SpeedLoop_Init)：
 *    - 校验硬件定时器传入的物理控制周期 fDtSec (> 0)，清零上下文状态，设置最大允许目标转速
 *      及最大输出电流限幅；
 *    - 根据 MaxCurrentMa / Ki 自动折算位置式 PID 积分器状态上限，并启用积分分离，
 *      防止大阶跃起步时积分器过度累积导致超调。
 * 2. 无冲击启停管理 (SpeedLoop_SetEnable)：
 *    - 仅在使能状态实际翻转时复位斜坡目标、转速滤波历史与底层 PID 积分器，并通过先关使能后清零/
 *      先清零后开使能的顺序避免高频定时器中断抢占竞态；若处于软件超速锁存态则禁止直接使能。
 * 3. 周期性闭环解算 (SpeedLoop_Update)：
 *    - 步骤1：实测转速单向规范化（剔除异常负值）；
 *    - 步骤2：霍尔测速一阶 IIR 低通滤波（平滑低速 60° 换相周期测速量化抖动）；
 *    - 步骤3：使能与超速故障锁存门控检查；
 *    - 步骤4：连续多拍软件超速保护检测与故障自锁；
 *    - 步骤5：目标转速斜坡加减速规划（限制加速率，使内环电流平稳爬升）；
 *    - 步骤6：零目标转速快速停机与防负积分积累处理；
 *    - 步骤7：调用底层位置式 PID 计算目标母线回路电流（单位：mA）；
 *    - 步骤8：安全限幅输出 [0.0f, fMaxOutputCurrentMa]，供内环 CurrentLoop_SetTargetMa() 使用。
 * ============================================================================
 * @note    编码格式：UTF-8（ARM Compiler 5 严格零警告版本；不直接依赖任何外设头文件）
 ******************************************************************************
 */

#include "My_Speed_Loop.h" /* 引入本模块头文件（上下文结构体定义与对外接口声明） */
#include <stddef.h>        /* 引入标准空指针宏 NULL */
#include <string.h>        /* 引入内存操作函数 memset()，用于结构体整体清零 */

/* ======================== 内部私有辅助函数 ================================ */

/**
 * @brief  单精度浮点数区间钳位辅助函数
 * @param  fVal: 待限幅的原始浮点数值
 * @param  fMin: 允许的最小下限值
 * @param  fMax: 允许的最大上限值
 * @retval float 钳位后的合法浮点数值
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

/**
 * @brief  根据最大输出电流上限与积分系数 Ki 计算物理量纲一致的积分器状态上限
 * @param  fMaxOutCurrentMa: 速度环最大输出电流限幅（单位：mA）
 * @param  fKi:              当前设定的积分系数 Ki
 * @retval float             适配 PID_Controller::integral_limit 的积分状态上限值
 */
static float SpeedLoop_PrvCalcIntegralLimit(float fMaxOutCurrentMa, float fKi)
{
    if (fKi > 1e-6f)
    {
        return (fMaxOutCurrentMa / fKi); /* 最大积分输出 = Ki * integral_limit = fMaxOutCurrentMa */
    }
    return fMaxOutCurrentMa;
}

/* ======================== 对外控制接口实现 ================================ */

/**
 * @brief  初始化速度闭环控制器上下文及底层位置式PID参数
 * @param  ptCtx:            速度环运行上下文结构体指针
 * @param  fDtSec:           速度环实际调用周期（单位：秒，必须 > 0.0f，如 TIM7 4分频 200us 调用传 0.0002f）
 * @param  fMaxTargetRpm:    允许设定的最大目标转速上限（单位：RPM，如 5000.0f）
 * @param  fMaxOutCurrentMa: 速度环最大输出目标电流上限（单位：mA，如 2000.0f）
 * @retval 无
 */
void SpeedLoop_Init(SpeedLoop_Ctx_t *ptCtx, float fDtSec, float fMaxTargetRpm, float fMaxOutCurrentMa)
{
    /* 防御性校验：空指针或非法控制周期直接拒绝初始化（控制器保持未使能安全态） */
    if ((ptCtx == NULL) || (fDtSec <= 0.0f))
    {
        return;
    }

    /* 第 1 步：将整个上下文结构体内存清零，确保使能标志、故障标志、目标值及历史缓存全部处于安全初始态 */
    memset(ptCtx, 0, sizeof(SpeedLoop_Ctx_t));

    /* 第 2 步：装载参数与默认保护配置 */
    ptCtx->fMaxTargetSpeedRpm  = (fMaxTargetRpm > 0.0f) ? fMaxTargetRpm : SPEED_LOOP_DEFAULT_MAX_RPM;
    ptCtx->fMaxOutputCurrentMa = (fMaxOutCurrentMa > 0.0f) ? fMaxOutCurrentMa : SPEED_LOOP_DEFAULT_MAX_CURR_MA;
    ptCtx->fOverSpeedLimitRpm  = SPEED_LOOP_DEFAULT_OS_FAULT_RPM;
    ptCtx->fRampStepRpmPerTick = SPEED_LOOP_DEFAULT_RAMP_RPM_TICK;
    ptCtx->fLpfAlpha           = SPEED_LOOP_DEFAULT_LPF_ALPHA;

    /* 第 3 步：计算与 Ki 匹配的积分器状态限幅，并初始化底层位置式 PID 控制器 */
    float fIntLimit = SpeedLoop_PrvCalcIntegralLimit(ptCtx->fMaxOutputCurrentMa, SPEED_LOOP_DEFAULT_KI);

    PID_Init(&ptCtx->tPid,
             SPEED_LOOP_DEFAULT_KP,      /* 比例系数 Kp：误差立即响应增益 (mA/RPM) */
             SPEED_LOOP_DEFAULT_KI,      /* 积分系数 Ki：消除稳态转速静差 */
             SPEED_LOOP_DEFAULT_KD,      /* 微分系数 Kd：默认设为 0 避免放大低速霍尔测速量化噪声 */
             ptCtx->fMaxOutputCurrentMa, /* 控制器输出上限：对应内环最大允许目标电流 (mA) */
             0.0f,                       /* 控制器输出下限：单向调速输出最低为 0.0f mA */
             fIntLimit);                 /* 积分状态限幅：保证 Ki * integral <= fMaxOutputCurrentMa */

    /* 第 4 步：设置物理控制周期 dt（秒）与默认积分分离阈值 */
    PID_SetSampleTime(&ptCtx->tPid, fDtSec);
    PID_SetIntegralSeparation(&ptCtx->tPid, SPEED_LOOP_DEFAULT_INT_SEP_RPM);
}

/**
 * @brief  使能或关闭速度闭环控制（状态翻转时自动复位积分器，实现无冲击平滑启停）
 * @param  ptCtx:   速度环运行上下文结构体指针
 * @param  bEnable: true-使能速度闭环; false-关闭速度闭环并复位输出电流为 0mA
 * @retval 无
 */
void SpeedLoop_SetEnable(SpeedLoop_Ctx_t *ptCtx, bool bEnable)
{
    if (ptCtx == NULL)
    {
        return;
    }

    /* 安全互锁：若当前已触发软件超速保护锁存，禁止直接重新使能，必须先调用 SpeedLoop_ClearFault() 确认清除 */
    if (bEnable && ptCtx->bOverSpeedFault)
    {
        return;
    }

    /* 仅当目标使能状态与当前状态不同时才执行状态切换，防止主循环重复调用时反复清空正常积分 */
    if (ptCtx->bEnabled != bEnable)
    {
        if (!bEnable)
        {
            /* 关闭闭环：必须先将 bEnabled 置 false 阻止高频定时器中断继续执行更新，再复位内部状态 */
            ptCtx->bEnabled          = false;
            ptCtx->fTargetSpeedRpm   = 0.0f;
            ptCtx->fRampedTargetRpm  = 0.0f;
            ptCtx->fFilteredSpeedRpm = 0.0f;
            ptCtx->u8OsDebounceCnt   = 0U;
            ptCtx->fOutputCurrentMa  = 0.0f;
            PID_Reset(&ptCtx->tPid);
        }
        else
        {
            /* 开启闭环：必须先清零所有历史缓存与 PID 积分器，最后再置位 bEnabled = true 允许中断接入 */
            ptCtx->fRampedTargetRpm  = 0.0f;
            ptCtx->fFilteredSpeedRpm = 0.0f;
            ptCtx->u8OsDebounceCnt   = 0U;
            ptCtx->fOutputCurrentMa  = 0.0f;
            PID_Reset(&ptCtx->tPid);
            ptCtx->bEnabled          = true;
        }
    }
}

/**
 * @brief  设定目标机械转速 (单位：RPM)
 * @param  ptCtx:      速度环运行上下文结构体指针
 * @param  fTargetRpm: 期望设定的目标转速（单位：RPM，如 1800.0f）
 * @retval 无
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
 * @brief  在线调整速度环 PID 参数（自动同步重算积分状态限幅，防止参数切换过冲）
 * @param  ptCtx: 速度环运行上下文结构体指针
 * @param  fKp:   新的比例系数 Kp（>= 0）
 * @param  fKi:   新的积分系数 Ki（>= 0）
 * @param  fKd:   新的微分系数 Kd（>= 0）
 * @retval 无
 */
void SpeedLoop_SetTunings(SpeedLoop_Ctx_t *ptCtx, float fKp, float fKi, float fKd)
{
    if (ptCtx == NULL)
    {
        return;
    }

    float fSafeKp = (fKp >= 0.0f) ? fKp : 0.0f;
    float fSafeKi = (fKi >= 0.0f) ? fKi : 0.0f;
    float fSafeKd = (fKd >= 0.0f) ? fKd : 0.0f;

    PID_SetTunings(&ptCtx->tPid, fSafeKp, fSafeKi, fSafeKd);

    float fNewIntLimit         = SpeedLoop_PrvCalcIntegralLimit(ptCtx->fMaxOutputCurrentMa, fSafeKi);
    ptCtx->tPid.integral_limit = fNewIntLimit;
    ptCtx->tPid.integral       = SpeedLoop_PrvClampF(ptCtx->tPid.integral, -fNewIntLimit, fNewIntLimit);
}

/**
 * @brief  配置目标转速斜坡加减速速率与反馈转速一阶低通滤波系数
 * @param  ptCtx:            速度环运行上下文结构体指针
 * @param  fRampStepRpmTick: 每控制周期允许的目标转速最大变化步长（RPM/拍；<=0 表示关闭斜坡直接阶跃）
 * @param  fLpfAlpha:        反馈转速一阶低通滤波系数（范围 0.05f ~ 1.0f；1.0f 表示直通不额外滤波）
 * @retval 无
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
 * @brief  配置积分分离阈值
 * @param  ptCtx:         速度环运行上下文结构体指针
 * @param  fSepThreshold: 积分分离转速误差阈值（单位：RPM，<=0 表示关闭）
 * @retval 无
 */
void SpeedLoop_SetIntegralSeparation(SpeedLoop_Ctx_t *ptCtx, float fSepThreshold)
{
    if (ptCtx == NULL)
    {
        return;
    }
    PID_SetIntegralSeparation(&ptCtx->tPid, fSepThreshold);
}

/**
 * @brief  配置速度前馈系数
 * @param  ptCtx: 速度环运行上下文结构体指针
 * @param  fKff:  速度前馈增益（单位：mA / RPM，>= 0）
 * @retval 无
 */
void SpeedLoop_SetFeedforward(SpeedLoop_Ctx_t *ptCtx, float fKff)
{
    if (ptCtx == NULL)
    {
        return;
    }
    float fSafeKff = (fKff >= 0.0f) ? fKff : 0.0f;
    PID_SetFeedforward(&ptCtx->tPid, fSafeKff);
}

/**
 * @brief  配置软件超速保护触发阈值
 * @param  ptCtx:         速度环运行上下文结构体指针
 * @param  fFaultLimitRpm: 软件超速保护阈值（单位：RPM，必须 > 0）
 * @retval 无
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
 * @param  ptCtx: 速度环运行上下文结构体指针
 * @retval 无
 */
void SpeedLoop_ClearFault(SpeedLoop_Ctx_t *ptCtx)
{
    if (ptCtx == NULL)
    {
        return;
    }

    ptCtx->bEnabled          = false; /* 先确保处于安全失能态 */
    ptCtx->bOverSpeedFault   = false; /* 清除超速故障锁存标志 */
    ptCtx->u8OsDebounceCnt   = 0U;    /* 清零超速消抖计数器 */
    ptCtx->fTargetSpeedRpm   = 0.0f;  /* 清零目标转速 */
    ptCtx->fRampedTargetRpm  = 0.0f;  /* 清零斜坡转速 */
    ptCtx->fFilteredSpeedRpm = 0.0f;  /* 清零滤波转速缓存 */
    ptCtx->fOutputCurrentMa  = 0.0f;  /* 清零输出目标电流 */
    PID_Reset(&ptCtx->tPid);            /* 复位底层 PID 内部状态 */
}

/**
 * @brief  执行单次速度闭环控制解算（核心周期调度函数）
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

    /* 第 1 步：规范化反馈转速幅值 */
    float fCleanMeasRpm = (fFeedbackSpeedRpm > 0.0f) ? fFeedbackSpeedRpm : 0.0f;

    /* 第 2 步：霍尔实测转速一阶 IIR 低通滤波 */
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

    /* 第 4 步：软件超速保护检测（连续 SPEED_LOOP_OS_DEBOUNCE_TICKS 拍超限才触发） */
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
            PID_Reset(&ptCtx->tPid);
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

    /* 第 6 步：零目标转速快速停机与防负积分积累处理 */
    if ((ptCtx->fTargetSpeedRpm <= 0.0f) && (ptCtx->fRampedTargetRpm <= 0.0f))
    {
        PID_Reset(&ptCtx->tPid);
        ptCtx->fOutputCurrentMa = 0.0f;
        return 0.0f;
    }

    /* 第 7 步：调用底层位置式 PID 控制器执行核心闭环运算 */
    float fRawOutCurrentMa = PID_Compute(&ptCtx->tPid, ptCtx->fRampedTargetRpm, ptCtx->fFilteredSpeedRpm);

    /* 第 8 步：输出安全钳位 */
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


