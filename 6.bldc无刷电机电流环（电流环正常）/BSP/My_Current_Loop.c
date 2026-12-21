/**
 ******************************************************************************
 * @file    My_Current_Loop.c
 * @author  猴子爱编程
 * @version V1.1.0
 * @date    2026-11-16
 * @brief   BLDC电机单向母线回路电流闭环控制模块源文件（电流内环：位置式PI，输出PWM CCR）
 * @details
 * ============================================================================
 * 【电流内环位置式 PI 核心控制流程说明】
 * ============================================================================
 * 1. 参数与状态初始化 (CurrentLoop_Init)：
 *    - 校验硬件定时器传入的物理控制周期 fDtSec (> 0)，清零上下文状态，设置最大输出 CCR 上限
 *      及最大允许目标电流；
 *    - 初始化底层 PID 并显式配置为【位置式模式】(PID_MODE_POSITIONAL)，关闭 D 项 (Kd = 0)；
 *    - 根据 MaxCcr / Ki 自动折算位置式 PI 积分器状态上限 (integral_limit)，配合底层遇限削弱
 *      抗饱和机制，防止母线压降或堵转时积分器深度饱和。
 * 2. 无冲击启停管理 (CurrentLoop_SetEnable)：
 *    - 仅在使能状态实际翻转时复位斜坡目标、滤波历史与底层位置式积分器，并通过“先关使能后清零 /
 *      先清零后开使能”的顺序避免高频定时器中断抢占竞态；若处于软件过流锁存态则禁止直接使能。
 * 3. 周期性闭环解算 (CurrentLoop_Update)：
 *    - 步骤1：反馈电流单向规范化（剔除采样运放微弱负向零漂）；
 *    - 步骤2：可选一阶 IIR 低通滤波（alpha=1.0 时直通无相位滞后，含停机归零截尾）；
 *    - 步骤3：使能与过流故障锁存门控检查；
 *    - 步骤4：连续多拍软件过流保护检测与故障自锁；
 *    - 步骤5：目标电流斜坡限速规划（抑制阶跃电流冲击；串级联调时可按需调大或关闭）；
 *    - 步骤6：零目标电流快速关断（主动清零位置式积分器，防止电感续流期间累积负积分导致下次启动延迟）；
 *    - 步骤7：调用底层位置式 PI 计算目标 CCR 浮点控制量；
 *    - 步骤8：安全限幅与带 ±0.25f 滞回死区的四舍五入定点化，输出 uint16_t 定时器比较值。
 * ============================================================================
 * @note    编码格式：UTF-8（ARM Compiler 5 严格零警告版本；不直接依赖任何外设头文件）
 ******************************************************************************
 */

#include "My_Current_Loop.h" /* 引入本模块头文件（上下文结构体定义与对外接口声明） */
#include <stddef.h>          /* 引入标准空指针宏 NULL */
#include <string.h>          /* 引入内存操作函数 memset()，用于结构体整体清零 */

/* ======================== 内部私有辅助函数 ================================ */

/**
 * @brief  单精度浮点数区间钳位辅助函数
 * @param  fVal: 待限幅的原始浮点数值
 * @param  fMin: 允许的最小下限值
 * @param  fMax: 允许的最大上限值
 * @retval float 钳位后的合法浮点数值
 */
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
/**
 * @brief  根据PWM输出上限与积分系数 Ki 计算物理量纲一致的位置式积分器状态上限
 * @param  u16MaxCcr: PWM定时器比较值CCR上限（如 4200）
 * @param  fKi:       当前设定的积分系数 Ki
 * @retval float      适配 PID_Controller::integral_limit 的积分状态上限值
 */
static float CurrentLoop_PrvCalcIntegralLimit(uint16_t u16MaxCcr, float fKi)
{
    float fMaxOut = (float)u16MaxCcr;
    if (fKi > 1e-6f)// 防止除零或除以极小数导致积分限幅异常
    {
        return (fMaxOut / fKi); /* 保证最大积分输出 Ki * integral_limit = MaxCcr */
    }
    return fMaxOut;
}


/* ======================== 对外控制接口实现 ================================ */

/**
 * @brief  初始化电流闭环控制器上下文及底层位置式PI参数
 * @param  ptCtx:        电流环运行上下文结构体指针
 * @param  fDtSec:       电流环实际调用周期（单位：秒，必须 > 0.0f，如 TIM7 50us 调用则传 0.00005f）
 * @param  u16MaxCcr:    PWM输出比较值上限（如 TIM1 满周期 4200）
 * @param  fMaxTargetMa: 允许设定的最大目标回路电流上限（单位：mA，如 5000.0f）
 * @retval 无
 */
void CurrentLoop_Init(CurrentLoop_Ctx_t *ptCtx, float fDtSec, uint16_t u16MaxCcr, float fMaxTargetMa)
{
    /* 防御性校验：空指针或非法控制周期直接拒绝初始化（控制器保持未使能安全态） */
    if ((ptCtx == NULL) || (fDtSec <= 0.0f))
    {
        return;
    }

    /* 第 1 步：将整个上下文结构体内存清零，确保使能标志、故障标志、目标值及历史缓存全部处于安全初始态 */
    memset(ptCtx, 0, sizeof(CurrentLoop_Ctx_t));

    /* 第 2 步：装载量程参数与默认保护配置 */
    ptCtx->u16MaxOutputCcr     = (u16MaxCcr > 0U) ? u16MaxCcr : CURR_LOOP_DEFAULT_MAX_CCR;
    ptCtx->fMaxTargetCurrentMa = (fMaxTargetMa > 0.0f) ? fMaxTargetMa : CURR_LOOP_DEFAULT_MAX_TARGET_MA;
    ptCtx->fOverCurrentLimitMa = CURR_LOOP_DEFAULT_OC_FAULT_MA;
    ptCtx->fRampStepMaPerTick  = CURR_LOOP_DEFAULT_RAMP_MA_TICK;
    ptCtx->fLpfAlpha           = CURR_LOOP_DEFAULT_LPF_ALPHA;

    /* 第 3 步：计算与 Ki 匹配的积分器状态限幅，并初始化底层位置式 PI 控制器 */
    float fOutMax   = (float)ptCtx->u16MaxOutputCcr;
    float fIntLimit = CurrentLoop_PrvCalcIntegralLimit(ptCtx->u16MaxOutputCcr, CURR_LOOP_DEFAULT_KI);

    PID_Init(&ptCtx->tPid,
             CURR_LOOP_DEFAULT_KP, /* 比例系数 Kp：电流偏差即时响应增益 (CCR/mA) */
             CURR_LOOP_DEFAULT_KI, /* 积分系数 Ki：建立稳态反电势+电阻压降占空比基准 (CCR/(mA·s)) */
             0.0f,                 /* 微分系数 Kd：电流环含PWM开关纹波，位置式PI固定关闭微分设为 0.0f */
             fOutMax,              /* 控制器输出上限：对应最大PWM占空比 CCR */
             0.0f,                 /* 控制器输出下限：单向回路电流驱动最低为 0 CCR */
             fIntLimit);           /* 积分状态限幅：保证 Ki * integral <= MaxCcr，防止积分深度饱和 */

    /* 第 4 步：显式配置电流内环工作模式为【位置式 PI】，并复位内部状态 */
    PID_SetMode(&ptCtx->tPid, PID_MODE_POSITIONAL);

    /* 第 5 步：设置底层 PID 的物理控制周期 dt（秒），使积分项按硬件定时器真实物理时间累加 */
    PID_SetSampleTime(&ptCtx->tPid, fDtSec);
}

/**
 * @brief  使能或关闭电流闭环控制（状态翻转时自动复位位置式积分器，实现无冲击平滑启停）
 * @param  ptCtx:   电流环运行上下文结构体指针
 * @param  bEnable: true-使能电流闭环; false-关闭电流闭环并复位输出为0
 * @retval 无
 */
void CurrentLoop_SetEnable(CurrentLoop_Ctx_t *ptCtx, bool bEnable)
{
    if (ptCtx == NULL)
    {
        return;
    }

    /* 安全互锁：若当前已触发软件过流保护锁存，禁止直接重新使能，必须先调用 CurrentLoop_ClearFault() 确认清除 */
    if (bEnable && ptCtx->bOverCurrentFault)
    {
        return;
    }

    /* 仅当目标使能状态与当前状态不同时才执行状态切换，防止主循环重复调用时反复清空正常积分 */
    if (ptCtx->bEnabled != bEnable)
    {
        if (!bEnable)
        {
            /* 关闭闭环：必须先将 bEnabled 置 false 阻止高频定时器中断继续执行更新，再复位内部状态 */
            ptCtx->bEnabled         = false;
            ptCtx->fTargetCurrentMa = 0.0f;
            ptCtx->fRampedTargetMa  = 0.0f;
            ptCtx->fFilteredCurrMa  = 0.0f;
            ptCtx->u8OcDebounceCnt  = 0U;
            ptCtx->u16OutputCcr     = 0U;
            PID_Reset(&ptCtx->tPid); /* 清零位置式积分器 integral 及历史队列 */
        }
        else
        {
            /* 开启闭环：必须先清零所有历史缓存与位置式积分器，最后再置位 bEnabled = true 允许中断接入 */
            ptCtx->fRampedTargetMa = 0.0f;
            ptCtx->fFilteredCurrMa = 0.0f;
            ptCtx->u8OcDebounceCnt = 0U;
            ptCtx->u16OutputCcr    = 0U;
            PID_Reset(&ptCtx->tPid); /* 清零位置式积分器 integral，确保从 0 占空比平滑软启动 */
            ptCtx->bEnabled        = true;
        }
    }
}

/**
 * @brief  设定目标母线回路电流 (单位：mA)（设置BLDC电流内环的目标电流，并对目标电流进行限幅，防止设定值超过允许范围。）
 * @param  ptCtx:     电流环运行上下文结构体指针
 * @param  fTargetMa: 期望设定的目标回路电流（单位：mA，如 1200.0f 表示 1.2A）
 * @retval 无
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
 * @brief  在线调整电流环位置式 PI 参数（自动同步重算积分状态限幅，防止参数切换过冲）
 * @param  ptCtx: 电流环运行上下文结构体指针
 * @param  fKp:   新的比例系数 Kp（>= 0）
 * @param  fKi:   新的积分系数 Ki（>= 0）
 * @retval 无
 */
void CurrentLoop_SetTunings(CurrentLoop_Ctx_t *ptCtx, float fKp, float fKi)
{
    if (ptCtx == NULL)
    {
        return;
    }

    float fSafeKp = (fKp >= 0.0f) ? fKp : 0.0f;
    float fSafeKi = (fKi >= 0.0f) ? fKi : 0.0f;

    /* 更新位置式 PI 增益（Kd 固定保持 0.0f） */
    PID_SetTunings(&ptCtx->tPid, fSafeKp, fSafeKi, 0.0f);

    /* 位置式 PI 必须同步更新 integral_limit 并钳位现有 integral，防止调大 Ki 时积分输出瞬间暴涨 */
    float fNewIntLimit         = CurrentLoop_PrvCalcIntegralLimit(ptCtx->u16MaxOutputCcr, fSafeKi);
    ptCtx->tPid.integral_limit = fNewIntLimit;
    ptCtx->tPid.integral       = CurrentLoop_PrvClampF(ptCtx->tPid.integral, -fNewIntLimit, fNewIntLimit);
}

/**
 * @brief  配置目标电流斜坡变化速率与反馈电流一阶低通滤波系数
 * @param  ptCtx:           电流环运行上下文结构体指针
 * @param  fRampStepMaTick: 每控制周期允许的目标电流最大变化步长（mA/拍；<=0 表示关闭斜坡直接阶跃）
 * @param  fLpfAlpha:       反馈电流一阶低通滤波系数（范围 0.05f ~ 1.0f；1.0f 表示直通不额外滤波）
 * @retval 无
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
 * @param  ptCtx:         电流环运行上下文结构体指针
 * @param  fFaultLimitMa: 软件过流保护阈值（单位：mA，必须 > 0）
 * @retval 无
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
 * @param  ptCtx: 电流环运行上下文结构体指针
 * @retval 无
 */
void CurrentLoop_ClearFault(CurrentLoop_Ctx_t *ptCtx)
{
    if (ptCtx == NULL)
    {
        return;
    }

    ptCtx->bEnabled          = false; /* 先确保处于安全失能态 */
    ptCtx->bOverCurrentFault = false; /* 清除过流故障锁存标志 */
    ptCtx->u8OcDebounceCnt   = 0U;    /* 清零过流消抖计数器 */
    ptCtx->fTargetCurrentMa  = 0.0f;  /* 清零目标电流 */
    ptCtx->fRampedTargetMa   = 0.0f;  /* 清零斜坡电流 */
    ptCtx->fFilteredCurrMa   = 0.0f;  /* 清零滤波电流历史缓存，防止残留故障大电流影响重启 */
    ptCtx->u16OutputCcr      = 0U;    /* 清零输出 CCR */
    PID_Reset(&ptCtx->tPid);          /* 复位底层位置式PI内部状态 */
}


/**
 * @brief  执行单次电流闭环位置式PI控制解算（核心周期调度函数）
 * @param  ptCtx:              电流环运行上下文结构体指针
 * @param  fFeedbackCurrentMa: 当前实测等效母线回路电流 Ic（单位：mA）
 * @retval uint16_t            计算得到的目标 PWM 比较值 CCR（范围：0 ~ u16MaxOutputCcr）
 */
uint16_t CurrentLoop_Update(CurrentLoop_Ctx_t *ptCtx, float fFeedbackCurrentMa)
{
    if (ptCtx == NULL)
    {
        return 0U;
    }

    /* 第 1 步：规范化反馈电流幅值（单向母线回路电流物理上 >= 0，剔除运放微弱负零漂） */
    float fCleanMeasMa = (fFeedbackCurrentMa > 0.0f) ? fFeedbackCurrentMa : 0.0f;

    /* 第 2 步：可选反馈电流一阶 IIR 低通滤波（默认 alpha=1.0f 直通无相位滞后） */
    if ((ptCtx->fLpfAlpha >= 0.999f) || ((ptCtx->fFilteredCurrMa <= 0.0f) && (fCleanMeasMa > 0.0f)))
    {
        ptCtx->fFilteredCurrMa = fCleanMeasMa;
    }
    else
    {
        ptCtx->fFilteredCurrMa += ptCtx->fLpfAlpha * (fCleanMeasMa - ptCtx->fFilteredCurrMa);
        if ((fCleanMeasMa <= 0.0f) && (ptCtx->fFilteredCurrMa < 1.0f))
        {
            ptCtx->fFilteredCurrMa = 0.0f; /* 零电流归零截尾，防止滤波指数拖尾残留虚电流 */
        }
    }

    /* 第 3 步：闭环使能与软件过流锁存门控检查 */
    if ((!ptCtx->bEnabled) || ptCtx->bOverCurrentFault)
    {
        ptCtx->u16OutputCcr = 0U;
        return 0U;
    }

    /* 第 4 步：软件过流保护检测（连续 CURR_LOOP_OC_DEBOUNCE_TICKS 拍超限才触发，过滤换相尖峰） */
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

    /* 第 5 步：目标电流斜坡限速规划（抑制阶跃电流冲击） */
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

    /* 第 6 步：零目标电流快速关断与防负积分积累处理（防止电感续流期间产生负积分拖慢下次启动） */
    if (ptCtx->fRampedTargetMa <= 0.0f)
    {
        PID_Reset(&ptCtx->tPid);
        ptCtx->u16OutputCcr = 0U;
        return 0U;
    }

    /* 第 7 步：调用底层【位置式 PI】控制器执行核心闭环运算
     *          CCR(k) = Kp*e(k) + Ki*Σ[e(k)*dt] + Kff*I_ref(k) */
    float fRawOutCcr = PID_Compute(&ptCtx->tPid, ptCtx->fRampedTargetMa, ptCtx->fFilteredCurrMa);

    /* 第 8 步：输出安全钳位与带 ±0.25f 滞回死区的四舍五入定点化（消除临界点 1-tick PWM 抖动） */
    float fClampedCcr = CurrentLoop_PrvClampF(fRawOutCcr, 0.0f, (float)ptCtx->u16MaxOutputCcr);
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
























