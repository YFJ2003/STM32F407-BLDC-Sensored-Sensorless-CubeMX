/**
 ******************************************************************************
 * @file    My_Speed_Loop.c
 * @author  猴子爱编程
 * @version V1.1.0
 * @date    2026-11-16
 * @brief   BLDC电机转速闭环控制模块源文件（速度外环：增量式PI，输出目标电流mA）
 * @details
 * ============================================================================
 * 【速度外环增量式 PI 核心控制流程说明】
 * ============================================================================
 * 1. 参数与状态初始化 (SpeedLoop_Init)：
 *    - 校验硬件定时器传入的物理控制周期 fDtSec (> 0)，清零上下文状态，设置最大允许目标转速
 *      及最大输出电流限幅；
 *    - 初始化底层 PID 并显式切换为【增量式模式】(PID_MODE_INCREMENTAL)，关闭 D 项 (Kd = 0)，
 *      启用积分分离，防止大阶跃起步时积分增量过度累积导致超调；
 *    - 增量式 PI 的输出累加器 (tPid.accumulated) 由底层自动钳位在输出限幅内，无需额外折算
 *      integral_limit，且支持运行中无扰动在线修改 Kp / Ki。
 * 2. 无冲击启停管理 (SpeedLoop_SetEnable)：
 *    - 仅在使能状态实际翻转时复位斜坡目标、转速滤波历史与底层增量累加器，并通过“先关使能后清零 /
 *      先清零后开使能”的顺序避免高频定时器中断抢占竞态；若处于软件超速锁存态则禁止直接使能。
 * 3. 周期性闭环解算 (SpeedLoop_Update)：
 *    - 步骤1：实测转速单向规范化（剔除异常负值）；
 *    - 步骤2：霍尔测速一阶 IIR 低通滤波（平滑低速 60° 换相周期测速量化抖动，含零点截尾）；
 *    - 步骤3：使能与超速故障锁存门控检查；
 *    - 步骤4：连续多拍软件超速保护检测与故障自锁；
 *    - 步骤5：目标转速斜坡加减速规划（限制加速率，使内环电流给定平稳爬升）；
 *    - 步骤6：零目标转速快速停机与增量累加器清零处理（防止停机阶段残留正输出）；
 *    - 步骤7：调用底层增量式 PI 计算本拍电流增量 ΔI(k) 并累加限幅，得到目标母线电流（mA）；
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

/* ======================== 对外控制接口实现 ================================ */

/**
 * @brief  初始化速度闭环控制器上下文及底层增量式PI参数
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

    /* 第 3 步：初始化底层 PID 控制器参数 */
    PID_Init(&ptCtx->tPid,
             SPEED_LOOP_DEFAULT_KP,
             SPEED_LOOP_DEFAULT_KI,
             0.0f,
             ptCtx->fMaxOutputCurrentMa,
             0.0f,
             ptCtx->fMaxOutputCurrentMa);

    /* 第 4 步：显式切换速度外环工作模式为【增量式 PI】 */
    PID_SetMode(&ptCtx->tPid, PID_MODE_INCREMENTAL);

    /* 第 5 步：设置物理控制周期 dt（秒），并强制关闭增量式PI的积分分离以防大扰动死锁 */
    PID_SetSampleTime(&ptCtx->tPid, fDtSec);
    PID_SetIntegralSeparation(&ptCtx->tPid, 0.0f);
}
/**
 * @brief  使能或关闭速度闭环控制（状态翻转时自动复位增量累加器，实现无冲击平滑启停）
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

    /* 仅当目标使能状态与当前状态不同时才执行状态切换，防止主循环重复调用时反复清空正常输出累加值 */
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
            PID_Reset(&ptCtx->tPid); /* 清零增量累加器 accumulated 及历史误差队列 */
        }
        else
        {
            /* 开启闭环：必须先清零所有历史缓存与增量累加器，最后再置位 bEnabled = true 允许中断接入 */
            ptCtx->fRampedTargetRpm  = 0.0f;
            ptCtx->fFilteredSpeedRpm = 0.0f;
            ptCtx->u8OsDebounceCnt   = 0U;
            ptCtx->fOutputCurrentMa  = 0.0f;
            PID_Reset(&ptCtx->tPid); /* 清零增量累加器 accumulated 并将 initialized 置 0 以防首拍冲击 */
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
 * @brief  在线调整速度环增量式 PI 参数（直接更新增益，增量式算法天然无积分突跳）
 * @param  ptCtx: 速度环运行上下文结构体指针
 * @param  fKp:   新的比例系数 Kp（>= 0）
 * @param  fKi:   新的积分系数 Ki（>= 0）
 * @param  fKd:   保留形参以兼容调用接口，速度环纯PI模式下固定忽略并置 0.0f
 * @retval 无
 */
void SpeedLoop_SetTunings(SpeedLoop_Ctx_t *ptCtx, float fKp, float fKi, float fKd)
{
    (void)fKd; /* 显式消除 ARM Compiler 5 未使用形参警告，速度外环严格采用纯增量式 PI */

    if (ptCtx == NULL)
    {
        return;
    }

    float fSafeKp = (fKp >= 0.0f) ? fKp : 0.0f;
    float fSafeKi = (fKi >= 0.0f) ? fKi : 0.0f;

    /* 增量式 PI 的历史输出保存在 tPid.accumulated 中，修改 Kp/Ki 仅影响后续增量 Δu，不会产生输出阶跃 */
    PID_SetTunings(&ptCtx->tPid, fSafeKp, fSafeKi, 0.0f);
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
 * @note   速度外环采用增量式PI，底层累加器自带输出钳位抗饱和；若在增量模式下启用积分分离，
 *         大扰动掉速且 Δe=0 时会导致 Δu=0 死锁，因此增量模式下强制保持关闭 (0.0f)
 */
void SpeedLoop_SetIntegralSeparation(SpeedLoop_Ctx_t *ptCtx, float fSepThreshold)
{
    (void)fSepThreshold;
    if (ptCtx == NULL)
    {
        return;
    }
    PID_SetIntegralSeparation(&ptCtx->tPid, 0.0f);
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
    PID_Reset(&ptCtx->tPid);            /* 复位底层增量式PI内部状态 */
}

/**
 * @brief  执行单次速度闭环增量式PI控制解算（核心周期调度函数）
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

    /* 第 2 步：霍尔实测转速一阶 IIR 低通滤波（平滑换相周期量化台阶，起步首次测得有效转速时直通防滞后） */
    if ((ptCtx->fLpfAlpha >= 0.999f) || ((ptCtx->fFilteredSpeedRpm <= 0.0f) && (fCleanMeasRpm > 0.0f)))
    {
        ptCtx->fFilteredSpeedRpm = fCleanMeasRpm;
    }
    else
    {
        ptCtx->fFilteredSpeedRpm += ptCtx->fLpfAlpha * (fCleanMeasRpm - ptCtx->fFilteredSpeedRpm);
        if ((fCleanMeasRpm <= 0.0f) && (ptCtx->fFilteredSpeedRpm < 0.5f))
        {
            ptCtx->fFilteredSpeedRpm = 0.0f; /* 停机归零截尾，消除指数衰减拖尾 */
        }
    }

    /* 第 3 步：闭环使能与软件超速锁存门控检查 */
    if ((!ptCtx->bEnabled) || ptCtx->bOverSpeedFault)
    {
        ptCtx->fOutputCurrentMa = 0.0f;
        return 0.0f;
    }

    /* 第 4 步：软件超速保护检测（连续 SPEED_LOOP_OS_DEBOUNCE_TICKS 拍超限才触发，抗传感器毛刺） */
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

    /* 第 5 步：目标转速斜坡加减速规划（限制加速率，使电流内环给定平滑爬升） */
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

    /* 第 6 步：零目标转速快速停机处理（主动清零增量累加器，防止滑行减速阶段残留正电流给定） */
    if ((ptCtx->fTargetSpeedRpm <= 0.0f) && (ptCtx->fRampedTargetRpm <= 0.0f))
    {
        PID_Reset(&ptCtx->tPid);
        ptCtx->fOutputCurrentMa = 0.0f;
        return 0.0f;
    }

    /* 第 7 步：调用底层【增量式 PI】执行核心闭环运算
     *          ΔI(k) = Kp*[e(k)-e(k-1)] + Ki*e(k)*dt
     *          I_ref(k) = Clamp(accumulated + ΔI(k), -ff, MaxCurr - ff) + ff */
    float fRawOutCurrentMa = PID_Compute(&ptCtx->tPid, ptCtx->fRampedTargetRpm, ptCtx->fFilteredSpeedRpm);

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


