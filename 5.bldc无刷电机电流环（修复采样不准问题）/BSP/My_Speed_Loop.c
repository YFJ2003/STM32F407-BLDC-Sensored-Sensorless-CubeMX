/**
 ******************************************************************************
 * @file    My_Speed_Loop.c
 * @author  猴子爱编程
 * @version V1.0.0
 * @date    2026-11-16
 * @brief   BLDC电机转速闭环控制模块源文件（低耦合硬件无关设计，输出目标电流mA）
 * @details
 * ============================================================================
 * 【速度闭环核心控制流程说明】
 * ============================================================================
 * 1. 参数与状态初始化 (SpeedLoop_Init)：
 *    - 清零上下文状态，设置控制周期 dt(秒)、最大允许目标转速及最大输出电流限幅；
 *    - 根据 MaxCurrentMa / Ki 自动折算位置式 PID 积分器状态上限，并启用积分分离，
 *      防止大阶跃起步时积分器过度累积导致超调。
 * 2. 无冲击启停管理 (SpeedLoop_SetEnable)：
 *    - 仅在使能状态实际翻转时复位斜坡目标、转速滤波历史与底层 PID 积分器，确保启动无冲击、
 *      关断无残留；若处于软件超速锁存态则禁止直接使能。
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
 * @note   【代码用处】将输入浮点数限制在 [fMin, fMax] 闭区间内，防止参数越界或电流指令超限。
 *         【应该在哪使用】仅限本文件内部由目标转速限幅、调参限幅及输出电流限幅逻辑调用。
 * @param  fVal: 待限幅的原始浮点数值
 * @param  fMin: 允许的最小下限值
 * @param  fMax: 允许的最大上限值
 * @retval float 钳位后的合法浮点数值
 */
static inline float SpeedLoop_PrvClampF(float fVal, float fMin, float fMax)
{
    if (fVal > fMax) /* 若输入值超过上限，直接钳位返回上限值 */
    {
        return fMax;
    }
    if (fVal < fMin) /* 若输入值低于下限，直接钳位返回下限值 */
    {
        return fMin;
    }
    return fVal; /* 处于合法区间内，原样返回 */
}

/**
 * @brief  根据最大输出电流上限与积分系数 Ki 计算物理量纲一致的积分器状态上限
 * @note   【代码用处】在 PID.c 位置式算法中，pid->integral 存储的是 Σ(error * dt)（单位：RPM·s），
 *         最终 I 项输出为 (Ki * pid->integral)（单位：mA）。为保证积分项最大贡献不超过
 *         fMaxOutCurrentMa，必须将 integral_limit 设为 (MaxCurrentMa / Ki)，避免积分深度饱和。
 *         【应该在哪使用】仅限本文件内部在 SpeedLoop_Init() 和 SpeedLoop_SetTunings() 中调用。
 * @param  fMaxOutCurrentMa: 速度环最大输出电流限幅（单位：mA）
 * @param  fKi:              当前设定的积分系数 Ki
 * @retval float             适配 PID_Controller::integral_limit 的积分状态上限值
 */
static float SpeedLoop_PrvCalcIntegralLimit(float fMaxOutCurrentMa, float fKi)
{
    if (fKi > 1e-6f) /* 保护判断：仅当 Ki 大于极小正阈值时执行除法，防止除零异常 */
    {
        return (fMaxOutCurrentMa / fKi); /* 最大积分输出 = Ki * integral_limit = fMaxOutCurrentMa */
    }
    return fMaxOutCurrentMa; /* 当 Ki 为 0（纯比例控制）时，返回默认上限值兜底 */
}

/* ======================== 对外控制接口实现 ================================ */

/**
 * @brief  初始化速度闭环控制器上下文及底层位置式PID参数
 * @note   【代码用处】清零全部历史运行状态，装载控制周期、转速上限、电流输出限幅、默认斜坡与滤波参数，
 *         并完成底层 PID 控制器初始化、积分分离与采样周期配置。
 *         【应该在哪使用】系统上电初始化阶段，在启动电机或开启速度闭环前调用一次。
 * @param  ptCtx:            速度环运行上下文结构体指针
 * @param  fDtSec:           速度环实际调用周期（单位：秒，如 TIM6 1ms 中断调用则传 0.001f；<=0 时用默认值）
 * @param  fMaxTargetRpm:    允许设定的最大目标转速上限（单位：RPM，如 5000.0f）
 * @param  fMaxOutCurrentMa: 速度环最大输出目标电流上限（单位：mA，如 3000.0f）
 * @retval 无
 */
void SpeedLoop_Init(SpeedLoop_Ctx_t *ptCtx, float fDtSec, float fMaxTargetRpm, float fMaxOutCurrentMa)
{
    if (ptCtx == NULL) /* 防御性空指针检查：防止传入无效指针导致硬件 HardFault */
    {
        return;
    }

    /* 第 1 步：将整个上下文结构体内存清零，确保使能标志、故障标志、目标值及历史缓存全部处于安全初始态 */
    memset(ptCtx, 0, sizeof(SpeedLoop_Ctx_t));

    /* 第 2 步：校验输入参数合法性并装载默认保护与规划配置 */
    float fValidDt             = (fDtSec > 0.0f) ? fDtSec : SPEED_LOOP_DEFAULT_DT_S;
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
    PID_SetSampleTime(&ptCtx->tPid, fValidDt);
    PID_SetIntegralSeparation(&ptCtx->tPid, SPEED_LOOP_DEFAULT_INT_SEP_RPM);
}

/**
 * @brief  使能或关闭速度闭环控制（状态翻转时自动复位积分器，实现无冲击平滑启停）
 * @note   【代码用处】控制速度环的投入与退出；切入闭环时从 0 重新斜坡起步，退出闭环时同步清零目标与输出。
 *         【应该在哪使用】在电机准备进入速度闭环调速时传 true，在停机或切回开环/纯电流模式时传 false。
 * @param  ptCtx:   速度环运行上下文结构体指针
 * @param  bEnable: true-使能速度闭环; false-关闭速度闭环并复位输出电流为 0mA
 * @retval 无
 */
void SpeedLoop_SetEnable(SpeedLoop_Ctx_t *ptCtx, bool bEnable)
{
    if (ptCtx == NULL) /* 空指针保护 */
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
        ptCtx->bEnabled          = bEnable; /* 更新使能标志位 */
        ptCtx->fRampedTargetRpm  = 0.0f;    /* 清零内部斜坡目标，使每次使能都从 0 RPM 平稳加速 */
        ptCtx->fFilteredSpeedRpm = 0.0f;    /* 清零转速滤波历史缓存 */
        ptCtx->u8OsDebounceCnt   = 0U;      /* 清零超速连续确认计数器 */
        ptCtx->fOutputCurrentMa  = 0.0f;    /* 立即将输出目标电流缓存清零 */
        PID_Reset(&ptCtx->tPid);            /* 重置底层 PID 的积分累加值、误差及历史采样记录 */

        if (!bEnable) /* 若为关闭速度闭环操作 */
        {
            ptCtx->fTargetSpeedRpm = 0.0f; /* 同步将用户目标转速清零，防止下次误使能时直接带载突跳 */
        }
    }
}

/**
 * @brief  设定目标机械转速 (单位：RPM)
 * @note   【代码用处】更新期望跟踪的电机转速目标值，并自动限制在 [0, fMaxTargetSpeedRpm] 安全区间内。
 *         【应该在哪使用】在按键调速、电位器调速或上位机指令解析中调用。
 * @param  ptCtx:      速度环运行上下文结构体指针
 * @param  fTargetRpm: 期望设定的目标转速（单位：RPM，如 1800.0f）
 * @retval 无
 */
void SpeedLoop_SetTargetRpm(SpeedLoop_Ctx_t *ptCtx, float fTargetRpm)
{
    if (ptCtx == NULL) /* 空指针保护 */
    {
        return;
    }

    /* 将用户输入的目标转速安全钳位在 [0.0f, ptCtx->fMaxTargetSpeedRpm] 范围内 */
    ptCtx->fTargetSpeedRpm = SpeedLoop_PrvClampF(fTargetRpm, 0.0f, ptCtx->fMaxTargetSpeedRpm);
}

/**
 * @brief  在线调整速度环 PID 参数（自动同步重算积分状态限幅，防止参数切换过冲）
 * @note   【代码用处】支持在调试或运行期间动态修改 Kp、Ki、Kd，同时按新的 Ki 重新折算 integral_limit
 *         并对当前已累积的 integral 进行防越界钳位。
 *         【应该在哪使用】上位机在线调参或根据不同转速段增益调度时调用。
 * @param  ptCtx: 速度环运行上下文结构体指针
 * @param  fKp:   新的比例系数 Kp（>= 0）
 * @param  fKi:   新的积分系数 Ki（>= 0）
 * @param  fKd:   新的微分系数 Kd（>= 0）
 * @retval 无
 */
void SpeedLoop_SetTunings(SpeedLoop_Ctx_t *ptCtx, float fKp, float fKi, float fKd)
{
    if (ptCtx == NULL) /* 空指针保护 */
    {
        return;
    }

    float fSafeKp = (fKp >= 0.0f) ? fKp : 0.0f; /* 钳位保护：防止误传入负数导致正反馈失控 */
    float fSafeKi = (fKi >= 0.0f) ? fKi : 0.0f; /* 钳位保护：积分系数不允许为负 */
    float fSafeKd = (fKd >= 0.0f) ? fKd : 0.0f; /* 钳位保护：微分系数不允许为负 */

    /* 更新底层 PID 控制器的 Kp、Ki 与 Kd */
    PID_SetTunings(&ptCtx->tPid, fSafeKp, fSafeKi, fSafeKd);

    /* 根据新的 Ki 重新计算积分状态上限，并立即对现有积分器状态执行双向限幅，避免调大 Ki 时输出突跳 */
    float fNewIntLimit         = SpeedLoop_PrvCalcIntegralLimit(ptCtx->fMaxOutputCurrentMa, fSafeKi);
    ptCtx->tPid.integral_limit = fNewIntLimit;
    ptCtx->tPid.integral       = SpeedLoop_PrvClampF(ptCtx->tPid.integral, -fNewIntLimit, fNewIntLimit);
}

/**
 * @brief  配置目标转速斜坡加减速速率与反馈转速一阶低通滤波系数
 * @note   【代码用处】允许外部按需调整加减速软硬度及霍尔测速信号的平滑度。
 *         【应该在哪使用】初始化配置阶段，或做转速阶跃响应测试需要关闭斜坡（传 0）时调用。
 * @param  ptCtx:            速度环运行上下文结构体指针
 * @param  fRampStepRpmTick: 每控制周期允许的目标转速最大变化步长（RPM/拍；<=0 表示关闭斜坡直接阶跃）
 * @param  fLpfAlpha:        反馈转速一阶低通滤波系数（范围 0.05f ~ 1.0f；1.0f 表示直通不额外滤波）
 * @retval 无
 */
void SpeedLoop_ConfigFilterAndRamp(SpeedLoop_Ctx_t *ptCtx, float fRampStepRpmTick, float fLpfAlpha)
{
    if (ptCtx == NULL) /* 空指针保护 */
    {
        return;
    }

    ptCtx->fRampStepRpmPerTick = (fRampStepRpmTick > 0.0f) ? fRampStepRpmTick : 0.0f; /* <=0 时关闭斜坡限制 */
    ptCtx->fLpfAlpha           = SpeedLoop_PrvClampF(fLpfAlpha, 0.05f, 1.0f);        /* 限制滤波系数在合理有效区间 */
}

/**
 * @brief  配置积分分离阈值
 * @note   【代码用处】设定仅当 |error| <= fSepThreshold 时才进行积分累加，防止起步大误差引发严重超调。
 *         【应该在哪使用】初始化配置阶段或调参优化动态响应时调用。
 * @param  ptCtx:         速度环运行上下文结构体指针
 * @param  fSepThreshold: 积分分离转速误差阈值（单位：RPM，<=0 表示关闭）
 * @retval 无
 */
void SpeedLoop_SetIntegralSeparation(SpeedLoop_Ctx_t *ptCtx, float fSepThreshold)
{
    if (ptCtx == NULL) /* 空指针保护 */
    {
        return;
    }
    PID_SetIntegralSeparation(&ptCtx->tPid, fSepThreshold);
}

/**
 * @brief  配置速度前馈系数
 * @note   【代码用处】根据电机空载阻尼特性设置前馈电流，使目标转速变化时前馈分量立即补偿机械阻力，
 *         减轻积分器负担。
 *         【应该在哪使用】空载标定出“转速-空载电流”比例关系后配置调用。
 * @param  ptCtx: 速度环运行上下文结构体指针
 * @param  fKff:  速度前馈增益（单位：mA / RPM，>= 0）
 * @retval 无
 */
void SpeedLoop_SetFeedforward(SpeedLoop_Ctx_t *ptCtx, float fKff)
{
    if (ptCtx == NULL) /* 空指针保护 */
    {
        return;
    }
    float fSafeKff = (fKff >= 0.0f) ? fKff : 0.0f;
    PID_SetFeedforward(&ptCtx->tPid, fSafeKff);
}

/**
 * @brief  配置软件超速保护触发阈值
 * @note   【代码用处】设置连续超速保护的转速门限值（单位：RPM）。
 *         【应该在哪使用】系统初始化阶段根据电机最高允许机械转速设置。
 * @param  ptCtx:         速度环运行上下文结构体指针
 * @param  fFaultLimitRpm: 软件超速保护阈值（单位：RPM，必须 > 0）
 * @retval 无
 */
void SpeedLoop_SetOverSpeedLimit(SpeedLoop_Ctx_t *ptCtx, float fFaultLimitRpm)
{
    if ((ptCtx == NULL) || (fFaultLimitRpm <= 0.0f)) /* 忽略空指针与非正数阈值 */
    {
        return;
    }
    ptCtx->fOverSpeedLimitRpm = fFaultLimitRpm; /* 更新软件超速保护门限 */
}

/**
 * @brief  清除软件超速保护锁存标志并复位控制器全部状态
 * @note   【代码用处】在排查完超速原因后解除软件保护锁存，控制器保持失能归零态等待重新使能。
 *         【应该在哪使用】用户按下故障复位按键或发送复位指令时调用。
 * @param  ptCtx: 速度环运行上下文结构体指针
 * @retval 无
 */
void SpeedLoop_ClearFault(SpeedLoop_Ctx_t *ptCtx)
{
    if (ptCtx == NULL) /* 空指针保护 */
    {
        return;
    }

    ptCtx->bOverSpeedFault   = false; /* 清除超速故障锁存标志 */
    ptCtx->u8OsDebounceCnt   = 0U;    /* 清零超速消抖计数器 */
    ptCtx->bEnabled          = false; /* 保持安全失能态，防止解除故障瞬间意外带电启动 */
    ptCtx->fTargetSpeedRpm   = 0.0f;  /* 清零目标转速 */
    ptCtx->fRampedTargetRpm  = 0.0f;  /* 清零斜坡转速 */
    ptCtx->fFilteredSpeedRpm = 0.0f;  /* 清零滤波转速缓存 */
    ptCtx->fOutputCurrentMa  = 0.0f;  /* 清零输出目标电流 */
    PID_Reset(&ptCtx->tPid);            /* 复位底层 PID 内部状态 */
}

/**
 * @brief  执行单次速度闭环控制解算（核心周期调度函数）
 * @note   【代码用处】完成霍尔转速滤波、超速检测、目标斜坡规划、零目标停机复位及 PID 闭环计算，
 *         输出可直接传递给电流环 CurrentLoop_SetTargetMa() 的目标母线回路电流 (mA)。
 *         【应该在哪使用】在固定周期控制任务（如 TIM6 1ms 中断）中调用，调用周期必须与
 *         SpeedLoop_Init() 传入的 fDtSec 保持一致。
 * @param  ptCtx:             速度环运行上下文结构体指针
 * @param  fFeedbackSpeedRpm: 当前霍尔测速模块返回的实时转速（单位：RPM）
 * @retval float              计算得到的目标母线回路电流（单位：mA，范围：0.0f ~ fMaxOutputCurrentMa）
 */
float SpeedLoop_Update(SpeedLoop_Ctx_t *ptCtx, float fFeedbackSpeedRpm)
{
    if (ptCtx == NULL) /* 防御性空指针检查 */
    {
        return 0.0f;
    }

    /* 第 1 步：规范化反馈转速幅值
     *         单向调速环转速幅值 >= 0，将任何异常负值钳位为 0.0f（旋转方向由 BLDC_CtrlSetDirection 管理） */
    float fCleanMeasRpm = (fFeedbackSpeedRpm > 0.0f) ? fFeedbackSpeedRpm : 0.0f;

    /* 第 2 步：霍尔实测转速一阶 IIR 低通滤波
     *         平滑低速阶段 60° 电角度换相测速周期的量化脉动；首次非零测速直接赋初值以消除起步延迟 */
    if ((ptCtx->fLpfAlpha >= 0.999f) || ((ptCtx->fFilteredSpeedRpm <= 0.0f) && (fCleanMeasRpm > 0.0f)))
    {
        ptCtx->fFilteredSpeedRpm = fCleanMeasRpm;
    }
    else
    {
        ptCtx->fFilteredSpeedRpm += ptCtx->fLpfAlpha * (fCleanMeasRpm - ptCtx->fFilteredSpeedRpm);
        if ((fCleanMeasRpm <= 0.0f) && (ptCtx->fFilteredSpeedRpm < 0.5f))
        {
            ptCtx->fFilteredSpeedRpm = 0.0f; /* 停机归零截断，防止指数衰减拖尾残留微小数 */
        }
    }

    /* 第 3 步：闭环使能与软件超速锁存门控检查
     *         若未使能或已锁存超速故障，强制输出 0.0f mA 并立即返回 */
    if ((!ptCtx->bEnabled) || ptCtx->bOverSpeedFault)
    {
        ptCtx->fOutputCurrentMa = 0.0f;
        return 0.0f;
    }

    /* 第 4 步：软件超速保护检测（连续 SPEED_LOOP_OS_DEBOUNCE_TICKS 拍超限才触发）
     *         采用多拍确认机制既能躲避霍尔信号偶发干扰，又能在飞车失控时 5ms 内快速切断电流指令 */
    if (ptCtx->fFilteredSpeedRpm >= ptCtx->fOverSpeedLimitRpm)
    {
        ptCtx->u8OsDebounceCnt++;                                   /* 累加连续超限拍数 */
        if (ptCtx->u8OsDebounceCnt >= SPEED_LOOP_OS_DEBOUNCE_TICKS) /* 达到连续确认次数阈值 */
        {
            ptCtx->bOverSpeedFault  = true;  /* 置位软件超速故障锁存标志 */
            ptCtx->bEnabled         = false; /* 强制关闭速度闭环使能 */
            ptCtx->fTargetSpeedRpm  = 0.0f;  /* 清零设定目标转速 */
            ptCtx->fRampedTargetRpm = 0.0f;  /* 清零内部斜坡目标 */
            ptCtx->fOutputCurrentMa = 0.0f;  /* 立即将输出目标电流归零 */
            PID_Reset(&ptCtx->tPid);         /* 复位 PID 积分与历史误差 */
            return 0.0f;                     /* 返回 0.0f mA 切断力矩输出 */
        }
    }
    else
    {
        ptCtx->u8OsDebounceCnt = 0U; /* 转速回落至安全阈值以下，清零超速计数 */
    }

    /* 第 5 步：目标转速斜坡加减速规划
     *         使内部实际跟踪目标 fRampedTargetRpm 按 fRampStepRpmPerTick 步长平滑逼近 fTargetSpeedRpm，
     *         避免速度大幅阶跃导致电流内环长时间饱和 */
    if (ptCtx->fRampStepRpmPerTick <= 0.0f)
    {
        /* 斜坡步长 <= 0 时禁用斜坡限制，直接阶跃跟踪目标转速（适用于阶跃响应性能测试） */
        ptCtx->fRampedTargetRpm = ptCtx->fTargetSpeedRpm;
    }
    else
    {
        float fDiff = ptCtx->fTargetSpeedRpm - ptCtx->fRampedTargetRpm; /* 计算目标转速差值 */
        if (fDiff > ptCtx->fRampStepRpmPerTick)
        {
            ptCtx->fRampedTargetRpm += ptCtx->fRampStepRpmPerTick; /* 目标加速：按最大加速度递增 */
        }
        else if (fDiff < -ptCtx->fRampStepRpmPerTick)
        {
            ptCtx->fRampedTargetRpm -= ptCtx->fRampStepRpmPerTick; /* 目标减速：按最大减速度递减 */
        }
        else
        {
            ptCtx->fRampedTargetRpm = ptCtx->fTargetSpeedRpm; /* 剩余差值不足一步，直接对齐目标转速 */
        }
    }

    /* 第 6 步：零目标转速快速停机与防负积分积累处理
     *         当目标转速与斜坡转速均已降至 0 RPM 时，主动重置 PID 积分器并直接输出 0.0f mA，
     *         避免惯性滑行期间（actual > 0, target = 0）持续累积负积分导致下次起步延迟 */
    if ((ptCtx->fTargetSpeedRpm <= 0.0f) && (ptCtx->fRampedTargetRpm <= 0.0f))
    {
        PID_Reset(&ptCtx->tPid);         /* 清零积分器，保证下次从 0 起步无延迟 */
        ptCtx->fOutputCurrentMa = 0.0f;  /* 输出目标电流归零 */
        return 0.0f;
    }

    /* 第 7 步：调用底层位置式 PID 控制器执行核心闭环运算
     *         根据当前斜坡目标转速 fRampedTargetRpm 与滤波实测转速 fFilteredSpeedRpm 计算目标电流 (mA) */
    float fRawOutCurrentMa = PID_Compute(&ptCtx->tPid, ptCtx->fRampedTargetRpm, ptCtx->fFilteredSpeedRpm);

    /* 第 8 步：输出安全钳位，保证传递给电流内环的目标电流严格处于 [0.0f, fMaxOutputCurrentMa] 区间 */
    ptCtx->fOutputCurrentMa = SpeedLoop_PrvClampF(fRawOutCurrentMa, 0.0f, ptCtx->fMaxOutputCurrentMa);

    return ptCtx->fOutputCurrentMa; /* 返回本拍最终目标母线回路电流 (mA) */
}

/* ======================== 只读状态查询接口实现 ============================ */

/**
 * @brief  获取当前速度环最终输出的目标母线回路电流 (单位：mA)
 * @note   【代码用处】供外部模块或遥测任务随时查询当前外环输出的电流给定值。
 *         【应该在哪使用】VOFA+ 遥测发送或状态监控时按需调用。
 * @param  ptCtx: 速度环运行上下文结构体只读指针
 * @retval float 当前输出目标电流 (单位：mA，指针为空时安全返回 0.0f)
 */
float SpeedLoop_GetOutputCurrentMa(const SpeedLoop_Ctx_t *ptCtx)
{
    return (ptCtx != NULL) ? ptCtx->fOutputCurrentMa : 0.0f;
}

/**
 * @brief  获取当前经过斜坡规划后的实际跟踪目标转速 (单位：RPM)
 * @note   【代码用处】读取当前拍正在跟踪的斜坡目标转速，便于在 VOFA+ 中对比目标曲线与实测曲线。
 *         【应该在哪使用】VOFA+ 遥测发送任务中按需调用。
 * @param  ptCtx: 速度环运行上下文结构体只读指针
 * @retval float 当前斜坡跟踪目标转速（单位：RPM，指针为空时安全返回 0.0f）
 */
float SpeedLoop_GetRampedTargetRpm(const SpeedLoop_Ctx_t *ptCtx)
{
    return (ptCtx != NULL) ? ptCtx->fRampedTargetRpm : 0.0f;
}

/**
 * @brief  获取当前经过低通滤波后的反馈转速 (单位：RPM)
 * @note   【代码用处】读取送入 PID 控制器的实际反馈转速值。
 *         【应该在哪使用】调试诊断或状态监控时按需调用。
 * @param  ptCtx: 速度环运行上下文结构体只读指针
 * @retval float 滤波后的反馈转速（单位：RPM，指针为空时安全返回 0.0f）
 */
float SpeedLoop_GetFilteredSpeedRpm(const SpeedLoop_Ctx_t *ptCtx)
{
    return (ptCtx != NULL) ? ptCtx->fFilteredSpeedRpm : 0.0f;
}

/**
 * @brief  获取当前速度环跟踪误差 (target - actual，单位：RPM)
 * @note   【代码用处】读取底层 PID 计算得到的当前拍转速误差值，用于评估稳态精度与动态超调。
 *         【应该在哪使用】PID 参数整定与性能分析时按需调用。
 * @param  ptCtx: 速度环运行上下文结构体只读指针
 * @retval float 当前转速跟踪误差（单位：RPM，指针为空时安全返回 0.0f）
 */
float SpeedLoop_GetErrorRpm(const SpeedLoop_Ctx_t *ptCtx)
{
    return (ptCtx != NULL) ? PID_GetError(&ptCtx->tPid) : 0.0f;
}

/**
 * @brief  查询速度闭环当前是否处于使能运行状态
 * @note   【代码用处】判断当前电机是否正由速度环外环闭环调速。
 *         【应该在哪使用】控制调度器判断当前处于开环、纯电流环还是速度-电流双闭环模式时调用。
 * @param  ptCtx: 速度环运行上下文结构体只读指针
 * @retval bool true-已使能速度闭环; false-未使能（指针为空时返回 false）
 */
bool SpeedLoop_IsEnabled(const SpeedLoop_Ctx_t *ptCtx)
{
    return (ptCtx != NULL) ? ptCtx->bEnabled : false;
}

/**
 * @brief  查询是否触发了软件超速保护锁存
 * @note   【代码用处】检测速度环是否因连续超速而进入保护停机状态。
 *         【应该在哪使用】主循环故障指示灯报警或底层硬件驱动关断联动逻辑中调用。
 * @param  ptCtx: 速度环运行上下文结构体只读指针
 * @retval bool true-已触发超速保护锁存; false-运行正常（指针为空时返回 false）
 */
bool SpeedLoop_IsFault(const SpeedLoop_Ctx_t *ptCtx)
{
    return (ptCtx != NULL) ? ptCtx->bOverSpeedFault : false;
}

