/**
 ******************************************************************************
 * @file    My_Current_Loop.c
 * @author  猴子爱编程
 * @version V1.0.1
 * @date    2026-11-16
 * @brief   BLDC电机单向母线回路电流闭环控制模块源文件（低耦合硬件无关设计）
 * @details
 * ============================================================================
 * 【电流闭环核心控制流程说明】
 * ============================================================================
 * 1. 参数与状态初始化 (CurrentLoop_Init)：
 *    - 清零上下文状态，设置控制周期 dt(秒)、最大输出 CCR 上限及最大允许目标电流；
 *    - 根据 MaxCcr / Ki 自动折算位置式 PI 积分器状态上限，防止积分深度饱和。
 * 2. 无冲击启停管理 (CurrentLoop_SetEnable)：
 *    - 仅在使能状态实际翻转时复位斜坡目标、滤波历史与底层 PID 积分器，确保启动无冲击、
 *      关断无残留；若处于软件过流锁存态则禁止直接使能。
 * 3. 周期性闭环解算 (CurrentLoop_Update)：
 *    - 步骤1：反馈电流单向规范化（剔除微弱负向零漂）；
 *    - 步骤2：可选一阶 IIR 低通滤波（alpha=1.0 时直通无相位滞后）；
 *    - 步骤3：使能与过流故障锁存门控检查；
 *    - 步骤4：连续多拍软件过流保护检测与故障自锁；
 *    - 步骤5：目标电流斜坡限速规划（抑制阶跃电流冲击）；
 *    - 步骤6：零目标电流快速关断（主动清零积分器，防止电感续流期间累积负积分）；
 *    - 步骤7：调用底层位置式 PI 计算目标 CCR 浮点控制量；
 *    - 步骤8：安全限幅与带滞回死区的四舍五入定点化，输出 uint16_t 定时器比较值。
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
 * @note   【代码用处】将输入浮点数限制在 [fMin, fMax] 闭区间内，防止参数越界或寄存器溢出。
 *         【应该在哪使用】仅限本文件内部由目标电流限幅、调参限幅及输出限幅逻辑调用。
 * @param  fVal: 待限幅的原始浮点数值
 * @param  fMin: 允许的最小下限值
 * @param  fMax: 允许的最大上限值
 * @retval float 钳位后的合法浮点数值
 */
static inline float CurrentLoop_PrvClampF(float fVal, float fMin, float fMax)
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
 * @brief  根据PWM输出上限与积分系数 Ki 计算物理量纲一致的积分器状态上限
 * @note   【代码用处】在 PID.c 位置式算法中，pid->integral 存储的是 Σ(error * dt)（单位：mA·s），
 *         最终 I 项输出为 (Ki * pid->integral)（单位：CCR ticks）。为保证积分项最大贡献不超过
 *         u16MaxCcr，必须将 integral_limit 设为 (MaxCcr / Ki)，避免积分器过度累积导致退饱和滞后。
 *         【应该在哪使用】仅限本文件内部在 CurrentLoop_Init() 和 CurrentLoop_SetTunings() 中调用。
 * @param  u16MaxCcr: PWM定时器比较值CCR上限（如 4200）
 * @param  fKi:       当前设定的积分系数 Ki
 * @retval float      适配 PID_Controller::integral_limit 的积分状态上限值
 */
static float CurrentLoop_PrvCalcIntegralLimit(uint16_t u16MaxCcr, float fKi)
{
    float fMaxOut = (float)u16MaxCcr; /* 将整型 CCR 上限转换为单精度浮点数 */
    if (fKi > 1e-6f)                  /* 保护判断：仅当 Ki 大于极小正阈值时执行除法，防止除零异常 */
    {
        return (fMaxOut / fKi); /* 最大积分输出 = Ki * integral_limit = MaxCcr */
    }
    return fMaxOut; /* 当 Ki 为 0（纯比例控制）时，返回默认上限值兜底 */
}

/* ======================== 对外控制接口实现 ================================ */

/**
 * @brief  初始化电流闭环控制器上下文及底层位置式PI参数
 * @note   【代码用处】清零全部历史运行状态，装载控制周期、CCR上限、电流安全量程、默认斜坡与滤波参数，
 *         并完成底层 PID 控制器初始化与采样周期配置。
 *         【应该在哪使用】系统上电初始化阶段，在启动电机或开启电流闭环前调用一次。
 * @param  ptCtx:        电流环运行上下文结构体指针
 * @param  fDtSec:       电流环实际调用周期（单位：秒，如 1ms 调用则传 0.001f，50us 调用则传 0.00005f）
 * @param  u16MaxCcr:    PWM输出比较值上限（如 TIM1 满周期 4200）
 * @param  fMaxTargetMa: 允许设定的最大目标回路电流上限（单位：mA，如 5000.0f）
 * @retval 无
 */
void CurrentLoop_Init(CurrentLoop_Ctx_t *ptCtx, float fDtSec, uint16_t u16MaxCcr, float fMaxTargetMa)
{
    if (ptCtx == NULL) /* 防御性空指针检查：防止传入无效指针导致硬件 HardFault */
    {
        return;
    }

    /* 第 1 步：将整个上下文结构体内存清零，确保使能标志、故障标志、目标值及历史缓存全部处于安全初始态 */
    memset(ptCtx, 0, sizeof(CurrentLoop_Ctx_t));

    /* 第 2 步：校验输入参数合法性并装载默认保护与规划配置 */
    float fValidDt             = (fDtSec > 0.0f) ? fDtSec : CURR_LOOP_DEFAULT_DT_S;               /* 校验控制周期(s)，非法时回退默认周期 */
    ptCtx->u16MaxOutputCcr     = (u16MaxCcr > 0U) ? u16MaxCcr : CURR_LOOP_DEFAULT_MAX_CCR;        /* 校验最大输出 CCR，非法时回退 4200 */
    ptCtx->fMaxTargetCurrentMa = (fMaxTargetMa > 0.0f) ? fMaxTargetMa : CURR_LOOP_DEFAULT_MAX_TARGET_MA; /* 校验最大目标电流(mA) */
    ptCtx->fOverCurrentLimitMa = CURR_LOOP_DEFAULT_OC_FAULT_MA;                                   /* 装载默认软件过流保护阈值 (8500mA) */
    ptCtx->fRampStepMaPerTick  = CURR_LOOP_DEFAULT_RAMP_MA_TICK;                                  /* 装载默认目标电流斜坡步长 (30mA/拍) */
    ptCtx->fLpfAlpha           = CURR_LOOP_DEFAULT_LPF_ALPHA;                                     /* 装载默认反馈低通滤波系数 (1.0直通) */

    /* 第 3 步：计算与 Ki 匹配的积分器状态限幅，并初始化底层位置式 PI 控制器 */
    float fOutMax   = (float)ptCtx->u16MaxOutputCcr;                                              /* 转换为浮点输出上限 */
    float fIntLimit = CurrentLoop_PrvCalcIntegralLimit(ptCtx->u16MaxOutputCcr, CURR_LOOP_DEFAULT_KI); /* 计算最大允许积分累加状态 */

    PID_Init(&ptCtx->tPid,
             CURR_LOOP_DEFAULT_KP, /* 比例系数 Kp：误差立即响应增益 */
             CURR_LOOP_DEFAULT_KI, /* 积分系数 Ki：消除稳态电流静差 */
             CURR_LOOP_DEFAULT_KD, /* 微分系数 Kd：电流环含PWM开关纹波，默认设为 0 关闭微分 */
             fOutMax,              /* 控制器输出上限：对应最大占空比 CCR */
             0.0f,                 /* 控制器输出下限：单向回路电流驱动最低为 0 CCR */
             fIntLimit);           /* 积分状态限幅：保证 Ki * integral <= MaxCcr */

    /* 第 4 步：设置底层 PID 的物理控制周期 dt（秒），使积分项按真实物理时间累加 */
    PID_SetSampleTime(&ptCtx->tPid, fValidDt);
}

/**
 * @brief  使能或关闭电流闭环控制（状态翻转时自动复位积分器，实现无冲击平滑启停）
 * @note   【代码用处】控制电流环的投入与退出；切入闭环时从 0 重新斜坡起步，退出闭环时同步清零目标与输出。
 *         【应该在哪使用】在电机启动准备进入闭环调流时传 true，在电机停机或切回开环占空比模式时传 false。
 * @param  ptCtx:   电流环运行上下文结构体指针
 * @param  bEnable: true-使能电流闭环; false-关闭电流闭环并复位输出为0
 * @retval 无
 */
void CurrentLoop_SetEnable(CurrentLoop_Ctx_t *ptCtx, bool bEnable)
{
    if (ptCtx == NULL) /* 空指针保护 */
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
        ptCtx->bEnabled        = bEnable; /* 更新使能标志位 */
        ptCtx->fRampedTargetMa = 0.0f;    /* 清零内部斜坡目标，使每次使能都从 0mA 平稳爬升 */
        ptCtx->fFilteredCurrMa = 0.0f;    /* 清零反馈滤波历史缓存 */
        ptCtx->u8OcDebounceCnt = 0U;      /* 清零过流连续确认计数器 */
        ptCtx->u16OutputCcr    = 0U;      /* 立即将输出 CCR 缓存清零 */
        PID_Reset(&ptCtx->tPid);          /* 重置底层 PID 的积分累加值、误差及历史采样记录 */

        if (!bEnable) /* 若为关闭电流闭环操作 */
        {
            ptCtx->fTargetCurrentMa = 0.0f; /* 同步将用户目标电流清零，防止下次误使能时直接带载突跳 */
        }
    }
}

/**
 * @brief  设定目标母线回路电流 (单位：mA)
 * @note   【代码用处】更新期望跟踪的电流目标值，并自动限制在 [0, fMaxTargetCurrentMa] 安全区间内。
 *         【应该在哪使用】在按键调流、上位机指令解析或外环（速度环）输出给定时调用。
 * @param  ptCtx:     电流环运行上下文结构体指针
 * @param  fTargetMa: 期望设定的目标回路电流（单位：mA，如 1200.0f 表示 1.2A）
 * @retval 无
 */
void CurrentLoop_SetTargetMa(CurrentLoop_Ctx_t *ptCtx, float fTargetMa)
{
    if (ptCtx == NULL) /* 空指针保护 */
    {
        return;
    }

    /* 将用户输入的目标电流安全钳位在 [0.0f, ptCtx->fMaxTargetCurrentMa] 范围内 */
    ptCtx->fTargetCurrentMa = CurrentLoop_PrvClampF(fTargetMa, 0.0f, ptCtx->fMaxTargetCurrentMa);
}

/**
 * @brief  在线调整电流环 PI 参数（自动同步重算积分状态限幅，防止参数切换过冲）
 * @note   【代码用处】支持在调试或运行期间动态修改 Kp、Ki，同时按新的 Ki 重新折算 integral_limit
 *         并对当前已累积的 integral 进行防越界钳位。
 *         【应该在哪使用】上位机在线调参或根据不同转速段增益调度时调用。
 * @param  ptCtx: 电流环运行上下文结构体指针
 * @param  fKp:   新的比例系数 Kp（>= 0）
 * @param  fKi:   新的积分系数 Ki（>= 0）
 * @retval 无
 */
void CurrentLoop_SetTunings(CurrentLoop_Ctx_t *ptCtx, float fKp, float fKi)
{
    if (ptCtx == NULL) /* 空指针保护 */
    {
        return;
    }

    float fSafeKp = (fKp >= 0.0f) ? fKp : 0.0f; /* 钳位保护：防止误传入负数导致正反馈失控 */
    float fSafeKi = (fKi >= 0.0f) ? fKi : 0.0f; /* 钳位保护：积分系数不允许为负 */

    /* 更新底层 PID 控制器的 Kp 与 Ki（电流环微分项 Kd 始终保持 0.0f） */
    PID_SetTunings(&ptCtx->tPid, fSafeKp, fSafeKi, 0.0f);

    /* 根据新的 Ki 重新计算积分状态上限，并立即对现有积分器状态执行双向限幅，避免调大 Ki 时输出突跳 */
    float fNewIntLimit         = CurrentLoop_PrvCalcIntegralLimit(ptCtx->u16MaxOutputCcr, fSafeKi);
    ptCtx->tPid.integral_limit = fNewIntLimit;
    ptCtx->tPid.integral       = CurrentLoop_PrvClampF(ptCtx->tPid.integral, -fNewIntLimit, fNewIntLimit);
}

/**
 * @brief  配置目标电流斜坡变化速率与反馈电流一阶低通滤波系数
 * @note   【代码用处】允许外部按需调整目标电流响应软硬度及反馈信号平滑度。
 *         【应该在哪使用】初始化配置阶段，或做电流阶跃响应测试需要关闭斜坡（传 0）时调用。
 * @param  ptCtx:           电流环运行上下文结构体指针
 * @param  fRampStepMaTick: 每控制周期允许的目标电流最大变化步长（mA/拍；<=0 表示关闭斜坡直接阶跃）
 * @param  fLpfAlpha:       反馈电流一阶低通滤波系数（范围 0.05f ~ 1.0f；1.0f 表示直通不额外滤波）
 * @retval 无
 */
void CurrentLoop_ConfigFilterAndRamp(CurrentLoop_Ctx_t *ptCtx, float fRampStepMaTick, float fLpfAlpha)
{
    if (ptCtx == NULL) /* 空指针保护 */
    {
        return;
    }

    ptCtx->fRampStepMaPerTick = (fRampStepMaTick > 0.0f) ? fRampStepMaTick : 0.0f; /* <=0 时关闭斜坡限制 */
    ptCtx->fLpfAlpha          = CurrentLoop_PrvClampF(fLpfAlpha, 0.05f, 1.0f);     /* 限制滤波系数在合理有效区间 */
}

/**
 * @brief  配置软件过流保护触发阈值
 * @note   【代码用处】设置连续过流保护的电流门限值（单位：mA）。
 *         【应该在哪使用】系统初始化阶段根据电机额定电流与功率管耐流能力设置。
 * @param  ptCtx:         电流环运行上下文结构体指针
 * @param  fFaultLimitMa: 软件过流保护阈值（单位：mA，必须 > 0）
 * @retval 无
 */
void CurrentLoop_SetOverCurrentLimit(CurrentLoop_Ctx_t *ptCtx, float fFaultLimitMa)
{
    if ((ptCtx == NULL) || (fFaultLimitMa <= 0.0f)) /* 忽略空指针与非正数阈值 */
    {
        return;
    }
    ptCtx->fOverCurrentLimitMa = fFaultLimitMa; /* 更新软件过流保护门限 */
}

/**
 * @brief  清除软件过流保护锁存标志并复位控制器全部状态
 * @note   【代码用处】在排查完过流原因后解除软件保护锁存，控制器保持失能归零态等待重新使能。
 *         【应该在哪使用】用户按下故障复位按键或发送复位指令时调用。
 * @param  ptCtx: 电流环运行上下文结构体指针
 * @retval 无
 */
void CurrentLoop_ClearFault(CurrentLoop_Ctx_t *ptCtx)
{
    if (ptCtx == NULL) /* 空指针保护 */
    {
        return;
    }

    ptCtx->bOverCurrentFault = false; /* 清除过流故障锁存标志 */
    ptCtx->u8OcDebounceCnt   = 0U;    /* 清零过流消抖计数器 */
    ptCtx->bEnabled          = false; /* 保持安全失能态，防止解除故障瞬间意外带电启动 */
    ptCtx->fTargetCurrentMa  = 0.0f;  /* 清零目标电流 */
    ptCtx->fRampedTargetMa   = 0.0f;  /* 清零斜坡电流 */
    ptCtx->u16OutputCcr      = 0U;    /* 清零输出 CCR */
    PID_Reset(&ptCtx->tPid);          /* 复位底层 PID 内部状态 */
}

/**
 * @brief  执行单次电流闭环控制解算（核心周期调度函数）
 * @note   【代码用处】完成反馈滤波、过流检测、目标斜坡规划、零目标防负积分复位及 PI 闭环计算，
 *         输出可直接写入硬件定时器 CCR 寄存器的无符号比较值。
 *         【应该在哪使用】在固定周期控制任务（如 TIM6 1ms 中断或 50us 电流环任务）中调用，
 *         调用周期必须与 CurrentLoop_Init() 传入的 fDtSec 保持一致。
 * @param  ptCtx:              电流环运行上下文结构体指针
 * @param  fFeedbackCurrentMa: 当前实测等效母线回路电流 Ic（单位：mA）
 * @retval uint16_t            计算得到的目标 PWM 比较值 CCR（范围：0 ~ u16MaxOutputCcr）
 */
uint16_t CurrentLoop_Update(CurrentLoop_Ctx_t *ptCtx, float fFeedbackCurrentMa)
{
    if (ptCtx == NULL) /* 防御性空指针检查 */
    {
        return 0U;
    }

    /* 第 1 步：规范化反馈电流幅值
     *         单向母线回路电流物理上 >= 0，将任何微弱负向零漂直接钳位为 0.0f */
    float fCleanMeasMa = (fFeedbackCurrentMa > 0.0f) ? fFeedbackCurrentMa : 0.0f;

    /* 第 2 步：可选反馈电流一阶 IIR 低通滤波
     *         若 fLpfAlpha >= 0.999f（默认 1.0f）则直通原始采样值（ADC 驱动层已完成 64 点滑动平均+Q8 IIR），
     *         避免双重滤波引入多余相位滞后；首次非零采样直接赋初值以消除从 0 爬升延迟 */
    if ((ptCtx->fLpfAlpha >= 0.999f) || (ptCtx->fFilteredCurrMa <= 0.0f))
    {
        ptCtx->fFilteredCurrMa = fCleanMeasMa;
    }
    else
    {
        ptCtx->fFilteredCurrMa += ptCtx->fLpfAlpha * (fCleanMeasMa - ptCtx->fFilteredCurrMa);
    }

    /* 第 3 步：闭环使能与软件过流锁存门控检查
     *         若未使能或已锁存过流故障，强制输出 0 CCR 并立即返回 */
    if ((!ptCtx->bEnabled) || ptCtx->bOverCurrentFault)
    {
        ptCtx->u16OutputCcr = 0U;
        return 0U;
    }

    /* 第 4 步：软件过流保护检测（连续 CURR_LOOP_OC_DEBOUNCE_TICKS 拍超限才触发）
     *         采用多拍确认机制既能有效躲避单拍换相尖峰，又能在真实堵转/短路时快速切断输出 */
    if (ptCtx->fFilteredCurrMa >= ptCtx->fOverCurrentLimitMa)
    {
        ptCtx->u8OcDebounceCnt++;                                  /* 累加连续超限拍数 */
        if (ptCtx->u8OcDebounceCnt >= CURR_LOOP_OC_DEBOUNCE_TICKS) /* 达到连续确认次数阈值 */
        {
            ptCtx->bOverCurrentFault = true;  /* 置位软件过流故障锁存标志 */
            ptCtx->bEnabled          = false; /* 强制关闭电流闭环使能 */
            ptCtx->fTargetCurrentMa  = 0.0f;  /* 清零设定目标电流 */
            ptCtx->fRampedTargetMa   = 0.0f;  /* 清零内部斜坡目标 */
            ptCtx->u16OutputCcr      = 0U;    /* 立即将输出 PWM 比较值归零 */
            PID_Reset(&ptCtx->tPid);          /* 复位 PID 积分与历史误差 */
            return 0U;                        /* 返回 0 CCR 切断功率输出 */
        }
    }
    else
    {
        ptCtx->u8OcDebounceCnt = 0U; /* 电流回落至安全阈值以下，清零过流计数 */
    }

    /* 第 5 步：目标电流斜坡限速规划
     *         使内部实际跟踪目标 fRampedTargetMa 按 fRampStepMaPerTick 步长平滑逼近 fTargetCurrentMa，
     *         既防止突变大电流导致机械冲击，又避免大误差引起积分过冲 */
    if (ptCtx->fRampStepMaPerTick <= 0.0f)
    {
        /* 斜坡步长 <= 0 时禁用斜坡限制，直接阶跃跟踪目标电流（适用于阶跃响应性能测试） */
        ptCtx->fRampedTargetMa = ptCtx->fTargetCurrentMa;
    }
    else
    {
        float fDiff = ptCtx->fTargetCurrentMa - ptCtx->fRampedTargetMa; /* 计算目标差值 */
        if (fDiff > ptCtx->fRampStepMaPerTick)
        {
            ptCtx->fRampedTargetMa += ptCtx->fRampStepMaPerTick; /* 目标上升：按最大步长递增 */
        }
        else if (fDiff < -ptCtx->fRampStepMaPerTick)
        {
            ptCtx->fRampedTargetMa -= ptCtx->fRampStepMaPerTick; /* 目标下降：按最大步长递减 */
        }
        else
        {
            ptCtx->fRampedTargetMa = ptCtx->fTargetCurrentMa; /* 剩余差值不足一步，直接对齐目标值 */
        }
    }

    /* 第 6 步：零目标电流快速关断与防负积分积累处理
     *         当跟踪目标电流已降至 0mA 时，主动重置 PID 积分器并直接输出 0 CCR，
     *         避免电机绕组电感续流尚未归零期间（actual > 0, target = 0）产生负误差并累积负积分 */
    if (ptCtx->fRampedTargetMa <= 0.0f)
    {
        PID_Reset(&ptCtx->tPid);  /* 清零积分器，保证下次从 0 起步无延迟 */
        ptCtx->u16OutputCcr = 0U; /* 输出比较值归零 */
        return 0U;
    }

    /* 第 7 步：调用底层位置式 PI 控制器执行核心闭环运算
     *         根据当前斜坡目标电流 fRampedTargetMa 与实测滤波电流 fFilteredCurrMa 计算目标 CCR */
    float fRawOutCcr = PID_Compute(&ptCtx->tPid, ptCtx->fRampedTargetMa, ptCtx->fFilteredCurrMa);

    /* 第 8 步：输出安全钳位与带 ±0.25f 滞回死区的定点化
     *         防止浮点输出在 N+0.50f 临界处因微小底噪导致 u16OutputCcr 在 N 与 N+1 之间频繁跳动 */
    float fClampedCcr = CurrentLoop_PrvClampF(fRawOutCcr, 0.0f, (float)ptCtx->u16MaxOutputCcr);
    float fPrevCcrF   = (float)ptCtx->u16OutputCcr;
    if ((fClampedCcr > (fPrevCcrF + 0.75f)) || (fClampedCcr < (fPrevCcrF - 0.75f)))
    {
        ptCtx->u16OutputCcr = (uint16_t)(fClampedCcr + 0.5f);
    }

    return ptCtx->u16OutputCcr; /* 返回本拍最终 PWM 比较值 CCR */
}

/* ======================== 只读状态查询接口实现 ============================ */

/**
 * @brief  获取当前电流环最终输出的 PWM 比较值 CCR
 * @note   【代码用处】供外部模块随时查询当前闭环输出的 CCR 数值。
 *         【应该在哪使用】遥测数据上报或调试打印时按需调用。
 * @param  ptCtx: 电流环运行上下文结构体只读指针
 * @retval uint16_t 当前输出 CCR 值（指针为空时安全返回 0）
 */
uint16_t CurrentLoop_GetOutputCcr(const CurrentLoop_Ctx_t *ptCtx)
{
    return (ptCtx != NULL) ? ptCtx->u16OutputCcr : 0U;
}

/**
 * @brief  获取当前经过斜坡规划后的实际跟踪目标电流 (单位：mA)
 * @note   【代码用处】读取当前拍正在跟踪的斜坡目标电流，便于在 VOFA+ 中对比目标曲线与实测曲线。
 *         【应该在哪使用】VOFA+ 遥测发送任务中按需调用。
 * @param  ptCtx: 电流环运行上下文结构体只读指针
 * @retval float 当前斜坡跟踪目标电流（单位：mA，指针为空时安全返回 0.0f）
 */
float CurrentLoop_GetRampedTargetMa(const CurrentLoop_Ctx_t *ptCtx)
{
    return (ptCtx != NULL) ? ptCtx->fRampedTargetMa : 0.0f;
}

/**
 * @brief  获取当前经过预处理/滤波后的反馈回路电流 (单位：mA)
 * @note   【代码用处】读取送入 PI 控制器的实际反馈电流值。
 *         【应该在哪使用】调试诊断或状态监控时按需调用。
 * @param  ptCtx: 电流环运行上下文结构体只读指针
 * @retval float 滤波后的反馈回路电流（单位：mA，指针为空时安全返回 0.0f）
 */
float CurrentLoop_GetFilteredCurrMa(const CurrentLoop_Ctx_t *ptCtx)
{
    return (ptCtx != NULL) ? ptCtx->fFilteredCurrMa : 0.0f;
}

/**
 * @brief  获取当前电流环跟踪误差 (target - actual，单位：mA)
 * @note   【代码用处】读取底层 PID 计算得到的当前拍电流误差值，用于评估稳态精度与动态超调。
 *         【应该在哪使用】PID 参数整定与性能分析时按需调用。
 * @param  ptCtx: 电流环运行上下文结构体只读指针
 * @retval float 当前电流跟踪误差（单位：mA，指针为空时安全返回 0.0f）
 */
float CurrentLoop_GetErrorMa(const CurrentLoop_Ctx_t *ptCtx)
{
    return (ptCtx != NULL) ? PID_GetError(&ptCtx->tPid) : 0.0f;
}

/**
 * @brief  查询电流闭环当前是否处于使能运行状态
 * @note   【代码用处】判断当前电机是否正由电流环闭环控制输出。
 *         【应该在哪使用】控制调度器判断当前处于开环还是闭环模式时调用。
 * @param  ptCtx: 电流环运行上下文结构体只读指针
 * @retval bool true-已使能闭环控制; false-未使能（指针为空时返回 false）
 */
bool CurrentLoop_IsEnabled(const CurrentLoop_Ctx_t *ptCtx)
{
    return (ptCtx != NULL) ? ptCtx->bEnabled : false;
}

/**
 * @brief  查询是否触发了软件过流保护锁存
 * @note   【代码用处】检测电流环是否因连续过流而进入保护停机状态。
 *         【应该在哪使用】主循环故障指示灯报警或底层硬件驱动关断联动逻辑中调用。
 * @param  ptCtx: 电流环运行上下文结构体只读指针
 * @retval bool true-已触发过流保护锁存; false-运行正常（指针为空时返回 false）
 */
bool CurrentLoop_IsFault(const CurrentLoop_Ctx_t *ptCtx)
{
    return (ptCtx != NULL) ? ptCtx->bOverCurrentFault : false;
}

