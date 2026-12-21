/**
 ******************************************************************************
 * @file    Set_Mode.c
 * @author  猴子爱编程
 * @version V1.0.0 (Industrial Standard Edition)
 * @date    2026-11-16
 * @brief   BLDC三模式(开环CCR/电流闭环/速度-电流串级双闭环)切换与按键调参管理源文件
 ******************************************************************************
 */

#include "Set_Mode.h"

/* ============================ 内部运行上下文结构体定义 ==================== */

/**
 * @brief 三模式控制运行上下文结构体
 */
typedef struct
{
    CurrentLoop_Ctx_t *ptCurrLoop;        /*!< 指向外部电流内环控制器上下文的指针 */
    SpeedLoop_Ctx_t   *ptSpeedLoop;       /*!< 指向外部速度外环控制器上下文的指针 */
    CtrlMode_e         eCtrlMode;         /*!< 当前系统激活的控制模式 */
    BldcDir_e          eMotorDir;         /*!< 电机当前旋转方向 (CW/CCW) */
    int32_t            i32OpenLoopCcr;    /*!< 模式1：开环有符号目标CCR (-4200 ~ +4200) */
    bool               bOpenLoopRunning;  /*!< 模式1：开环功率桥臂运行状态标志 */
    float              fTargetCurrMa;     /*!< 模式2：电流环有符号目标电流 (-2000 ~ +2000 mA) */
    int32_t            i32TargetSpeedRpm; /*!< 模式3：速度环有符号目标转速 (-5000 ~ +5000 RPM) */
} SetMode_Ctx_t;

/* 模块私有上下文实例 */
static SetMode_Ctx_t s_tModeCtx;

/* ============================ 内部静态辅助函数 ============================ */

/**
 * @brief  根据指定控制模式同步更新板载 LED0 / LED1 状态指示
 * @param  eMode: 目标控制模式
 * @retval 无
 */
static void SetMode_PrvUpdateModeLeds(CtrlMode_e eMode)
{
    switch (eMode)
    {
    case CTRL_MODE_OPEN_LOOP:
        /* 模式1（开环模式）：LED0灭，LED1亮 */
        BSP_Led01_Set(false, true);
        break;

    case CTRL_MODE_CURRENT_LOOP:
        /* 模式2（电流单闭环）：LED0亮，LED1灭 */
        BSP_Led01_Set(true, false);
        break;

    case CTRL_MODE_SPEED_LOOP:
        /* 模式3（速度-电流串级双闭环）：LED0亮，LED1亮 */
        BSP_Led01_Set(true, true);
        break;

    default:
        BSP_Led01_Set(false, false);
        break;
    }
}

/**
 * @brief  安全切断速度外环、电流内环及功率桥臂，并清零所有模式设定值
 * @param  无
 * @retval 无
 */
static void SetMode_PrvSafeStopAndResetAll(void)
{
    if ((s_tModeCtx.ptCurrLoop == NULL) || (s_tModeCtx.ptSpeedLoop == NULL))
    {
        return;
    }

    SpeedLoop_SetEnable(s_tModeCtx.ptSpeedLoop, false);  /* 先关闭速度外环 */
    CurrentLoop_SetEnable(s_tModeCtx.ptCurrLoop, false); /* 再关闭电流内环，防止TIM7继续写入CCR */
    SpeedLoop_ClearFault(s_tModeCtx.ptSpeedLoop);        /* 清除历史超速故障标志 */
    CurrentLoop_ClearFault(s_tModeCtx.ptCurrLoop);       /* 清除历史过流故障标志 */
    BLDC_CtrlStop();                                     /* 立即关断全桥MOS管并拉低驱动使能脚 */

    s_tModeCtx.bOpenLoopRunning  = false;
    s_tModeCtx.i32OpenLoopCcr    = 0L;
    s_tModeCtx.fTargetCurrMa     = 0.0f;
    s_tModeCtx.i32TargetSpeedRpm = 0L;
}

/**
 * @brief  软件过流/超速故障安全联动检测
 * @note   任一闭环触发故障锁存时，立即同步切断双环与功率级并清零设定值
 * @param  无
 * @retval 无
 */
static void SetMode_PrvCheckFaultInterlock(void)
{
    if ((s_tModeCtx.ptCurrLoop == NULL) || (s_tModeCtx.ptSpeedLoop == NULL))
    {
        return;
    }

    if (CurrentLoop_IsFault(s_tModeCtx.ptCurrLoop) || SpeedLoop_IsFault(s_tModeCtx.ptSpeedLoop))
    {
        if ((s_tModeCtx.fTargetCurrMa != 0.0f) || (s_tModeCtx.i32TargetSpeedRpm != 0L))
        {
            SpeedLoop_SetEnable(s_tModeCtx.ptSpeedLoop, false);
            CurrentLoop_SetEnable(s_tModeCtx.ptCurrLoop, false);
            s_tModeCtx.fTargetCurrMa     = 0.0f;
            s_tModeCtx.i32TargetSpeedRpm = 0L;
            BLDC_CtrlStop();
        }
    }
}

/**
 * @brief  开环模式下应用有符号目标 CCR（>0正转，<0反转，==0停机）
 * @param  i32SignedCcr: 有符号目标CCR (-4200 ~ +4200)
 * @retval 无
 */
static void SetMode_PrvApplyOpenLoopCcr(int32_t i32SignedCcr)
{
    if (i32SignedCcr == 0L)
    {
        /* CCR归零：立即关断功率桥臂并置位停机状态 */
        BLDC_CtrlStop();
        s_tModeCtx.bOpenLoopRunning = false;
        return;
    }

    BldcDir_e eTargetDir = (i32SignedCcr > 0L) ? BLDC_DIR_CW : BLDC_DIR_CCW;
    uint16_t  u16AbsCcr  = (uint16_t)((i32SignedCcr > 0L) ? i32SignedCcr : -i32SignedCcr);

    if (!s_tModeCtx.bOpenLoopRunning)
    {
        /* 从停机状态首次启动：执行IR2110使能与2ms自举预充电，再写入目标CCR */
        s_tModeCtx.eMotorDir = eTargetDir;
        BLDC_CtrlStart(eTargetDir, 0U);
        BLDC_CtrlSetCcr(u16AbsCcr);
        s_tModeCtx.bOpenLoopRunning = true;
    }
    else
    {
        /* 已在运行中：若方向发生跨零翻转则先执行安全死区换向，再更新CCR */
        if (s_tModeCtx.eMotorDir != eTargetDir)
        {
            s_tModeCtx.eMotorDir = eTargetDir;
            BLDC_CtrlSetDirection(eTargetDir);
        }
        BLDC_CtrlSetCcr(u16AbsCcr);
    }
}

/**
 * @brief  电流单闭环模式下应用有符号目标电流（>0正转，<0反转，==0停机）
 * @param  fSignedTargetMa: 有符号目标母线回路电流 (-2000.0f ~ +2000.0f mA)
 * @retval 无
 */
static void SetMode_PrvApplyCurrentLoopTarget(float fSignedTargetMa)
{
    if (s_tModeCtx.ptCurrLoop == NULL)
    {
        return;
    }

    /* 目标电流接近0（绝对值小于1mA视为0）：先关闭电流环防止TIM7写入CCR，再停机 */
    if ((fSignedTargetMa > -1.0f) && (fSignedTargetMa < 1.0f))
    {
        CurrentLoop_SetEnable(s_tModeCtx.ptCurrLoop, false);
        CurrentLoop_ClearFault(s_tModeCtx.ptCurrLoop);
        BLDC_CtrlStop();
        return;
    }

    BldcDir_e eTargetDir   = (fSignedTargetMa > 0.0f) ? BLDC_DIR_CW : BLDC_DIR_CCW;
    float     fAbsTargetMa = (fSignedTargetMa > 0.0f) ? fSignedTargetMa : -fSignedTargetMa;

    if (!CurrentLoop_IsEnabled(s_tModeCtx.ptCurrLoop))
    {
        /* 从停机状态首次启动：先完成硬件自举预充电，再设定目标电流并使能50us电流环 */
        s_tModeCtx.eMotorDir = eTargetDir;
        CurrentLoop_ClearFault(s_tModeCtx.ptCurrLoop);
        BLDC_CtrlStart(eTargetDir, 0U);
        CurrentLoop_SetTargetMa(s_tModeCtx.ptCurrLoop, fAbsTargetMa);
        CurrentLoop_SetEnable(s_tModeCtx.ptCurrLoop, true);
    }
    else
    {
        /* 已在电流闭环运行中：若跨零换向则先临时失能复位积分，完成死区换向后再重新使能 */
        if (s_tModeCtx.eMotorDir != eTargetDir)
        {
            CurrentLoop_SetEnable(s_tModeCtx.ptCurrLoop, false);
            s_tModeCtx.eMotorDir = eTargetDir;
            BLDC_CtrlSetDirection(eTargetDir);
            CurrentLoop_SetTargetMa(s_tModeCtx.ptCurrLoop, fAbsTargetMa);
            CurrentLoop_SetEnable(s_tModeCtx.ptCurrLoop, true);
        }
        else
        {
            CurrentLoop_SetTargetMa(s_tModeCtx.ptCurrLoop, fAbsTargetMa);
        }
    }
}

/**
 * @brief  速度-电流串级双闭环模式下应用有符号目标转速（>0正转，<0反转，==0停机）
 * @param  i32SignedTargetRpm: 有符号目标机械转速 (-5000 ~ +5000 RPM)
 * @retval 无
 */
static void SetMode_PrvApplySpeedLoopTarget(int32_t i32SignedTargetRpm)
{
    if ((s_tModeCtx.ptCurrLoop == NULL) || (s_tModeCtx.ptSpeedLoop == NULL))
    {
        return;
    }

    /* 目标转速为0：先依次关闭速度外环与电流内环防止TIM7继续输出，再停机 */
    if (i32SignedTargetRpm == 0L)
    {
        SpeedLoop_SetEnable(s_tModeCtx.ptSpeedLoop, false);
        CurrentLoop_SetEnable(s_tModeCtx.ptCurrLoop, false);
        SpeedLoop_ClearFault(s_tModeCtx.ptSpeedLoop);
        CurrentLoop_ClearFault(s_tModeCtx.ptCurrLoop);
        BLDC_CtrlStop();
        return;
    }

    BldcDir_e eTargetDir    = (i32SignedTargetRpm > 0L) ? BLDC_DIR_CW : BLDC_DIR_CCW;
    float     fAbsTargetRpm = (float)((i32SignedTargetRpm > 0L) ? i32SignedTargetRpm : -i32SignedTargetRpm);

    if (!SpeedLoop_IsEnabled(s_tModeCtx.ptSpeedLoop))
    {
        /* 从停机状态首次启动：完成自举预充电后，先使能电流内环，再使能速度外环 */
        s_tModeCtx.eMotorDir = eTargetDir;
        SpeedLoop_ClearFault(s_tModeCtx.ptSpeedLoop);
        CurrentLoop_ClearFault(s_tModeCtx.ptCurrLoop);
        BLDC_CtrlStart(eTargetDir, 0U);

        CurrentLoop_SetTargetMa(s_tModeCtx.ptCurrLoop, 0.0f);
        CurrentLoop_SetEnable(s_tModeCtx.ptCurrLoop, true);

        SpeedLoop_SetTargetRpm(s_tModeCtx.ptSpeedLoop, fAbsTargetRpm);
        SpeedLoop_SetEnable(s_tModeCtx.ptSpeedLoop, true);
    }
    else
    {
        /* 已在串级双闭环运行中：若目标转速跨零反转，则先复位双环积分并安全死区换向，再重新投入双环 */
        if (s_tModeCtx.eMotorDir != eTargetDir)
        {
            SpeedLoop_SetEnable(s_tModeCtx.ptSpeedLoop, false);
            CurrentLoop_SetEnable(s_tModeCtx.ptCurrLoop, false);

            s_tModeCtx.eMotorDir = eTargetDir;
            BLDC_CtrlSetDirection(eTargetDir);

            CurrentLoop_SetTargetMa(s_tModeCtx.ptCurrLoop, 0.0f);
            CurrentLoop_SetEnable(s_tModeCtx.ptCurrLoop, true);

            SpeedLoop_SetTargetRpm(s_tModeCtx.ptSpeedLoop, fAbsTargetRpm);
            SpeedLoop_SetEnable(s_tModeCtx.ptSpeedLoop, true);
        }
        else
        {
            SpeedLoop_SetTargetRpm(s_tModeCtx.ptSpeedLoop, fAbsTargetRpm);
        }
    }
}

/**
 * @brief  根据当前激活模式对给定值执行正向递增或负向递减并立即生效
 * @param  i8DirectionSign: +1 表示 KEY1 正向递增，-1 表示 KEY2 负向递减
 * @retval 无
 */
static void SetMode_PrvStepTarget(int8_t i8DirectionSign)
{
    if (s_tModeCtx.eCtrlMode == CTRL_MODE_OPEN_LOOP)
    {
        s_tModeCtx.i32OpenLoopCcr += (int32_t)i8DirectionSign * OPEN_LOOP_CCR_STEP;
        if (s_tModeCtx.i32OpenLoopCcr > OPEN_LOOP_MAX_CCR)
        {
            s_tModeCtx.i32OpenLoopCcr = OPEN_LOOP_MAX_CCR;
        }
        else if (s_tModeCtx.i32OpenLoopCcr < -OPEN_LOOP_MAX_CCR)
        {
            s_tModeCtx.i32OpenLoopCcr = -OPEN_LOOP_MAX_CCR;
        }
        SetMode_PrvApplyOpenLoopCcr(s_tModeCtx.i32OpenLoopCcr);
    }
    else if (s_tModeCtx.eCtrlMode == CTRL_MODE_CURRENT_LOOP)
    {
        s_tModeCtx.fTargetCurrMa += (float)i8DirectionSign * CURR_LOOP_KEY_STEP_MA;
        if (s_tModeCtx.fTargetCurrMa > CURR_LOOP_MAX_TARGET_MA)
        {
            s_tModeCtx.fTargetCurrMa = CURR_LOOP_MAX_TARGET_MA;
        }
        else if (s_tModeCtx.fTargetCurrMa < -CURR_LOOP_MAX_TARGET_MA)
        {
            s_tModeCtx.fTargetCurrMa = -CURR_LOOP_MAX_TARGET_MA;
        }
        SetMode_PrvApplyCurrentLoopTarget(s_tModeCtx.fTargetCurrMa);
    }
    else
    {
        s_tModeCtx.i32TargetSpeedRpm += (int32_t)i8DirectionSign * SPEED_LOOP_KEY_STEP_RPM;
        if (s_tModeCtx.i32TargetSpeedRpm > SPEED_LOOP_MAX_TARGET_RPM)
        {
            s_tModeCtx.i32TargetSpeedRpm = SPEED_LOOP_MAX_TARGET_RPM;
        }
        else if (s_tModeCtx.i32TargetSpeedRpm < -SPEED_LOOP_MAX_TARGET_RPM)
        {
            s_tModeCtx.i32TargetSpeedRpm = -SPEED_LOOP_MAX_TARGET_RPM;
        }
        SetMode_PrvApplySpeedLoopTarget(s_tModeCtx.i32TargetSpeedRpm);
    }
}

/* ============================ 工业规范化对外接口实现 ====================== */

/**
 * @brief  初始化三模式上下文并配置电流内环、速度外环控制器参数
 * @note   需在 BLDC_CtrlInit() 启动 TIM7 中断之前调用，确保双环上下文就绪
 * @param  ptCurrLoop:  指向 main.c 中电流内环控制器上下文的指针
 * @param  ptSpeedLoop: 指向 main.c 中速度外环控制器上下文的指针
 * @retval 无
 */
void SetMode_Init(CurrentLoop_Ctx_t *ptCurrLoop, SpeedLoop_Ctx_t *ptSpeedLoop)
{
    if ((ptCurrLoop == NULL) || (ptSpeedLoop == NULL))
    {
        return;
    }

    s_tModeCtx.ptCurrLoop        = ptCurrLoop;
    s_tModeCtx.ptSpeedLoop       = ptSpeedLoop;
    s_tModeCtx.eCtrlMode         = CTRL_MODE_OPEN_LOOP;
    s_tModeCtx.eMotorDir         = BLDC_DIR_CW;
    s_tModeCtx.i32OpenLoopCcr    = 0L;
    s_tModeCtx.bOpenLoopRunning  = false;
    s_tModeCtx.fTargetCurrMa     = 0.0f;
    s_tModeCtx.i32TargetSpeedRpm = 0L;

    /* 1. 初始化电流内环控制器（传入TIM7实际50us周期, 最大CCR=4200, 最大目标电流=2000mA） */
    CurrentLoop_Init(s_tModeCtx.ptCurrLoop,
                     CURR_LOOP_PERIOD_SEC,
                     (uint16_t)BLDC_PWM_PERIOD_TICKS,
                     CURR_LOOP_MAX_TARGET_MA);
    CurrentLoop_ConfigFilterAndRamp(s_tModeCtx.ptCurrLoop, CURR_LOOP_RAMP_50US_MA, 1.0f);

    /* 2. 初始化速度外环控制器（传入TIM7 4分频实际200us周期, 最大转速=5000RPM, 最大输出电流=2000mA） */
    SpeedLoop_Init(s_tModeCtx.ptSpeedLoop,
                   SPEED_LOOP_PERIOD_SEC,
                   (float)SPEED_LOOP_MAX_TARGET_RPM,
                   CURR_LOOP_MAX_TARGET_MA);
    SpeedLoop_ConfigFilterAndRamp(s_tModeCtx.ptSpeedLoop, SPEED_LOOP_RAMP_200US_RPM, SPEED_LOOP_DEFAULT_LPF_ALPHA);
}

/**
 * @brief  安全切换到指定的运行控制模式并同步更新LED状态指示
 * @param  eNewMode:       目标控制模式 (CTRL_MODE_OPEN_LOOP / CURRENT_LOOP / SPEED_LOOP)
 * @param  bWaitMotorStop: true-切断功率级后等待300ms使电机完全静止；false-立即切入（用于上电初始化）
 * @retval 无
 */
void SetMode_SwitchTo(CtrlMode_e eNewMode, bool bWaitMotorStop)
{
    if (eNewMode >= CTRL_MODE_MAX)
    {
        eNewMode = CTRL_MODE_OPEN_LOOP;
    }

    SetMode_PrvSafeStopAndResetAll();

    if (bWaitMotorStop)
    {
        HAL_Delay(MODE_SWITCH_STOP_DELAY_MS);
    }

    s_tModeCtx.eCtrlMode = eNewMode;
    SetMode_PrvUpdateModeLeds(eNewMode);
}

/**
 * @brief  按顺序循环切换下一个控制模式（开环 -> 电流环 -> 速度环 -> 开环）
 * @param  无
 * @retval 无
 */
void SetMode_SwitchNext(void)
{
    CtrlMode_e eNextMode = (CtrlMode_e)(((uint8_t)s_tModeCtx.eCtrlMode + 1U) % (uint8_t)CTRL_MODE_MAX);
    SetMode_SwitchTo(eNextMode, true);
}

/**
 * @brief  模式管理主循环任务（处理软件故障联锁与KEY0/KEY1/KEY2按键事件）
 * @note   放置于 main() 的 while(1) 主循环中周期调用
 * @param  无
 * @retval 无
 */
void SetMode_TaskProcess(void)
{
    /* 1. 软件过流/超速故障安全联动检查 */
    SetMode_PrvCheckFaultInterlock();

    /* 2. 独立按键单次扫描与事件分发 */
    BspKeyVal_e eKeyVal = BSP_KeyScanPolling(BSP_KEY_MODE_SINGLE);

    switch (eKeyVal)
    {
    case BSP_KEY0_PRES:
        /* KEY0按下：安全停机 -> 延迟300ms -> 循环切换模式1/模式2/模式3 */
        SetMode_SwitchNext();
        break;

    case BSP_KEY1_PRES:
        /* KEY1按下：当前模式给定值正向递增（>0正转） */
        SetMode_PrvStepTarget(1);
        break;

    case BSP_KEY2_PRES:
        /* KEY2按下：当前模式给定值负向递减（<0反转） */
        SetMode_PrvStepTarget(-1);
        break;

    default:
        break;
    }
}

/**
 * @brief  获取当前系统运行控制模式
 * @param  无
 * @retval CtrlMode_e 当前激活的控制模式
 */
CtrlMode_e SetMode_GetCurrentMode(void)
{
    return s_tModeCtx.eCtrlMode;
}

/**
 * @brief  获取当前电机目标旋转方向
 * @param  无
 * @retval BldcDir_e 电机方向 (BLDC_DIR_CW / BLDC_DIR_CCW)
 */
BldcDir_e SetMode_GetMotorDir(void)
{
    return s_tModeCtx.eMotorDir;
}

/**
 * @brief  获取供 VOFA+ 遥测发送的有符号目标速度与有符号目标电流
 * @param  pi32TargetRpm:   输出参数，指向有符号目标转速 (RPM) 的指针
 * @param  pfTargetCurrMa:  输出参数，指向有符号目标电流 (mA) 的指针
 * @retval 无
 */
void SetMode_GetVofaTargets(int32_t *pi32TargetRpm, float *pfTargetCurrMa)
{
    if (pi32TargetRpm != NULL)
    {
        *pi32TargetRpm = s_tModeCtx.i32TargetSpeedRpm;
    }

    if (pfTargetCurrMa != NULL)
    {
        float fSignedCurrMa = s_tModeCtx.fTargetCurrMa;
        if ((s_tModeCtx.eCtrlMode == CTRL_MODE_SPEED_LOOP) && (s_tModeCtx.ptSpeedLoop != NULL))
        {
            float fSpeedOutMa = SpeedLoop_GetOutputCurrentMa(s_tModeCtx.ptSpeedLoop);
            fSignedCurrMa = (s_tModeCtx.eMotorDir == BLDC_DIR_CW) ? fSpeedOutMa : -fSpeedOutMa;
        }
        *pfTargetCurrMa = fSignedCurrMa;
    }
}

