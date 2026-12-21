/**
 ******************************************************************************
 * @file    Set_Mode.c
 * @author  猴子爱编程
 * @version V1.1.0 (LADRC + Feedforward Cascade Optimization Edition)
 * @date    2026-11-26
 * @brief   BLDC三模式(开环CCR/电流闭环/速度-电流串级双闭环)切换与按键调参管理源文件
 ******************************************************************************
 */

#include "Set_Mode.h"

/* ============================ 内部运行上下文结构体定义 ==================== */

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

static SetMode_Ctx_t s_tModeCtx;

/* ============================ 内部静态辅助函数 ============================ */

static void SetMode_PrvUpdateModeLeds(CtrlMode_e eMode)
{
    switch (eMode)
    {
    case CTRL_MODE_OPEN_LOOP:
        BSP_Led01_Set(false, true);
        break;

    case CTRL_MODE_CURRENT_LOOP:
        BSP_Led01_Set(true, false);
        break;

    case CTRL_MODE_SPEED_LOOP:
        BSP_Led01_Set(true, true);
        break;

    default:
        BSP_Led01_Set(false, false);
        break;
    }
}

static void SetMode_PrvSafeStopAndResetAll(void)
{
    if ((s_tModeCtx.ptCurrLoop == NULL) || (s_tModeCtx.ptSpeedLoop == NULL))
    {
        return;
    }

    SpeedLoop_SetEnable(s_tModeCtx.ptSpeedLoop, false);
    CurrentLoop_SetEnable(s_tModeCtx.ptCurrLoop, false);
    SpeedLoop_ClearFault(s_tModeCtx.ptSpeedLoop);
    CurrentLoop_ClearFault(s_tModeCtx.ptCurrLoop);
    BLDC_CtrlStop();

    s_tModeCtx.bOpenLoopRunning  = false;
    s_tModeCtx.i32OpenLoopCcr    = 0L;
    s_tModeCtx.fTargetCurrMa     = 0.0f;
    s_tModeCtx.i32TargetSpeedRpm = 0L;
}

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

static void SetMode_PrvApplyOpenLoopCcr(int32_t i32SignedCcr)
{
    if (i32SignedCcr == 0L)
    {
        BLDC_CtrlStop();
        s_tModeCtx.bOpenLoopRunning = false;
        return;
    }

    BldcDir_e eTargetDir = (i32SignedCcr > 0L) ? BLDC_DIR_CW : BLDC_DIR_CCW;
    uint16_t  u16AbsCcr  = (uint16_t)((i32SignedCcr > 0L) ? i32SignedCcr : -i32SignedCcr);

    if (!s_tModeCtx.bOpenLoopRunning)
    {
        s_tModeCtx.eMotorDir = eTargetDir;
        BLDC_CtrlStart(eTargetDir, 0U);
        BLDC_CtrlSetCcr(u16AbsCcr);
        s_tModeCtx.bOpenLoopRunning = true;
    }
    else
    {
        if (s_tModeCtx.eMotorDir != eTargetDir)
        {
            s_tModeCtx.eMotorDir = eTargetDir;
            BLDC_CtrlSetDirection(eTargetDir);
        }
        BLDC_CtrlSetCcr(u16AbsCcr);
    }
}

static void SetMode_PrvApplyCurrentLoopTarget(float fSignedTargetMa)
{
    if (s_tModeCtx.ptCurrLoop == NULL)
    {
        return;
    }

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
        s_tModeCtx.eMotorDir = eTargetDir;
        CurrentLoop_ClearFault(s_tModeCtx.ptCurrLoop);
        BLDC_CtrlStart(eTargetDir, 0U);
        CurrentLoop_SetTargetMa(s_tModeCtx.ptCurrLoop, fAbsTargetMa);
        CurrentLoop_SetEnable(s_tModeCtx.ptCurrLoop, true);
    }
    else
    {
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

static void SetMode_PrvApplySpeedLoopTarget(int32_t i32SignedTargetRpm)
{
    if ((s_tModeCtx.ptCurrLoop == NULL) || (s_tModeCtx.ptSpeedLoop == NULL))
    {
        return;
    }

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

    /* 1. 初始化电流内环控制器 */
    CurrentLoop_Init(s_tModeCtx.ptCurrLoop,
                     CURR_LOOP_PERIOD_SEC,
                     (uint16_t)BLDC_PWM_PERIOD_TICKS,
                     CURR_LOOP_MAX_TARGET_MA);
    CurrentLoop_ConfigFilterAndRamp(s_tModeCtx.ptCurrLoop, CURR_LOOP_RAMP_50US_MA, 1.0f);

    /* 2. 初始化速度外环 LADRC 控制器 */
    SpeedLoop_Init(s_tModeCtx.ptSpeedLoop,
                   SPEED_LOOP_PERIOD_SEC,
                   (float)SPEED_LOOP_MAX_TARGET_RPM,
                   CURR_LOOP_MAX_TARGET_MA);
    SpeedLoop_ConfigFilterAndRamp(s_tModeCtx.ptSpeedLoop, SPEED_LOOP_RAMP_200US_RPM, SPEED_LOOP_DEFAULT_LPF_ALPHA);
}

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

    /* 串级双闭环模式下禁用电流内环斜坡，避免给速度外环 LADRC 引入额外相位滞后；
     * 电流单闭环模式下恢复斜坡规划以抑制手动阶跃冲击 */
    if (s_tModeCtx.ptCurrLoop != NULL)
    {
        if (eNewMode == CTRL_MODE_SPEED_LOOP)
        {
            CurrentLoop_ConfigFilterAndRamp(s_tModeCtx.ptCurrLoop, 0.0f, 1.0f);
        }
        else
        {
            CurrentLoop_ConfigFilterAndRamp(s_tModeCtx.ptCurrLoop, CURR_LOOP_RAMP_50US_MA, 1.0f);
        }
    }

    s_tModeCtx.eCtrlMode = eNewMode;
    SetMode_PrvUpdateModeLeds(eNewMode);
}

void SetMode_SwitchNext(void)
{
    CtrlMode_e eNextMode = (CtrlMode_e)(((uint8_t)s_tModeCtx.eCtrlMode + 1U) % (uint8_t)CTRL_MODE_MAX);
    SetMode_SwitchTo(eNextMode, true);
}

void SetMode_TaskProcess(void)
{
    SetMode_PrvCheckFaultInterlock();

    BspKeyVal_e eKeyVal = BSP_KeyScanPolling(BSP_KEY_MODE_SINGLE);

    switch (eKeyVal)
    {
    case BSP_KEY0_PRES:
        SetMode_SwitchNext();
        break;

    case BSP_KEY1_PRES:
        SetMode_PrvStepTarget(1);
        break;

    case BSP_KEY2_PRES:
        SetMode_PrvStepTarget(-1);
        break;

    default:
        break;
    }
}

CtrlMode_e SetMode_GetCurrentMode(void)
{
    return s_tModeCtx.eCtrlMode;
}

BldcDir_e SetMode_GetMotorDir(void)
{
    return s_tModeCtx.eMotorDir;
}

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

