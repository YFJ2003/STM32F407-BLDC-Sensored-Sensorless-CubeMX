/**
 ******************************************************************************
 * @file    my_bldc_control.c
 * @author  猴子爱编程 / Antigravity
 * @version V6.0.0 (Sensorless BEMF ZC & 15us Deadtime Edition)
 * @date    2026-11-30
 * @brief   精简差量换相、15us硬件死区保护与无感反电动势过零调速BLDC驱动源文件
 * @note    编码格式：UTF-8（依赖CubeMX的MX_GPIO_Init完成PB13~15与PF10推挽下拉低电平初始化）
 ******************************************************************************
 */

#include "my_bldc_control.h"

/* 单步换相硬件资源映射结构体：将逻辑步序(1~6)直接绑定到对应的TIM1 CCR寄存器地址和下桥臂GPIO掩码 */
typedef struct
{
    volatile uint32_t *pCcrReg; /*!< 当前步序上桥臂PWM比较寄存器地址 (&TIM1->CCR1 / CCR2 / CCR3) */
    uint16_t u16LowPin;         /*!< 当前步序下桥臂导通GPIO引脚掩码 (BLDC_LOW_U/V/W_PIN) */
} BldcStepHwMap_t;

/* BLDC六步换相内部运行状态结构体 */
typedef struct
{
    volatile BldcRunFlag_e eRunFlag;        /*!< 电机当前运行状态标志 (BLDC_STOP:停机, BLDC_RUN:运行) */
    volatile BldcDir_e     eDirection;      /*!< 电机当前设定的旋转方向 (BLDC_DIR_CW / BLDC_DIR_CCW) */
    volatile uint16_t      u16UserTargetCcr;/*!< 用户目标CCR比较值（待闭环切入后平滑收敛到该目标） */
    volatile uint16_t      u16ActiveCcr;    /*!< 当前硬件生效的TIM1 CCR比较寄存器计数值 (0 ~ 4200) */
    volatile uint8_t       u8ActiveStep;    /*!< 当前正在导通的换相步序编号 (1 ~ 6，0表示全关断) */
    volatile uint8_t       u8IsrLock;       /*!< 换相原子互斥锁 (1:正在换相中, 0:空闲) */
} BldcCtrlObj_t;

/* 1~6步换相硬件常量查找表（H_PWM - L_ON调制方式：上桥臂PWM斩波，下桥臂GPIO恒通） */
static const BldcStepHwMap_t s_atStepMap[7] = {
    {NULL, 0U},                    /* Step 0: 全关断占位项 */
    {&TIM1->CCR1, BLDC_LOW_W_PIN}, /* Step 1: UH_WL -> U相上桥臂PWM, W相下桥臂(PB15)恒通 */
    {&TIM1->CCR2, BLDC_LOW_U_PIN}, /* Step 2: VH_UL -> V相上桥臂PWM, U相下桥臂(PB13)恒通 */
    {&TIM1->CCR2, BLDC_LOW_W_PIN}, /* Step 3: VH_WL -> V相上桥臂PWM, W相下桥臂(PB15)恒通 */
    {&TIM1->CCR3, BLDC_LOW_V_PIN}, /* Step 4: WH_VL -> W相上桥臂PWM, V相下桥臂(PB14)恒通 */
    {&TIM1->CCR1, BLDC_LOW_V_PIN}, /* Step 5: UH_VL -> U相上桥臂PWM, V相下桥臂(PB14)恒通 */
    {&TIM1->CCR3, BLDC_LOW_U_PIN}  /* Step 6: WH_UL -> W相上桥臂PWM, U相下桥臂(PB13)恒通 */
};

static BldcCtrlObj_t s_tBldcObj = {BLDC_STOP, BLDC_DIR_CW, 0U, 0U, 0U, 0U};

/* ======================== 内部硬件控制辅助函数 ============================ */

/**
 * @brief  微秒级阻塞死区延时函数（168MHz主频下精确等待MOS管彻底关断）
 */
static void BLDC_PrvDelayUs(uint16_t u16Us)
{
    volatile uint32_t u32Loops = (uint32_t)u16Us * 35UL;
    while (u32Loops > 0UL)
    {
        __NOP();
        u32Loops--;
    }
}

/**
 * @brief  原子级强制关闭全部上桥臂PWM与全部下桥臂开关管
 */
static inline void BLDC_PrvForceAllBridgesOff(void)
{
    TIM1->CCR1 = 0UL;
    TIM1->CCR2 = 0UL;
    TIM1->CCR3 = 0UL;
    BLDC_LOW_PORT->BSRR = BLDC_BSRR_LOW_ALL_OFF;
    s_tBldcObj.u8ActiveStep = 0U;
}

/**
 * @brief  将占空比百分比(0~100%)换算为TIM1的CCR寄存器比较值
 */
static uint16_t BLDC_PrvPercentToCcr(uint8_t u8Percent)
{
    if (u8Percent > BLDC_MAX_DUTY_LIMIT)
    {
        u8Percent = BLDC_MAX_DUTY_LIMIT;
    }
    uint32_t u32Arr = (TIM1->ARR != 0UL) ? TIM1->ARR : (SL_TIM1_FULL_PERIOD - 1UL);
    return (uint16_t)(((uint32_t)u8Percent * (u32Arr + 1UL)) / 100UL);
}

/**
 * @brief  立即将指定CCR值刷新到当前导通的上桥臂寄存器
 */
static inline void BLDC_PrvWriteActiveStepCcr(uint16_t u16NewCcr)
{
    s_tBldcObj.u16ActiveCcr = u16NewCcr;
    uint8_t u8Step = s_tBldcObj.u8ActiveStep;
    if ((s_tBldcObj.eRunFlag == BLDC_RUN) && (u8Step >= 1U) && (u8Step <= 6U))
    {
        *(s_atStepMap[u8Step].pCcrReg) = u16NewCcr;
    }
}

/**
 * @brief  在原子临界区保护下更新用户目标CCR（闭环时立即平滑跟进，启动期仅保存待切闭环使用）
 */
static void BLDC_PrvUpdateTargetCcr(uint16_t u16NewCcr)
{
    uint32_t u32Primask = __get_PRIMASK();
    __disable_irq();

    s_tBldcObj.u16UserTargetCcr = u16NewCcr;

    if ((s_tBldcObj.eRunFlag == BLDC_RUN) && (SL_DrvGetState() == SL_STATE_CLOSED_LOOP))
    {
        /* 仅当处于正常闭环调速状态且变化量较小(如按键微调)时可由TIM6 1ms平滑斜坡快速跟进；
         * 若在闭环状态下需立即刷新小步进也可直接写入当前寄存器 */
        if ((s_tBldcObj.u16ActiveCcr == u16NewCcr) || (s_tBldcObj.u8ActiveStep == 0U))
        {
            BLDC_PrvWriteActiveStepCcr(u16NewCcr);
        }
    }

    __set_PRIMASK(u32Primask);
}

/**
 * @brief  按需差量安全换相：仅关断退出桥臂 -> 插15us死区 -> 仅开启新接入桥臂
 * @param  u8TargetStep: 直接指定的物理六步换相步序编号 (1 ~ 6)
 */
static void BLDC_PrvSafeCommutateStep(uint8_t u8TargetStep)
{
    if ((s_tBldcObj.eRunFlag != BLDC_RUN) || (u8TargetStep < 1U) || (u8TargetStep > 6U) || (s_tBldcObj.u8IsrLock != 0U))
    {
        return;
    }
    s_tBldcObj.u8IsrLock = 1U;

    uint8_t u8PrevStep = s_tBldcObj.u8ActiveStep;
    if (u8TargetStep == u8PrevStep)
    {
        s_tBldcObj.u8IsrLock = 0U;
        return;
    }

    const BldcStepHwMap_t *ptNew  = &s_atStepMap[u8TargetStep];
    const BldcStepHwMap_t *ptPrev = (u8PrevStep <= 6U) ? &s_atStepMap[u8PrevStep] : &s_atStepMap[0];

    bool bHighChanged  = (ptPrev->pCcrReg != ptNew->pCcrReg);
    bool bLowChanged   = (ptPrev->u16LowPin != ptNew->u16LowPin);
    bool bNeedDeadtime = false;

    /* 1. 仅关断发生变化的旧桥臂（仍在导通的另一桥臂保持原状态不断开） */
    if (bHighChanged && (ptPrev->pCcrReg != NULL))
    {
        *(ptPrev->pCcrReg) = 0UL;
        bNeedDeadtime = true;
    }
    if (bLowChanged && (ptPrev->u16LowPin != 0U))
    {
        BLDC_LOW_PORT->BSRR = ((uint32_t)ptPrev->u16LowPin << 16U);
        bNeedDeadtime = true;
    }

    /* 2. 插入15us死区确保光耦与MOS彻底关断（从全关断Step 0首次起步自动跳过空等） */
    if (bNeedDeadtime)
    {
        BLDC_PrvDelayUs(BLDC_DEADTIME_US);
    }

    /* 3. 仅开启新步序对应的新桥臂 */
    if (bLowChanged)
    {
        BLDC_LOW_PORT->BSRR = (uint32_t)ptNew->u16LowPin;
    }
    if (bHighChanged)
    {
        *(ptNew->pCcrReg) = s_tBldcObj.u16ActiveCcr;
    }
    else if ((ptNew->pCcrReg != NULL) && (*(ptNew->pCcrReg) != s_tBldcObj.u16ActiveCcr))
    {
        *(ptNew->pCcrReg) = s_tBldcObj.u16ActiveCcr;
    }

    s_tBldcObj.u8ActiveStep = u8TargetStep;
    s_tBldcObj.u8IsrLock    = 0U;
}

/* ======================== 对外精简接口实现 ================================ */

/**
 * @brief  初始化BLDC无感控制状态、TIM5测速基准并启动TIM1(20kHz)与TIM6(1ms)
 */
void BLDC_CtrlInit(void)
{
    s_tBldcObj = (BldcCtrlObj_t){BLDC_STOP, BLDC_DIR_CW, 0U, 0U, 0U, 0U};
    BLDC_CtrlStop();

    SL_DrvInit(); /* 初始化无感模块并启动TIM5 1us自由运行计数器 */

    if (htim1.Instance == TIM1)
    {
        (void)HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
        (void)HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);
        (void)HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3);
        __HAL_TIM_MOE_ENABLE(&htim1);
        __HAL_TIM_CLEAR_FLAG(&htim1, TIM_FLAG_UPDATE);
        (void)HAL_TIM_Base_Start_IT(&htim1); /* 启动TIM1 20kHz更新中断（无感控制核心时基） */
    }

    if (htim6.Instance == TIM6)
    {
        __HAL_TIM_CLEAR_FLAG(&htim6, TIM_FLAG_UPDATE);
        (void)HAL_TIM_Base_Start_IT(&htim6); /* 启动TIM6 1ms周期中断（调速斜坡与看门狗） */
    }
}

/**
 * @brief  启动BLDC电机（驱动复位 -> 2ms自举预充电 -> 启动无感三段式预定位与加速）
 */
void BLDC_CtrlStart(BldcDir_e eDir, uint8_t u8TargetDutyPercent)
{
    BldcDir_e eValidDir = (eDir == BLDC_DIR_CCW) ? BLDC_DIR_CCW : BLDC_DIR_CW;
    uint16_t u16InitCcr = BLDC_PrvPercentToCcr(u8TargetDutyPercent);

    s_tBldcObj.eRunFlag = BLDC_STOP;
    BLDC_PrvForceAllBridgesOff();

    /* 1. 复位PF10清除驱动板过流比较器锁存并使能IR2110 */
    HAL_GPIO_WritePin(BLDC_SD_PORT, BLDC_SD_PIN, GPIO_PIN_RESET);
    BLDC_PrvDelayUs(500U);
    HAL_GPIO_WritePin(BLDC_SD_PORT, BLDC_SD_PIN, GPIO_PIN_SET);

    /* 2. 三路下桥臂导通2ms为高侧自举电容预充电（此时上桥臂CCR全为0，绝无直通风险） */
    BLDC_LOW_PORT->BSRR = (uint32_t)BLDC_LOW_ALL_PINS;
    BLDC_PrvDelayUs(2000U);
    BLDC_PrvForceAllBridgesOff();
    BLDC_PrvDelayUs(50U);

    /* 3. 在临界区内初始化无感三段式状态机并执行首步预定位导通 */
    uint32_t u32Primask = __get_PRIMASK();
    __disable_irq();

    s_tBldcObj.eDirection       = eValidDir;
    s_tBldcObj.u16UserTargetCcr = u16InitCcr;
    s_tBldcObj.u16ActiveCcr     = BLDC_PrvPercentToCcr(SL_ALIGN_START_DUTY_PCT);
    s_tBldcObj.u8IsrLock        = 0U;

    SL_DrvStart((SlDir_e)eValidDir);
    s_tBldcObj.eRunFlag = BLDC_RUN;
    BLDC_PrvSafeCommutateStep(SL_ALIGN_STEP);

    __set_PRIMASK(u32Primask);
}

/**
 * @brief  紧急停机并关断全部功率桥臂与栅极驱动芯片
 */
void BLDC_CtrlStop(void)
{
    uint32_t u32Primask = __get_PRIMASK();
    __disable_irq();

    s_tBldcObj.eRunFlag         = BLDC_STOP;
    s_tBldcObj.u16ActiveCcr     = 0U;
    s_tBldcObj.u16UserTargetCcr = 0U;
    s_tBldcObj.u8IsrLock        = 0U;

    SL_DrvStop();
    BLDC_PrvForceAllBridgesOff();
    HAL_GPIO_WritePin(BLDC_SD_PORT, BLDC_SD_PIN, GPIO_PIN_RESET);

    __set_PRIMASK(u32Primask);
}

/**
 * @brief  按百分比设置目标占空比 (0 ~ 100%)
 */
void BLDC_CtrlSetDutyPercent(uint8_t u8TargetDutyPercent)
{
    BLDC_PrvUpdateTargetCcr(BLDC_PrvPercentToCcr(u8TargetDutyPercent));
}

/**
 * @brief  直接设置TIM1目标比较值CCR (0 ~ 4200)
 */
void BLDC_CtrlSetCcrPercent(uint16_t u16TargetCcr)
{
    uint32_t u32Period = ((TIM1->ARR != 0UL) ? TIM1->ARR : (SL_TIM1_FULL_PERIOD - 1UL)) + 1UL;
    uint16_t u16MaxCcr = (uint16_t)((u32Period * (uint32_t)BLDC_MAX_DUTY_LIMIT) / 100UL);

    if (u16TargetCcr > u16MaxCcr)
    {
        u16TargetCcr = u16MaxCcr;
    }

    BLDC_PrvUpdateTargetCcr(u16TargetCcr);
}

/**
 * @brief  安全切换电机旋转方向（停机时直接保存方向；运行中先全关断滑行再重新无感启动）
 */
void BLDC_CtrlSetDirection(BldcDir_e eDir)
{
    BldcDir_e eNewDir = (eDir == BLDC_DIR_CCW) ? BLDC_DIR_CCW : BLDC_DIR_CW;
    if (eNewDir == s_tBldcObj.eDirection)
    {
        return;
    }

    uint32_t u32Primask = __get_PRIMASK();
    __disable_irq();

    s_tBldcObj.eDirection = eNewDir;
    if (s_tBldcObj.eRunFlag == BLDC_RUN)
    {
        s_tBldcObj.u16ActiveCcr = 0U;
        BLDC_PrvForceAllBridgesOff();
        SL_DrvRequestReverse((SlDir_e)eNewDir);
    }

    __set_PRIMASK(u32Primask);
}

/**
 * @brief  TIM1 20kHz更新中断处理：推进无感三段式启动与过零闭环换相（主实时入口）
 */
void BLDC_CtrlOnTim1UpdateIsr(void)
{
    if (s_tBldcObj.eRunFlag != BLDC_RUN)
    {
        return;
    }

    SlAction_t tAction;
    SL_DrvTick20kHz(s_tBldcObj.u16UserTargetCcr, &tAction);

    if (tAction.bFaultStop)
    {
        BLDC_CtrlStop();
        return;
    }

    if (tAction.bForceAllOff)
    {
        s_tBldcObj.u16ActiveCcr = 0U;
        BLDC_PrvForceAllBridgesOff();
        return;
    }

    if (tAction.bOverrideCcr)
    {
        if (tAction.bNeedCommutate)
        {
            s_tBldcObj.u16ActiveCcr = tAction.u16StartupCcr;
        }
        else if (s_tBldcObj.u16ActiveCcr != tAction.u16StartupCcr)
        {
            BLDC_PrvWriteActiveStepCcr(tAction.u16StartupCcr);
        }
    }

    if (tAction.bNeedCommutate)
    {
        BLDC_PrvSafeCommutateStep(tAction.u8TargetStep);
    }
}

/**
 * @brief  TIM6 1ms中断处理：闭环CCR平滑斜坡跟踪与无感停转超时看门狗
 */
void BLDC_CtrlOnTim6UpdateIsr(void)
{
    if ((s_tBldcObj.eRunFlag == BLDC_RUN) && (SL_DrvGetState() == SL_STATE_CLOSED_LOOP))
    {
        uint32_t u32Primask = __get_PRIMASK();
        __disable_irq();

        uint16_t u16Target = s_tBldcObj.u16UserTargetCcr;
        uint16_t u16Curr   = s_tBldcObj.u16ActiveCcr;

        if (u16Curr < u16Target)
        {
            uint16_t u16Diff = u16Target - u16Curr;
            uint16_t u16Next = u16Curr + ((u16Diff > BLDC_CLOSED_LOOP_SLEW_CCR) ? BLDC_CLOSED_LOOP_SLEW_CCR : u16Diff);
            BLDC_PrvWriteActiveStepCcr(u16Next);
        }
        else if (u16Curr > u16Target)
        {
            uint16_t u16Diff = u16Curr - u16Target;
            uint16_t u16Next = u16Curr - ((u16Diff > BLDC_CLOSED_LOOP_SLEW_CCR) ? BLDC_CLOSED_LOOP_SLEW_CCR : u16Diff);
            BLDC_PrvWriteActiveStepCcr(u16Next);
        }

        __set_PRIMASK(u32Primask);
    }

    SL_DrvWatchdog1ms();
}

/**
 * @brief  查询电机当前是否处于运行状态
 */
bool BLDC_CtrlIsRunning(void)
{
    return (s_tBldcObj.eRunFlag == BLDC_RUN);
}

/**
 * @brief  获取当前平滑滤波后的电机机械转速 (RPM)
 */
int32_t BLDC_CtrlGetSpeedRpm(void)
{
    return SL_DrvGetSpeedRpm();
}

/**
 * @brief  获取当前无感控制状态机阶段
 */
SlState_e BLDC_CtrlGetSensorlessState(void)
{
    return SL_DrvGetState();
}

/**
 * @brief  获取无感控制最近故障码
 */
SlFault_e BLDC_CtrlGetFault(void)
{
    return SL_DrvGetFault();
}
