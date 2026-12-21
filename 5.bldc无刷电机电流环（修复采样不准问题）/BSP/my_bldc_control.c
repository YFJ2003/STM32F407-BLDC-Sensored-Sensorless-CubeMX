/**
 ******************************************************************************
 * @file    my_bldc_control.c
 * @author  猴子爱编程
 * @version V6.4.0 (Single-Channel Valley-Symmetric CCR4=60 Edition)
 * @date    2026-11-16
 * @brief   适配TIM1_CH4(OC4REF, CCR4=60)单通道波谷中心对称采样的BLDC六步换相驱动源文件
 * @note    编码格式：UTF-8（CCR立即生效；主换相由TIM5负责；TIM6仅做停转看门狗与ADC2更新）
 ******************************************************************************
 */

#include "my_bldc_control.h"

/* 单步换相硬件资源映射结构体 */
typedef struct
{
    volatile uint32_t *pCcrReg; /*!< 当前步序上桥臂PWM比较寄存器地址 (&TIM1->CCR1 / CCR2 / CCR3) */
    uint16_t u16LowPin;         /*!< 当前步序下桥臂导通GPIO引脚掩码 (BLDC_LOW_U/V/W_PIN) */
} BldcStepHwMap_t;

/* BLDC六步换相内部运行状态结构体 */
typedef struct
{
    volatile BldcRunFlag_e eRunFlag; /*!< 电机当前运行状态标志 (BLDC_STOP / BLDC_RUN) */
    volatile BldcDir_e eDirection;   /*!< 电机当前设定的旋转方向 (BLDC_DIR_CW / BLDC_DIR_CCW) */
    volatile uint16_t u16ActiveCcr;  /*!< 当前实际生效的TIM1 CCR比较值 (0 ~ 4200) */
    volatile uint8_t u8ActiveStep;   /*!< 当前正在导通的换相步序编号 (1 ~ 6，0表示全关断) */
    volatile uint8_t u8IsrLock;      /*!< 换相原子互斥锁 (1:正在换相中, 0:空闲) */
} BldcCtrlObj_t;

/* 1~6步换相硬件常量查找表（H_PWM - L_ON调制方式） */
static const BldcStepHwMap_t s_atStepMap[7] = {
    {NULL, 0U},                    /* Step 0: 全关断占位项 */
    {&TIM1->CCR1, BLDC_LOW_W_PIN}, /* Step 1: UH_WL -> U相上桥臂PWM, W相下桥臂(PB15)恒通 */
    {&TIM1->CCR2, BLDC_LOW_U_PIN}, /* Step 2: VH_UL -> V相上桥臂PWM, U相下桥臂(PB13)恒通 */
    {&TIM1->CCR2, BLDC_LOW_W_PIN}, /* Step 3: VH_WL -> V相上桥臂PWM, W相下桥臂(PB15)恒通 */
    {&TIM1->CCR3, BLDC_LOW_V_PIN}, /* Step 4: WH_VL -> W相上桥臂PWM, V相下桥臂(PB14)恒通 */
    {&TIM1->CCR1, BLDC_LOW_V_PIN}, /* Step 5: UH_VL -> U相上桥臂PWM, V相下桥臂(PB14)恒通 */
    {&TIM1->CCR3, BLDC_LOW_U_PIN}  /* Step 6: WH_UL -> W相上桥臂PWM, U相下桥臂(PB13)恒通 */
};

static BldcCtrlObj_t s_tBldcObj = {BLDC_STOP, BLDC_DIR_CW, 0U, 0U, 0U};

/* ======================== 内部硬件控制辅助函数 ============================ */

/**
 * @brief  微秒级阻塞死区延时函数（168MHz主频下精确等待MOS管关断）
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
 * @brief  原子级强制关闭全部上桥臂PWM与全部下桥臂开关管（保持TIM1->CCR4触发基准不变）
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
 * @brief  直接将指定的瞬时CCR值写入硬件寄存器并同步更新波谷对称采样触发点CCR4
 */
static void BLDC_PrvApplyActiveCcrNow(uint16_t u16NewActiveCcr)
{
    uint16_t u16TrigCcr4 = BLDC_ADC_TRIG_SYMMETRIC_CCR4;
    if (u16NewActiveCcr == 0U)
    {
        /* CCR=0 进入被动滑行感应电流检测，匹配三通道扫描窗口中心 CCR4 = 180 */
        u16TrigCcr4 = BLDC_ADC_TRIG_SCAN3_CCR4;
    }
    else if (u16NewActiveCcr < BLDC_ADC_TRIG_SAFE_MIN_CCR)
    {
        /* 极窄占空比(CCR < 80)时自适应微调单通道触发点，防止滑出有效导通脉冲 */
        u16TrigCcr4 = (u16NewActiveCcr > 20U) ? (uint16_t)(u16NewActiveCcr - 15U) : 10U;
    }

    uint32_t u32Primask = __get_PRIMASK();
    __disable_irq();

    s_tBldcObj.u16ActiveCcr = u16NewActiveCcr;
    TIM1->CCR4              = u16TrigCcr4;

    if (u16NewActiveCcr == 0U)
    {
        BLDC_PrvForceAllBridgesOff();
    }
    else if (s_tBldcObj.eRunFlag == BLDC_RUN)
    {
        uint8_t u8Step = s_tBldcObj.u8ActiveStep;
        if ((u8Step >= 1U) && (u8Step <= 6U))
        {
            *(s_atStepMap[u8Step].pCcrReg) = u16NewActiveCcr;
        }
    }

    if (u32Primask == 0UL)
    {
        __enable_irq();
    }
}

/**
 * @brief  按需差量安全换相：仅关断退出桥臂 -> 插3us死区 -> 仅开启新接入桥臂
 */
static void BLDC_PrvSafeCommutate(uint8_t u8HallState)
{
    if ((s_tBldcObj.eRunFlag != BLDC_RUN) || (s_tBldcObj.u16ActiveCcr == 0U) ||
        (u8HallState < 1U) || (u8HallState > 6U) || (s_tBldcObj.u8IsrLock != 0U))
    {
        return;
    }
    s_tBldcObj.u8IsrLock = 1U;

    uint8_t u8TargetStep = (s_tBldcObj.eDirection == BLDC_DIR_CW) ? u8HallState : (7U - u8HallState);
    uint8_t u8PrevStep   = s_tBldcObj.u8ActiveStep;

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

    /* 1. 仅关断发生变化的旧桥臂 */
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

    /* 2. 仅当确实关断了旧导通桥臂时才插入3us死区 */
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

    s_tBldcObj.u8ActiveStep = u8TargetStep;
    s_tBldcObj.u8IsrLock    = 0U;
}

/* ======================== 对外精简接口实现 ================================ */

/**
 * @brief  初始化BLDC控制状态、霍尔与ADC驱动并启动TIM1 PWM与TIM6时基
 */
void BLDC_CtrlInit(void)
{
    s_tBldcObj = (BldcCtrlObj_t){BLDC_STOP, BLDC_DIR_CW, 0U, 0U, 0U};

    HALL_DrvInit();
    ADC_DrvInit();
    BLDC_CtrlStop();

    (void)HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
    (void)HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);
    (void)HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3);
    (void)HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_4);

    (void)HAL_TIM_Base_Start_IT(&htim6);
    (void)HAL_TIM_Base_Start_IT(&htim7);
}

/**
 * @brief  启动BLDC电机（芯片复位 -> 2ms自举预充电 -> 直接按设定占空比首步换相）
 */
void BLDC_CtrlStart(BldcDir_e eDir, uint8_t u8TargetDutyPercent)
{
    s_tBldcObj.eRunFlag = BLDC_STOP;
    BLDC_PrvForceAllBridgesOff();

    /* 1. 复位PF10清除驱动板过流比较器锁存并使能IR2110 */
    HAL_GPIO_WritePin(BLDC_SD_PORT, BLDC_SD_PIN, GPIO_PIN_RESET);
    BLDC_PrvDelayUs(500U);
    HAL_GPIO_WritePin(BLDC_SD_PORT, BLDC_SD_PIN, GPIO_PIN_SET);

    /* 2. 三路下桥臂导通2ms为高侧自举电容预充电 */
    BLDC_LOW_PORT->BSRR = (uint32_t)BLDC_LOW_ALL_PINS;
    BLDC_PrvDelayUs(2000U);
    BLDC_PrvForceAllBridgesOff();
    BLDC_PrvDelayUs(50U);

    /* 3. 配置旋转方向与初始CCR，对齐当前霍尔位置并执行首步换相 */
    uint8_t u8InitSector = HALL_DrvReadStablePort();
    HALL_DrvSyncSector(u8InitSector);

    s_tBldcObj.eDirection = (eDir == BLDC_DIR_CCW) ? BLDC_DIR_CCW : BLDC_DIR_CW;
    s_tBldcObj.u8IsrLock  = 0U;
    s_tBldcObj.eRunFlag   = BLDC_RUN;
    BLDC_CtrlSetDutyPercent(u8TargetDutyPercent);
}

/**
 * @brief  紧急停机并关断全部功率桥臂与栅极驱动芯片（保留惯性滑行与手拨测速/电流检测）
 */
void BLDC_CtrlStop(void)
{
    s_tBldcObj.eRunFlag     = BLDC_STOP;
    s_tBldcObj.u16ActiveCcr = 0U;
    TIM1->CCR4              = BLDC_ADC_TRIG_SCAN3_CCR4;

    BLDC_PrvForceAllBridgesOff();
    HAL_GPIO_WritePin(BLDC_SD_PORT, BLDC_SD_PIN, GPIO_PIN_RESET);
}

/**
 * @brief  设置TIM1比较值CCR (0 ~ 4200)，立即写入硬件并生效
 * @note   若当前步序为0且目标>0，则立即对齐霍尔并完成首步换相
 */
void BLDC_CtrlSetCcr(uint16_t u16TargetCcr)
{
    const uint16_t u16MaxCcr = (uint16_t)((BLDC_PWM_PERIOD_TICKS * (uint32_t)BLDC_MAX_DUTY_LIMIT) / 100UL);
    if (u16TargetCcr > u16MaxCcr)
    {
        u16TargetCcr = u16MaxCcr;
    }

    /* 立即将 CCR 写入 TIM1->CCR1/2/3 及采样触发点 CCR4 */
    BLDC_PrvApplyActiveCcrNow(u16TargetCcr);

    /* 从全关断起步时，立即按当前霍尔位置完成首步换相 */
    if ((u16TargetCcr > 0U) && (s_tBldcObj.eRunFlag == BLDC_RUN) && (s_tBldcObj.u8ActiveStep == 0U))
    {
        uint8_t u8CurSector = HALL_DrvReadStablePort();
        HALL_DrvSyncSector(u8CurSector);
        BLDC_PrvSafeCommutate(u8CurSector);
    }
}

/**
 * @brief  按百分比设置占空比并立即生效 (0 ~ 100%)
 */
void BLDC_CtrlSetDutyPercent(uint8_t u8TargetDutyPercent)
{
    if (u8TargetDutyPercent > BLDC_MAX_DUTY_LIMIT)
    {
        u8TargetDutyPercent = BLDC_MAX_DUTY_LIMIT;
    }
    uint16_t u16NewCcr = (uint16_t)(((uint32_t)u8TargetDutyPercent * BLDC_PWM_PERIOD_TICKS) / 100UL);
    BLDC_CtrlSetCcr(u16NewCcr);
}

/**
 * @brief  安全切换电机旋转方向（先全关断死区再反向换相）
 */
void BLDC_CtrlSetDirection(BldcDir_e eDir)
{
    BldcDir_e eNewDir = (eDir == BLDC_DIR_CCW) ? BLDC_DIR_CCW : BLDC_DIR_CW;
    if (eNewDir != s_tBldcObj.eDirection)
    {
        BLDC_PrvForceAllBridgesOff();
        BLDC_PrvDelayUs(50U);
        s_tBldcObj.eDirection = eNewDir;
        if ((s_tBldcObj.eRunFlag == BLDC_RUN) && (s_tBldcObj.u16ActiveCcr > 0U))
        {
            uint8_t u8CurSector = HALL_DrvReadStablePort();
            HALL_DrvSyncSector(u8CurSector);
            BLDC_PrvSafeCommutate(u8CurSector);
        }
    }
}

/**
 * @brief  TIM5霍尔捕获中断处理：全工况实时检测边沿并解算转速，仅在主动驱动时触发功率管换相
 */
void BLDC_CtrlOnHallEdgeIsr(void)
{
    uint8_t u8NewSector = 0U;
    if (HALL_DrvCheckEdge(&u8NewSector))
    {
        if ((s_tBldcObj.eRunFlag == BLDC_RUN) && (s_tBldcObj.u16ActiveCcr > 0U))
        {
            BLDC_PrvSafeCommutate(u8NewSector);
        }
    }
}

/**
 * @brief  TIM6 1ms中断处理：停转看门狗与ADC2常规采样
 * @note   主换相由TIM5负责，CCR由SetCcr立即写入，此处不再做斜坡与兜底换相
 */
void BLDC_CtrlOnTim6UpdateIsr(void)
{
    HALL_DrvWatchdog1ms();
    ADC_DrvProcessRegularTask();
}

/**
 * @brief  获取当前正在导通的换相步序编号 (1 ~ 6，0表示全桥关断)
 */
uint8_t BLDC_CtrlGetActiveStep(void)
{
    return s_tBldcObj.u8ActiveStep;
}



