/**
 ******************************************************************************
 * @file    my_bldc_control.c
 * @author  猴子爱编程
 * @version V6.0.1 (CubeMX-Aligned & Stop-Speed-Reset Edition)
 * @date    2026-11-15
 * @brief   适配TIM1_CH4(OC4REF, CCR4=180)波谷中心对称采样的BLDC六步换相驱动源文件
 * @note    编码格式：UTF-8（停机立即同步复位测速上下文，启动与换向自动对齐当前扇区）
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
    volatile uint16_t u16ActiveCcr;  /*!< 当前生效的TIM1 CCR比较寄存器计数值 (0 ~ 4200) */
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
 * @brief  按需差量安全换相：仅关断退出桥臂 -> 插3us死区 -> 仅开启新接入桥臂
 */
static void BLDC_PrvSafeCommutate(uint8_t u8HallState)
{
    if ((s_tBldcObj.eRunFlag != BLDC_RUN) || (u8HallState < 1U) || (u8HallState > 6U) || (s_tBldcObj.u8IsrLock != 0U))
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
 * @note   CCR4=180 触发点、CH1~3禁预装载及 MOE 使能均由 CubeMX 与 HAL_TIM_PWM_Start 自动完成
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

    /* 3. 配置旋转方向、重置并同步霍尔初始位置，随后执行静态首步换相 */
    uint8_t u8InitSector = HALL_DrvReadStablePort();
    HALL_DrvReset();
    HALL_DrvSyncSector(u8InitSector);

    s_tBldcObj.eDirection = (eDir == BLDC_DIR_CCW) ? BLDC_DIR_CCW : BLDC_DIR_CW;
    BLDC_CtrlSetDutyPercent(u8TargetDutyPercent);
    s_tBldcObj.u8IsrLock  = 0U;

    s_tBldcObj.eRunFlag = BLDC_RUN;
    BLDC_PrvSafeCommutate(u8InitSector);
}

/**
 * @brief  紧急停机并关断全部功率桥臂与栅极驱动芯片，同时立即清零测速状态
 */
void BLDC_CtrlStop(void)
{
    s_tBldcObj.eRunFlag     = BLDC_STOP;
    s_tBldcObj.u16ActiveCcr = 0U;
    TIM1->CCR4              = BLDC_ADC_TRIG_SYMMETRIC_CCR4;

    BLDC_PrvForceAllBridgesOff();
    HAL_GPIO_WritePin(BLDC_SD_PORT, BLDC_SD_PIN, GPIO_PIN_RESET);
    HALL_DrvReset();
}

/**
 * @brief  直接设置TIM1目标比较值CCR并立即刷新当前导通上桥臂输出 (0 ~ 4200)
 */
void BLDC_CtrlSetCcr(uint16_t u16TargetCcr)
{
    const uint16_t u16MaxCcr = (uint16_t)((BLDC_PWM_PERIOD_TICKS * (uint32_t)BLDC_MAX_DUTY_LIMIT) / 100UL);
    if (u16TargetCcr > u16MaxCcr)
    {
        u16TargetCcr = u16MaxCcr;
    }

    /* 正常占空比锁定CCR4=180实现跨波谷(CNT=0)中心对称采样；极窄脉冲(<220)时向波谷中心收缩避开开关沿 */
    uint16_t u16TrigCcr4 = BLDC_ADC_TRIG_SYMMETRIC_CCR4;
    if ((u16TargetCcr > 0U) && (u16TargetCcr < BLDC_ADC_TRIG_SAFE_MIN_CCR))
    {
        u16TrigCcr4 = (u16TargetCcr > 30U) ? (uint16_t)(u16TargetCcr - 20U) : 10U;
    }

    uint32_t u32Primask = __get_PRIMASK();
    __disable_irq();

    s_tBldcObj.u16ActiveCcr = u16TargetCcr;
    TIM1->CCR4              = u16TrigCcr4;

    uint8_t u8Step = s_tBldcObj.u8ActiveStep;
    if ((s_tBldcObj.eRunFlag == BLDC_RUN) && (u8Step >= 1U) && (u8Step <= 6U))
    {
        *(s_atStepMap[u8Step].pCcrReg) = u16TargetCcr;
    }

    if (u32Primask == 0UL)
    {
        __enable_irq();
    }
}

/**
 * @brief  按百分比设置目标占空比并立即刷新当前导通上桥臂输出 (0 ~ 100%)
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
        if (s_tBldcObj.eRunFlag == BLDC_RUN)
        {
            uint8_t u8CurSector = HALL_DrvReadStablePort();
            HALL_DrvSyncSector(u8CurSector);
            BLDC_PrvSafeCommutate(u8CurSector);
        }
    }
}

/**
 * @brief  TIM5霍尔捕获中断处理：检测到有效边沿跳变立即执行差量换相
 */
void BLDC_CtrlOnHallEdgeIsr(void)
{
    uint8_t u8NewSector = 0U;
    if ((s_tBldcObj.eRunFlag == BLDC_RUN) && HALL_DrvCheckEdge(&u8NewSector))
    {
        BLDC_PrvSafeCommutate(u8NewSector);
    }
}

/**
 * @brief  TIM6 1ms中断处理：兜底防堵转换相、停转看门狗与ADC2常规采样
 */
void BLDC_CtrlOnTim6UpdateIsr(void)
{
    if (s_tBldcObj.eRunFlag == BLDC_RUN)
    {
        uint8_t u8NewSector = 0U;
        if (HALL_DrvCheckEdge(&u8NewSector))
        {
            BLDC_PrvSafeCommutate(u8NewSector);
        }
    }

    HALL_DrvWatchdog1ms();
    ADC_DrvProcessRegularTask();
}

/**
 * @brief  获取当前正在导通的换相步序编号 (1 ~ 6)
 */
uint8_t BLDC_CtrlGetActiveStep(void)
{
    return s_tBldcObj.u8ActiveStep;
}

