/**
 ******************************************************************************
 * @file    my_bldc_control.c
 * @author  猴子爱编程
 * @version V8.0.0 (TIM7 50us Current Closed-Loop & Bumpless Handoff Edition)
 * @date    2026-12-01
 * @brief   精简差量换相、15us硬件死区保护与TIM7(50us)电流闭环BLDC驱动源文件
 * @note    编码格式：UTF-8（ARM Compiler 5 严格零警告版本）
 *          模块职责：功率驱动执行与电流内环控制层：
 *          1. TIM5 (20us, 优先级0) 调度无感状态机与六步差量换相；
 *          2. TIM7 (50us, 优先级3) 在无感切入闭环后，读取 ADC1 波谷采样得到的平滑母线电流 Ic，
 *             执行位置式PI闭环调节并无扰刷新 TIM1->CCRx 占空比；
 *          3. TIM6 (1ms, 优先级1) 执行停转看门狗与 ADC2 母线电压/NTC温度解算。
 ******************************************************************************
 */

#include "my_bldc_control.h" /* 引入本模块头文件及无感/电流环模块声明 */
#include "get_adc.h"         /* 引入母线回路电流反馈 ADC_DrvGetLoopCurrentIcmA() 及规则组任务接口 */

/**
 * @brief 单步换相硬件映射结构体
 * @note  将逻辑换相步序 (1 ~ 6) 直接绑定到对应的上桥臂PWM比较寄存器地址和下桥臂GPIO引脚掩码
 */
typedef struct
{
    volatile uint32_t *pCcrReg;   /*!< 当前步序上桥臂PWM比较寄存器地址 (&TIM1->CCR1 / CCR2 / CCR3) */
    uint16_t           u16LowPin; /*!< 当前步序下桥臂恒通GPIO引脚掩码 (BLDC_LOW_U/V/W_PIN) */
} BldcStepHwMap_t;

/**
 * @brief BLDC六步换相与电流闭环运行上下文结构体（封装所有模块内部私有状态，防止外部误改）
 */
typedef struct
{
    volatile BldcRunFlag_e eRunFlag;          /*!< 电机运行状态标志 (BLDC_STOP:停机, BLDC_RUN:运行) */
    volatile BldcDir_e     eDirection;        /*!< 电机当前设定的旋转方向 (BLDC_DIR_CW / BLDC_DIR_CCW) */
    volatile float         fUserTargetCurrMa; /*!< 用户设定的闭环目标母线回路电流 [单位: mA] */
    volatile uint16_t      u16ActiveCcr;      /*!< 当前硬件实际写入TIM1->CCRx生效的比较值 */
    volatile uint8_t       u8ActiveStep;      /*!< 当前正在导通的换相步序编号 (1 ~ 6，0表示全关断) */
    volatile uint8_t       u8IsrLock;         /*!< 换相原子互斥锁 (1:正在执行换相序列, 0:空闲) */
    volatile bool          bCurrLoopPrimed;   /*!< 开环切闭环瞬间的电流环无扰积分预装完成标志 */
    CurrentLoop_Ctx_t      tCurrLoop;         /*!< 单向母线回路电流闭环控制上下文实例 */
} BldcCtrlObj_t;

/**
 * @brief 1~6步换相硬件常量查找表（索引0为全关断占位项）
 * @note  调制方式：H_PWM - L_ON（上桥臂输出PWM斩波调压，下桥臂GPIO恒定高电平导通）
 */
static const BldcStepHwMap_t s_atStepMap[7] = {
    {NULL,        0U},             /* Step 0: 全关断占位项（无上下桥臂导通） */
    {&TIM1->CCR1, BLDC_LOW_W_PIN}, /* Step 1: UH_WL -> U相上桥臂PWM斩波, W相下桥臂(PB15)恒通 */
    {&TIM1->CCR2, BLDC_LOW_U_PIN}, /* Step 2: VH_UL -> V相上桥臂PWM斩波, U相下桥臂(PB13)恒通 */
    {&TIM1->CCR2, BLDC_LOW_W_PIN}, /* Step 3: VH_WL -> V相上桥臂PWM斩波, W相下桥臂(PB15)恒通 */
    {&TIM1->CCR3, BLDC_LOW_V_PIN}, /* Step 4: WH_VL -> W相上桥臂PWM斩波, V相下桥臂(PB14)恒通 */
    {&TIM1->CCR1, BLDC_LOW_V_PIN}, /* Step 5: UH_VL -> U相上桥臂PWM斩波, V相下桥臂(PB14)恒通 */
    {&TIM1->CCR3, BLDC_LOW_U_PIN}  /* Step 6: WH_UL -> W相上桥臂PWM斩波, U相下桥臂(PB13)恒通 */
};

/* 定义并初始化模块全局唯一控制对象实例 */
static BldcCtrlObj_t s_tBldcObj = {BLDC_STOP, BLDC_DIR_CW, 0.0f, 0U, 0U, 0U, false};

/* ======================== 内部硬件控制辅助函数 ============================ */

/**
 * @brief   微秒级阻塞死区延时函数
 * @details 在STM32F407 168MHz主频下，通过空指令循环消耗精确时钟周期，等待功率MOS管与光耦彻底关断。
 * @caller  被 BLDC_PrvCommutate()（插入15us换相死区）和 BLDC_CtrlStart()（驱动复位及2ms自举预充电）调用。
 * @role    保障功率逆变桥在上下管切换瞬间绝不发生电源到地的直通短路，是硬件安全的核心屏障。
 * @param   u16Us: 需要阻塞等待的微秒数 [单位: us]
 * @retval  无
 */
static void BLDC_PrvDelayUs(uint16_t u16Us)
{
    volatile uint32_t u32Loops = (uint32_t)u16Us * 35UL; /* 168MHz下每次循环约4~5周期，35次循环约等于1us */
    while (u32Loops-- > 0UL)                            /* volatile防止编译器优化掉空循环 */
    {
        __NOP();                                        /* 插入单周期空操作指令稳定流水线耗时 */
    }
}

/**
 * @brief   获取TIM1完整计数周期刻度值
 * @details TIM1->ARR 已由 CubeMX 在 tim.c (MX_TIM1_Init) 中初始化为 4199，直接返回 ARR + 1 (4200)。
 * @caller  被 BLDC_PrvPercentToCcr()、BLDC_CtrlInit() 和 BLDC_CtrlGetActiveDutyPercent() 调用。
 * @role    获取100%占空比对应的定时器满周期刻度值。
 * @param   无
 * @retval  TIM1满周期刻度值（4200）
 */
static inline uint32_t BLDC_PrvGetPwmPeriod(void)
{
    return (TIM1->ARR + 1UL); /* MX_TIM1_Init已配置ARR=4199 */
}

/**
 * @brief   将占空比百分比 (0 ~ 100%) 换算为TIM1 CCR比较寄存器值
 * @caller  被 BLDC_CtrlStart() 和 BLDC_CtrlOnTim5OcIsr()（向无感开环传递最大钳位CCR）调用。
 * @role    完成百分比到定时器硬件计数刻度值的转换。
 * @param   u8Percent: 目标占空比百分比 [0 ~ 100%]
 * @retval  对应的TIM1 CCR比较计数值
 */
static inline uint16_t BLDC_PrvPercentToCcr(uint8_t u8Percent)
{
    if (u8Percent > 100U)
    {
        u8Percent = 100U;
    }
    return (uint16_t)(((uint32_t)u8Percent * BLDC_PrvGetPwmPeriod()) / 100UL);
}

/**
 * @brief   原子级强制关闭全部上桥臂PWM与全部下桥臂开关管
 * @details 立即清零TIM1三个通道的CCR寄存器，并通过BSRR高16位一次性拉低PB13~PB15，同时复位当前步序记录。
 * @caller  被 BLDC_CtrlStart()、BLDC_CtrlStop()、BLDC_CtrlSetDirection() 以及 BLDC_CtrlOnTim5OcIsr() 调用。
 * @role    在停机、故障保护、自举预充电结束及运行换向滑行时，瞬间切断电机三相电流。
 * @param   无
 * @retval  无
 */
static inline void BLDC_PrvForceAllOff(void)
{
    TIM1->CCR1 = 0UL;                           /* U相上桥臂PWM比较值清零，输出强制拉低 */
    TIM1->CCR2 = 0UL;                           /* V相上桥臂PWM比较值清零，输出强制拉低 */
    TIM1->CCR3 = 0UL;                           /* W相上桥臂PWM比较值清零，输出强制拉低 */
    BLDC_LOW_PORT->BSRR = BLDC_BSRR_LOW_ALL_OFF;/* 写GPIOB->BSRR高16位，单时钟周期原子关断PB13/14/15下管 */
    s_tBldcObj.u8ActiveStep = 0U;               /* 标记当前功率桥处于全关断Step 0状态 */
}

/**
 * @brief   立即将指定CCR值刷新到当前正在导通的上桥臂比较寄存器
 * @details 更新内部缓存 u16ActiveCcr，并在电机运行且步序合法(1~6)时直接写入对应的 TIM1->CCRx 寄存器。
 * @caller  被 BLDC_CtrlOnTim5OcIsr()（启动斜坡升压）和 BLDC_CtrlOnTim7UpdateIsr()（电流PI闭环输出）调用。
 * @role    在不触发换相的PWM周期内，实时调整当前导通相的斩波占空比，实现平滑升压与电流闭环调节。
 * @param   u16NewCcr: 新的TIM1 CCR比较计数值
 * @retval  无
 */
static inline void BLDC_PrvSetActiveCcr(uint16_t u16NewCcr)
{
    s_tBldcObj.u16ActiveCcr = u16NewCcr;                                      /* 更新当前硬件生效CCR缓存 */
    uint8_t u8Step = s_tBldcObj.u8ActiveStep;                                 /* 读取当前正在导通的步序 */
    if ((s_tBldcObj.eRunFlag == BLDC_RUN) && (u8Step >= 1U) && (u8Step <= 6U))/* 仅在运行且有合法导通步序时写硬件 */
    {
        *(s_atStepMap[u8Step].pCcrReg) = u16NewCcr;                           /* 直接修改当前导通上桥臂的TIM1->CCRx */
    }
}

/**
 * @brief   按需差量安全换相执行函数
 * @details 对比旧步序与目标新步序的硬件映射：
 *          1. 仅关断发生切换的旧桥臂（仍需保持导通的另一桥臂全程不断开）；
 *          2. 若有任意桥臂发生关断切换，则插入15us死区等待MOS管彻底关断；
 *          3. 开启新步序对应的下桥臂与上桥臂PWM。
 * @caller  被 BLDC_CtrlStart()（执行首步预定位导通）和 BLDC_CtrlOnTim5OcIsr()（20us高频周期换相）调用。
 * @role    执行六步换相的底层功率开关动作，差量切换可显著降低开关损耗与相电流换相尖峰。
 * @param   u8TargetStep: 目标物理六步换相步序编号 (1 ~ 6)
 * @retval  无
 */
static void BLDC_PrvCommutate(uint8_t u8TargetStep)
{
    /* 安全卫士：停机状态、步序越界、互斥锁占用或目标步序与当前相同，均直接返回 */
    if ((s_tBldcObj.eRunFlag != BLDC_RUN) || (u8TargetStep < 1U) || (u8TargetStep > 6U) ||
        (s_tBldcObj.u8IsrLock != 0U) || (u8TargetStep == s_tBldcObj.u8ActiveStep))
    {
        return;
    }

    s_tBldcObj.u8IsrLock = 1U; /* 加原子互斥锁，防止换相期间被高优先级中断重入 */

    uint8_t u8PrevStep = (s_tBldcObj.u8ActiveStep <= 6U) ? s_tBldcObj.u8ActiveStep : 0U; /* 获取安全索引的旧步序 */
    const BldcStepHwMap_t *ptPrev = &s_atStepMap[u8PrevStep];   /* 指向旧步序的硬件寄存器/引脚映射 */
    const BldcStepHwMap_t *ptNew  = &s_atStepMap[u8TargetStep]; /* 指向新步序的硬件寄存器/引脚映射 */

    bool bHighChanged = (ptPrev->pCcrReg != ptNew->pCcrReg);     /* 判断上桥臂PWM通道是否发生切换 */
    bool bLowChanged  = (ptPrev->u16LowPin != ptNew->u16LowPin); /* 判断下桥臂恒通引脚是否发生切换 */

    /* 第1步：仅关断发生变化的旧桥臂（仍在导通的另一相桥臂保持原导通状态不断开） */
    if (bHighChanged && (ptPrev->pCcrReg != NULL))               /* 若旧上桥臂存在且需要切换 */
    {
        *(ptPrev->pCcrReg) = 0UL;                                /* 立即关闭旧上桥臂PWM输出 */
    }
    if (bLowChanged && (ptPrev->u16LowPin != 0U))                /* 若旧下桥臂存在且需要切换 */
    {
        BLDC_LOW_PORT->BSRR = ((uint32_t)ptPrev->u16LowPin << 16U); /* 写BSRR高16位拉低关闭旧下桥臂 */
    }

    /* 第2步：只要有任意桥臂发生关断切换，即插入15us死区确保光耦与MOS管彻底关断 */
    if (bHighChanged || bLowChanged)
    {
        BLDC_PrvDelayUs(BLDC_DEADTIME_US);                       /* 阻塞等待15us死区时间 */
    }

    /* 第3步：开启新步序对应的下桥臂与上桥臂PWM */
    if (bLowChanged)                                             /* 若下桥臂发生切换 */
    {
        BLDC_LOW_PORT->BSRR = (uint32_t)ptNew->u16LowPin;        /* 写BSRR低16位拉高导通新下桥臂 */
    }
    *(ptNew->pCcrReg) = s_tBldcObj.u16ActiveCcr;                 /* 将当前生效CCR写入新上桥臂，输出PWM */

    s_tBldcObj.u8ActiveStep = u8TargetStep;                      /* 更新当前正在导通的步序记录 */
    s_tBldcObj.u8IsrLock    = 0U;                                /* 释放换相互斥锁 */
}

/* ======================== 对外电机转动与电流闭环接口实现 ================ */

/**
 * @brief   启动CubeMX配置好的TIM1、TIM5、TIM6、TIM7外设并初始化电流闭环控制器
 * @details 定时器硬件参数与NVIC中断优先级(TIM5=0, TIM6=1, ADC1=2, TIM7=3)均已在CubeMX生成的
 *          tim.c 中完成配置，此处完成电流环初始化与定时器启动：
 *          1. 初始化单向母线回路电流环 (dt=50us, MaxCCR=4200, MaxTarget=3000mA)；
 *          2. 启动 TIM1 PWM输出及 CH4 波谷触发；
 *          3. 启动 TIM5 CH1 (20us输出比较中断)、TIM6 (1ms更新中断) 与 TIM7 (50us更新中断)。
 * @caller  在 main.c 的 main() 函数外设初始化段 (USER CODE BEGIN 2) 中调用。
 * @role    建立四定时器职责分离的硬件执行与电流闭环时基骨架。
 * @param   无
 * @retval  无
 */
void BLDC_CtrlInit(void)
{
    uint16_t u16MaxCcr = (uint16_t)BLDC_PrvGetPwmPeriod();

    s_tBldcObj.eRunFlag          = BLDC_STOP;
    s_tBldcObj.eDirection        = BLDC_DIR_CW;
    s_tBldcObj.fUserTargetCurrMa = 0.0f;
    s_tBldcObj.u16ActiveCcr      = 0U;
    s_tBldcObj.u8ActiveStep      = 0U;
    s_tBldcObj.u8IsrLock         = 0U;
    s_tBldcObj.bCurrLoopPrimed   = false;

    /* 初始化单向母线回路电流闭环控制器 (50us周期，双参数组位置式PI) */
    CurrentLoop_Init(&s_tBldcObj.tCurrLoop,
                     BLDC_CURR_LOOP_DT_SEC,
                     u16MaxCcr,
                     BLDC_CURR_MAX_TARGET_MA);

    BLDC_CtrlStop(); /* 确保上电功率桥臂与驱动芯片全关断 */
    SL_DrvInit();    /* 启动TIM5 1us自由运行计数基准 */

    /* 1. 启动TIM1 PWM及CH4波谷比较（参数、CCR4=60、TRGO=OC4REF及禁用更新中断均已在MX_TIM1_Init中配置） */
    (void)HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
    (void)HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);
    (void)HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3);
    (void)HAL_TIM_OC_Start(&htim1, TIM_CHANNEL_4);

    /* 2. 启动TIM5 CH1 20us输出比较中断（TIM5_IRQn抢占优先级0已在tim.c中配置使能） */
    __HAL_TIM_CLEAR_FLAG(&htim5, TIM_FLAG_CC1);
    __HAL_TIM_SET_COMPARE(&htim5, TIM_CHANNEL_1, TIM5->CNT + SL_CTRL_TICK_US);
    (void)HAL_TIM_OC_Start_IT(&htim5, TIM_CHANNEL_1);

    /* 3. 启动TIM6 1ms更新中断（TIM6_DAC_IRQn抢占优先级1已在tim.c中配置使能） */
    __HAL_TIM_CLEAR_FLAG(&htim6, TIM_FLAG_UPDATE);
    (void)HAL_TIM_Base_Start_IT(&htim6);

    /* 4. 启动TIM7 50us更新中断用于电流内环计算（TIM7_IRQn抢占优先级3已在tim.c中配置使能） */
    __HAL_TIM_CLEAR_FLAG(&htim7, TIM_FLAG_UPDATE);
    (void)HAL_TIM_Base_Start_IT(&htim7);
}

/**
 * @brief   启动BLDC电机进入三段式无感启动及电流闭环运行流程
 * @details 执行完整的硬件上电安全启动时序：
 *          1. 若上次发生过软件过流保护，先清除故障锁存；
 *          2. 关断所有桥臂并拉低PF10(500us)再拉高，清除IR2110驱动板硬件过流锁存；
 *          3. 同时导通三路下桥臂2ms（上桥臂CCR=0），为高侧自举电容充满电荷；
 *          4. 临界区内使能电流环（启动阶段先保持目标为0等待无感锁相，切入闭环瞬间无扰接管），
 *             启动无感状态机并执行首步预定位导通。
 * @caller  在 main.c 主循环中按下 KEY1 启动电机时调用。
 * @role    安全唤醒功率驱动芯片、完成自举充电并启动三段式无感电流闭环运行。
 * @param   eDir: 设定的电机旋转方向 (BLDC_DIR_CW / BLDC_DIR_CCW)
 * @param   fTargetCurrentMa: 切入闭环后的目标母线回路电流 [单位: mA]
 * @retval  无
 */
void BLDC_CtrlStart(BldcDir_e eDir, float fTargetCurrentMa)
{
    BldcDir_e eValidDir = (eDir == BLDC_DIR_CCW) ? BLDC_DIR_CCW : BLDC_DIR_CW;

    if (fTargetCurrentMa < 0.0f)
    {
        fTargetCurrentMa = 0.0f;
    }
    else if (fTargetCurrentMa > BLDC_CURR_MAX_TARGET_MA)
    {
        fTargetCurrentMa = BLDC_CURR_MAX_TARGET_MA;
    }

    s_tBldcObj.eRunFlag = BLDC_STOP; /* 先置停机标志，防止启动准备期间中断误介入 */
    BLDC_PrvForceAllOff();           /* 强制关断所有上下桥臂 */

    /* 第1步：复位PF10清除驱动板硬件过流锁存并使能IR2110栅极驱动芯片 */
    HAL_GPIO_WritePin(BLDC_SD_PORT, BLDC_SD_PIN, GPIO_PIN_RESET);
    BLDC_PrvDelayUs(500U);
    HAL_GPIO_WritePin(BLDC_SD_PORT, BLDC_SD_PIN, GPIO_PIN_SET);

    /* 第2步：三路下桥臂全开2ms为高侧自举电容预充电（此时上桥臂CCR全为0，绝无直通风险） */
    BLDC_LOW_PORT->BSRR = (uint32_t)BLDC_LOW_ALL_PINS;
    BLDC_PrvDelayUs(2000U);
    BLDC_PrvForceAllOff();
    BLDC_PrvDelayUs(50U);

    /* 第3步：关全局中断进入临界区，原子化初始化无感状态机、电流环并执行首步预定位导通 */
    uint32_t u32Primask = __get_PRIMASK();
    __disable_irq();

    if (CurrentLoop_IsFault(&s_tBldcObj.tCurrLoop))
    {
        CurrentLoop_ClearFault(&s_tBldcObj.tCurrLoop); /* 手动重新启动时自动解除历史过流锁存 */
    }

    s_tBldcObj.eDirection        = eValidDir;
    s_tBldcObj.fUserTargetCurrMa = fTargetCurrentMa;
    s_tBldcObj.u16ActiveCcr      = BLDC_PrvPercentToCcr(SL_ALIGN_START_DUTY_PCT);
    s_tBldcObj.u8IsrLock         = 0U;
    s_tBldcObj.bCurrLoopPrimed   = false;

    CurrentLoop_SetEnable(&s_tBldcObj.tCurrLoop, true);
    CurrentLoop_SetTargetMa(&s_tBldcObj.tCurrLoop, 0.0f); /* 开环启动期保持0，切入闭环瞬间无扰接管 */

    SL_DrvStart((SlDir_e)eValidDir);
    s_tBldcObj.eRunFlag = BLDC_RUN;
    BLDC_PrvCommutate(SL_ALIGN_STEP);

    __set_PRIMASK(u32Primask);
}

/**
 * @brief   紧急停机并彻底关断全部功率管、禁能栅极驱动芯片及复位电流闭环
 * @caller  1. 在 BLDC_CtrlInit() 初始化及 main.c 按下 KEY2 减至0停机时调用；
 *          2. 在检测到无感启动失败/堵转或电流环软件过流保护时调用。
 * @role    提供最高优先级的硬件与软件双重安全停机保障。
 * @param   无
 * @retval  无
 */
void BLDC_CtrlStop(void)
{
    uint32_t u32Primask = __get_PRIMASK();
    __disable_irq();

    s_tBldcObj.eRunFlag          = BLDC_STOP;
    s_tBldcObj.u16ActiveCcr      = 0U;
    s_tBldcObj.fUserTargetCurrMa = 0.0f;
    s_tBldcObj.u8IsrLock         = 0U;
    s_tBldcObj.bCurrLoopPrimed   = false;

    CurrentLoop_SetEnable(&s_tBldcObj.tCurrLoop, false); /* 禁能电流环并复位PI积分状态 */
    SL_DrvStop();                                        /* 停止无感状态机并清零浮点转速估计 */
    BLDC_PrvForceAllOff();                               /* 立即关断全部上桥臂PWM与下桥臂GPIO */
    HAL_GPIO_WritePin(BLDC_SD_PORT, BLDC_SD_PIN, GPIO_PIN_RESET); /* 拉低PF10硬件禁能IR2110 */

    __set_PRIMASK(u32Primask);
}

/**
 * @brief   在线设定闭环目标母线回路电流 [单位: mA]
 * @details 对目标电流进行 [0, BLDC_CURR_MAX_TARGET_MA] 安全限幅并保存；若已处于闭环状态，
 *          同步更新电流环目标值（由电流环内部斜坡与位置式PI平滑跟踪）。
 * @caller  在 main.c 主循环中按下 KEY1(+200mA) 或 KEY2(-200mA) 时调用。
 * @param   fTargetCurrentMa: 目标母线回路电流 [单位: mA]
 * @retval  无
 */
void BLDC_CtrlSetTargetCurrentMa(float fTargetCurrentMa)
{
    if (fTargetCurrentMa < 0.0f)
    {
        fTargetCurrentMa = 0.0f;
    }
    else if (fTargetCurrentMa > BLDC_CURR_MAX_TARGET_MA)
    {
        fTargetCurrentMa = BLDC_CURR_MAX_TARGET_MA;
    }

    s_tBldcObj.fUserTargetCurrMa = fTargetCurrentMa;
    if ((s_tBldcObj.eRunFlag == BLDC_RUN) && (SL_DrvGetState() == SL_STATE_CLOSED_LOOP))
    {
        CurrentLoop_SetTargetMa(&s_tBldcObj.tCurrLoop, fTargetCurrentMa);
    }
}

/**
 * @brief   安全切换电机旋转方向
 * @details 若电机处于停机状态，直接保存新方向供下次启动使用；
 *          若电机正在运行中，先原子关断所有功率桥臂、复位电流环并清零生效CCR，随后通知无感模块
 *          进入400ms自由滑行减速状态，待转子停稳后再按新方向重新三段式启动并恢复目标电流闭环。
 * @caller  在 main.c 主循环中按下 KEY0 切换正反转时调用。
 * @param   eDir: 目标旋转方向 (BLDC_DIR_CW / BLDC_DIR_CCW)
 * @retval  无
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
        s_tBldcObj.u16ActiveCcr    = 0U;
        s_tBldcObj.bCurrLoopPrimed = false;
        CurrentLoop_SetTargetMa(&s_tBldcObj.tCurrLoop, 0.0f);
        PID_Reset(&s_tBldcObj.tCurrLoop.tPid);
        BLDC_PrvForceAllOff();
        SL_DrvRequestReverse((SlDir_e)eNewDir);
    }

    __set_PRIMASK(u32Primask);
}

/**
 * @brief   清除电流环软件过流故障锁存
 * @caller  外部需要手动复位过流保护状态时调用。
 * @param   无
 * @retval  无
 */
void BLDC_CtrlClearOverCurrentFault(void)
{
    CurrentLoop_ClearFault(&s_tBldcObj.tCurrLoop);
}

/**
 * @brief   TIM5 CH1 20us(50kHz)输出比较中断处理函数（最高抢占优先级0换相执行入口）
 * @details 每20us执行一次：
 *          1. 调用 SL_DrvTick50kHz() 推进无感三段式启动、过零检测与30°延时计算；
 *          2. 在启动阶段(ALIGN/OPEN_RAMP)由无感斜坡控制占空比；切入闭环后占空比交由TIM7电流环接管；
 *          3. 到达换相点时插入15us死区执行六步差量安全换相。
 * @caller  在 main.c 的 HAL_TIM_OC_DelayElapsedCallback() 中当 TIM5 CH1 触发时调用。
 * @param   无
 * @retval  无
 */
void BLDC_CtrlOnTim5OcIsr(void)
{
    if (s_tBldcObj.eRunFlag != BLDC_RUN)
    {
        return;
    }

    SlAction_t tAct;
    uint16_t u16OpenCapCcr = BLDC_PrvPercentToCcr(SL_OPEN_END_DUTY_PERCENT);
    SL_DrvTick50kHz(u16OpenCapCcr, &tAct);

    if (tAct.bFaultStop)
    {
        BLDC_CtrlStop();
        return;
    }

    if (tAct.bForceAllOff)
    {
        s_tBldcObj.u16ActiveCcr = 0U;
        BLDC_PrvForceAllOff();
        return;
    }

    /* 启动阶段（预定位/开环强拖）由无感斜坡接管CCR，i32OverrideCcr >= 0 表示需覆写占空比 */
    if (tAct.i32OverrideCcr >= 0)
    {
        uint16_t u16NewCcr = (uint16_t)tAct.i32OverrideCcr;
        if (tAct.u8NextStep != 0U)
        {
            s_tBldcObj.u16ActiveCcr = u16NewCcr;
        }
        else if (s_tBldcObj.u16ActiveCcr != u16NewCcr)
        {
            BLDC_PrvSetActiveCcr(u16NewCcr);
        }
    }

    /* 到达换相时刻，执行15us死区差量安全换相 */
    if (tAct.u8NextStep != 0U)
    {
        BLDC_PrvCommutate(tAct.u8NextStep);
    }
}

/**
 * @brief   TIM6 1ms更新中断处理函数（停转看门狗与ADC2规则组后台解算）
 * @caller  在 main.c 的 HAL_TIM_PeriodElapsedCallback() 中当 htim->Instance == TIM6 时调用。
 * @param   无
 * @retval  无
 */
void BLDC_CtrlOnTim6UpdateIsr(void)
{
    SL_DrvWatchdog1ms();         /* 推进1ms停转超时看门狗（超过500ms无换相自动清零RPM） */
    ADC_DrvProcessRegularTask(); /* 每1ms从ADC2 DMA缓存解算母线电压(mV)与NTC温度(°C) */
}

/**
 * @brief   TIM7 50us(20kHz)更新中断处理函数（单向母线回路电流PI闭环核心调度）
 * @details 每50us执行一次（NVIC优先级3，紧随ADC1波谷电流采样完成之后）：
 *          1. 若尚处于无感预定位/开环强拖阶段，保持电流环待命不干涉开环占空比；
 *          2. 首次切入闭环(SL_STATE_CLOSED_LOOP)瞬间，将开环末段生效的 u16ActiveCcr 无扰预装入
 *             位置式PI积分项，实现零跳变切换；
 *          3. 根据实时机械转速自动无扰切换低速/高速PI参数组（2000RPM带200RPM滞回）；
 *          4. 读取最新平直母线电流 Ic 执行 PI 计算，若触发软件过流保护则立即停机，否则更新PWM占空比。
 * @caller  在 main.c 的 HAL_TIM_PeriodElapsedCallback() 中当 htim->Instance == TIM7 时调用。
 * @param   无
 * @retval  无
 */
void BLDC_CtrlOnTim7UpdateIsr(void)
{
    if (s_tBldcObj.eRunFlag != BLDC_RUN)
    {
        return;
    }

    /* 仅在无感状态机锁相切入闭环后，才投入电流闭环输出占空比 */
    if (SL_DrvGetState() != SL_STATE_CLOSED_LOOP)
    {
        s_tBldcObj.bCurrLoopPrimed = false;
        CurrentLoop_SetTargetMa(&s_tBldcObj.tCurrLoop, 0.0f);
        return;
    }

    float fMeasCurrMa = (float)ADC_DrvGetLoopCurrentIcmA();

    /* 开环切闭环首拍无扰预装：将开环末段占空比折算为PI积分初值，防止切闭环瞬间占空比跌零 */
    if (!s_tBldcObj.bCurrLoopPrimed)
    {
        float fInitCcr = (float)s_tBldcObj.u16ActiveCcr;
        float fKi      = s_tBldcObj.tCurrLoop.tPid.Ki;
        if (fKi > 1e-6f)
        {
            s_tBldcObj.tCurrLoop.tPid.integral = fInitCcr / fKi;
        }
        s_tBldcObj.tCurrLoop.tPid.output      = fInitCcr;
        s_tBldcObj.tCurrLoop.tPid.initialized = 1U;
        s_tBldcObj.tCurrLoop.fRampedTargetMa  = (fMeasCurrMa > 0.0f) ? fMeasCurrMa : 0.0f;
        s_tBldcObj.tCurrLoop.u16OutputCcr     = s_tBldcObj.u16ActiveCcr;
        s_tBldcObj.bCurrLoopPrimed            = true;
    }

    /* 根据实时转速自适应无扰切换第1套(标准/低速)与第2套(高速>=2000RPM)PI参数 */
    float fSpeedRpm = SL_DrvGetSpeedRpm();
    if (fSpeedRpm >= BLDC_CURR_HIGH_SPD_ENTER_RPM)
    {
        CurrentLoop_SelectParamSet(&s_tBldcObj.tCurrLoop, 2U);
    }
    else if (fSpeedRpm < BLDC_CURR_HIGH_SPD_EXIT_RPM)
    {
        CurrentLoop_SelectParamSet(&s_tBldcObj.tCurrLoop, 1U);
    }

    /* 刷新目标电流并执行50us周期电流闭环PI计算 */
    CurrentLoop_SetTargetMa(&s_tBldcObj.tCurrLoop, s_tBldcObj.fUserTargetCurrMa);
    uint16_t u16NewCcr = CurrentLoop_Update(&s_tBldcObj.tCurrLoop, fMeasCurrMa);

    /* 若触发软件过流保护锁存，立即执行紧急停机 */
    if (CurrentLoop_IsFault(&s_tBldcObj.tCurrLoop))
    {
        BLDC_CtrlStop();
        return;
    }

    /* 临界区内原子更新生效CCR，防止与优先级0的TIM5换相中断产生寄存器写入竞争 */
    uint32_t u32Primask = __get_PRIMASK();
    __disable_irq();
    if ((s_tBldcObj.eRunFlag == BLDC_RUN) && (SL_DrvGetState() == SL_STATE_CLOSED_LOOP))
    {
        BLDC_PrvSetActiveCcr(u16NewCcr);
    }
    __set_PRIMASK(u32Primask);
}

/**
 * @brief   查询电机当前是否处于功率输出运行状态
 */
bool BLDC_CtrlIsRunning(void)
{
    return (s_tBldcObj.eRunFlag == BLDC_RUN);
}

/**
 * @brief   查询电流环是否触发了软件过流保护锁存
 */
bool BLDC_CtrlIsOverCurrentFault(void)
{
    return CurrentLoop_IsFault(&s_tBldcObj.tCurrLoop);
}

/**
 * @brief   获取用户设定的目标母线回路电流 [单位: mA, float]
 */
float BLDC_CtrlGetTargetCurrentMa(void)
{
    return s_tBldcObj.fUserTargetCurrMa;
}

/**
 * @brief   获取经电流斜坡平滑后的当前期望电流 [单位: mA, float]
 */
float BLDC_CtrlGetRampedCurrentMa(void)
{
    return CurrentLoop_GetRampedTargetMa(&s_tBldcObj.tCurrLoop);
}

/**
 * @brief   获取当前硬件实际生效的PWM占空比百分比 [%, float]
 */
float BLDC_CtrlGetActiveDutyPercent(void)
{
    if (s_tBldcObj.eRunFlag != BLDC_RUN)
    {
        return 0.0f;
    }
    return ((float)s_tBldcObj.u16ActiveCcr * 100.0f) / (float)BLDC_PrvGetPwmPeriod();
}

/**
 * @brief   获取当前正在导通的物理换相步序编号
 */
uint8_t BLDC_CtrlGetActiveStep(void)
{
    return s_tBldcObj.u8ActiveStep;
}


