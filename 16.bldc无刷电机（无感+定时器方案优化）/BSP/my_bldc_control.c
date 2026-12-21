/**
 ******************************************************************************
 * @file    my_bldc_control.c
 * @author  猴子爱编程 / Antigravity
 * @version V7.1.0 (TIM1 Pure PWM + Valley Trigger & TIM5 20us OC Edition)
 * @date    2026-12-01
 * @brief   精简差量换相、15us硬件死区保护与无感反电动势过零调速BLDC驱动源文件
 * @note    编码格式：UTF-8
 *          模块职责：作为硬件功率执行层，向上为 main.c 提供简洁的启停/调速/换向API，
 *          向下调用 My_Sensorless.c 获取无感状态机决策，并直接操作 TIM1 与 GPIOB/F
 *          寄存器执行安全的六步差量换相。
 ******************************************************************************
 */

#include "my_bldc_control.h" /* 引入本模块头文件及无感模块声明 */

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
 * @brief BLDC六步换相驱动运行上下文结构体（封装所有模块内部私有状态，防止外部误改）
 */
typedef struct
{
    volatile BldcRunFlag_e eRunFlag;         /*!< 电机运行状态标志 (BLDC_STOP:停机, BLDC_RUN:运行) */
    volatile BldcDir_e     eDirection;       /*!< 电机当前设定的旋转方向 (BLDC_DIR_CW / BLDC_DIR_CCW) */
    volatile uint16_t      u16UserTargetCcr; /*!< 用户设定的闭环目标CCR比较值 (0 ~ 4200) */
    volatile uint16_t      u16ActiveCcr;     /*!< 当前硬件实际写入TIM1->CCRx生效的比较值 */
    volatile uint8_t       u8ActiveStep;     /*!< 当前正在导通的换相步序编号 (1 ~ 6，0表示全关断) */
    volatile uint8_t       u8IsrLock;        /*!< 换相原子互斥锁 (1:正在执行换相序列, 0:空闲) */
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

/* 定义并初始化模块全局唯一控制对象实例：默认停机、顺时针方向、所有计数值归零 */
static BldcCtrlObj_t s_tBldcObj = {BLDC_STOP, BLDC_DIR_CW, 0U, 0U, 0U, 0U};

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
 * @details 读取硬件寄存器 TIM1->ARR 并加1（中心对齐模式下单边计数值为4200）；若未初始化则返回默认宏4200。
 * @caller  被 BLDC_PrvPercentToCcr() 和 BLDC_CtrlSetCcrPercent() 调用。
 * @role    动态适配CubeMX配置的PWM频率周期，避免硬编码4200导致修改载波频率后占空比计算失真。
 * @param   无
 * @retval  TIM1满周期刻度值（即100%占空比对应的CCR值，默认4200）
 */
static inline uint32_t BLDC_PrvGetPwmPeriod(void)
{
    return ((TIM1->ARR != 0UL) ? TIM1->ARR : (SL_TIM1_FULL_PERIOD - 1UL)) + 1UL; /* 返回 ARR + 1 */
}

/**
 * @brief   将占空比百分比 (0 ~ 100%) 换算为TIM1 CCR比较寄存器值
 * @details 先对输入百分比进行安全上限钳位，再按比例乘以TIM1满周期刻度值。
 * @caller  被 BLDC_CtrlStart() 和 BLDC_CtrlSetDutyPercent() 调用。
 * @role    完成上层百分比物理量到定时器硬件计数刻度值的转换。
 * @param   u8Percent: 目标占空比百分比 [0 ~ 100%]
 * @retval  对应的TIM1 CCR比较计数值
 */
static inline uint16_t BLDC_PrvPercentToCcr(uint8_t u8Percent)
{
    if (u8Percent > BLDC_MAX_DUTY_LIMIT)                                  /* 检查是否超过允许的最大占空比上限 */
    {
        u8Percent = BLDC_MAX_DUTY_LIMIT;                                  /* 钳位至最大允许值（默认100%） */
    }
    return (uint16_t)(((uint32_t)u8Percent * BLDC_PrvGetPwmPeriod()) / 100UL); /* 按比例换算为CCR计数值 */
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
 * @caller  被 BLDC_CtrlOnTim5OcIsr()（启动斜坡升压）和 BLDC_CtrlOnTim6UpdateIsr()（闭环斜坡调速）调用。
 * @role    在不触发换相的PWM周期内，实时调整当前导通相的斩波占空比，实现平滑升压与无级调速。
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

/* ======================== 对外控制接口实现 ================================ */

/**
 * @brief   初始化BLDC无感控制模块及解耦后的三定时器硬件时基
 * @details 1. 复位控制对象状态并调用 BLDC_CtrlStop() 确保上电功率桥全关断；
 *          2. 调用 SL_DrvInit() 初始化无感模块并启动TIM5 1MHz(1us)自由运行测速计数器；
 *          3. 配置TIM1：禁用更新中断，启动CH1~CH3 PWM输出，启动CH4波谷比较输出(TRGO触发ADC)并使能MOE；
 *          4. 配置TIM5：锁定NVIC抢占优先级为0（最高），启动CH1 20us(50kHz)输出比较中断；
 *          5. 配置TIM6：锁定NVIC抢占优先级为1，启动1ms周期更新中断。
 * @caller  在 main.c 的 main() 函数外设初始化段 (USER CODE BEGIN 2) 中调用。
 * @role    建立三定时器职责分离的硬件时基骨架，实现PWM载波、波谷采样与高精度过零换相完全解耦。
 * @param   无
 * @retval  无
 */
void BLDC_CtrlInit(void)
{
    s_tBldcObj = (BldcCtrlObj_t){BLDC_STOP, BLDC_DIR_CW, 0U, 0U, 0U, 0U}; /* 结构体全体成员清零初始化 */
    BLDC_CtrlStop();                                                      /* 确保初始化前桥臂与驱动芯片处于安全关断态 */
    SL_DrvInit();                                                         /* 初始化无感算法状态机并启动TIM5 1us计数器 */

    /* 1. TIM1 仅负责生成三路上桥臂 PWM + CH4 波谷硬件触发信号，关闭更新中断 */
    if (htim1.Instance == TIM1)                                           /* 确认TIM1句柄已由MX_TIM1_Init初始化 */
    {
        __HAL_TIM_DISABLE_IT(&htim1, TIM_IT_UPDATE);                      /* 彻底关闭TIM1更新中断，使其纯硬件运行 */
        (void)HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);                   /* 开启TIM1通道1(U相上桥臂)PWM输出 */
        (void)HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);                   /* 开启TIM1通道2(V相上桥臂)PWM输出 */
        (void)HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3);                   /* 开启TIM1通道3(W相上桥臂)PWM输出 */

        /* 使能 CH4 内部无输出比较通道（产生 OC4REF/TRGO 硬件脉冲供 ADC 在波谷正中心对称采样） */
        if (TIM1->CCR4 == 0UL)
        {
            TIM1->CCR4 = BLDC_VALLEY_ADC_TRIG_CCR;                        /* 若CubeMX未设非零值则默认设在CNT=10波谷处 */
        }
        (void)HAL_TIM_OC_Start(&htim1, TIM_CHANNEL_4);                    /* 启动CH4无输出比较(仅触发TRGO，不进中断) */

        __HAL_TIM_MOE_ENABLE(&htim1);                                     /* 置位BDTR寄存器MOE位，使能高级定时器主输出 */
    }

    /* 2. TIM5 设为最高抢占优先级(0)，启动 CH1 每 20us(50kHz) 输出比较中断负责过零检测与换相 */
    if (htim5.Instance == TIM5)                                           /* 确认TIM5句柄已由MX_TIM5_Init初始化 */
    {
        HAL_NVIC_SetPriority(TIM5_IRQn, 0U, 0U);                          /* 代码级锁定TIM5抢占优先级为0（全系统最高） */
        HAL_NVIC_EnableIRQ(TIM5_IRQn);                                    /* 使能NVIC TIM5全局中断通道 */
        __HAL_TIM_CLEAR_FLAG(&htim5, TIM_FLAG_CC1);                       /* 清除上电残留的通道1输出比较中断标志 */
        __HAL_TIM_SET_COMPARE(&htim5, TIM_CHANNEL_1, TIM5->CNT + SL_CTRL_TICK_US); /* 设置首个20us比较触发时刻 */
        (void)HAL_TIM_OC_Start_IT(&htim5, TIM_CHANNEL_1);                 /* 启动TIM5 CH1输出比较中断 */
    }

    /* 3. TIM6 设为次高抢占优先级(1)，负责 1ms 占空比斜坡与停转看门狗 */
    if (htim6.Instance == TIM6)                                           /* 确认TIM6句柄已由MX_TIM6_Init初始化 */
    {
        HAL_NVIC_SetPriority(TIM6_DAC_IRQn, 1U, 0U);                      /* 锁定TIM6抢占优先级为1（低于TIM5） */
        HAL_NVIC_EnableIRQ(TIM6_DAC_IRQn);                                /* 使能NVIC TIM6全局中断通道 */
        __HAL_TIM_CLEAR_FLAG(&htim6, TIM_FLAG_UPDATE);                    /* 清除上电残留的TIM6更新中断标志位 */
        (void)HAL_TIM_Base_Start_IT(&htim6);                              /* 启动TIM6 1ms周期更新中断 */
    }
}

/**
 * @brief   启动BLDC电机进入三段式无感运行流程
 * @details 执行完整的硬件上电安全启动时序：
 *          1. 关断所有桥臂并拉低PF10(500us)再拉高，清除IR2110驱动板过流比较器锁存；
 *          2. 同时导通三路下桥臂2ms（上桥臂CCR=0），为高侧自举电容充满电荷；
 *          3. 关中断进入临界区，设置初始预定位占空比(2%)，启动无感状态机并执行首步预定位导通。
 * @caller  在 main.c 主循环中按下 KEY1 启动电机时调用。
 * @role    安全唤醒功率驱动芯片、完成高侧自举电容预充电，并触发无感三段式启动的第一步。
 * @param   eDir: 设定的电机旋转方向 (BLDC_DIR_CW / BLDC_DIR_CCW)
 * @param   u8TargetDutyPercent: 启动切入闭环后的目标占空比百分比 [0 ~ 100%]（若后续紧跟SetCcrPercent可传0）
 * @retval  无
 */
void BLDC_CtrlStart(BldcDir_e eDir, uint8_t u8TargetDutyPercent)
{
    BldcDir_e eValidDir = (eDir == BLDC_DIR_CCW) ? BLDC_DIR_CCW : BLDC_DIR_CW; /* 校验方向枚举合法性 */
    uint16_t u16InitCcr = BLDC_PrvPercentToCcr(u8TargetDutyPercent);           /* 将初始目标百分比换算为CCR值 */

    s_tBldcObj.eRunFlag = BLDC_STOP; /* 先置停机标志，防止启动准备期间TIM5中断误介入 */
    BLDC_PrvForceAllOff();           /* 强制关断所有上下桥臂 */

    /* 第1步：复位PF10清除驱动板硬件过流锁存并使能IR2110栅极驱动芯片 */
    HAL_GPIO_WritePin(BLDC_SD_PORT, BLDC_SD_PIN, GPIO_PIN_RESET); /* 拉低PF10复位过流锁存器 */
    BLDC_PrvDelayUs(500U);                                        /* 保持低电平500us确保锁存彻底复位 */
    HAL_GPIO_WritePin(BLDC_SD_PORT, BLDC_SD_PIN, GPIO_PIN_SET);   /* 拉高PF10使能IR2110正常输出 */

    /* 第2步：三路下桥臂全开2ms为高侧自举电容预充电（此时上桥臂CCR全为0，绝无直通风险） */
    BLDC_LOW_PORT->BSRR = (uint32_t)BLDC_LOW_ALL_PINS;            /* 同时拉高PB13/14/15导通三路下管 */
    BLDC_PrvDelayUs(2000U);                                       /* 充电2ms使自举电容电压充至12V/15V */
    BLDC_PrvForceAllOff();                                        /* 充电完毕立即关断全部下管 */
    BLDC_PrvDelayUs(50U);                                         /* 等待50us确保下管完全关断后再启动换相 */

    /* 第3步：关全局中断进入临界区，原子化初始化无感状态机并执行首步预定位导通 */
    uint32_t u32Primask = __get_PRIMASK();                        /* 保存进入临界区前的中断使能状态 */
    __disable_irq();                                              /* 关闭全局中断，防止状态机初始化被TIM5打断 */

    s_tBldcObj.eDirection       = eValidDir;                      /* 保存有效旋转方向 */
    s_tBldcObj.u16UserTargetCcr = u16InitCcr;                     /* 保存用户设定的闭环目标CCR */
    s_tBldcObj.u16ActiveCcr     = BLDC_PrvPercentToCcr(SL_ALIGN_START_DUTY_PCT); /* 设定预定位起始软起占空比(2%) */
    s_tBldcObj.u8IsrLock        = 0U;                             /* 清除换相互斥锁 */

    SL_DrvStart((SlDir_e)eValidDir);                              /* 启动无感三段式状态机（进入SL_STATE_ALIGN） */
    s_tBldcObj.eRunFlag = BLDC_RUN;                               /* 置位全局运行标志，允许TIM5中断调度 */
    BLDC_PrvCommutate(SL_ALIGN_STEP);                             /* 立即导通预定位步序 Step 5 (UH_VL) */

    __set_PRIMASK(u32Primask);                                    /* 恢复进入临界区前的中断使能状态 */
}

/**
 * @brief   紧急停机并彻底关断全部功率管与栅极驱动芯片
 * @details 在临界区保护下清零运行标志与目标CCR，复位无感状态机，关断全部上下桥臂并拉低PF10禁能IR2110。
 * @caller  1. 在 main.c 上电初始检查及按下 KEY2 减速至0停机时调用；
 *          2. 在 BLDC_CtrlOnTim5OcIsr() 检测到启动失败或堵转故障保护时调用。
 * @role    提供最高优先级的硬件与软件双重安全停机保障。
 * @param   无
 * @retval  无
 */
void BLDC_CtrlStop(void)
{
    uint32_t u32Primask = __get_PRIMASK();                        /* 保存中断屏蔽状态 */
    __disable_irq();                                              /* 进入临界区，确保停机动作原子执行 */

    s_tBldcObj.eRunFlag         = BLDC_STOP;                      /* 清除运行标志，停止后续中断换相 */
    s_tBldcObj.u16ActiveCcr     = 0U;                             /* 清零当前生效CCR */
    s_tBldcObj.u16UserTargetCcr = 0U;                             /* 清零用户目标CCR */
    s_tBldcObj.u8IsrLock        = 0U;                             /* 复位换相互斥锁 */

    SL_DrvStop();                                                 /* 停止无感状态机并清零转速估计 */
    BLDC_PrvForceAllOff();                                        /* 立即关断全部上桥臂PWM与下桥臂GPIO */
    HAL_GPIO_WritePin(BLDC_SD_PORT, BLDC_SD_PIN, GPIO_PIN_RESET); /* 拉低PF10硬件禁能IR2110栅极驱动 */

    __set_PRIMASK(u32Primask);                                    /* 恢复中断屏蔽状态 */
}

/**
 * @brief   按百分比设定闭环目标占空比 (0 ~ 100%)
 * @details 将百分比换算为CCR计数值并更新至 u16UserTargetCcr。
 * @caller  供外部应用层按百分比方式调速时调用。
 * @role    提供基于百分比的占空比目标设置接口。
 * @param   u8TargetDutyPercent: 目标占空比百分比 [0 ~ 100%]
 * @retval  无
 */
void BLDC_CtrlSetDutyPercent(uint8_t u8TargetDutyPercent)
{
    s_tBldcObj.u16UserTargetCcr = BLDC_PrvPercentToCcr(u8TargetDutyPercent); /* 换算并更新目标CCR */
}

/**
 * @brief   直接设定闭环目标CCR比较值 (0 ~ 4200)
 * @details 对输入CCR值进行最大占空比限幅后存入 u16UserTargetCcr。
 *          注意：此函数仅更新目标设定值，不直接改写TIM1->CCR寄存器；启动期由无感斜坡接管，
 *          闭环期由TIM6 1ms中断按每毫秒12 CCR的斜坡平滑追赶到位，防止突变失步。
 * @caller  在 main.c 主循环中按下 KEY1 启动/加速 或按下 KEY2 减速时调用。
 * @role    解耦用户调速指令与底层硬件寄存器写入，实现无冲击平滑调速。
 * @param   u16TargetCcr: 目标TIM1 CCR比较计数值 (0 ~ 4200)
 * @retval  无
 */
void BLDC_CtrlSetCcrPercent(uint16_t u16TargetCcr)
{
    uint16_t u16MaxCcr = (uint16_t)((BLDC_PrvGetPwmPeriod() * (uint32_t)BLDC_MAX_DUTY_LIMIT) / 100UL); /* 计算最大允许CCR */
    s_tBldcObj.u16UserTargetCcr = (u16TargetCcr > u16MaxCcr) ? u16MaxCcr : u16TargetCcr; /* 限幅后保存目标CCR */
}

/**
 * @brief   安全切换电机旋转方向
 * @details 若电机处于停机状态，直接保存新方向供下次启动使用；
 *          若电机正在运行中，先原子关断所有功率桥臂并清零生效CCR，随后通知无感模块进入400ms
 *          自由滑行减速状态 (SL_STATE_COAST_REVERSE)，待转子停稳后再按新方向重新三段式启动。
 * @caller  在 main.c 主循环中按下 KEY0 切换正反转时调用。
 * @role    防止电机高速运转时直接反向通电导致超大反电动势叠加母线电压烧毁MOS管。
 * @param   eDir: 目标旋转方向 (BLDC_DIR_CW / BLDC_DIR_CCW)
 * @retval  无
 */
void BLDC_CtrlSetDirection(BldcDir_e eDir)
{
    BldcDir_e eNewDir = (eDir == BLDC_DIR_CCW) ? BLDC_DIR_CCW : BLDC_DIR_CW; /* 校验方向枚举合法性 */
    if (eNewDir == s_tBldcObj.eDirection)                                    /* 若目标方向与当前方向相同则直接返回 */
    {
        return;
    }

    uint32_t u32Primask = __get_PRIMASK();          /* 保存中断屏蔽状态 */
    __disable_irq();                                /* 进入临界区，防止换向瞬间TIM5中断冲突 */

    s_tBldcObj.eDirection = eNewDir;                /* 更新本地保存的目标旋转方向 */
    if (s_tBldcObj.eRunFlag == BLDC_RUN)            /* 若电机当前正在运行中 */
    {
        s_tBldcObj.u16ActiveCcr = 0U;               /* 清零当前生效CCR */
        BLDC_PrvForceAllOff();                      /* 立即关断全部功率管进入自由滑行 */
        SL_DrvRequestReverse((SlDir_e)eNewDir);     /* 通知无感状态机启动400ms滑行停稳与重启动序列 */
    }

    __set_PRIMASK(u32Primask);                      /* 恢复中断屏蔽状态 */
}

/**
 * @brief   TIM5 CH1 20us(50kHz)输出比较中断处理函数（最高抢占优先级0无感换相中枢）
 * @details 每20us执行一次：
 *          1. 调用 SL_DrvTick50kHz() 推进无感三段式启动、过零检测与30°延时计算；
 *          2. 根据返回的控制指令结构体 tAct 执行故障停机、全关断滑行、启动期占空比覆写或六步换相。
 * @caller  在 main.c 的 HAL_TIM_OC_DelayElapsedCallback() 中当 TIM5 CH1 触发时调用。
 * @role    整个无感BLDC控制系统的“最高优先级神经中枢”，以50kHz高频率驱动无感算法与硬件功率换相。
 * @param   无
 * @retval  无
 */
void BLDC_CtrlOnTim5OcIsr(void)
{
    if (s_tBldcObj.eRunFlag != BLDC_RUN)            /* 若电机处于停机状态，直接退出中断节省CPU开销 */
    {
        return;
    }

    SlAction_t tAct;                                /* 定义接收无感状态机决策结果的动作指令结构体 */
    SL_DrvTick50kHz(s_tBldcObj.u16UserTargetCcr, &tAct); /* 推进50kHz无感算法，传入目标CCR用于开环末段钳位 */

    if (tAct.bFaultStop)                            /* 优先级1：若检测到启动超时或闭环堵转故障 */
    {
        BLDC_CtrlStop();                            /* 立即执行紧急停机保护 */
        return;
    }

    if (tAct.bForceAllOff)                          /* 优先级2：若处于运行换向前的自由滑行阶段 */
    {
        s_tBldcObj.u16ActiveCcr = 0U;               /* 清零生效CCR */
        BLDC_PrvForceAllOff();                      /* 保持全部功率桥臂关断 */
        return;
    }

    /* 优先级3：启动阶段（预定位/开环强拖）由无感斜坡接管CCR，i32OverrideCcr >= 0 表示需覆写占空比 */
    if (tAct.i32OverrideCcr >= 0)
    {
        uint16_t u16NewCcr = (uint16_t)tAct.i32OverrideCcr; /* 提取无感斜坡计算出的当前周期CCR */
        if (tAct.u8NextStep != 0U)                          /* 若本周期同时触发了换相 */
        {
            s_tBldcObj.u16ActiveCcr = u16NewCcr;            /* 仅更新缓存，稍后随新步序导通一并写入硬件寄存器 */
        }
        else if (s_tBldcObj.u16ActiveCcr != u16NewCcr)      /* 若本周期不换相但斜坡CCR有变化 */
        {
            BLDC_PrvSetActiveCcr(u16NewCcr);                /* 立即刷新当前导通相的CCR寄存器实现无级升压 */
        }
    }

    /* 优先级4：若无感状态机指示本周期到达换相时刻 (u8NextStep 为 1~6) */
    if (tAct.u8NextStep != 0U)
    {
        BLDC_PrvCommutate(tAct.u8NextStep);                 /* 执行15us死区差量安全换相 */
    }
}

/**
 * @brief   TIM6 1ms更新中断处理函数（闭环占空比斜坡跟踪与停转看门狗）
 * @details 每1ms执行一次：
 *          1. 当电机运行且已切入闭环 (SL_STATE_CLOSED_LOOP) 时，比较 u16ActiveCcr 与 u16UserTargetCcr，
 *             每次最多增减 BLDC_CLOSED_LOOP_SLEW_CCR (12)，平滑过渡到用户设定占空比；
 *          2. 调用 SL_DrvWatchdog1ms() 推进停转超时看门狗计时。
 * @caller  在 main.c 的 HAL_TIM_PeriodElapsedCallback() 中当 htim->Instance == TIM6 时调用。
 * @role    实现闭环加减速时的柔性电流过渡（防丢步），并维护系统停转转速清零监控。
 * @param   无
 * @retval  无
 */
void BLDC_CtrlOnTim6UpdateIsr(void)
{
    /* 仅在电机运行且无感状态机已锁相切入闭环后，才允许外部目标CCR斜坡生效 */
    if ((s_tBldcObj.eRunFlag == BLDC_RUN) && (SL_DrvGetState() == SL_STATE_CLOSED_LOOP))
    {
        uint32_t u32Primask = __get_PRIMASK();              /* 保存中断屏蔽状态 */
        __disable_irq();                                    /* 进入临界区，防止修改CCR时被优先级0的TIM5抢占 */

        uint16_t u16Target = s_tBldcObj.u16UserTargetCcr;   /* 读取用户设定的闭环目标CCR */
        uint16_t u16Curr   = s_tBldcObj.u16ActiveCcr;       /* 读取当前硬件实际生效CCR */

        if (u16Curr != u16Target)                           /* 若当前CCR尚未追上目标CCR */
        {
            if (u16Curr < u16Target)                        /* 加速过程：当前值小于目标值 */
            {
                uint16_t u16Diff = u16Target - u16Curr;     /* 计算剩余差值 */
                u16Curr += (u16Diff > BLDC_CLOSED_LOOP_SLEW_CCR) ? BLDC_CLOSED_LOOP_SLEW_CCR : u16Diff; /* 每次最多增加12 */
            }
            else                                            /* 减速过程：当前值大于目标值 */
            {
                uint16_t u16Diff = u16Curr - u16Target;     /* 计算剩余差值 */
                u16Curr -= (u16Diff > BLDC_CLOSED_LOOP_SLEW_CCR) ? BLDC_CLOSED_LOOP_SLEW_CCR : u16Diff; /* 每次最多减小12 */
            }
            BLDC_PrvSetActiveCcr(u16Curr);                  /* 将平滑步进后的新CCR立即写入硬件寄存器 */
        }

        __set_PRIMASK(u32Primask);                          /* 恢复中断屏蔽状态 */
    }

    SL_DrvWatchdog1ms();                                    /* 推进1ms停转超时看门狗（超过500ms无换相自动清零RPM） */
}

/**
 * @brief   查询电机当前是否处于运行状态
 * @caller  在 main.c 主循环中用于按键启停状态判断、LED指示及掉线复位检测。
 * @role    向上层应用屏蔽内部状态结构体细节，提供只读运行状态查询。
 * @param   无
 * @retval  true: 电机正在运行中; false: 电机已停机
 */
bool BLDC_CtrlIsRunning(void)
{
    return (s_tBldcObj.eRunFlag == BLDC_RUN);
}

/**
 * @brief   获取当前平滑滤波后的电机机械转速
 * @caller  在 main.c 主循环每100ms遥测打印时调用，通过VOFA+发送转速波形。
 * @role    作为外观包装函数，将无感模块解算的机械转速转发给应用层。
 * @param   无
 * @retval  平滑滤波后的电机机械转速 [单位: RPM]
 */
int32_t BLDC_CtrlGetSpeedRpm(void)
{
    return SL_DrvGetSpeedRpm();
}

/**
 * @brief   获取当前无感控制状态机所处阶段
 * @caller  在 main.c 主循环每100ms遥测打印及LED运行状态闪烁控制时调用。
 * @role    转发无感状态机当前所处阶段（空闲/滑行/预定位/开环强拖/闭环运行）。
 * @param   无
 * @retval  无感状态机阶段枚举值 (SlState_e)
 */
SlState_e BLDC_CtrlGetSensorlessState(void)
{
    return SL_DrvGetState();
}

/**
 * @brief   获取无感控制最近一次记录的故障码
 * @caller  在 main.c 主循环每100ms遥测打印及LED故障闪烁报警指示时调用。
 * @role    转发无感模块的故障保护状态（无故障/启动锁相失败/闭环堵转）。
 * @param   无
 * @retval  无感控制故障码枚举值 (SlFault_e)
 */
SlFault_e BLDC_CtrlGetFault(void)
{
    return SL_DrvGetFault();
}


