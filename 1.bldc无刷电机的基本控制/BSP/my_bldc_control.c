/**
 ******************************************************************************
 * @file    my_bldc_control.c
 * @author  猴子爱编程
 * @version V5.6.0 (Immediate Duty/CCR Update & Decoupled TIM6 Edition)
 * @date    2026-11-14
 * @brief   精简差量换相、硬件死区保护与即时占空比/CCR更新的BLDC驱动源文件
 * @note    编码格式：UTF-8（依赖CubeMX的MX_GPIO_Init完成PB13~15与PF10推挽下拉低电平初始化）
 ******************************************************************************
 */

#include "my_bldc_control.h" /* 引入BLDC控制驱动头文件（含引脚宏、枚举及霍尔/ADC底层接口） */

/* 单步换相硬件资源映射结构体：将逻辑步序(1~6)直接绑定到对应的TIM1 CCR寄存器地址和下桥臂GPIO掩码 */
typedef struct
{
    volatile uint32_t *pCcrReg; /*!< 当前步序上桥臂PWM比较寄存器地址 (&TIM1->CCR1 / CCR2 / CCR3) */
    uint16_t u16LowPin;         /*!< 当前步序下桥臂导通GPIO引脚掩码 (BLDC_LOW_U/V/W_PIN) */
} BldcStepHwMap_t;

/* BLDC六步换相内部运行状态结构体（已移除斜坡冗余状态，占空比/CCR修改即刻生效） */
typedef struct
{
    volatile BldcRunFlag_e eRunFlag;   /*!< 电机当前运行状态标志 (BLDC_STOP:停机, BLDC_RUN:运行) */
    volatile BldcDir_e eDirection;     /*!< 电机当前设定的旋转方向 (BLDC_DIR_CW / BLDC_DIR_CCW) */
    volatile uint16_t u16ActiveCcr;    /*!< 当前生效的TIM1 CCR比较寄存器计数值 (0 ~ 4200) */
    volatile uint8_t u8ActiveStep;     /*!< 当前正在导通的换相步序编号 (1 ~ 6，0表示全关断) */
    volatile uint8_t u8IsrLock;        /*!< 换相原子互斥锁 (1:正在换相中, 0:空闲)，防TIM5与TIM6并发重入 */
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

static BldcCtrlObj_t s_tBldcObj = {BLDC_STOP, BLDC_DIR_CW, 0U, 0U, 0U}; /* 定义模块私有控制对象实例 */

/* ======================== 内部硬件控制辅助函数 ============================ */

/**
 * @brief  微秒级阻塞死区延时函数（168MHz主频下精确等待MOS管彻底关断）
 * @note   【代码用处】通过空指令循环在168MHz主频下实现微秒级精确阻塞延时（35次循环≈1us），
 *         避免在中断服务函数内调用依赖SysTick的 HAL_Delay() 导致死锁。
 *         【应该在哪使用】仅限本文件内部调用，用于换相15us硬件死区、PF10复位脉宽及2ms自举电容预充电。
 * @param  u16Us: 需要阻塞延时的微秒数 (us)
 * @retval 无
 */
static void BLDC_PrvDelayUs(uint16_t u16Us)
{
    volatile uint32_t u32Loops = (uint32_t)u16Us * 35UL; /* 按168MHz主频标定循环次数，volatile防止编译器优化掉空循环 */
    while (u32Loops > 0UL)                               /* 循环递减直至计数归零 */
    {
        __NOP();    /* 插入单周期空操作指令，稳定循环指令流水线耗时 */
        u32Loops--; /* 计数器减1 */
    }
}

/**
 * @brief  原子级强制关闭全部上桥臂PWM与全部下桥臂开关管（寄存器CCR直接写0，关闭下桥臂，直接寄存器操作速度快）
 * @note   【代码用处】立即将TIM1三路比较寄存器CCR1~3清零（关闭上桥臂），并通过BSRR高16位单指令拉低
 *         PB13~15（关闭下桥臂），同时将当前步序记录复位为0。
 *         【应该在哪使用】仅限本文件内部在紧急停机(BLDC_CtrlStop)、方向切换及预充电前后调用；
 *         正常六步旋转换相时不调用此函数，以保留未变化桥臂的连续导通。
 * @param  无
 * @retval 无
 */
static inline void BLDC_PrvForceAllBridgesOff(void)
{
    TIM1->CCR1 = 0UL;                            /* 立即清零U相上桥臂比较值（CubeMX已禁预装载，立即输出低电平关断） */
    TIM1->CCR2 = 0UL;                            /* 立即清零V相上桥臂比较值 */
    TIM1->CCR3 = 0UL;                            /* 立即清零W相上桥臂比较值 */
    BLDC_LOW_PORT->BSRR = BLDC_BSRR_LOW_ALL_OFF; /* 单条写操作原子拉低PB13、PB14、PB15，关闭全部下桥臂 */
    s_tBldcObj.u8ActiveStep = 0U;                /* 将当前导通步序复位为0（代表全关断状态） */
}

/**
 * @brief  将占空比百分比(0~100%)换算为TIM1的CCR寄存器比较值
 * @note   【代码用处】对输入百分比执行上限100%限幅保护，并结合TIM1当前自动重装载值ARR按比例计算CCR。
 *         【应该在哪使用】仅限本文件内部调用，在 BLDC_CtrlStart() 启动初始化及 BLDC_CtrlSetDutyPercent() 中调用。
 * @param  u8Percent: 期望的PWM占空比百分比 (0 ~ 100)
 * @retval uint16_t 换算得到的TIM1通道比较寄存器CCR计数值
 */
static uint16_t BLDC_PrvPercentToCcr(uint8_t u8Percent)
{
    if (u8Percent > BLDC_MAX_DUTY_LIMIT) /* 若传入占空比超过上限 */
    {
        u8Percent = BLDC_MAX_DUTY_LIMIT; /* 强制钳位在最大允许占空比上限 */
    }
    uint32_t u32Arr = (TIM1->ARR != 0UL) ? TIM1->ARR : 4199UL;         /* 读取TIM1实际ARR值(4199)，若未初始化则兜底4199 */
    return (uint16_t)(((uint32_t)u8Percent * (u32Arr + 1UL)) / 100UL); /* 按比例计算CCR = Percent * (ARR + 1) / 100 */
}

/**
 * @brief  在原子临界区保护下立即更新生效CCR值并刷新当前导通上桥臂硬件寄存器
 * @note   【代码用处】保存新的比较值到 u16ActiveCcr（供后续六步换相继承），若电机当前处于运行状态且步序合法，
 *         立即将该比较值写入当前导通上桥臂的 TIM1->CCRx 寄存器，全程关中断防止被TIM5换相中断抢占导致直通。
 *         【应该在哪使用】仅限本文件内部调用，被 BLDC_CtrlSetDutyPercent() 和 BLDC_CtrlSetCcrPercent() 共用。
 * @param  u16NewCcr: 已经过安全限幅的最新TIM1比较寄存器值
 * @retval 无
 */
static void BLDC_PrvApplyCcrImmediate(uint16_t u16NewCcr)
{
    uint32_t u32Primask = __get_PRIMASK(); /* 备份进入临界区前的全局中断使能状态 */
    __disable_irq();                       /* 临时关闭全局中断，防止写CCR瞬间被TIM5换相中断抢占 */

    s_tBldcObj.u16ActiveCcr = u16NewCcr; /* 保存最新生效CCR值供后续换相继承使用 */

    uint8_t u8Step = s_tBldcObj.u8ActiveStep;                                   /* 获取当前正在导通的换相步序编号 */
    if ((s_tBldcObj.eRunFlag == BLDC_RUN) && (u8Step >= 1U) && (u8Step <= 6U))  /* 确认电机处于运行状态且步序合法 */
    {
        *(s_atStepMap[u8Step].pCcrReg) = u16NewCcr; /* 立即将最新比较值写入当前导通上桥臂的TIM1 CCR寄存器 */
    }

    if (u32Primask == 0UL) /* 若进入临界区前全局中断处于开启状态 */
    {
        __enable_irq(); /* 恢复开启全局中断 */
    }
}

/**
 * @brief  按需差量安全换相：仅关断退出桥臂 -> 插15us死区 -> 仅开启新接入桥臂（六步查表差量换相）
 * @note   【代码用处】六步换相核心执行函数。通过查表比对“上一导通步序”与“目标步序”的上下桥臂硬件配置：
 *         1) 仍需保持导通的那一侧桥臂全程不断开（消除无谓开关损耗与转矩断续）；
 *         2) 仅关断需要退出的旧桥臂，插入15us硬件死区等待光耦与MOS彻底关断后，再开启新接入的桥臂；
 *         3) 若从全关断(Step 0)首次启动，自动跳过空等死区直接导通首步上下桥臂。
 *         【应该在哪使用】仅限本文件内部调用，被 BLDC_CtrlStart()、BLDC_CtrlSetDirection()、
 *         BLDC_CtrlOnHallEdgeIsr() 与 BLDC_CtrlOnTim6UpdateIsr() 调用。
 * @param  u8HallState: 经过消抖确认后的当前霍尔扇区编号 (1 ~ 6)
 * @retval 无
 */
static void BLDC_PrvSafeCommutate(uint8_t u8HallState)
{
    /* 安全拦截：若处于停机状态、扇区编号非法(非1~6)或另一中断正在执行换相(互斥锁非0)，立即直接退出 */
    if ((s_tBldcObj.eRunFlag != BLDC_RUN) || (u8HallState < 1U) || (u8HallState > 6U) || (s_tBldcObj.u8IsrLock != 0U))
    {
        return;
    }
    s_tBldcObj.u8IsrLock = 1U; /* 获取原子互斥锁，阻止并发中断重入 */

    /* 根据旋转方向计算目标换相步序：顺时针正转(CW)直接取u8HallState，逆时针反转(CCW)取互补步序 7 - u8HallState */
    uint8_t u8TargetStep = (s_tBldcObj.eDirection == BLDC_DIR_CW) ? u8HallState : (7U - u8HallState);
    uint8_t u8PrevStep = s_tBldcObj.u8ActiveStep; /* 读取当前正在导通的旧换相步序 */

    if (u8TargetStep == u8PrevStep) /* 若目标步序与当前正在导通的步序完全相同 */
    {
        s_tBldcObj.u8IsrLock = 0U; /* 释放互斥锁 */
        return;                    /* 无需切换任何桥臂，直接返回 */
    }

    const BldcStepHwMap_t *ptNew = &s_atStepMap[u8TargetStep];                                       /* 指向目标步序的上下桥臂硬件配置项 */
    const BldcStepHwMap_t *ptPrev = (u8PrevStep <= 6U) ? &s_atStepMap[u8PrevStep] : &s_atStepMap[0]; /* 指向旧步序硬件配置项 */

    bool bHighChanged = (ptPrev->pCcrReg != ptNew->pCcrReg);    /* 判断上桥臂PWM相是否发生变化 */
    bool bLowChanged = (ptPrev->u16LowPin != ptNew->u16LowPin); /* 判断下桥臂恒通相是否发生变化 */
    bool bNeedDeadtime = false;                                 /* 标记本次换相是否关断了旧导通桥臂（需要插入死区） */

    /* 1. 仅关断发生变化的旧桥臂（仍在导通的另一桥臂保持原状态不断开） */
    if (bHighChanged && (ptPrev->pCcrReg != NULL)) /* 若旧上桥臂存在且需要退出导通 */
    {
        *(ptPrev->pCcrReg) = 0UL; /* 立即将旧上桥臂CCR写0关断 */
        bNeedDeadtime = true;     /* 标记需要插入关断死区 */
    }
    if (bLowChanged && (ptPrev->u16LowPin != 0U)) /* 若旧下桥臂存在且需要退出导通 */
    {
        BLDC_LOW_PORT->BSRR = ((uint32_t)ptPrev->u16LowPin << 16U); /* 通过BSRR高16位立即拉低旧下桥臂GPIO */
        bNeedDeadtime = true;                                       /* 标记需要插入关断死区 */
    }

    /* 2. 仅当确实关断了旧导通桥臂时才插入15us死区（首次从全关断启动时跳过空等，实现零延迟起步） */
    if (bNeedDeadtime)
    {
        BLDC_PrvDelayUs(BLDC_DEADTIME_US); /* 阻塞等待15us，确保光耦与MOS管完全关断后再开启新桥臂 */
    }

    /* 3. 仅开启新步序对应的新桥臂 */
    if (bLowChanged) /* 若下桥臂发生了切换 */
    {
        BLDC_LOW_PORT->BSRR = (uint32_t)ptNew->u16LowPin; /* 通过BSRR低16位原子置高新目标下桥臂GPIO */
    }
    if (bHighChanged) /* 若上桥臂发生了切换 */
    {
        *(ptNew->pCcrReg) = s_tBldcObj.u16ActiveCcr; /* 向新目标上桥臂CCR写入当前有效的PWM比较值 */
    }

    s_tBldcObj.u8ActiveStep = u8TargetStep; /* 更新记录当前已生效的换相步序编号 */
    s_tBldcObj.u8IsrLock = 0U;              /* 释放换相互斥锁 */
}

/* ======================== 对外精简接口实现 ================================ */

/**
 * @brief  初始化BLDC控制状态、霍尔驱动并启动TIM1 PWM与TIM6时基
 * @note   【代码用处】复位控制对象并确保桥臂与PF10处于安全关断状态（GPIO模式/上下拉/速度已在CubeMX的
 *         MX_GPIO_Init() 中配置完成，此处不再重复初始化GPIO）；随后初始化霍尔测速并启动TIM1与TIM6。
 *         【应该在哪使用】在 main.c 的 USER CODE BEGIN 2 外设初始化区调用一次（需在MX_GPIO/TIM_Init之后）。
 * @param  无
 * @retval 无
 */
void BLDC_CtrlInit(void)
{
    s_tBldcObj = (BldcCtrlObj_t){BLDC_STOP, BLDC_DIR_CW, 0U, 0U, 0U}; /* 初始化控制对象状态并设默认正转方向 */
    BLDC_CtrlStop();                                                  /* 确保全部上下桥臂全关断且PF10拉低禁用栅极驱动芯片 */

    HALL_DrvInit(); /* 初始化霍尔传感器初始位置并启动TIM5三通道输入捕获中断 */
                    // ADC_DrvInit();  /* 在功率管全关断的纯净零电流环境下执行ADC上电静态零偏标定与DMA启动（***目前不需要adc采样***） */

    if (htim1.Instance == TIM1) /* 确认TIM1高级定时器已实例化 */
    {
        (void)HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1); /* 启动TIM1通道1(U相上桥臂)PWM输出 */
        (void)HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2); /* 启动TIM1通道2(V相上桥臂)PWM输出 */
        (void)HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3); /* 启动TIM1通道3(W相上桥臂)PWM输出 */
        __HAL_TIM_MOE_ENABLE(&htim1);                   /* 置位高级定时器主输出使能MOE位 */
    }

    if (htim6.Instance == TIM6) /* 确认TIM6基本定时器已实例化 */
    {
        (void)HAL_TIM_Base_Start_IT(&htim6); /* 启动TIM6 1ms周期更新中断（用于兜底换相与停转看门狗） */
    }
}

/**
 * @brief  启动BLDC电机（芯片复位 -> 2ms自举预充电 -> 直接按设定占空比首步换相）
 * @note   【代码用处】执行安全启动序列：1) 全关断桥臂并发送PF10复位脉冲清除硬件过流锁存；
 *         2) 导通三路下桥臂2ms为高侧自举电容充满电；3) 直接换算设定占空比对应的CCR值并触发首步换相。
 *         【应该在哪使用】在 main.c 主循环中当电机从停机状态首次收到启动命令（如按下KEY1）时调用。
 * @param  eDir: 期望的旋转方向 (BLDC_DIR_CW 顺时针正转 / BLDC_DIR_CCW 逆时针反转)
 * @param  u8TargetDutyPercent: 初始启动占空比百分比 (0 ~ 100)
 * @retval 无
 */
void BLDC_CtrlStart(BldcDir_e eDir, uint8_t u8TargetDutyPercent)
{
    s_tBldcObj.eRunFlag = BLDC_STOP; /* 启动准备期间保持停机状态，屏蔽中断误触发 */
    BLDC_PrvForceAllBridgesOff();    /* 确保全部6个功率管处于关断状态 */

    /* 1. 复位PF10清除驱动板过流比较器锁存并使能IR2110 */
    HAL_GPIO_WritePin(BLDC_SD_PORT, BLDC_SD_PIN, GPIO_PIN_RESET); /* 拉低PF10持续500us复位锁存触发器 */
    BLDC_PrvDelayUs(500U);                                        /* 保持500us低电平复位脉宽 */
    HAL_GPIO_WritePin(BLDC_SD_PORT, BLDC_SD_PIN, GPIO_PIN_SET);   /* 拉高PF10使能半桥栅极驱动工作 */

    /* 2. 三路下桥臂导通2ms为高侧自举电容预充电（此时上桥臂CCR全为0，绝无直通风险） */
    BLDC_LOW_PORT->BSRR = (uint32_t)BLDC_LOW_ALL_PINS; /* 同时导通PB13、PB14、PB15，建立自举电容充电回路 */
    BLDC_PrvDelayUs(2000U);                            /* 持续充电2000us (2ms)，确保首步高侧驱动电压充足 */
    BLDC_PrvForceAllBridgesOff();                      /* 充电完毕立即关断全部下桥臂 */
    BLDC_PrvDelayUs(50U);                              /* 插入50us安全消能死区 */

    /* 3. 配置旋转方向与初始比较值CCR并执行静态首步换相 */
    s_tBldcObj.eDirection   = (eDir == BLDC_DIR_CCW) ? BLDC_DIR_CCW : BLDC_DIR_CW; /* 保存有效旋转方向 */
    s_tBldcObj.u16ActiveCcr = BLDC_PrvPercentToCcr(u8TargetDutyPercent);           /* 直接换算初始占空比对应的CCR比较值 */
    s_tBldcObj.u8IsrLock    = 0U;                                                  /* 确保互斥锁处于释放状态 */

    s_tBldcObj.eRunFlag = BLDC_RUN;                  /* 置位电机运行状态标志 */
    BLDC_PrvSafeCommutate(HALL_DrvReadStablePort()); /* 消抖读取静止转子霍尔位置并执行首步差量导通 */
}

/**
 * @brief  紧急停机并关断全部功率桥臂与栅极驱动芯片
 * @note   【代码用处】立即置位停机标志，关断全部6个功率MOS管，并拉低PF10硬件禁用IR2110输出，
 *         使电机进入自由滑行安全状态。
 *         【应该在哪使用】在 BLDC_CtrlInit() 初始化、main.c 上电停机、按KEY2将占空比减至0%，
 *         或检测到过流/过温故障保护时调用。
 * @param  无
 * @retval 无
 */
void BLDC_CtrlStop(void)
{
    s_tBldcObj.eRunFlag     = BLDC_STOP; /* 置位停机标志，阻止后续中断执行换相 */
    s_tBldcObj.u16ActiveCcr = 0U;        /* 清零当前生效CCR值 */

    BLDC_PrvForceAllBridgesOff();                                 /* 立即关断全部上下桥臂 */
    HAL_GPIO_WritePin(BLDC_SD_PORT, BLDC_SD_PIN, GPIO_PIN_RESET); /* 拉低PF10硬件关断栅极驱动输出 */
}

/**
 * @brief  按百分比设置目标占空比并立即刷新当前导通上桥臂输出 (0 ~ 100%)
 * @note   【代码用处】将输入占空比百分比(0~100%)按当前TIM1->ARR比例换算为CCR比较值，不经过TIM6延时斜坡，
 *         直接通过原子临界区立即写入当前导通上桥臂的TIM1->CCRx寄存器并同步更新u16ActiveCcr。
 *         【应该在哪使用】在 main.c 主循环按键加减速(KEY1/KEY2)或按百分比调速时调用，调用即刻生效。
 * @param  u8TargetDutyPercent: 目标占空比百分比 (0 ~ 100)
 * @retval 无
 */
void BLDC_CtrlSetDutyPercent(uint8_t u8TargetDutyPercent)
{
    uint16_t u16NewCcr = BLDC_PrvPercentToCcr(u8TargetDutyPercent); /* 限幅并换算为对应的TIM1 CCR比较值 */
    BLDC_PrvApplyCcrImmediate(u16NewCcr);                           /* 立即更新内存CCR并刷新当前导通相硬件寄存器 */
}

/**
 * @brief  直接设置TIM1目标比较值CCR并立即刷新当前导通上桥臂输出 (0 ~ 4200)
 * @note   【代码用处】直接接收原始比较寄存器计数值(例如ARR=4199时传2100即50%占空比)，按最大安全上限
 *         限幅后，直接通过原子临界区立即写入当前导通上桥臂的TIM1->CCRx寄存器并同步更新u16ActiveCcr。
 *         【应该在哪使用】需要直接按定时器比较器刻度精确控制PWM的场合调用，例如串级速度/电流PID控制器
 *         输出PWM比较值，或调试阶段直接指定阶跃比较值测试。
 * @param  u16TargetCcr: 目标PWM比较寄存器计数值 (范围 0 ~ 4200，ARR=4199时 2100 对应 50% 占空比)
 * @retval 无
 */
void BLDC_CtrlSetCcrPercent(uint16_t u16TargetCcr)
{
    uint32_t u32Period = ((TIM1->ARR != 0UL) ? TIM1->ARR : 4199UL) + 1UL;                 /* 获取TIM1完整计数周期(4199+1=4200) */
    uint16_t u16MaxCcr = (uint16_t)((u32Period * (uint32_t)BLDC_MAX_DUTY_LIMIT) / 100UL); /* 计算上限百分比对应的最大CCR(4200) */

    if (u16TargetCcr > u16MaxCcr) /* 若传入的比较值超过最大允许上限 */
    {
        u16TargetCcr = u16MaxCcr; /* 强制钳位在最大安全CCR值 */
    }

    BLDC_PrvApplyCcrImmediate(u16TargetCcr); /* 立即更新内存CCR并刷新当前导通相硬件寄存器 */
}

/**
 * @brief  安全切换电机旋转方向（先全关断死区再反向换相）
 * @note   【代码用处】仅当新方向与当前方向不同时，先全关断上下桥臂并插入50us安全死区，随后更新方向并
 *         重新读取霍尔位置按新方向触发换相。
 *         【应该在哪使用】在 main.c 主循环检测到方向切换按键(KEY0)按下时调用（建议低速或停机状态下换向）。
 * @param  eDir: 新的目标旋转方向 (BLDC_DIR_CW / BLDC_DIR_CCW)
 * @retval 无
 */
void BLDC_CtrlSetDirection(BldcDir_e eDir)
{
    BldcDir_e eNewDir = (eDir == BLDC_DIR_CCW) ? BLDC_DIR_CCW : BLDC_DIR_CW; /* 规范化方向枚举参数 */
    if (eNewDir != s_tBldcObj.eDirection)                                    /* 仅当方向确实发生改变时才执行切换操作 */
    {
        BLDC_PrvForceAllBridgesOff();        /* 全关断上下桥臂并复位当前步序为0 */
        BLDC_PrvDelayUs(50U);                /* 插入50us安全死区 */
        s_tBldcObj.eDirection = eNewDir;     /* 更新控制对象旋转方向 */
        if (s_tBldcObj.eRunFlag == BLDC_RUN) /* 若电机当前正处于运行状态 */
        {
            BLDC_PrvSafeCommutate(HALL_DrvReadStablePort()); /* 立即按新方向重新触发换相 */
        }
    }
}

/**
 * @brief  TIM5霍尔捕获中断处理：检测到有效边沿跳变立即执行差量换相（主换相路径）
 * @note   【代码用处】响应霍尔引脚电平变化中断，调用 HALL_DrvCheckEdge() 完成消抖与测速更新，
 *         一旦确认扇区跳变立即执行差量安全换相，负责正常运转下99.99%的实时换相。
 *         【应该在哪使用】在 main.c 的 HAL_TIM_IC_CaptureCallback() 中（当 htim->Instance == TIM5 时）调用。
 * @param  无
 * @retval 无
 */
void BLDC_CtrlOnHallEdgeIsr(void)
{
    uint8_t u8NewSector = 0U;                                                /* 用于接收新确认霍尔扇区号的局部变量 */
    if ((s_tBldcObj.eRunFlag == BLDC_RUN) && HALL_DrvCheckEdge(&u8NewSector)) /* 电机运行中且检测到有效扇区跳变 */
    {
        BLDC_PrvSafeCommutate(u8NewSector); /* 立即执行差量安全换相 */
    }
}

/**
 * @brief  TIM6 1ms中断处理：仅执行兜底防堵转换相、停转看门狗与ADC2常规采样（不干涉占空比更新）
 * @note   【代码用处】已完全移除占空比/CCR改写逻辑，仅作为1ms后台安全守护：
 *         1) 电机运行期间执行1ms周期霍尔扇区兜底巡检，防止强干扰漏捕边沿导致堵转；
 *         2) 每1ms驱动霍尔停转超时看门狗（超过500ms无跳变自动清零转速）；
 *         3) 预留ADC2母线电压与NTC温度周期解算任务入口。
 *         【应该在哪使用】在 main.c 的 HAL_TIM_PeriodElapsedCallback() 中（当 htim->Instance == TIM6 时）调用。
 * @param  无
 * @retval 无
 */
void BLDC_CtrlOnTim6UpdateIsr(void)
{
    if (s_tBldcObj.eRunFlag == BLDC_RUN) /* 仅在电机处于运行状态时执行1ms兜底换相保护 */
    {
        uint8_t u8NewSector = 0U;            /* 用于接收新确认霍尔扇区号的局部变量 */
        if (HALL_DrvCheckEdge(&u8NewSector)) /* 周期巡检霍尔状态，防止极端噪声漏捕边沿引起卡死 */
        {
            BLDC_PrvSafeCommutate(u8NewSector); /* 补发差量安全换相指令 */
        }
    }

    HALL_DrvWatchdog1ms(); /* 无论启停，每1ms执行霍尔停转超时看门狗检查 */
    // ADC_DrvProcessRegularTask(); /* 无论启停，每1ms更新母线电压与NTC板载温度（目前adc的任务还没用到） */
}

