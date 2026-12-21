/**
 ******************************************************************************
 * @file    My_Sensorless.c
 * @author  Antigravity
 * @version V1.0.0
 * @date    2026-11-30
 * @brief   两对磁极BLDC无感方波反电动势过零检测与三段式启动控制源文件
 * @note    编码格式：UTF-8
 *          设计说明：
 *          1. 利用ATK-PD6010B板载虚拟中性点BEMF_M与LMV393比较器输出ZERO_U/V/W，
 *             经JP3跳线帽接入PH10(bit0)/PH11(bit1)/PH12(bit2)。
 *          2. 与普通3位盲查表不同，本模块按当前导通步序精准锁定唯一悬空相及预期跳变
 *             极性（上升0->1或下降1->0），结合换相消隐、动态数字消抖及硬件RC滤波
 *             滞后补偿，精确计算30°电角度延迟换相，彻底避免换相尖峰误触发与高速滞后。
 *          3. 采用TIM5(1MHz=1us)测量真实步进耗时，结合2对极(12步/圈)6步滑动平均
 *             与一阶IIR低通滤波输出平滑机械转速RPM。
 ******************************************************************************
 */

#include "My_Sensorless.h"

/* 单个导通步序对应的悬空相过零检测规则描述结构体 */
typedef struct
{
    uint8_t u8FloatMask;  /*!< 当前步序下处于悬空状态的相掩码: U=0x01, V=0x02, W=0x04 */
    uint8_t u8ExpectBit;  /*!< 过零发生后的预期电平: 非0表示高电平(上升过零), 0表示低电平(下降过零) */
    uint8_t u8NextStep;   /*!< 延迟30°电角度后应当切换的下一导通步序 (1 ~ 6) */
} SlStepRule_t;

/* 无感控制模块内部完整运行上下文结构体 */
typedef struct
{
    volatile SlState_e      eState;           /*!< 主状态机当前阶段 */
    volatile SlZcSubState_e eZcSubState;      /*!< 过零检测子状态 */
    volatile SlDir_e        eDirection;       /*!< 当前设定的电机旋转方向 */
    volatile SlFault_e      eFault;           /*!< 最近一次记录的故障码 */

    volatile uint8_t        u8CurrStep;       /*!< 当前逻辑导通步序 (1 ~ 6, 0为全关断) */
    volatile int32_t        i32SpeedRpm;      /*!< 滤波后的机械转速 (RPM，停转严格为0) */

    /* 定时计数器（以20kHz / 50us为单位） */
    uint32_t u32StateTicks;                   /*!< 阶段通用计时器（用于滑行等待/预定位计时） */
    uint32_t u32StepTicks;                    /*!< 当前步内已走过的50us周期计数 */
    uint32_t u32OpenTargetTicks;              /*!< 开环强拖当前步目标周期数 */
    uint32_t u32OpenStepUs;                   /*!< 开环强拖当前步距微秒数 */
    uint16_t u16OpenStepCount;                /*!< 开环强拖已执行的换相步数 */

    /* 过零检测与30°延时变量 */
    uint16_t u16BlankTicks;                   /*!< 本步换相消隐等待周期数 */
    uint16_t u16DelayTicks;                   /*!< 过零确认后剩余30°换相等待周期数 */
    uint8_t  u8DebounceCnt;                   /*!< 过零连续一致采样计数 */
    uint8_t  u8LockValidCnt;                  /*!< 开环期间连续捕获的有效过零步数 */
    uint8_t  u8MissZcCnt;                     /*!< 闭环期间连续丢失过零强制补步次数 */
    bool     bSawPreZc;                       /*!< 本步消隐后是否已观测到过零前的初始电平 */
    bool     bStepZcCaptured;                 /*!< 当前开环步内是否已成功捕获过一次有效过零 */

    /* 1us精确测速与6步电周期平均缓存 */
    uint32_t u32LastZcUs;                     /*!< 上一次有效过零时刻的TIM5 1us时间戳 */
    uint32_t u32AvgStepUs;                    /*!< 最近6步(1个电周期)平均单步耗时 (us) */
    uint32_t au32StepBuf[SL_FILTER_DEPTH];    /*!< 最近6步耗时环形队列 (us) */
    uint8_t  u8BufIdx;                        /*!< 环形队列写索引 (0 ~ 5) */
    bool     bBufFull;                        /*!< 环形队列是否蓄满6个样本 */
    bool     bHasLastZc;                      /*!< 是否已记录至少一次有效过零时间戳 */
    volatile uint16_t u16WatchdogMs;          /*!< TIM6 1ms无有效换相停转超时计数 */
} SlCtx_t;

/*
 * 物理步序与导通相对应关系（与my_bldc_control.c中s_atStepMap[1..6]严格一致）：
 * Step 1: UH_WL (V悬空)   Step 2: VH_UL (W悬空)   Step 3: VH_WL (U悬空)
 * Step 4: WH_VL (U悬空)   Step 5: UH_VL (W悬空)   Step 6: WH_UL (V悬空)
 */

/* 顺时针正转(CW)六步过零规则表：5(UH_VL) -> 1(UH_WL) -> 3(VH_WL) -> 2(VH_UL) -> 6(WH_UL) -> 4(WH_VL) */
static const SlStepRule_t s_atCwRules[7] = {
    {0x00U, 0x00U, 5U}, /* Step 0占位 */
    {0x02U, 0x02U, 3U}, /* Step 1(UH_WL): V悬空上行(- -> +)，V==1后延30°切Step 3(VH_WL) */
    {0x04U, 0x04U, 6U}, /* Step 2(VH_UL): W悬空上行(- -> +)，W==1后延30°切Step 6(WH_UL) */
    {0x01U, 0x00U, 2U}, /* Step 3(VH_WL): U悬空下行(+ -> -)，U==0后延30°切Step 2(VH_UL) */
    {0x01U, 0x01U, 5U}, /* Step 4(WH_VL): U悬空上行(- -> +)，U==1后延30°切Step 5(UH_VL) */
    {0x04U, 0x00U, 1U}, /* Step 5(UH_VL): W悬空下行(+ -> -)，W==0后延30°切Step 1(UH_WL) */
    {0x02U, 0x00U, 4U}  /* Step 6(WH_UL): V悬空下行(+ -> -)，V==0后延30°切Step 4(WH_VL) */
};

/* 逆时针反转(CCW)六步过零规则表：5(UH_VL) -> 4(WH_VL) -> 6(WH_UL) -> 2(VH_UL) -> 3(VH_WL) -> 1(UH_WL) */
static const SlStepRule_t s_atCcwRules[7] = {
    {0x00U, 0x00U, 5U}, /* Step 0占位 */
    {0x02U, 0x00U, 5U}, /* Step 1(UH_WL): V悬空下行(+ -> -)，V==0后延30°切Step 5(UH_VL) */
    {0x04U, 0x00U, 3U}, /* Step 2(VH_UL): W悬空下行(+ -> -)，W==0后延30°切Step 3(VH_WL) */
    {0x01U, 0x01U, 1U}, /* Step 3(VH_WL): U悬空上行(- -> +)，U==1后延30°切Step 1(UH_WL) */
    {0x01U, 0x00U, 6U}, /* Step 4(WH_VL): U悬空下行(+ -> -)，U==0后延30°切Step 6(WH_UL) */
    {0x04U, 0x04U, 4U}, /* Step 5(UH_VL): W悬空上行(- -> +)，W==1后延30°切Step 4(WH_VL) */
    {0x02U, 0x02U, 2U}  /* Step 6(WH_UL): V悬空上行(- -> +)，V==1后延30°切Step 2(VH_UL) */
};

static SlCtx_t s_tSlCtx = {SL_STATE_IDLE, SL_ZC_WAIT_BLANKING, SL_DIR_CW, SL_FAULT_NONE, 0U, 0};

/* ======================== 内部静态辅助函数 ================================ */

/**
 * @brief  将占空比百分比换算为TIM1 CCR计数值
 */
static inline uint16_t SL_PrvPercentToCcr(uint8_t u8Percent)
{
    uint32_t u32Period = ((TIM1->ARR != 0UL) ? TIM1->ARR : (SL_TIM1_FULL_PERIOD - 1UL)) + 1UL;
    return (uint16_t)(((uint32_t)u8Percent * u32Period) / 100UL);
}

/**
 * @brief  获取TIM5的1us单调时间戳
 */
static inline uint32_t SL_PrvGetTimeUs(void)
{
    return (htim5.Instance == TIM5) ? TIM5->CNT : (HAL_GetTick() * 1000UL);
}

/**
 * @brief  根据当前方向与当前步序获取对应的悬空相过零规则指针
 */
static inline const SlStepRule_t *SL_PrvGetRule(uint8_t u8Step)
{
    if ((u8Step < 1U) || (u8Step > 6U))
    {
        u8Step = SL_ALIGN_STEP;
    }
    return (s_tSlCtx.eDirection == SL_DIR_CCW) ? &s_atCcwRules[u8Step] : &s_atCwRules[u8Step];
}

/**
 * @brief  复位测速环形缓存与过零检测瞬态标志
 */
static void SL_PrvResetTimingAndSpeed(void)
{
    s_tSlCtx.i32SpeedRpm     = 0;
    s_tSlCtx.u32StepTicks    = 0UL;
    s_tSlCtx.u16BlankTicks   = SL_MIN_BLANKING_TICKS;
    s_tSlCtx.u16DelayTicks   = 0U;
    s_tSlCtx.u8DebounceCnt   = 0U;
    s_tSlCtx.u8LockValidCnt  = 0U;
    s_tSlCtx.u8MissZcCnt     = 0U;
    s_tSlCtx.bSawPreZc       = false;
    s_tSlCtx.bStepZcCaptured = false;
    s_tSlCtx.u32LastZcUs     = 0UL;
    s_tSlCtx.u32AvgStepUs    = SL_OPEN_INIT_STEP_US;
    s_tSlCtx.u8BufIdx        = 0U;
    s_tSlCtx.bBufFull        = false;
    s_tSlCtx.bHasLastZc      = false;
    s_tSlCtx.u16WatchdogMs   = 0U;
    for (uint8_t i = 0U; i < SL_FILTER_DEPTH; i++)
    {
        s_tSlCtx.au32StepBuf[i] = 0UL;
    }
}

/**
 * @brief  录入一次有效过零间隔(us)，刷新6步平均步距与2对极滤波机械转速RPM
 * @return true-间隔有效并已计入平均; false-异常跳变间隔已剔除
 */
static bool SL_PrvRecordZcInterval(uint32_t u32NowUs, bool bOpenLoop)
{
    if (!s_tSlCtx.bHasLastZc)
    {
        s_tSlCtx.u32LastZcUs = u32NowUs;
        s_tSlCtx.bHasLastZc  = true;
        return true;
    }

    uint32_t u32DeltaUs = u32NowUs - s_tSlCtx.u32LastZcUs;

    /* 合法步距筛选：120us(约41,666 RPM) ~ 120,000us(约41 RPM) */
    if ((u32DeltaUs < 120UL) || (u32DeltaUs > 120000UL))
    {
        s_tSlCtx.u32LastZcUs = u32NowUs;
        return false;
    }

    if (bOpenLoop)
    {
        uint32_t u32MinOk = (s_tSlCtx.u32OpenStepUs * 35UL) / 100UL;
        uint32_t u32MaxOk = (s_tSlCtx.u32OpenStepUs * 200UL) / 100UL;
        if ((u32DeltaUs < u32MinOk) || (u32DeltaUs > u32MaxOk))
        {
            s_tSlCtx.u32LastZcUs = u32NowUs;
            return false;
        }
    }
    else if (s_tSlCtx.bBufFull && (s_tSlCtx.u32AvgStepUs > 0UL))
    {
        /* 闭环期间对单步异常跳变做柔和限幅，防止单次干扰拉偏30°延时 */
        uint32_t u32MinClosed = (s_tSlCtx.u32AvgStepUs * 40UL) / 100UL;
        uint32_t u32MaxClosed = (s_tSlCtx.u32AvgStepUs * 220UL) / 100UL;
        if (u32DeltaUs < u32MinClosed)
        {
            u32DeltaUs = u32MinClosed;
        }
        else if (u32DeltaUs > u32MaxClosed)
        {
            u32DeltaUs = u32MaxClosed;
        }
    }

    s_tSlCtx.u32LastZcUs = u32NowUs;
    s_tSlCtx.au32StepBuf[s_tSlCtx.u8BufIdx++] = u32DeltaUs;
    if (s_tSlCtx.u8BufIdx >= SL_FILTER_DEPTH)
    {
        s_tSlCtx.u8BufIdx = 0U;
        s_tSlCtx.bBufFull = true;
    }

    uint8_t u8Cnt = s_tSlCtx.bBufFull ? SL_FILTER_DEPTH : s_tSlCtx.u8BufIdx;
    uint64_t u64Sum = 0ULL;
    for (uint8_t i = 0U; i < u8Cnt; i++)
    {
        u64Sum += s_tSlCtx.au32StepBuf[i];
    }

    uint32_t u32AvgUs = (uint32_t)(u64Sum / u8Cnt);
    if (u32AvgUs > 0UL)
    {
        s_tSlCtx.u32AvgStepUs = u32AvgUs;
        int32_t i32RawRpm = (int32_t)(SL_RPM_NUMERATOR / u32AvgUs);
        s_tSlCtx.i32SpeedRpm = (s_tSlCtx.i32SpeedRpm == 0)
                               ? i32RawRpm
                               : (((s_tSlCtx.i32SpeedRpm * 3) + i32RawRpm) >> 2);
    }
    return true;
}

/**
 * @brief  根据6步平均步距计算30°电角度延迟与硬件/软件滤波补偿后的剩余等待周期数
 */
static uint16_t SL_PrvCalcDelay30Ticks(uint8_t u8ReqDebounce)
{
    uint32_t u32HalfStepUs = s_tSlCtx.u32AvgStepUs >> 1U;
    /* 补偿量 = 驱动板硬件RC滞后(~80us) + 数字消抖采样总滞后((N-0.5)*50us) */
    uint32_t u32CompUs = SL_HW_FILTER_LAG_US + ((uint32_t)u8ReqDebounce * SL_PWM_TICK_US) - (SL_PWM_TICK_US >> 1U);
    uint32_t u32RemainUs = (u32HalfStepUs > u32CompUs) ? (u32HalfStepUs - u32CompUs) : 0UL;

    return (uint16_t)((u32RemainUs + (SL_PWM_TICK_US >> 1U)) / SL_PWM_TICK_US);
}

/**
 * @brief  计算闭环换相后的消隐周期数（屏蔽续流二极管退磁尖峰，限制在150us~500us）
 */
static uint16_t SL_PrvCalcBlankTicks(void)
{
    uint32_t u32PropTicks = s_tSlCtx.u32AvgStepUs / (7UL * SL_PWM_TICK_US);
    if (u32PropTicks < SL_MIN_BLANKING_TICKS)
    {
        u32PropTicks = SL_MIN_BLANKING_TICKS;
    }
    if (u32PropTicks > SL_MAX_BLANKING_TICKS)
    {
        u32PropTicks = SL_MAX_BLANKING_TICKS;
    }
    return (uint16_t)u32PropTicks;
}

/**
 * @brief  进入新步序后复位步内消隐期与消抖状态
 */
static void SL_PrvEnterNewStep(uint8_t u8Step, bool bOpenLoop)
{
    s_tSlCtx.u8CurrStep      = u8Step;
    s_tSlCtx.u32StepTicks    = 0UL;
    s_tSlCtx.u8DebounceCnt   = 0U;
    s_tSlCtx.bSawPreZc       = false;
    s_tSlCtx.bStepZcCaptured = false;
    s_tSlCtx.eZcSubState     = SL_ZC_WAIT_BLANKING;
    s_tSlCtx.u16WatchdogMs   = 0U;

    if (bOpenLoop)
    {
        /* 开环阶段仅使用固定短消隐(250us)，防止长步距下的比例消隐遮蔽空载超前过零 */
        uint32_t u32MaxOpenBlank = s_tSlCtx.u32OpenTargetTicks / 6UL;
        uint32_t u32OpenBlank = (u32MaxOpenBlank < SL_OPEN_MIN_BLANK_TICKS) ? u32MaxOpenBlank : SL_OPEN_MIN_BLANK_TICKS;
        if (u32OpenBlank < 2UL)
        {
            u32OpenBlank = 2UL;
        }
        s_tSlCtx.u16BlankTicks = (uint16_t)u32OpenBlank;
    }
    else
    {
        s_tSlCtx.u16BlankTicks = SL_PrvCalcBlankTicks();
    }
}

/**
 * @brief  初始化阶段1（预定位）与阶段2（开环加速）的起始状态
 */
static void SL_PrvBeginAlignSequence(void)
{
    SL_PrvResetTimingAndSpeed();
    s_tSlCtx.eState             = SL_STATE_ALIGN;
    s_tSlCtx.u32StateTicks      = 0UL;
    s_tSlCtx.u32OpenStepUs      = SL_OPEN_INIT_STEP_US;
    s_tSlCtx.u32OpenTargetTicks = (SL_OPEN_INIT_STEP_US + (SL_PWM_TICK_US >> 1U)) / SL_PWM_TICK_US;
    s_tSlCtx.u16OpenStepCount   = 0U;
    s_tSlCtx.u8CurrStep         = SL_ALIGN_STEP;
    s_tSlCtx.eZcSubState        = SL_ZC_WAIT_BLANKING;
}

/* ======================== 对外精简接口实现 ================================ */

/**
 * @brief  初始化无感驱动模块并启动TIM5 1MHz自由运行微秒计数器
 */
void SL_DrvInit(void)
{
    SlDir_e eSavedDir = s_tSlCtx.eDirection;
    s_tSlCtx = (SlCtx_t){SL_STATE_IDLE, SL_ZC_WAIT_BLANKING, SL_DIR_CW, SL_FAULT_NONE, 0U, 0};
    s_tSlCtx.eDirection = (eSavedDir == SL_DIR_CCW) ? SL_DIR_CCW : SL_DIR_CW;

    if (htim5.Instance == TIM5)
    {
        TIM5->CNT = 0UL;
        (void)HAL_TIM_Base_Start(&htim5);
    }
}

/**
 * @brief  启动三段式无感启动流程（先进入转子预定位）
 */
void SL_DrvStart(SlDir_e eDir)
{
    s_tSlCtx.eDirection = (eDir == SL_DIR_CCW) ? SL_DIR_CCW : SL_DIR_CW;
    s_tSlCtx.eFault     = SL_FAULT_NONE;
    SL_PrvBeginAlignSequence();
}

/**
 * @brief  停止无感状态机并归零运行状态与转速
 */
void SL_DrvStop(void)
{
    s_tSlCtx.eState     = SL_STATE_IDLE;
    s_tSlCtx.u8CurrStep = 0U;
    SL_PrvResetTimingAndSpeed();
}

/**
 * @brief  运行中安全切换旋转方向：先关断滑行停稳，再按新方向重新执行三段式启动
 */
void SL_DrvRequestReverse(SlDir_e eNewDir)
{
    SlDir_e eValidDir = (eNewDir == SL_DIR_CCW) ? SL_DIR_CCW : SL_DIR_CW;
    if (eValidDir == s_tSlCtx.eDirection)
    {
        return;
    }

    s_tSlCtx.eDirection = eValidDir;
    s_tSlCtx.eFault     = SL_FAULT_NONE;

    if (s_tSlCtx.eState != SL_STATE_IDLE)
    {
        SL_PrvResetTimingAndSpeed();
        s_tSlCtx.u8CurrStep    = 0U;
        s_tSlCtx.u32StateTicks = 0UL;
        s_tSlCtx.eState        = SL_STATE_COAST_REVERSE;
    }
}

/**
 * @brief  20kHz (50us) TIM1更新中断核心无感控制调度器
 * @param  u16TargetCcr: 外部目标CCR值（用于限制开环末段占空比不超过低速目标，消除超速回落）
 * @param  ptOutAction: 输出控制动作给底层换相驱动执行
 */
void SL_DrvTick20kHz(uint16_t u16TargetCcr, SlAction_t *ptOutAction)
{
    if (ptOutAction == NULL)
    {
        return;
    }

    *ptOutAction = (SlAction_t){false, 0U, false, false, 0U, false};

    switch (s_tSlCtx.eState)
    {
    case SL_STATE_IDLE:
        break;

    case SL_STATE_COAST_REVERSE:
    {
        /* 运行中反转前全关断桥臂自由滑行400ms，避免高速逆向通电产生大电流冲击 */
        ptOutAction->bForceAllOff = true;
        ptOutAction->bOverrideCcr = true;
        ptOutAction->u16StartupCcr = 0U;
        s_tSlCtx.u32StateTicks++;

        if (s_tSlCtx.u32StateTicks >= ((uint32_t)SL_REVERSE_COAST_MS * 20UL))
        {
            SL_PrvBeginAlignSequence();
            ptOutAction->bForceAllOff   = false;
            ptOutAction->bNeedCommutate = true;
            ptOutAction->u8TargetStep   = SL_ALIGN_STEP;
            ptOutAction->bOverrideCcr   = true;
            ptOutAction->u16StartupCcr  = SL_PrvPercentToCcr(SL_ALIGN_START_DUTY_PCT);
        }
        break;
    }

    case SL_STATE_ALIGN:
    {
        /* 第1阶段：固定Step 5 (UH_VL) 软斜坡升压预定位，消除突加定位电流造成的机械顿挫 */
        uint32_t u32RampTicks = (uint32_t)SL_ALIGN_RAMP_MS * 20UL;
        uint16_t u16StartCcr  = SL_PrvPercentToCcr(SL_ALIGN_START_DUTY_PCT);
        uint16_t u16EndCcr    = SL_PrvPercentToCcr(SL_ALIGN_DUTY_PERCENT);
        uint16_t u16AlignCcr;

        if (s_tSlCtx.u32StateTicks < u32RampTicks)
        {
            u16AlignCcr = u16StartCcr + (uint16_t)(((uint32_t)(u16EndCcr - u16StartCcr) * s_tSlCtx.u32StateTicks) / u32RampTicks);
        }
        else
        {
            u16AlignCcr = u16EndCcr;
        }

        ptOutAction->bOverrideCcr  = true;
        ptOutAction->u16StartupCcr = u16AlignCcr;
        s_tSlCtx.u32StateTicks++;

        if (s_tSlCtx.u32StateTicks >= ((uint32_t)SL_ALIGN_TIME_MS * 20UL))
        {
            const SlStepRule_t *ptRule = SL_PrvGetRule(SL_ALIGN_STEP);
            s_tSlCtx.eState           = SL_STATE_OPEN_RAMP;
            s_tSlCtx.u32StateTicks    = 0UL; /* 复用为开环总tick计数，用于逐tick无级平滑升压 */
            s_tSlCtx.u16OpenStepCount = 1U;
            SL_PrvEnterNewStep(ptRule->u8NextStep, true);

            ptOutAction->bNeedCommutate = true;
            ptOutAction->u8TargetStep   = ptRule->u8NextStep;
            ptOutAction->u16StartupCcr  = SL_PrvPercentToCcr(SL_OPEN_START_DUTY_PERCENT);
        }
        break;
    }

    case SL_STATE_OPEN_RAMP:
    {
        /* 第2阶段：开环逐tick无级升压 + 连续升频强拖；末段占空比受用户目标CCR钳位以防超速回落 */
        uint16_t u16OpenStartCcr = SL_PrvPercentToCcr(SL_OPEN_START_DUTY_PERCENT);
        uint16_t u16OpenMinEnd   = SL_PrvPercentToCcr(SL_OPEN_MIN_END_DUTY_PCT);
        uint16_t u16OpenCapCcr   = SL_PrvPercentToCcr(SL_OPEN_END_DUTY_PERCENT);
        uint16_t u16OpenEndCcr   = (u16TargetCcr > u16OpenMinEnd) ? u16TargetCcr : u16OpenMinEnd;
        if (u16OpenEndCcr > u16OpenCapCcr)
        {
            u16OpenEndCcr = u16OpenCapCcr;
        }
        if (u16OpenEndCcr < u16OpenStartCcr)
        {
            u16OpenEndCcr = u16OpenStartCcr;
        }

        uint32_t u32OpenCcrRampTicks = (uint32_t)SL_OPEN_CCR_RAMP_MS * 20UL;
        uint16_t u16OpenCurrCcr;
        if (s_tSlCtx.u32StateTicks < u32OpenCcrRampTicks)
        {
            u16OpenCurrCcr = u16OpenStartCcr +
                             (uint16_t)(((uint32_t)(u16OpenEndCcr - u16OpenStartCcr) * s_tSlCtx.u32StateTicks) / u32OpenCcrRampTicks);
        }
        else
        {
            u16OpenCurrCcr = u16OpenEndCcr;
        }
        s_tSlCtx.u32StateTicks++;

        ptOutAction->bOverrideCcr  = true;
        ptOutAction->u16StartupCcr = u16OpenCurrCcr;

        s_tSlCtx.u32StepTicks++;
        const SlStepRule_t *ptRule = SL_PrvGetRule(s_tSlCtx.u8CurrStep);

        /* 当已完成至少4步强拖且未在本步捕获过零时，观察悬空相过零状态 */
        if ((s_tSlCtx.u16OpenStepCount >= SL_OPEN_LOCK_OBSERVE_STEPS) && (!s_tSlCtx.bStepZcCaptured))
        {
            if (s_tSlCtx.u32StepTicks > s_tSlCtx.u16BlankTicks)
            {
                uint8_t u8Bit = SL_DrvReadZeroRaw() & ptRule->u8FloatMask;
                if (u8Bit != ptRule->u8ExpectBit)
                {
                    s_tSlCtx.bSawPreZc     = true;
                    s_tSlCtx.u8DebounceCnt = 0U;
                }
                else
                {
                    /* 若开环期间转子超前导致消隐前已过零，允许以更高采样确认数捕获，相邻步0/1交替可防常高常低误锁 */
                    uint8_t u8NeedCnt = s_tSlCtx.bSawPreZc ? SL_DEBOUNCE_TICKS_NORMAL : (uint8_t)(SL_DEBOUNCE_TICKS_NORMAL + 1U);
                    s_tSlCtx.u8DebounceCnt++;
                    if (s_tSlCtx.u8DebounceCnt >= u8NeedCnt)
                    {
                        if (s_tSlCtx.u32StepTicks <= ((s_tSlCtx.u32OpenTargetTicks * 95UL) / 100UL))
                        {
                            s_tSlCtx.bStepZcCaptured = true;
                            if (SL_PrvRecordZcInterval(SL_PrvGetTimeUs(), true))
                            {
                                s_tSlCtx.u8LockValidCnt++;
                            }
                            else
                            {
                                s_tSlCtx.u8LockValidCnt = 1U;
                            }

                            /* 连续捕获4个交替有效过零 -> 立即切入闭环，避免滞留开环强拖产生顿挫与超速 */
                            if (s_tSlCtx.u8LockValidCnt >= SL_OPEN_LOCK_REQUIRED_ZCS)
                            {
                                uint16_t u16Remain = SL_PrvCalcDelay30Ticks(u8NeedCnt);
                                if (!s_tSlCtx.bSawPreZc)
                                {
                                    u16Remain >>= 2U; /* 超前过零说明实际已接近换相点，快速衔接至闭环 */
                                }
                                s_tSlCtx.eState      = SL_STATE_CLOSED_LOOP;
                                s_tSlCtx.u8MissZcCnt = 0U;
                                if (u16Remain == 0U)
                                {
                                    SL_PrvEnterNewStep(ptRule->u8NextStep, false);
                                    ptOutAction->bNeedCommutate = true;
                                    ptOutAction->u8TargetStep   = ptRule->u8NextStep;
                                }
                                else
                                {
                                    s_tSlCtx.u16DelayTicks = u16Remain;
                                    s_tSlCtx.eZcSubState   = SL_ZC_WAIT_DELAY;
                                }
                                ptOutAction->bOverrideCcr = false;
                                break;
                            }
                        }
                    }
                }
            }
        }

        /* 到达开环当前步距时间，执行强制换相 */
        if (s_tSlCtx.u32StepTicks >= s_tSlCtx.u32OpenTargetTicks)
        {
            if ((s_tSlCtx.u16OpenStepCount >= SL_OPEN_LOCK_OBSERVE_STEPS) && (!s_tSlCtx.bStepZcCaptured))
            {
                /* 单步未捕捉到有效过零仅柔和减1，避免偶发扰动清零全部锁相进度 */
                if (s_tSlCtx.u8LockValidCnt > 0U)
                {
                    s_tSlCtx.u8LockValidCnt--;
                }
            }

            if (s_tSlCtx.u16OpenStepCount >= SL_OPEN_MAX_STEPS)
            {
                /* 开环强拖超时未能锁相（检查电机接线或驱动板JP3跳线帽是否接在ZERO端） */
                s_tSlCtx.eFault         = SL_FAULT_STARTUP_FAIL;
                ptOutAction->bFaultStop = true;
                break;
            }

            s_tSlCtx.u16OpenStepCount++;
            s_tSlCtx.u32OpenStepUs -= (s_tSlCtx.u32OpenStepUs / 12UL) + 40UL;
            if (s_tSlCtx.u32OpenStepUs < SL_OPEN_MIN_STEP_US)
            {
                s_tSlCtx.u32OpenStepUs = SL_OPEN_MIN_STEP_US;
            }
            s_tSlCtx.u32OpenTargetTicks = (s_tSlCtx.u32OpenStepUs + (SL_PWM_TICK_US >> 1U)) / SL_PWM_TICK_US;

            SL_PrvEnterNewStep(ptRule->u8NextStep, true);
            ptOutAction->bNeedCommutate = true;
            ptOutAction->u8TargetStep   = ptRule->u8NextStep;
        }
        break;
    }

    case SL_STATE_CLOSED_LOOP:
    {
        /* 第3阶段：反电动势过零闭环控制（CCR完全交给外部调速目标值） */
        ptOutAction->bOverrideCcr = false;
        s_tSlCtx.u32StepTicks++;
        const SlStepRule_t *ptRule = SL_PrvGetRule(s_tSlCtx.u8CurrStep);

        if (s_tSlCtx.eZcSubState == SL_ZC_WAIT_BLANKING)
        {
            if (s_tSlCtx.u32StepTicks >= s_tSlCtx.u16BlankTicks)
            {
                s_tSlCtx.eZcSubState   = SL_ZC_WAIT_CROSSING;
                s_tSlCtx.u8DebounceCnt = 0U;
            }
        }
        else if (s_tSlCtx.eZcSubState == SL_ZC_WAIT_CROSSING)
        {
            uint8_t u8Bit = SL_DrvReadZeroRaw() & ptRule->u8FloatMask;
            uint8_t u8ReqDeb = (s_tSlCtx.u32AvgStepUs < SL_HIGH_SPEED_STEP_US)
                               ? SL_DEBOUNCE_TICKS_HIGH
                               : SL_DEBOUNCE_TICKS_NORMAL;

            if (u8Bit != ptRule->u8ExpectBit)
            {
                s_tSlCtx.bSawPreZc     = true;
                s_tSlCtx.u8DebounceCnt = 0U;
            }
            else
            {
                /* 若过零发生在消隐窗内（如负载突增轻微滞后），多要求1次确认以避开退磁尾迹 */
                uint8_t u8NeedCnt = s_tSlCtx.bSawPreZc ? u8ReqDeb : (uint8_t)(u8ReqDeb + 1U);
                s_tSlCtx.u8DebounceCnt++;
                if (s_tSlCtx.u8DebounceCnt >= u8NeedCnt)
                {
                    (void)SL_PrvRecordZcInterval(SL_PrvGetTimeUs(), false);
                    s_tSlCtx.u8MissZcCnt   = 0U;
                    s_tSlCtx.u16DelayTicks = SL_PrvCalcDelay30Ticks(u8NeedCnt);

                    if (s_tSlCtx.u16DelayTicks == 0U)
                    {
                        SL_PrvEnterNewStep(ptRule->u8NextStep, false);
                        ptOutAction->bNeedCommutate = true;
                        ptOutAction->u8TargetStep   = ptRule->u8NextStep;
                    }
                    else
                    {
                        s_tSlCtx.eZcSubState = SL_ZC_WAIT_DELAY;
                    }
                    break;
                }
            }

            /* 单步等待过零超时保护：超过2.5倍平均步距+3ms未见有效过零 */
            uint32_t u32TimeoutTicks = ((s_tSlCtx.u32AvgStepUs * 25UL) / (10UL * SL_PWM_TICK_US)) + 60UL;
            if (u32TimeoutTicks < 100UL)
            {
                u32TimeoutTicks = 100UL; /* 至少5ms */
            }
            if (s_tSlCtx.u32StepTicks >= u32TimeoutTicks)
            {
                if (s_tSlCtx.u8MissZcCnt < SL_MAX_CONSECUTIVE_MISS_ZC)
                {
                    s_tSlCtx.u8MissZcCnt++;
                    /* 略微放宽估算周期并补发一次安全换相尝试自恢复 */
                    s_tSlCtx.u32AvgStepUs += (s_tSlCtx.u32AvgStepUs >> 3U);
                    if (s_tSlCtx.u32AvgStepUs > 100000UL)
                    {
                        s_tSlCtx.u32AvgStepUs = 100000UL;
                    }
                    SL_PrvEnterNewStep(ptRule->u8NextStep, false);
                    ptOutAction->bNeedCommutate = true;
                    ptOutAction->u8TargetStep   = ptRule->u8NextStep;
                }
                else
                {
                    s_tSlCtx.eFault         = SL_FAULT_STALL;
                    ptOutAction->bFaultStop = true;
                }
            }
        }
        else /* SL_ZC_WAIT_DELAY */
        {
            if (s_tSlCtx.u16DelayTicks > 0U)
            {
                s_tSlCtx.u16DelayTicks--;
            }
            if (s_tSlCtx.u16DelayTicks == 0U)
            {
                SL_PrvEnterNewStep(ptRule->u8NextStep, false);
                ptOutAction->bNeedCommutate = true;
                ptOutAction->u8TargetStep   = ptRule->u8NextStep;
            }
        }
        break;
    }

    default:
        s_tSlCtx.eState = SL_STATE_IDLE;
        break;
    }
}

/**
 * @brief  1ms停转看门狗（TIM6中断调用）：超过500ms无有效换相自动清零转速
 */
void SL_DrvWatchdog1ms(void)
{
    if (s_tSlCtx.u16WatchdogMs < SL_STOP_TIMEOUT_MS)
    {
        s_tSlCtx.u16WatchdogMs++;
    }
    else if (s_tSlCtx.i32SpeedRpm != 0)
    {
        s_tSlCtx.i32SpeedRpm = 0;
        s_tSlCtx.bHasLastZc  = false;
    }
}

/**
 * @brief  获取当前平滑滤波后的电机机械转速 (RPM, 两对磁极)
 */
int32_t SL_DrvGetSpeedRpm(void)
{
    return s_tSlCtx.i32SpeedRpm;
}

/**
 * @brief  获取当前无感控制状态机阶段
 */
SlState_e SL_DrvGetState(void)
{
    return s_tSlCtx.eState;
}

/**
 * @brief  获取最近一次记录的无感控制故障码
 */
SlFault_e SL_DrvGetFault(void)
{
    return s_tSlCtx.eFault;
}

/**
 * @brief  单指令读取PH10~PH12组合后的3位反电动势过零比较状态 (bit0=U, bit1=V, bit2=W)
 */
uint8_t SL_DrvReadZeroRaw(void)
{
    return (uint8_t)((SL_ZERO_PORT->IDR >> SL_ZERO_PORT_SHIFT) & 0x07U);
}
