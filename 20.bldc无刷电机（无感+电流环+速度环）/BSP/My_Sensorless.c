/**
 ******************************************************************************
 * @file    My_Sensorless.c
 * @author  猴子爱编程
 * @version V2.3.0 (Float Speed & Decoupled Architecture Edition)
 * @date    2026-12-01
 * @brief   两对磁极BLDC无感方波反电动势过零检测、三段式启动与浮点转速解算源文件
 * @note    编码格式：UTF-8（ARM Compiler 5 严格零警告版本）
 *          模块职责：纯无感算法、状态机决策与速度解算层（不直接操作PWM与功率管），
 *          由TIM5 CH1 20us(50kHz)最高抢占优先级(0)输出比较中断调度，通过读取PH10~12过零
 *          信号和TIM5->CNT微秒时间戳，完成“预定位 -> 开环强拖锁相 -> 闭环30°延时换相”
 *          及浮点数机械转速/电频率计算，并向应用层直接提供速度查询接口。
 ******************************************************************************
 */

#include "My_Sensorless.h" /* 引入无感算法头文件、宏定义与结构体声明 */

/**
 * @brief 单个导通步序对应的悬空相过零检测规则描述结构体
 */
typedef struct
{
    uint8_t u8FloatMask; /*!< 当前导通步序下处于悬空状态的相掩码：U=0x01(PH10), V=0x02(PH11), W=0x04(PH12) */
    uint8_t u8ExpectBit; /*!< 过零发生后的预期比较器电平：非0表示高电平(上升过零0->1)，0表示低电平(下降过零1->0) */
    uint8_t u8NextStep;  /*!< 检测到过零并延迟30°电角度后应当切换的下一逻辑导通步序 (1 ~ 6) */
} SlStepRule_t;

/**
 * @brief 无感控制模块完整运行状态上下文结构体（封装所有状态变量、滑动窗口与浮点速度）
 */
typedef struct
{
    volatile SlState_e      eState;           /*!< 无感主状态机当前阶段 (IDLE / COAST_REVERSE / ALIGN / OPEN_RAMP / CLOSED_LOOP) */
    volatile SlZcSubState_e eZcSubState;      /*!< 闭环单步内过零检测子状态 (WAIT_BLANKING / WAIT_CROSSING / WAIT_DELAY) */
    volatile SlDir_e        eDirection;       /*!< 当前设定的电机旋转方向 (SL_DIR_CW / SL_DIR_CCW) */
    volatile SlFault_e      eFault;           /*!< 最近一次记录的故障保护码 */
    volatile uint8_t        u8CurrStep;       /*!< 当前逻辑导通步序 (1 ~ 6, 0表示全关断) */
    volatile float          fSpeedRpm;        /*!< 经6步滑动平均与一阶IIR低通滤波后的机械转速 [RPM] */
    volatile uint16_t       u16WatchdogMs;    /*!< 停转看门狗累计无换相毫秒数 [ms] */

    /* 50kHz(20us)控制周期计数器 */
    uint32_t u32StateTicks;                   /*!< 当前主状态阶段通用周期计数（用于滑行/预定位/开环升压斜坡计时） */
    uint32_t u32StepTicks;                    /*!< 当前导通步内已走过的20us周期计数 */
    uint32_t u32OpenTargetTicks;              /*!< 开环强拖当前步目标周期数（由 u32OpenStepUs 换算得到） */
    uint32_t u32OpenStepUs;                   /*!< 开环强拖当前步距时间 [us]（随步数递增逐步缩短实现升频） */
    uint16_t u16OpenStepCount;                /*!< 开环强拖已累计执行的强制换相步数 */

    /* 过零消隐、消抖与30°电角度延时状态 */
    uint16_t u16BlankTicks;                   /*!< 本步换相消隐等待周期数（屏蔽续流二极管退磁尖峰） */
    uint16_t u16DelayTicks;                   /*!< 过零确认后剩余需等待的30°电角度周期数 */
    uint8_t  u8DebounceCnt;                   /*!< 过零连续一致采样计数器 */
    uint8_t  u8LockValidCnt;                  /*!< 开环强拖期间连续捕获的有效过零步数（达到4步即切闭环） */
    uint8_t  u8MissZcCnt;                     /*!< 闭环运行期间连续丢失过零强制补步的次数 */
    bool     bSawPreZc;                       /*!< 本步消隐期结束后是否已观测到过零前的初始反向电平 */
    bool     bStepZcCaptured;                 /*!< 当前开环步内是否已成功捕获过一次有效过零（防止单步重复计数） */

    /* TIM5 1us精确测速与O(1)增量滑动窗口缓存 */
    uint32_t u32LastZcUs;                     /*!< 上一次有效过零时刻的TIM5 1us时间戳 [us] */
    volatile uint32_t u32AvgStepUs;           /*!< 最近6步(1个电周期)平均单步耗时 [us]，用于计算转速、频率与30°延时 */
    uint32_t u32StepSumUs;                    /*!< 滑动窗口内历史步距总和 [us]（支持O(1)时间复杂度求均值） */
    uint32_t au32StepBuf[SL_FILTER_DEPTH];    /*!< 最近6步单步耗时环形队列数组 [us] */
    uint8_t  u8BufIdx;                        /*!< 环形队列当前写入下标 (0 ~ 5) */
    uint8_t  u8SampleCnt;                     /*!< 环形队列当前已蓄满的有效样本数 (0 ~ 6) */
    bool     bHasLastZc;                      /*!< 是否已记录至少一次有效基准过零时间戳 */
} SlCtx_t;

/*
 * 物理步序与悬空相对照表（必须与 my_bldc_control.c 中 s_atStepMap[1..6] 严格一致）：
 * Step 1: UH_WL (U上V悬W下 -> V相悬空) | Step 2: VH_UL (V上W悬U下 -> W相悬空)
 * Step 3: VH_WL (V上U悬W下 -> U相悬空) | Step 4: WH_VL (W上U悬V下 -> U相悬空)
 * Step 5: UH_VL (U上W悬V下 -> W相悬空) | Step 6: WH_UL (W上V悬U下 -> V相悬空)
 */

/**
 * @brief 顺时针正转(CW)六步过零规则查找表
 * @note  换相序列：Step 5(UH_VL) -> Step 1(UH_WL) -> Step 3(VH_WL) -> Step 2(VH_UL) -> Step 6(WH_UL) -> Step 4(WH_VL)
 */
static const SlStepRule_t s_atCwRules[7] = {
    {0x00U, 0x00U, 5U}, /* Step 0: 全关断占位项 */
    {0x02U, 0x02U, 3U}, /* Step 1(UH_WL): V悬空反电动势上行(- -> +)，监测到V==1后延30°切Step 3(VH_WL) */
    {0x04U, 0x04U, 6U}, /* Step 2(VH_UL): W悬空反电动势上行(- -> +)，监测到W==1后延30°切Step 6(WH_UL) */
    {0x01U, 0x00U, 2U}, /* Step 3(VH_WL): U悬空反电动势下行(+ -> -)，监测到U==0后延30°切Step 2(VH_UL) */
    {0x01U, 0x01U, 5U}, /* Step 4(WH_VL): U悬空反电动势上行(- -> +)，监测到U==1后延30°切Step 5(UH_VL) */
    {0x04U, 0x00U, 1U}, /* Step 5(UH_VL): W悬空反电动势下行(+ -> -)，监测到W==0后延30°切Step 1(UH_WL) */
    {0x02U, 0x00U, 4U}  /* Step 6(WH_UL): V悬空反电动势下行(+ -> -)，监测到V==0后延30°切Step 4(WH_VL) */
};

/**
 * @brief 逆时针反转(CCW)六步过零规则查找表
 * @note  换相序列：Step 5(UH_VL) -> Step 4(WH_VL) -> Step 6(WH_UL) -> Step 2(VH_UL) -> Step 3(VH_WL) -> Step 1(UH_WL)
 */
static const SlStepRule_t s_atCcwRules[7] = {
    {0x00U, 0x00U, 5U}, /* Step 0: 全关断占位项 */
    {0x02U, 0x00U, 5U}, /* Step 1(UH_WL): V悬空反电动势下行(+ -> -)，监测到V==0后延30°切Step 5(UH_VL) */
    {0x04U, 0x00U, 3U}, /* Step 2(VH_UL): W悬空反电动势下行(+ -> -)，监测到W==0后延30°切Step 3(VH_WL) */
    {0x01U, 0x01U, 1U}, /* Step 3(VH_WL): U悬空反电动势上行(- -> +)，监测到U==1后延30°切Step 1(UH_WL) */
    {0x01U, 0x00U, 6U}, /* Step 4(WH_VL): U悬空反电动势下行(+ -> -)，监测到U==0后延30°切Step 6(WH_UL) */
    {0x04U, 0x04U, 4U}, /* Step 5(UH_VL): W悬空反电动势上行(- -> +)，监测到W==1后延30°切Step 4(WH_VL) */
    {0x02U, 0x02U, 2U}  /* Step 6(WH_UL): V悬空反电动势上行(- -> +)，监测到V==1后延30°切Step 2(VH_UL) */
};

/* 定义并初始化模块全局唯一无感运行上下文实例 */
static SlCtx_t s_tSlCtx = {SL_STATE_IDLE, SL_ZC_WAIT_BLANKING, SL_DIR_CW, SL_FAULT_NONE, 0U, 0.0f, 0U};

/* ======================== 内部静态辅助函数 ================================ */

/**
 * @brief   将占空比百分比换算为TIM1 CCR计数值
 * @details TIM1->ARR 已由 CubeMX 在 tim.c (MX_TIM1_Init) 中初始化为 4199，故满周期刻度直接取 TIM1->ARR + 1。
 * @caller  被 SL_DrvTick50kHz() 在滑行恢复、预定位斜坡和开环升压斜坡阶段调用。
 * @role    为启动阶段各占空比配置宏提供统一的定时器刻度换算。
 * @param   u8Percent: 占空比百分比 [0 ~ 100%]
 * @retval  对应的TIM1 CCR比较值
 */
static inline uint16_t SL_PrvPercentToCcr(uint8_t u8Percent)
{
    return (uint16_t)(((uint32_t)u8Percent * (TIM1->ARR + 1UL)) / 100UL); /* MX_TIM1_Init已配ARR=4199 */
}

/**
 * @brief   获取TIM5的1us单调递增微秒时间戳
 * @details TIM5 已由 CubeMX 在 tim.c (MX_TIM5_Init) 中配置为 PSC=83(1MHz/1us)、ARR=0xFFFFFFFF 自由运行。
 * @caller  被 SL_DrvTick50kHz() 在开环锁相与闭环确认过零瞬间调用。
 * @role    提供1微秒级高分辨率时间基准，用于精确测量相邻两次过零点的时间间隔。
 * @param   无
 * @retval  当前微秒时间戳 [单位: us]
 */
static inline uint32_t SL_PrvGetTimeUs(void)
{
    return TIM5->CNT; /* 直接读取MX_TIM5_Init配置好的32位1us硬件计数器 */
}

/**
 * @brief   通用无符号16位线性斜坡插值函数
 * @details 根据当前已流逝周期数 u32Elapsed 与总斜坡周期数 u32Total 的比例，在 u16Start 与 u16End 之间线性插值。
 * @caller  被 SL_DrvTick50kHz() 在预定位软升压 (SL_STATE_ALIGN) 和开环升压 (SL_STATE_OPEN_RAMP) 分支调用。
 * @role    消除启动阶段占空比阶跃跳变引起的电流冲击与转子机械顿挫。
 * @param   u32Elapsed: 当前阶段已流逝的20us周期数
 * @param   u32Total: 整个斜坡过程的总20us周期数
 * @param   u16Start: 斜坡起始CCR值
 * @param   u16End: 斜坡目标终值CCR
 * @retval  当前时刻对应的线性插值CCR输出
 */
static inline uint16_t SL_PrvLerpU16(uint32_t u32Elapsed, uint32_t u32Total, uint16_t u16Start, uint16_t u16End)
{
    if ((u32Elapsed >= u32Total) || (u16End <= u16Start))                        /* 若已达斜坡终点或无需上升 */
    {
        return u16End;                                                           /* 直接返回目标终值 */
    }
    return u16Start + (uint16_t)(((uint32_t)(u16End - u16Start) * u32Elapsed) / u32Total); /* 线性比例插值计算 */
}

/**
 * @brief   根据当前旋转方向与逻辑导通步序查表获取过零检测规则
 * @details 对步序进行安全范围保护(1~6)后，依据 eDirection 选择顺时针或逆时针规则表指针。
 * @caller  被 SL_DrvTick50kHz() 在预定位结束切开环、开环监测过零以及闭环过零检测时调用。
 * @role    将当前通电相序动态映射为“哪一相悬空”、“期待上升还是下降过零”以及“下一步切向哪里”。
 * @param   u8Step: 当前逻辑导通步序 (1 ~ 6)
 * @retval  指向对应 SlStepRule_t 规则项的常量指针
 */
static inline const SlStepRule_t *SL_PrvGetRule(uint8_t u8Step)
{
    if ((u8Step < 1U) || (u8Step > 6U))                                          /* 步序越界保护，回退至默认预定位步序 */
    {
        u8Step = SL_ALIGN_STEP;
    }
    return (s_tSlCtx.eDirection == SL_DIR_CCW) ? &s_atCcwRules[u8Step] : &s_atCwRules[u8Step]; /* 按方向返回规则指针 */
}

/**
 * @brief   清零测速滑动窗口、浮点转速估计及过零状态标志
 * @details 复位浮点转速、看门狗、消隐/延时计数器、锁相计数以及6步滑动窗口环形数组。
 * @caller  被 SL_DrvStop()、SL_DrvRequestReverse() 和 SL_PrvBeginAlignSequence() 调用。
 * @role    在电机停止、换向或重新启动前彻底清除历史速度残留，避免旧周期数据干扰新启动过程。
 * @param   无
 * @retval  无
 */
static void SL_PrvResetMetrics(void)
{
    s_tSlCtx.fSpeedRpm       = 0.0f;                    /* 清零滤波机械浮点转速显示 */
    s_tSlCtx.u16WatchdogMs   = 0U;                      /* 清零停转看门狗毫秒计数 */
    s_tSlCtx.u32StepTicks    = 0UL;                     /* 清零当前步内周期计数 */
    s_tSlCtx.u16BlankTicks   = SL_MIN_BLANKING_TICKS;   /* 恢复默认最小消隐周期数 */
    s_tSlCtx.u16DelayTicks   = 0U;                      /* 清零30°延时等待计数 */
    s_tSlCtx.u8DebounceCnt   = 0U;                      /* 清零过零连续消抖计数 */
    s_tSlCtx.u8LockValidCnt  = 0U;                      /* 清零开环连续有效过零锁相计数 */
    s_tSlCtx.u8MissZcCnt     = 0U;                      /* 清零闭环连续丢过零补步计数 */
    s_tSlCtx.bSawPreZc       = false;                   /* 复位过零前初始电平观测标志 */
    s_tSlCtx.bStepZcCaptured = false;                   /* 复位开环单步过零捕获标志 */
    s_tSlCtx.u32LastZcUs     = 0UL;                     /* 清零上次过零时间戳 */
    s_tSlCtx.u32AvgStepUs    = SL_OPEN_INIT_STEP_US;    /* 平均步距恢复为开环初始步距(26ms) */
    s_tSlCtx.u32StepSumUs    = 0UL;                     /* 清零滑动窗口步距总和 */
    s_tSlCtx.u8BufIdx        = 0U;                      /* 环形数组写索引归零 */
    s_tSlCtx.u8SampleCnt     = 0U;                      /* 环形数组有效样本数归零 */
    s_tSlCtx.bHasLastZc      = false;                   /* 清除基准时间戳有效标志 */

    for (uint8_t i = 0U; i < SL_FILTER_DEPTH; i++)      /* 遍历清空6步耗时环形缓存数组 */
    {
        s_tSlCtx.au32StepBuf[i] = 0UL;
    }
}

/**
 * @brief   录入一次有效过零时间间隔，O(1)更新6步平均步距与2对极浮点滤波机械转速RPM
 * @details 1. 计算本次过零与上次过零的时间差 u32DeltaUs（自动兼容32位TIM5无符号溢出回卷）；
 *          2. 过滤物理不合理的极短/极长毛刺；开环期校验与强拖步距的匹配度，闭环期对突变做柔和限幅；
 *          3. 采用增量滑动窗口求和（减去最旧样本、加上最新样本）在O(1)复杂度内求出1电周期(6步)平均步距；
 *          4. 利用硬件单精度FPU换算机械转速并通过一阶IIR低通滤波 (0.75*旧值 + 0.25*新值) 输出平滑浮点RPM。
 * @caller  被 SL_DrvTick50kHz() 在开环锁相捕获有效过零以及闭环确认有效过零时调用。
 * @role    为闭环30°电角度延时换相提供精准的电周期基准，同时输出高精度浮点数机械转速。
 * @param   u32NowUs: 当前TIM5微秒时间戳 [us]
 * @param   bOpenLoop: true=开环阶段（启用严格窗口剔除异常跳变）; false=闭环阶段
 * @retval  true=间隔合法并已更新均值; false=异常干扰间隔已丢弃
 */
static bool SL_PrvRecordZcInterval(uint32_t u32NowUs, bool bOpenLoop)
{
    if (!s_tSlCtx.bHasLastZc)                                                    /* 若是启动后的第一个过零点 */
    {
        s_tSlCtx.u32LastZcUs = u32NowUs;                                         /* 仅记录作为时间基准点，无法计算间隔 */
        s_tSlCtx.bHasLastZc  = true;                                             /* 标记基准时间戳已就绪 */
        return true;
    }

    uint32_t u32DeltaUs = u32NowUs - s_tSlCtx.u32LastZcUs;                       /* 计算相邻两次过零的微秒时间差 */
    s_tSlCtx.u32LastZcUs = u32NowUs;                                             /* 刷新基准时间戳供下一次使用 */

    /* 物理合理性范围过滤：单步小于120us(>41,666.67 RPM)或大于120,000us(<41.67 RPM)视为干扰毛刺 */
    if ((u32DeltaUs < 120UL) || (u32DeltaUs > 120000UL))
    {
        return false;                                                            /* 丢弃异常间隔 */
    }

    if (bOpenLoop)                                                               /* 开环锁相阶段的严格一致性校验 */
    {
        /* 要求测得的过零间隔必须落在当前强拖步距的 0.35倍 ~ 2.0倍 之间，防止谐波假锁相 */
        if ((u32DeltaUs < ((s_tSlCtx.u32OpenStepUs * 35UL) / 100UL)) ||
            (u32DeltaUs > (s_tSlCtx.u32OpenStepUs * 2UL)))
        {
            return false;
        }
    }
    else if (s_tSlCtx.u8SampleCnt >= SL_FILTER_DEPTH)                            /* 闭环且滑动窗口已蓄满6步后 */
    {
        /* 对闭环单步异常波动做柔和限幅 (0.4x ~ 2.2x 平均步距)，抑制偶发干扰拉偏30°换相延时 */
        uint32_t u32MinClosed = (s_tSlCtx.u32AvgStepUs * 40UL) / 100UL;
        uint32_t u32MaxClosed = (s_tSlCtx.u32AvgStepUs * 220UL) / 100UL;
        if (u32DeltaUs < u32MinClosed)
        {
            u32DeltaUs = u32MinClosed;                                           /* 过短间隔钳位至下限 */
        }
        else if (u32DeltaUs > u32MaxClosed)
        {
            u32DeltaUs = u32MaxClosed;                                           /* 过长间隔钳位至上限 */
        }
    }

    /* O(1) 增量更新滑动窗口总和：减去即将被覆盖的旧样本，加上本次新样本 */
    s_tSlCtx.u32StepSumUs = s_tSlCtx.u32StepSumUs - s_tSlCtx.au32StepBuf[s_tSlCtx.u8BufIdx] + u32DeltaUs;
    s_tSlCtx.au32StepBuf[s_tSlCtx.u8BufIdx] = u32DeltaUs;                        /* 将新样本存入环形数组当前位置 */
    s_tSlCtx.u8BufIdx = (uint8_t)((s_tSlCtx.u8BufIdx + 1U) % SL_FILTER_DEPTH);   /* 写索引循环递增 (0->1->...->5->0) */
    if (s_tSlCtx.u8SampleCnt < SL_FILTER_DEPTH)                                  /* 若窗口尚未蓄满6个样本 */
    {
        s_tSlCtx.u8SampleCnt++;                                                  /* 有效样本计数加1 */
    }

    uint32_t u32AvgUs = s_tSlCtx.u32StepSumUs / s_tSlCtx.u8SampleCnt;            /* 计算最近1电周期(6步)平均单步耗时 */
    s_tSlCtx.u32AvgStepUs = u32AvgUs;                                            /* 更新平均步距缓存 */
    if (u32AvgUs > 0UL)
    {
        float fRawRpm = SL_RPM_NUMERATOR_F / (float)u32AvgUs;                    /* 硬件FPU浮点计算：RPM = 5,000,000.0f / 单步us */
        s_tSlCtx.fSpeedRpm = (s_tSlCtx.fSpeedRpm <= 0.0f)
                             ? fRawRpm                                           /* 首次测速直接赋值，消除启动显示延迟 */
                             : ((s_tSlCtx.fSpeedRpm * 0.75f) + (fRawRpm * 0.25f)); /* 一阶浮点IIR低通滤波平滑输出 */
    }
    return true;
}

/**
 * @brief   采样悬空相比较器输出并执行数字消抖，判定是否确认有效过零
 * @details 读取PH10~12原始电平并用掩码提取当前悬空相；若仍处于过零前电平则记录 bSawPreZc 并清零消抖计数；
 *          若已翻转至预期过零后电平，则累加消抖计数，达到阈值后返回true。
 *          若消隐期结束时信号已提前翻转（未见前导反向电平），则自动多要求1次确认以防退磁尾迹误触发。
 * @caller  被 SL_DrvTick50kHz() 在开环锁相监测和闭环过零等待阶段调用。
 * @role    过滤PWM斩波耦合毛刺与换相退磁干扰，精准锁定真实的反电动势过零时刻。
 * @param   ptRule: 当前导通步序过零规则指针
 * @param   u8BaseDebounce: 基础连续采样确认次数（中低速7次=140us，高速4次=80us）
 * @retval  true=确认发生有效过零（u8DebounceCnt记录实际消耗采样数）; false=尚未过零
 */
static bool SL_PrvCheckZeroCross(const SlStepRule_t *ptRule, uint8_t u8BaseDebounce)
{
    uint8_t u8Bit = SL_DrvReadZeroRaw() & ptRule->u8FloatMask;                   /* 单指令读取GPIOH并掩码提取唯一悬空相 */
    if (u8Bit != ptRule->u8ExpectBit)                                            /* 若当前电平尚未翻转到过零后的预期极性 */
    {
        s_tSlCtx.bSawPreZc     = true;                                           /* 标记已观测到过零前的正常初始电平 */
        s_tSlCtx.u8DebounceCnt = 0U;                                             /* 重置连续一致消抖计数器 */
        return false;                                                            /* 尚未过零 */
    }

    /* 已观测到预期电平：若见过前导电平按基础次数消抖，否则多加1次确认防常高/常低误判 */
    uint8_t u8NeedCnt = s_tSlCtx.bSawPreZc ? u8BaseDebounce : (uint8_t)(u8BaseDebounce + 1U);
    s_tSlCtx.u8DebounceCnt++;                                                    /* 连续一致采样次数加1 */
    return (s_tSlCtx.u8DebounceCnt >= u8NeedCnt);                                /* 达到确认阈值则返回过零成立 */
}

/**
 * @brief   计算扣除硬件RC滤波与软件消抖滞后后的剩余30°电角度延时周期数
 * @details 理想无感方波换相点在过零后30°电角度（即半个步距 u32AvgStepUs / 2）。
 *          由于驱动板RC滤波硬件滞后约80us，且数字消抖本身已消耗了 (N - 0.5)*20us 时间，
 *          本函数从半步距中扣除上述滞后并四舍五入转换为20us周期数，实现高速不滞后换相。
 * @caller  被 SL_DrvTick50kHz() 在开环切闭环瞬间和闭环确认过零瞬间调用。
 * @role    实现精准的30°电角度换相相位补偿，最大化电机输出转矩并降低高速运行电流。
 * @param   u8UsedDebounce: 本次过零确认实际消耗的消抖采样次数
 * @retval  剩余需等待的20us控制周期数（0表示滞后已抵消30°，需立即换相）
 */
static uint16_t SL_PrvCalcDelay30Ticks(uint8_t u8UsedDebounce)
{
    uint32_t u32HalfStepUs = s_tSlCtx.u32AvgStepUs >> 1U;                        /* 计算30°电角度对应的理想时间(半步距) */
    /* 计算总相位滞后时间 = 硬件RC滤波滞后(80us) + 数字消抖采样消耗时间((N - 0.5) * 20us) */
    uint32_t u32CompUs     = SL_HW_FILTER_LAG_US + ((uint32_t)u8UsedDebounce * SL_CTRL_TICK_US) - (SL_CTRL_TICK_US >> 1U);
    uint32_t u32RemainUs   = (u32HalfStepUs > u32CompUs) ? (u32HalfStepUs - u32CompUs) : 0UL; /* 扣除滞后，防止无符号下溢 */

    return (uint16_t)((u32RemainUs + (SL_CTRL_TICK_US >> 1U)) / SL_CTRL_TICK_US); /* 加半周期四舍五入转换为20us tick数 */
}

/**
 * @brief   切换进入新导通步序时复位步内计时器与换相消隐窗口
 * @details 更新当前步序记录，清零步内计时与消抖状态，并按开环/闭环模式计算本步的换相消隐窗口时长。
 * @caller  被 SL_DrvTick50kHz() 在每次决定输出换相指令 (ptOutAction->u8NextStep != 0) 前调用。
 * @role    重置单步状态机至 SL_ZC_WAIT_BLANKING，为新导通相的续流退磁过程建立屏蔽保护期。
 * @param   u8Step: 即将切换进入的新逻辑导通步序 (1 ~ 6)
 * @param   bOpenLoop: true=开环阶段（固定短消隐240us）; false=闭环阶段（按步距1/7比例动态消隐160~500us）
 * @retval  无
 */
static void SL_PrvEnterNewStep(uint8_t u8Step, bool bOpenLoop)
{
    s_tSlCtx.u8CurrStep      = u8Step;                  /* 记录即将导通的新步序 */
    s_tSlCtx.u32StepTicks    = 0UL;                     /* 步内20us周期计数器归零 */
    s_tSlCtx.u8DebounceCnt   = 0U;                      /* 过零消抖计数器归零 */
    s_tSlCtx.bSawPreZc       = false;                   /* 清除前导反向电平观测标志 */
    s_tSlCtx.bStepZcCaptured = false;                   /* 清除开环单步过零捕获标志 */
    s_tSlCtx.eZcSubState     = SL_ZC_WAIT_BLANKING;     /* 子状态切换为等待换相消隐期 */
    s_tSlCtx.u16WatchdogMs   = 0U;                      /* 每次成功换相均喂狗，清零停转超时计数 */

    if (bOpenLoop)                                      /* 开环强拖阶段消隐窗口计算 */
    {
        uint32_t u32Limit = s_tSlCtx.u32OpenTargetTicks / 6UL; /* 消隐期不超过当前开环步距的1/6 */
        uint32_t u32Blank = (u32Limit < SL_OPEN_MIN_BLANK_TICKS) ? u32Limit : SL_OPEN_MIN_BLANK_TICKS; /* 上限240us */
        s_tSlCtx.u16BlankTicks = (uint16_t)((u32Blank < 5UL) ? 5UL : u32Blank); /* 下限至少100us(5*20us) */
    }
    else                                                /* 闭环自同步阶段动态消隐窗口计算 */
    {
        uint32_t u32Blank = s_tSlCtx.u32AvgStepUs / (7UL * SL_CTRL_TICK_US); /* 取平均步距的约1/7（约8.5°电角度） */
        if (u32Blank < SL_MIN_BLANKING_TICKS)
        {
            u32Blank = SL_MIN_BLANKING_TICKS;           /* 最小不低于160us(8 ticks)，确保续流二极管完全关断 */
        }
        else if (u32Blank > SL_MAX_BLANKING_TICKS)
        {
            u32Blank = SL_MAX_BLANKING_TICKS;           /* 最大不超过500us(25 ticks)，防止低速遮蔽正常过零 */
        }
        s_tSlCtx.u16BlankTicks = (uint16_t)u32Blank;    /* 保存本步闭环消隐周期数 */
    }
}

/**
 * @brief   初始化三段式无感启动序列（从第1阶段转子预定位开始）
 * @details 清零历史测速与状态指标，将状态机置为 SL_STATE_ALIGN，装载开环初始步距(26ms)与预定位步序(Step 5)。
 * @caller  被 SL_DrvStart()（正常启动）和 SL_DrvTick50kHz()（运行中换向滑行结束）调用。
 * @role    统一初始化三段式无感启动的起点参数。
 * @param   无
 * @retval  无
 */
static void SL_PrvBeginAlignSequence(void)
{
    SL_PrvResetMetrics();                                                                    /* 清零历史转速与滑动窗口 */
    s_tSlCtx.eState             = SL_STATE_ALIGN;                                            /* 进入第1阶段：转子预定位 */
    s_tSlCtx.u32StateTicks      = 0UL;                                                       /* 预定位计时器归零 */
    s_tSlCtx.u32OpenStepUs      = SL_OPEN_INIT_STEP_US;                                      /* 装载开环初始步距26,000us */
    s_tSlCtx.u32OpenTargetTicks = (SL_OPEN_INIT_STEP_US + (SL_CTRL_TICK_US >> 1U)) / SL_CTRL_TICK_US; /* 换算为1300 ticks */
    s_tSlCtx.u16OpenStepCount   = 0U;                                                        /* 开环强拖步数清零 */
    s_tSlCtx.u8CurrStep         = SL_ALIGN_STEP;                                             /* 设定当前导通步序为Step 5 */
    s_tSlCtx.eZcSubState        = SL_ZC_WAIT_BLANKING;                                       /* 子状态初始化为等待消隐 */
}

/* ======================== 对外无感检测与速度接口实现 ======================== */

/**
 * @brief   初始化无感模块上下文并启动TIM5 1MHz(1us)自由运行微秒计数器
 * @details TIM5 的时钟分频(PSC=83)与32位周期(ARR=0xFFFFFFFF)已在 tim.c (MX_TIM5_Init) 中配置完成，
 *          此处仅需清零计数值并启动计数器本体即可。
 * @caller  在 my_bldc_control.c 的 BLDC_CtrlInit() 中调用。
 * @role    建立1微秒高精度时间戳硬件基准，初始化无感算法内存状态。
 * @param   无
 * @retval  无
 */
void SL_DrvInit(void)
{
    SlDir_e eSavedDir = (s_tSlCtx.eDirection == SL_DIR_CCW) ? SL_DIR_CCW : SL_DIR_CW; /* 保留当前方向设定 */
    s_tSlCtx = (SlCtx_t){SL_STATE_IDLE, SL_ZC_WAIT_BLANKING, eSavedDir, SL_FAULT_NONE, 0U, 0.0f, 0U}; /* 全结构体清零 */

    TIM5->CNT = 0UL;                  /* 硬件微秒计数器清零（参数已在MX_TIM5_Init中配好） */
    (void)HAL_TIM_Base_Start(&htim5); /* 启动TIM5 32位自由运行计数 */
}

/**
 * @brief   启动三段式无感启动流程（预定位 -> 开环升频强拖 -> 过零闭环）
 * @details 保存有效旋转方向，清除历史故障码，并调用 SL_PrvBeginAlignSequence() 进入预定位阶段。
 * @caller  在 my_bldc_control.c 的 BLDC_CtrlStart() 临界区内调用。
 * @role    激活无感算法状态机，开始执行三段式启动。
 * @param   eDir: 设定的旋转方向 (SL_DIR_CW / SL_DIR_CCW)
 * @retval  无
 */
void SL_DrvStart(SlDir_e eDir)
{
    s_tSlCtx.eDirection = (eDir == SL_DIR_CCW) ? SL_DIR_CCW : SL_DIR_CW; /* 保存有效旋转方向 */
    s_tSlCtx.eFault     = SL_FAULT_NONE;                                 /* 清除上一次运行可能残留的故障码 */
    SL_PrvBeginAlignSequence();                                          /* 初始化并进入第1阶段转子预定位 */
}

/**
 * @brief   停止无感状态机并清零浮点转速与内部计时状态
 * @details 将主状态机置为 SL_STATE_IDLE，步序清零，并调用 SL_PrvResetMetrics() 复位所有度量指标。
 * @caller  在 my_bldc_control.c 的 BLDC_CtrlStop() 中调用。
 * @role    停机时复位算法状态，确保转速立即归零且下次启动从干净状态开始。
 * @param   无
 * @retval  无
 */
void SL_DrvStop(void)
{
    s_tSlCtx.eState     = SL_STATE_IDLE; /* 主状态机切回空闲停机态 */
    s_tSlCtx.u8CurrStep = 0U;            /* 当前导通步序归零 */
    SL_PrvResetMetrics();                /* 清零浮点转速与滑动窗口缓存 */
}

/**
 * @brief   运行中请求安全切换旋转方向
 * @details 更新目标方向并清除故障码；若当前处于非空闲运行态，则复位测速指标并切入 SL_STATE_COAST_REVERSE，
 *          在接下来的400ms内指示底层关断全部桥臂让转子自由滑行停稳，随后自动按新方向重新启动。
 * @caller  在 my_bldc_control.c 的 BLDC_CtrlSetDirection() 临界区内调用。
 * @role    实现运行中一键安全换向的状态机平滑过渡，避免反向制动过流。
 * @param   eNewDir: 新的目标旋转方向
 * @retval  无
 */
void SL_DrvRequestReverse(SlDir_e eNewDir)
{
    SlDir_e eValidDir = (eNewDir == SL_DIR_CCW) ? SL_DIR_CCW : SL_DIR_CW; /* 校验新方向合法性 */
    if (eValidDir == s_tSlCtx.eDirection)                                 /* 方向未发生变化则直接返回 */
    {
        return;
    }

    s_tSlCtx.eDirection = eValidDir;                                      /* 更新目标旋转方向 */
    s_tSlCtx.eFault     = SL_FAULT_NONE;                                  /* 清除故障码 */

    if (s_tSlCtx.eState != SL_STATE_IDLE)                                 /* 仅在运行状态下才需要插入滑行停稳阶段 */
    {
        SL_PrvResetMetrics();                                             /* 清零旧方向下的转速与测速缓存 */
        s_tSlCtx.u8CurrStep    = 0U;                                      /* 导通步序清零 */
        s_tSlCtx.u32StateTicks = 0UL;                                     /* 滑行阶段计时器归零 */
        s_tSlCtx.eState        = SL_STATE_COAST_REVERSE;                  /* 状态机切入滑行减速等待阶段 */
    }
}

/**
 * @brief   50kHz(20us)无感核心状态机调度函数（整个无感算法的中枢引擎）
 * @details 每20us由TIM5 CH1最高优先级输出比较中断调用一次，按状态分支推进：
 *          - SL_STATE_COAST_REVERSE：输出全关断指令等待400ms，到期后自动进入预定位；
 *          - SL_STATE_ALIGN：前80ms将占空比由2%软升至7%，满120ms后切换至开环强拖首步；
 *          - SL_STATE_OPEN_RAMP：在240ms内平滑升压至目标占空比（受u16TargetCcr钳位防超调），
 *            同时按指数规律缩短步距升频强拖；第4步起监测悬空相过零，连续捕获4个有效过零点后
 *            立即无缝切入闭环；若超过180步仍未锁相则触发 SL_FAULT_STARTUP_FAIL 保护；
 *          - SL_STATE_CLOSED_LOOP：依次执行“换相消隐 -> 过零采样消抖 -> 30°电角度延时 -> 触发换相”，
 *            若单步超时未见过零则尝试最多8次估算补步自恢复，超出则触发 SL_FAULT_STALL 堵转停机。
 * @caller  在 my_bldc_control.c 的 BLDC_CtrlOnTim5OcIsr() 中每20us调用一次。
 * @role    完成无感控制全部核心算法决策，并将执行指令打包输出到 ptOutAction。
 * @param   u16TargetCcr: 外部设定的闭环目标CCR值（用于限制开环末段占空比不超过低速目标）
 * @param   ptOutAction: 指向输出动作指令结构体的指针
 * @retval  无
 */
void SL_DrvTick50kHz(uint16_t u16TargetCcr, SlAction_t *ptOutAction)
{
    if (ptOutAction == NULL)                                        /* 防空指针保护 */
    {
        return;
    }

    *ptOutAction = (SlAction_t){0U, false, false, -1};              /* 初始化默认动作：不换相、不断电、无故障、不覆写CCR */

    switch (s_tSlCtx.eState)                                        /* 根据无感主状态机当前阶段分发执行 */
    {
    case SL_STATE_IDLE:                                             /* 状态0：停机空闲态，无任何动作 */
        break;

    case SL_STATE_COAST_REVERSE:                                    /* 状态1：运行中换向前的自由滑行减速阶段 */
    {
        ptOutAction->bForceAllOff   = true;                         /* 指示底层持续保持全桥关断 */
        ptOutAction->i32OverrideCcr = 0;                            /* 覆写CCR为0 */

        if (++s_tSlCtx.u32StateTicks >= ((uint32_t)SL_REVERSE_COAST_MS * SL_TICKS_PER_MS)) /* 累计滑行满400ms(20,000 ticks) */
        {
            SL_PrvBeginAlignSequence();                             /* 重新初始化三段式启动（进入预定位） */
            ptOutAction->bForceAllOff   = false;                    /* 解除全关断标志 */
            ptOutAction->u8NextStep     = SL_ALIGN_STEP;            /* 指示底层立即导通预定位步序 Step 5 */
            ptOutAction->i32OverrideCcr = (int32_t)SL_PrvPercentToCcr(SL_ALIGN_START_DUTY_PCT); /* 设置2%软起CCR */
        }
        break;
    }

    case SL_STATE_ALIGN:                                            /* 状态2：第1阶段转子预定位锁相 */
    {
        uint16_t u16StartCcr = SL_PrvPercentToCcr(SL_ALIGN_START_DUTY_PCT); /* 计算起始2%占空比CCR */
        uint16_t u16EndCcr   = SL_PrvPercentToCcr(SL_ALIGN_DUTY_PERCENT);   /* 计算终值7%占空比CCR */
        /* 前80ms内由2%线性升压至7%，后40ms恒定7%，轻柔将转子磁极拉入Step 5固定位置 */
        ptOutAction->i32OverrideCcr = (int32_t)SL_PrvLerpU16(s_tSlCtx.u32StateTicks,
                                                             (uint32_t)SL_ALIGN_RAMP_MS * SL_TICKS_PER_MS,
                                                             u16StartCcr, u16EndCcr);

        if (++s_tSlCtx.u32StateTicks >= ((uint32_t)SL_ALIGN_TIME_MS * SL_TICKS_PER_MS)) /* 预定位总时长满120ms(6,000 ticks) */
        {
            const SlStepRule_t *ptRule = SL_PrvGetRule(SL_ALIGN_STEP); /* 查表获取Step 5在当前方向下的下一步序 */
            s_tSlCtx.eState           = SL_STATE_OPEN_RAMP;         /* 主状态机切换至第2阶段：开环升频升压强拖 */
            s_tSlCtx.u32StateTicks    = 0UL;                        /* 复用u32StateTicks为开环升压斜坡总计时器 */
            s_tSlCtx.u16OpenStepCount = 1U;                         /* 记录开环强拖第1步开始 */
            SL_PrvEnterNewStep(ptRule->u8NextStep, true);           /* 复位单步计时并按开环模式设置消隐期 */

            ptOutAction->u8NextStep     = ptRule->u8NextStep;       /* 指示底层换相至开环第1步 */
            ptOutAction->i32OverrideCcr = (int32_t)SL_PrvPercentToCcr(SL_OPEN_START_DUTY_PERCENT); /* 起始7%无缝衔接 */
        }
        break;
    }

    case SL_STATE_OPEN_RAMP:                                        /* 状态3：第2阶段开环升频升压强拖与过零锁相 */
    {
        uint16_t u16OpenStartCcr = SL_PrvPercentToCcr(SL_OPEN_START_DUTY_PERCENT); /* 开环起始CCR (7%) */
        uint16_t u16OpenMinEnd   = SL_PrvPercentToCcr(SL_OPEN_MIN_END_DUTY_PCT);   /* 开环末段保底CCR (10%) */
        uint16_t u16OpenCapCcr   = SL_PrvPercentToCcr(SL_OPEN_END_DUTY_PERCENT);   /* 开环末段上限CCR (15%) */
        /* 开环末段目标CCR受用户设定目标CCR钳位（防止低速目标时开环冲过头），但不低于10%保底值 */
        uint16_t u16OpenEndCcr   = (u16TargetCcr > u16OpenMinEnd) ? u16TargetCcr : u16OpenMinEnd;
        if (u16OpenEndCcr > u16OpenCapCcr)
        {
            u16OpenEndCcr = u16OpenCapCcr;                          /* 最高不超过15%，防止开环强拖电流过大 */
        }

        /* 在240ms内逐tick无级平滑提升占空比 */
        ptOutAction->i32OverrideCcr = (int32_t)SL_PrvLerpU16(s_tSlCtx.u32StateTicks,
                                                             (uint32_t)SL_OPEN_CCR_RAMP_MS * SL_TICKS_PER_MS,
                                                             u16OpenStartCcr, u16OpenEndCcr);
        s_tSlCtx.u32StateTicks++;                                   /* 开环总周期计数加1 */
        s_tSlCtx.u32StepTicks++;                                    /* 当前步内周期计数加1 */

        const SlStepRule_t *ptRule = SL_PrvGetRule(s_tSlCtx.u8CurrStep); /* 获取当前导通步序的过零检测规则 */

        /* 当至少完成4步强拖、本步尚未捕获过零且已过消隐期时，监测悬空相过零以尝试切入闭环 */
        if ((s_tSlCtx.u16OpenStepCount >= SL_OPEN_LOCK_OBSERVE_STEPS) &&
            (!s_tSlCtx.bStepZcCaptured) &&
            (s_tSlCtx.u32StepTicks > s_tSlCtx.u16BlankTicks))
        {
            /* 执行数字消抖判定，且要求过零发生在步距前95%内（排除强制换相沿的干扰） */
            if (SL_PrvCheckZeroCross(ptRule, SL_DEBOUNCE_TICKS_NORMAL) &&
                (s_tSlCtx.u32StepTicks <= ((s_tSlCtx.u32OpenTargetTicks * 95UL) / 100UL)))
            {
                s_tSlCtx.bStepZcCaptured = true;                    /* 标记本开环步已捕获过零，避免重复计数 */
                /* 记录过零时间戳并校验间隔合法性：合法则锁相计数+1，异常则重置为1 */
                s_tSlCtx.u8LockValidCnt  = SL_PrvRecordZcInterval(SL_PrvGetTimeUs(), true)
                                           ? (uint8_t)(s_tSlCtx.u8LockValidCnt + 1U)
                                           : 1U;

                /* 连续捕获4个有效过零点 -> 转子已与定子磁场同步，立即无扰切入闭环自同步控制 */
                if (s_tSlCtx.u8LockValidCnt >= SL_OPEN_LOCK_REQUIRED_ZCS)
                {
                    uint16_t u16Remain = SL_PrvCalcDelay30Ticks(s_tSlCtx.u8DebounceCnt); /* 计算剩余30°换相延时 */
                    if (!s_tSlCtx.bSawPreZc)                        /* 若属于消隐前已超前过零 */
                    {
                        u16Remain >>= 2U;                           /* 说明转子已接近换相点，缩短延时至1/4快速衔接 */
                    }

                    s_tSlCtx.eState             = SL_STATE_CLOSED_LOOP; /* 主状态机正式切换至第3阶段：闭环运行 */
                    s_tSlCtx.u8MissZcCnt        = 0U;               /* 清零闭环丢过零计数 */
                    ptOutAction->i32OverrideCcr = -1;               /* 释放CCR控制权，交由外部闭环接管 */

                    if (u16Remain == 0U)                            /* 若扣除滞后后剩余延时为0，立即执行换相 */
                    {
                        SL_PrvEnterNewStep(ptRule->u8NextStep, false); /* 按闭环模式进入下一步序 */
                        ptOutAction->u8NextStep = ptRule->u8NextStep;  /* 下发换相指令 */
                    }
                    else                                            /* 若仍需等待剩余30°电角度 */
                    {
                        s_tSlCtx.u16DelayTicks = u16Remain;         /* 装载30°倒计时周期数 */
                        s_tSlCtx.eZcSubState   = SL_ZC_WAIT_DELAY;  /* 直接切入闭环30°延时等待子状态 */
                    }
                    break;                                          /* 切闭环完成，跳出当前case */
                }
            }
        }

        /* 若在强拖定时到达前仍未锁相切闭环，则按开环加速曲线执行强制换相 */
        if (s_tSlCtx.u32StepTicks >= s_tSlCtx.u32OpenTargetTicks)
        {
            if ((s_tSlCtx.u16OpenStepCount >= SL_OPEN_LOCK_OBSERVE_STEPS) &&
                (!s_tSlCtx.bStepZcCaptured) && (s_tSlCtx.u8LockValidCnt > 0U))
            {
                s_tSlCtx.u8LockValidCnt--;                          /* 本步未捕到过零仅柔和减1，保留历史锁相进度 */
            }

            if (s_tSlCtx.u16OpenStepCount >= SL_OPEN_MAX_STEPS)     /* 若已强拖满180步仍未能锁相 */
            {
                s_tSlCtx.eFault         = SL_FAULT_STARTUP_FAIL;    /* 记录故障码1：开环启动锁相失败 */
                ptOutAction->bFaultStop = true;                     /* 指示底层立即紧急停机 */
                break;
            }

            s_tSlCtx.u16OpenStepCount++;                            /* 开环已执行步数加1 */
            /* 开环升频加速公式：每步缩短约 1/12 + 40us，实现平稳的加速曲线 */
            s_tSlCtx.u32OpenStepUs -= (s_tSlCtx.u32OpenStepUs / 12UL) + 40UL;
            if (s_tSlCtx.u32OpenStepUs < SL_OPEN_MIN_STEP_US)
            {
                s_tSlCtx.u32OpenStepUs = SL_OPEN_MIN_STEP_US;       /* 钳位至最小步距9ms(约555 RPM) */
            }
            /* 将新步距微秒数四舍五入换算为20us周期数 */
            s_tSlCtx.u32OpenTargetTicks = (s_tSlCtx.u32OpenStepUs + (SL_CTRL_TICK_US >> 1U)) / SL_CTRL_TICK_US;

            SL_PrvEnterNewStep(ptRule->u8NextStep, true);           /* 按开环模式复位单步状态 */
            ptOutAction->u8NextStep = ptRule->u8NextStep;           /* 下发开环强制换相指令 */
        }
        break;
    }

    case SL_STATE_CLOSED_LOOP:                                      /* 状态4：第3阶段反电动势过零闭环自同步运行 */
    {
        s_tSlCtx.u32StepTicks++;                                    /* 闭环当前步内周期计数加1 */
        const SlStepRule_t *ptRule = SL_PrvGetRule(s_tSlCtx.u8CurrStep); /* 获取当前步序的悬空相过零规则 */

        if (s_tSlCtx.eZcSubState == SL_ZC_WAIT_BLANKING)            /* 子状态0：换相消隐期（屏蔽续流退磁尖峰） */
        {
            if (s_tSlCtx.u32StepTicks >= s_tSlCtx.u16BlankTicks)    /* 消隐等待时间到达 */
            {
                s_tSlCtx.eZcSubState   = SL_ZC_WAIT_CROSSING;       /* 切换至子状态1：开始监测悬空相过零 */
                s_tSlCtx.u8DebounceCnt = 0U;                        /* 清零消抖计数器 */
            }
        }
        else if (s_tSlCtx.eZcSubState == SL_ZC_WAIT_CROSSING)       /* 子状态1：悬空相反电动势过零检测期 */
        {
            /* 根据当前平均步距自适应选择消抖次数：高速(<1200us)用4次(80us)，中低速用7次(140us) */
            uint8_t u8ReqDeb = (s_tSlCtx.u32AvgStepUs < SL_HIGH_SPEED_STEP_US)
                               ? SL_DEBOUNCE_TICKS_HIGH
                               : SL_DEBOUNCE_TICKS_NORMAL;

            if (SL_PrvCheckZeroCross(ptRule, u8ReqDeb))             /* 采样悬空相并执行数字消抖，若确认有效过零 */
            {
                (void)SL_PrvRecordZcInterval(SL_PrvGetTimeUs(), false); /* 记录过零时间间隔，刷新平均步距与浮点RPM */
                s_tSlCtx.u8MissZcCnt   = 0U;                        /* 有效过零清零连续丢步计数器 */
                s_tSlCtx.u16DelayTicks = SL_PrvCalcDelay30Ticks(s_tSlCtx.u8DebounceCnt); /* 计算剩余30°换相延时 */

                if (s_tSlCtx.u16DelayTicks == 0U)                   /* 若高速下滞后已抵消30°，无需再等，立即换相 */
                {
                    SL_PrvEnterNewStep(ptRule->u8NextStep, false);  /* 进入下一步序并重置消隐期 */
                    ptOutAction->u8NextStep = ptRule->u8NextStep;   /* 下发换相指令 */
                }
                else                                                /* 若仍需等待剩余30°电角度 */
                {
                    s_tSlCtx.eZcSubState = SL_ZC_WAIT_DELAY;        /* 切换至子状态2：30°延时倒计时 */
                }
                break;
            }

            /* 闭环单步过零超时保护阈值 = 2.5倍平均步距 + 3ms(3000us) */
            uint32_t u32TimeoutTicks = ((s_tSlCtx.u32AvgStepUs * 25UL) / (10UL * SL_CTRL_TICK_US)) +
                                       (3000UL / SL_CTRL_TICK_US);
            if (u32TimeoutTicks < (5000UL / SL_CTRL_TICK_US))
            {
                u32TimeoutTicks = (5000UL / SL_CTRL_TICK_US);       /* 最低超时保护阈值不小于5ms(250 ticks) */
            }

            if (s_tSlCtx.u32StepTicks >= u32TimeoutTicks)           /* 若单步等待超时仍未检测到过零 */
            {
                if (s_tSlCtx.u8MissZcCnt < SL_MAX_CONSECUTIVE_MISS_ZC) /* 若连续丢过零未满8次，尝试软自恢复补步 */
                {
                    s_tSlCtx.u8MissZcCnt++;                         /* 连续丢过零次数加1 */
                    s_tSlCtx.u32AvgStepUs += (s_tSlCtx.u32AvgStepUs >> 3U); /* 减速估算：平均步距放宽12.5% */
                    if (s_tSlCtx.u32AvgStepUs > 100000UL)
                    {
                        s_tSlCtx.u32AvgStepUs = 100000UL;           /* 步距上限钳位至100ms */
                    }
                    SL_PrvEnterNewStep(ptRule->u8NextStep, false);  /* 强制补发一次换相尝试重新捕捉下步过零 */
                    ptOutAction->u8NextStep = ptRule->u8NextStep;
                }
                else                                                /* 连续8步丢失过零，判定电机已物理堵转或失步 */
                {
                    s_tSlCtx.eFault         = SL_FAULT_STALL;       /* 记录故障码2：闭环堵转保护 */
                    ptOutAction->bFaultStop = true;                 /* 指示底层立即紧急停机 */
                }
            }
        }
        else                                                        /* 子状态2 (SL_ZC_WAIT_DELAY)：30°电角度延时倒计时 */
        {
            if ((s_tSlCtx.u16DelayTicks == 0U) || (--s_tSlCtx.u16DelayTicks == 0U)) /* 倒计时归零，精确到达30°换相点 */
            {
                SL_PrvEnterNewStep(ptRule->u8NextStep, false);      /* 切换至下一逻辑步序并重置消隐期 */
                ptOutAction->u8NextStep = ptRule->u8NextStep;       /* 下发换相指令给底层硬件驱动 */
            }
        }
        break;
    }

    default:                                                        /* 异常状态容错保护，强制回退至空闲停机态 */
        s_tSlCtx.eState = SL_STATE_IDLE;
        break;
    }
}

/**
 * @brief   1ms停转超时看门狗函数
 * @details 每1ms递增 u16WatchdogMs（每次换相在 SL_PrvEnterNewStep 中清零）；
 *          当累计超过500ms无任何有效换相时，自动将浮点转速归零并清除历史基准时间戳。
 * @caller  在 my_bldc_control.c 的 BLDC_CtrlOnTim6UpdateIsr() 中每1ms调用一次。
 * @role    防止电机在停转或断线瞬间，因无新过零中断触发导致屏幕/VOFA+转速一直卡在停机前最后数值。
 * @param   无
 * @retval  无
 */
void SL_DrvWatchdog1ms(void)
{
    if (s_tSlCtx.u16WatchdogMs < SL_STOP_TIMEOUT_MS) /* 若未达到500ms超时阈值 */
    {
        s_tSlCtx.u16WatchdogMs++;                    /* 看门狗毫秒计数器加1 */
    }
    else if (s_tSlCtx.fSpeedRpm > 0.0f)              /* 已超过500ms无换相且当前显示转速非零 */
    {
        s_tSlCtx.fSpeedRpm  = 0.0f;                  /* 强制清零浮点数机械转速 */
        s_tSlCtx.bHasLastZc = false;                 /* 清除旧过零基准时间戳，避免重启首步计算超大间隔 */
    }
}

/**
 * @brief   获取当前平滑滤波后的电机机械转速
 * @caller  直接在 main.c 主循环遥测打印及 get_adc.c 转速自适应消隐中调用。
 * @role    直接向应用层提供高精度浮点数机械转速 [RPM]。
 * @param   无
 * @retval  平滑滤波后的电机机械转速 [单位: RPM, float]
 */
float SL_DrvGetSpeedRpm(void)
{
    return s_tSlCtx.fSpeedRpm;
}

/**
 * @brief   获取当前定子六步换相电频率
 * @details 根据最近6步平均单步耗时 u32AvgStepUs 计算电频率：f_e = 1,000,000 / (6 * T_step_us)。
 * @caller  供 main.c 遥测打印或上位机分析电机电频率特性时调用。
 * @role    提供浮点数定子电频率查询接口 [Hz]。
 * @param   无
 * @retval  当前电频率 [单位: Hz, float]（停转时严格返回 0.0f）
 */
float SL_DrvGetElecFreqHz(void)
{
    if ((s_tSlCtx.fSpeedRpm <= 0.0f) || (s_tSlCtx.u32AvgStepUs == 0UL)) /* 停转时直接返回0.0f */
    {
        return 0.0f;
    }
    return 1000000.0f / ((float)s_tSlCtx.u32AvgStepUs * 6.0f);         /* 1电周期=6步，换算电频率Hz */
}

/**
 * @brief   获取最近6步平均单步换相周期
 * @caller  供 main.c 遥测、get_adc.c 动态消隐限制或调试观察单步换相时间变化时调用。
 * @role    提供浮点数单步换相时间查询接口 [ms]。
 * @param   无
 * @retval  平均单步换相耗时 [单位: ms, float]（停转时严格返回 0.0f）
 */
float SL_DrvGetAvgStepMs(void)
{
    if (s_tSlCtx.fSpeedRpm <= 0.0f)                    /* 停转时直接返回0.0f */
    {
        return 0.0f;
    }
    return (float)s_tSlCtx.u32AvgStepUs / 1000.0f;     /* 微秒转换为毫秒 */
}

/**
 * @brief   获取当前无感控制主状态机所处阶段
 * @caller  被 main.c 主循环、BLDC_CtrlOnTim6UpdateIsr() 及 BLDC_CtrlOnTim7UpdateIsr() 调用。
 * @role    返回无感状态机当前所处阶段（空闲/滑行/预定位/开环强拖/闭环运行）。
 * @param   无
 * @retval  无感状态机阶段枚举值 (SlState_e)
 */
SlState_e SL_DrvGetState(void)
{
    return s_tSlCtx.eState;
}

/**
 * @brief   获取最近一次记录的无感控制故障码
 * @caller  直接在 main.c 主循环遥测打印及LED故障闪烁报警指示时调用。
 * @role    提供只读的故障码查询接口。
 * @param   无
 * @retval  故障码枚举值 (SlFault_e)
 */
SlFault_e SL_DrvGetFault(void)
{
    return s_tSlCtx.eFault;
}

/**
 * @brief   单指令读取PH10~PH12组合后的3位反电动势过零比较状态
 * @details 直接读取 GPIOH 输入数据寄存器 IDR，右移10位并与 0x07 按位与，一次性获取三相过零电平。
 * @caller  1. 被 SL_PrvCheckZeroCross() 在50kHz中断中高频调用以检测悬空相电平翻转；
 *          2. 在 main.c 主循环遥测打印时直接调用。
 * @role    以最高执行效率（单条LDR+UBFX汇编指令）获取驱动板比较器输出的实时过零数字信号。
 * @param   无
 * @retval  3位过零状态掩码 (bit0=ZERO_U[PH10], bit1=ZERO_V[PH11], bit2=ZERO_W[PH12])
 */
uint8_t SL_DrvReadZeroRaw(void)
{
    return (uint8_t)((SL_ZERO_PORT->IDR >> SL_ZERO_PORT_SHIFT) & 0x07U); /* 提取PH10~PH12三位实时电平 */
}


