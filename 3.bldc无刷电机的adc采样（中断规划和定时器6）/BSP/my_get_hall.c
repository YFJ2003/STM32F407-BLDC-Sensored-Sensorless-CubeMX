/**
 ******************************************************************************
 * @file    my_get_hall.c
 * @author  猴子爱编程
 * @version V5.5.0 (Zero-Lag Kinematic Decay & Hand-Spin Edition)
 * @date    2026-11-15
 * @brief   两对磁极BLDC电机霍尔消抖检测与TIM5无延迟实时测速驱动源文件
 * @note    编码格式：UTF-8（引入基于TIM5流逝时间的物理上限实时衰减与急减速清窗，消除停转显示滞后）
 ******************************************************************************
 */

#include "my_get_hall.h" /* 引入霍尔驱动模块头文件（包含引脚宏、测速常量及上下文结构体定义） */

static HallDrvCtx_t s_tHallCtx = {0}; /* 定义模块私有霍尔运行状态上下文实例，静态存储区上电自动全清零 */

/**
 * @brief  单指令读取PH10~PH12组合后的3位霍尔状态 (0 ~ 7)
 * @param  无
 * @retval uint8_t 原始3位霍尔编码 (1~6为合法扇区，0和7为传感器断线或短路异常编码)
 */
static inline uint8_t HALL_PrvReadRaw(void)
{
    return (uint8_t)((HALL_PORT->IDR >> 10U) & 0x07U); /* 读取GPIOH->IDR，将bit12~bit10移至bit2~bit0并保留低3位 */
}

/**
 * @brief  获取TIM5的1us基准单调微秒时间戳
 * @param  无
 * @retval uint32_t 单调递增的微秒级时间戳 (单位：us)
 */
static inline uint32_t HALL_PrvGetTimeUs(void)
{
    return (htim5.Instance == TIM5) ? TIM5->CNT : (HAL_GetTick() * 1000UL); /* 直接返回1us计数值，未初始化时兜底SysTick */
}

/**
 * @brief  复位测速历史步数与滑动平均窗口（内部辅助函数，需在临界区内调用）
 * @param  无
 * @retval 无
 */
static inline void HALL_PrvResetFilterState(void)
{
    s_tHallCtx.i32SpeedRpm   = 0;
    s_tHallCtx.u32TotalSteps = 0UL;
    s_tHallCtx.u8FilterIdx   = 0U;
    s_tHallCtx.bFilterFull   = false;
}

/**
 * @brief  根据距离上次有效跳变的已流逝时间，计算当前物理允许的最大瞬时转速
 * @note   若已超过 HALL_STOP_TIMEOUT_US (200ms) 无新跳变，直接返回 0；
 *         否则按 5,000,000 / u32ElapsedUs 实时上限钳位，使减速到停转的过程无任何高原滞后。
 * @param  i32CachedRpm: 当前缓存的滤波转速
 * @param  u32TotalSteps: 累计连续跳变步数
 * @param  u32LastEdgeUs: 上次跳变微秒时间戳
 * @retval int32_t 经过物理上限约束后的真实实时转速 (RPM)
 */
static int32_t HALL_PrvCalcBoundedSpeed(int32_t i32CachedRpm, uint32_t u32TotalSteps, uint32_t u32LastEdgeUs)
{
    if ((i32CachedRpm <= 0) || (u32TotalSteps == 0UL))
    {
        return 0;
    }

    uint32_t u32ElapsedUs = HALL_PrvGetTimeUs() - u32LastEdgeUs;
    if (u32ElapsedUs >= HALL_STOP_TIMEOUT_US)
    {
        return 0;
    }

    if (u32ElapsedUs > 0UL)
    {
        int32_t i32PhysicalMaxRpm = (int32_t)(HALL_RPM_NUMERATOR / u32ElapsedUs);
        if (i32CachedRpm > i32PhysicalMaxRpm)
        {
            return i32PhysicalMaxRpm;
        }
    }

    return i32CachedRpm;
}

/**
 * @brief  根据6步周期缓存计算并平滑电机实时转速（含急减速自动清窗防拖尾）
 * @param  u32LatestDeltaUs: 本次最新捕获的单步耗时 (us)
 * @retval 无
 */
static void HALL_PrvUpdateSpeed(uint32_t u32LatestDeltaUs)
{
    uint8_t u8Cnt = s_tHallCtx.bFilterFull ? HALL_FILTER_DEPTH : s_tHallCtx.u8FilterIdx; /* 确定当前有效的周期样本数(1~6) */
    if (u8Cnt == 0U)
    {
        return;
    }

    uint64_t u64SumUs = 0ULL;
    for (uint8_t i = 0U; i < u8Cnt; i++)
    {
        u64SumUs += s_tHallCtx.au32PeriodBuf[i];
    }

    uint32_t u32AvgUs = (uint32_t)(u64SumUs / u8Cnt);

    /* 若当前步耗时显著大于历史均值(超过2倍)，说明处于急减速阶段，立即清空旧的高速历史样本防止速度虚高拖尾 */
    if ((u8Cnt > 1U) && (u32LatestDeltaUs > (u32AvgUs * 2UL)))
    {
        s_tHallCtx.au32PeriodBuf[0] = u32LatestDeltaUs;
        s_tHallCtx.u8FilterIdx      = 1U;
        s_tHallCtx.bFilterFull      = false;
        u32AvgUs                    = u32LatestDeltaUs;
    }

    if (u32AvgUs > 0UL)
    {
        int32_t i32RawRpm = (int32_t)(HALL_RPM_NUMERATOR / u32AvgUs);
        if (s_tHallCtx.i32SpeedRpm == 0)
        {
            s_tHallCtx.i32SpeedRpm = i32RawRpm;
        }
        else if (i32RawRpm < s_tHallCtx.i32SpeedRpm)
        {
            /* 减速阶段采用更快的 0.5 跟踪系数，避免滞后 */
            s_tHallCtx.i32SpeedRpm = (s_tHallCtx.i32SpeedRpm + i32RawRpm) >> 1;
        }
        else
        {
            /* 稳态及加速阶段采用 0.25 一阶IIR低通滤波抑制抖动 */
            s_tHallCtx.i32SpeedRpm = ((s_tHallCtx.i32SpeedRpm * 3) + i32RawRpm) >> 2;
        }
    }
}

/**
 * @brief  三重一致性采样消抖读取有效霍尔扇区 (1 ~ 6)
 * @param  无
 * @retval uint8_t 消抖确认后的有效霍尔扇区编号 (1 ~ 6)
 */
uint8_t HALL_DrvReadStablePort(void)
{
    for (uint8_t u8Retry = 0U; u8Retry < 5U; u8Retry++) /* 最多允许重试5轮三重采样投票 */
    {
        uint8_t s1 = HALL_PrvReadRaw(); /* 第1次读取原始霍尔引脚状态 */
        for (volatile uint32_t i = 0UL; i < 15UL; i++) { __NOP(); } /* 插入15个空指令周期(约0.4us)错开开关噪声边沿 */
        uint8_t s2 = HALL_PrvReadRaw(); /* 第2次读取原始霍尔引脚状态 */
        for (volatile uint32_t i = 0UL; i < 15UL; i++) { __NOP(); } /* 再次插入约0.4us间隔延时 */
        uint8_t s3 = HALL_PrvReadRaw(); /* 第3次读取原始霍尔引脚状态 */

        if ((s1 == s2) && (s2 == s3) && (s1 >= 1U) && (s1 <= 6U)) /* 判断3次采样完全一致且非000/111非法编码 */
        {
            return s1; /* 消抖通过，立即返回当前稳定的霍尔扇区编号 */
        }
    }
    return s_tHallCtx.u8CurrSector; /* 若5轮均受到强干扰未稳定，安全回退返回上一次已确认的扇区 */
}

/**
 * @brief  初始化霍尔初始位置并启动TIM5三通道输入捕获中断
 * @param  无
 * @retval 无
 */
void HALL_DrvInit(void)
{
    uint8_t u8InitHall = HALL_PrvReadRaw(); /* 读取上电瞬间转子所处的初始霍尔扇区编码 */
    s_tHallCtx = (HallDrvCtx_t){0};         /* 复合字面量清零全部运行上下文状态变量 */
    s_tHallCtx.u8CurrSector = ((u8InitHall >= 1U) && (u8InitHall <= 6U)) ? u8InitHall : 1U; /* 保存合法初始扇区，异常则兜底为1 */

    if (htim5.Instance == TIM5) /* 确认TIM5硬件外设已实例化 */
    {
        TIM5->CNT = 0UL;                                  /* 清零TIM5 32位自由运行计数器 */
        (void)HAL_TIM_IC_Start_IT(&htim5, TIM_CHANNEL_1); /* 启动TIM5通道1(PH10)输入捕获及中断 */
        (void)HAL_TIM_IC_Start_IT(&htim5, TIM_CHANNEL_2); /* 启动TIM5通道2(PH11)输入捕获及中断 */
        (void)HAL_TIM_IC_Start_IT(&htim5, TIM_CHANNEL_3); /* 启动TIM5通道3(PH12)输入捕获及中断 */
    }
}

/**
 * @brief  同步更新当前已知的稳定霍尔扇区编号 (1 ~ 6)
 * @param  u8Sector: 当前确认的合法霍尔扇区编号 (1 ~ 6)
 * @retval 无
 */
void HALL_DrvSyncSector(uint8_t u8Sector)
{
    if ((u8Sector >= 1U) && (u8Sector <= 6U))
    {
        s_tHallCtx.u8CurrSector = u8Sector;
    }
}

/**
 * @brief  检测霍尔扇区有效跳变并实时更新转速（主动运行、滑行、手拨全工况有效）
 * @param  pu8OutNewSector: 输出指针，当返回 true 时通过该指针传出最新确认的霍尔扇区编号 (1 ~ 6)
 * @retval bool: true-检测到合法且有效的扇区跳变; false-扇区未变化或为毛刺干扰
 */
bool HALL_DrvCheckEdge(uint8_t *pu8OutNewSector)
{
    uint8_t u8StableHall = HALL_DrvReadStablePort(); /* 消抖读取当前稳定的霍尔扇区编码 */
    if ((u8StableHall < 1U) || (u8StableHall > 6U))  /* 若扇区编码非法 */
    {
        return false;
    }

    uint32_t u32Primask = __get_PRIMASK();
    __disable_irq(); /* 临界区保护，防止TIM5与TIM6中断互相抢占导致索引竞争 */

    if (u8StableHall == s_tHallCtx.u8CurrSector) /* 若扇区未发生变化 */
    {
        if (u32Primask == 0UL) { __enable_irq(); }
        return false;
    }

    uint32_t u32NowUs   = HALL_PrvGetTimeUs();                 /* 获取本次跳变时刻的TIM5微秒时间戳 */
    uint32_t u32DeltaUs = u32NowUs - s_tHallCtx.u32LastEdgeUs; /* 利用无符号减法自动处理32位计数器溢出，求得本步耗时(us) */

    if ((s_tHallCtx.u32TotalSteps > 0UL) && (u32DeltaUs < HALL_MIN_STEP_INTERVAL_US)) /* 若非首步且间隔小于100us */
    {
        if (u32Primask == 0UL) { __enable_irq(); }
        return false; /* 判定为高频EMI噪声抖动，丢弃本次跳变 */
    }

    /* 若距离上次跳变已超时(>200ms)，视作静止后的全新起步，重置历史步数从第1步重新开始 */
    if ((s_tHallCtx.u32TotalSteps > 0UL) && (u32DeltaUs >= HALL_STOP_TIMEOUT_US))
    {
        HALL_PrvResetFilterState();
    }

    s_tHallCtx.u8CurrSector  = u8StableHall; /* 更新当前确认的霍尔扇区编号 */
    s_tHallCtx.u32LastEdgeUs = u32NowUs;     /* 刷新上次有效跳变时间戳 */
    s_tHallCtx.u32TotalSteps++;              /* 连续有效跳变步数加1 */
    s_tHallCtx.u16TimeoutMs  = 0U;           /* 清零停转超时计数器 */

    if ((s_tHallCtx.u32TotalSteps > 1UL) && (u32DeltaUs > 0UL)) /* 从第2步开始写入测速滤波队列 */
    {
        s_tHallCtx.au32PeriodBuf[s_tHallCtx.u8FilterIdx++] = u32DeltaUs; /* 将单步耗时存入环形缓存并推进写索引 */
        if (s_tHallCtx.u8FilterIdx >= HALL_FILTER_DEPTH) /* 若写入索引达到窗口长度6 */
        {
            s_tHallCtx.u8FilterIdx = 0U;   /* 索引回绕至数组头部0 */
            s_tHallCtx.bFilterFull = true; /* 标记6步滤波窗口已蓄满 */
        }
        HALL_PrvUpdateSpeed(u32DeltaUs); /* 立即根据最新周期数据刷新滤波转速 */
    }

    if (u32Primask == 0UL)
    {
        __enable_irq();
    }

    if (pu8OutNewSector != NULL) /* 若调用方传入了有效的输出指针 */
    {
        *pu8OutNewSector = u8StableHall; /* 将确认的新霍尔扇区号写入输出参数 */
    }
    return true;
}

/**
 * @brief  1ms停转超时看门狗：实时执行物理上限衰减，静止超过200ms后彻底复位滤波状态
 * @param  无
 * @retval 无
 */
void HALL_DrvWatchdog1ms(void)
{
    uint32_t u32Primask = __get_PRIMASK();
    __disable_irq();

    if (s_tHallCtx.u32TotalSteps > 0UL)
    {
        uint32_t u32ElapsedUs = HALL_PrvGetTimeUs() - s_tHallCtx.u32LastEdgeUs;
        if (u32ElapsedUs >= HALL_STOP_TIMEOUT_US)
        {
            HALL_PrvResetFilterState();
            s_tHallCtx.u16TimeoutMs = HALL_STOP_TIMEOUT_MS;
        }
        else
        {
            s_tHallCtx.u16TimeoutMs = (uint16_t)(u32ElapsedUs / 1000UL);
            s_tHallCtx.i32SpeedRpm  = HALL_PrvCalcBoundedSpeed(s_tHallCtx.i32SpeedRpm,
                                                               s_tHallCtx.u32TotalSteps,
                                                               s_tHallCtx.u32LastEdgeUs);
        }
    }
    else if (s_tHallCtx.i32SpeedRpm != 0)
    {
        s_tHallCtx.i32SpeedRpm = 0;
    }

    if (u32Primask == 0UL)
    {
        __enable_irq();
    }
}

/**
 * @brief  获取当前无延迟实时电机机械转速 (RPM)
 * @param  无
 * @retval int32_t 电机当前机械转速 (单位：RPM)
 */
int32_t HALL_DrvGetSpeedRpm(void)
{
    uint32_t u32Primask = __get_PRIMASK();
    __disable_irq();

    int32_t  i32Rpm        = s_tHallCtx.i32SpeedRpm;
    uint32_t u32TotalSteps = s_tHallCtx.u32TotalSteps;
    uint32_t u32LastEdgeUs = s_tHallCtx.u32LastEdgeUs;

    if (u32Primask == 0UL)
    {
        __enable_irq();
    }

    return HALL_PrvCalcBoundedSpeed(i32Rpm, u32TotalSteps, u32LastEdgeUs);
}

