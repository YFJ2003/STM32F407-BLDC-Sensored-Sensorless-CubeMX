/**
 ******************************************************************************
 * @file    my_get_hall.c
 * @author  猴子爱编程
 * @version V5.3.1 (CubeMX Aligned & Stop-Reset Fixed Edition)
 * @date    2026-11-15
 * @brief   两对磁极BLDC电机霍尔消抖检测与TIM5实时测速驱动源文件
 * @note    编码格式：UTF-8
 ******************************************************************************
 */

#include "my_get_hall.h" /* 引入霍尔驱动模块头文件（包含引脚宏、测速常量及上下文结构体定义） */

static HallDrvCtx_t s_tHallCtx = {0}; /* 定义模块私有霍尔运行状态上下文实例，静态存储区上电自动全清零 */

/**
 * @brief  单指令读取PH10~PH12组合后的3位霍尔状态 (0 ~ 7)
 * @note   【代码用处】一次性读取GPIOH输入数据寄存器IDR，利用PH10/11/12引脚连续排列的硬件特性，
 *         右移10位并屏蔽高位，以单条CPU指令直接得到 3 位二进制霍尔状态编码。
 *         【应该在哪使用】仅限本文件内部调用，被 HALL_DrvReadStablePort() 和 HALL_DrvInit() 调用。
 * @param  无
 * @retval uint8_t 原始3位霍尔编码 (1~6为合法扇区，0和7为传感器断线或短路异常编码)
 */
static inline uint8_t HALL_PrvReadRaw(void)
{
    return (uint8_t)((HALL_PORT->IDR >> 10U) & 0x07U); /* 读取GPIOH->IDR，将bit12~bit10移至bit2~bit0并保留低3位 */
}

/**
 * @brief  获取TIM5的1us基准单调微秒时间戳
 * @note   【代码用处】直接读取32位自由运行定时器TIM5的当前计数值CNT（CubeMX中已配置84MHz/PSC=83 -> 1us/tick）。
 *         【应该在哪使用】仅限本文件内部调用，在 HALL_DrvCheckEdge() 捕获到有效霍尔跳变时获取时间戳。
 * @param  无
 * @retval uint32_t 单调递增的微秒级时间戳 (单位：us)
 */
static inline uint32_t HALL_PrvGetTimeUs(void)
{
    return (htim5.Instance == TIM5) ? TIM5->CNT : (HAL_GetTick() * 1000UL); /* 直接返回1us计数值，未初始化时兜底SysTick */
}

/**
 * @brief  根据6步周期缓存计算并一阶IIR平滑电机实时转速
 * @note   【代码用处】对环形缓存中最近最多6步（1个完整电周期）的换相耗时求算术平均，消除霍尔传感器
 *         60°安装位置微偏差带来的周期抖动，换算为机械RPM后再经一阶低通滤波平滑输出。
 *         【应该在哪使用】仅限本文件内部调用，在 HALL_DrvCheckEdge() 写入新的有效步进周期后立即调用。
 * @param  无
 * @retval 无
 */
static void HALL_PrvUpdateSpeed(void)
{
    uint8_t u8Cnt = s_tHallCtx.bFilterFull ? HALL_FILTER_DEPTH : s_tHallCtx.u8FilterIdx; /* 确定当前有效的周期样本数(1~6) */
    if (u8Cnt == 0U) /* 若缓冲区内尚无有效样本 */
    {
        return; /* 直接返回，避免除零错误 */
    }

    uint64_t u64SumUs = 0ULL; /* 定义64位无符号累加器，防止低速大周期相加时发生32位溢出 */
    for (uint8_t i = 0U; i < u8Cnt; i++) /* 遍历缓冲区中的所有有效样本 */
    {
        u64SumUs += s_tHallCtx.au32PeriodBuf[i]; /* 累加每一步的微秒耗时 */
    }

    uint32_t u32AvgUs = (uint32_t)(u64SumUs / u8Cnt); /* 计算平均单步换相耗时(us) */
    if (u32AvgUs > 0UL) /* 确保平均耗时大于0，防止除零 */
    {
        int32_t i32RawRpm = (int32_t)(HALL_RPM_NUMERATOR / u32AvgUs); /* 按 5,000,000 / 平均微秒数 计算瞬时机械转速(RPM) */
        /* 若当前滤波转速为0(刚起步)则直接赋初值避免显示滞后；否则执行 alpha=0.25 一阶IIR低通滤波平滑转速 */
        s_tHallCtx.i32SpeedRpm = (s_tHallCtx.i32SpeedRpm == 0)
                                 ? i32RawRpm
                                 : (((s_tHallCtx.i32SpeedRpm * 3) + i32RawRpm) >> 2);
    }
}

/**
 * @brief  三重一致性采样消抖读取有效霍尔扇区 (1 ~ 6)
 * @note   【代码用处】连续读取3次霍尔引脚状态（每次间隔约0.4us），仅当3次采样完全一致且处于 1~6 合法范围
 *         时才采纳该值，有效滤除功率MOS管PWM斩波瞬间耦合到霍尔信号线上的窄脉冲尖峰毛刺。
 *         【应该在哪使用】内部被 HALL_DrvCheckEdge() 调用；外部被 my_bldc_control.c 中的 BLDC_CtrlStart()
 *         （电机启动读取初始位置）和 BLDC_CtrlSetDirection()（换向重读转子位置）调用。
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
 * @note   【代码用处】读取上电静态霍尔位置并清零TIM5计数器后，启动CH1~CH3输入捕获中断（引脚上拉、双边沿极性
 *         及硬件数字滤波器已在CubeMX的 MX_GPIO_Init() 和 MX_TIM5_Init() 中配置完成）。
 *         【应该在哪使用】系统上电初始化阶段调用，当前由 BLDC_CtrlInit() 内部自动调用。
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
 * @brief  立即清零转速与测速滤波缓存（保留当前硬件扇区状态）
 * @note   【代码用处】在执行 BLDC_CtrlStop() 停机时调用，原子清零当前速度、累计步数与滑动平均窗口，
 *         防止停机进入 BLDC_STOP 后速度显示残留在停机前的非零值。
 *         【应该在哪使用】由 my_bldc_control.c 中的 BLDC_CtrlStop() 与 BLDC_CtrlStart() 调用。
 * @param  无
 * @retval 无
 */
void HALL_DrvReset(void)
{
    uint8_t u8LatestSector = HALL_DrvReadStablePort(); /* 先在开中断条件下完成消抖读取当前实际霍尔位置 */

    uint32_t u32Primask = __get_PRIMASK();
    __disable_irq();

    s_tHallCtx.i32SpeedRpm   = 0;
    s_tHallCtx.u32TotalSteps = 0UL;
    s_tHallCtx.u16TimeoutMs  = 0U;
    s_tHallCtx.u8FilterIdx   = 0U;
    s_tHallCtx.bFilterFull   = false;
    if ((u8LatestSector >= 1U) && (u8LatestSector <= 6U))
    {
        s_tHallCtx.u8CurrSector = u8LatestSector;
    }

    if (u32Primask == 0UL)
    {
        __enable_irq();
    }
}

/**
 * @brief  同步更新当前已知的稳定霍尔扇区编号 (1 ~ 6)
 * @note   【代码用处】当电机从停机态启动或换向重读转子位置时，同步刷新内部记录的当前扇区，
 *         避免停机期间手动转动转子导致的首步跳变判断偏差。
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
 * @brief  检测霍尔扇区有效跳变并实时更新转速
 * @note   【代码用处】消抖读取当前霍尔扇区，若相比上次记录的扇区发生变化且间隔大于100us，则更新当前扇区、
 *         记录步进时间差到6步环形缓冲区并调用 HALL_PrvUpdateSpeed() 刷新转速。
 *         【应该在哪使用】在中断换相入口调用：1) my_bldc_control.c 的 BLDC_CtrlOnHallEdgeIsr() (TIM5捕获中断)；
 *         2) BLDC_CtrlOnTim6UpdateIsr() (TIM6 1ms兜底换相检查)。
 * @param  pu8OutNewSector: 输出指针，当返回 true 时通过该指针传出最新确认的霍尔扇区编号 (1 ~ 6)
 * @retval bool: true-检测到合法且有效的扇区跳变（需要执行换相）; false-扇区未变化或为毛刺干扰（无需换相）
 */
bool HALL_DrvCheckEdge(uint8_t *pu8OutNewSector)
{
    uint8_t u8StableHall = HALL_DrvReadStablePort(); /* 消抖读取当前稳定的霍尔扇区编码 */
    if ((u8StableHall < 1U) || (u8StableHall > 6U))  /* 若扇区编码非法 */
    {
        return false;
    }

    uint32_t u32Primask = __get_PRIMASK();
    __disable_irq(); /* 保护上下文状态更新，防止TIM5与TIM6中断互相抢占导致索引竞争 */

    if (u8StableHall == s_tHallCtx.u8CurrSector) /* 若扇区未发生变化 */
    {
        if (u32Primask == 0UL) { __enable_irq(); }
        return false; /* 直接返回false，不触发换相 */
    }

    uint32_t u32NowUs   = HALL_PrvGetTimeUs();                 /* 获取本次跳变时刻的TIM5微秒时间戳 */
    uint32_t u32DeltaUs = u32NowUs - s_tHallCtx.u32LastEdgeUs; /* 利用无符号减法自动处理32位计数器溢出，求得本步耗时(us) */

    if ((s_tHallCtx.u32TotalSteps > 0UL) && (u32DeltaUs < HALL_MIN_STEP_INTERVAL_US)) /* 若非首步且间隔小于100us(对应>50000RPM) */
    {
        if (u32Primask == 0UL) { __enable_irq(); }
        return false; /* 判定为高频EMI噪声抖动，丢弃本次跳变 */
    }

    s_tHallCtx.u8CurrSector  = u8StableHall; /* 更新当前确认的霍尔扇区编号 */
    s_tHallCtx.u32LastEdgeUs = u32NowUs;     /* 刷新上次有效换相时间戳 */
    s_tHallCtx.u32TotalSteps++;              /* 连续有效换相步数加1 */
    s_tHallCtx.u16TimeoutMs  = 0U;           /* 清零停转超时计数器 */

    if ((s_tHallCtx.u32TotalSteps > 1UL) && (u32DeltaUs > 0UL)) /* 从第2步开始才有真实相邻两步时间差，写入测速滤波队列 */
    {
        s_tHallCtx.au32PeriodBuf[s_tHallCtx.u8FilterIdx++] = u32DeltaUs; /* 将单步耗时存入环形缓存并推进写索引 */
        if (s_tHallCtx.u8FilterIdx >= HALL_FILTER_DEPTH) /* 若写入索引达到窗口长度6 */
        {
            s_tHallCtx.u8FilterIdx = 0U;   /* 索引回绕至数组头部0 */
            s_tHallCtx.bFilterFull = true; /* 标记6步滤波窗口已蓄满 */
        }
        HALL_PrvUpdateSpeed(); /* 立即根据最新周期数据刷新滤波转速 */
    }

    if (u32Primask == 0UL)
    {
        __enable_irq();
    }

    if (pu8OutNewSector != NULL) /* 若调用方传入了有效的输出指针 */
    {
        *pu8OutNewSector = u8StableHall; /* 将确认的新霍尔扇区号写入输出参数 */
    }
    return true; /* 返回true通知控制层执行六步换相 */
}

/**
 * @brief  1ms停转超时看门狗：超过500ms无跳变则自动清零转速与周期缓存
 * @note   【代码用处】当电机停止转动后不再产生霍尔边沿中断，依靠本函数每1ms累加计时，一旦超过500ms无跳变
 *         即强制将转速清零，并复位连续步数与滤波缓存（防止下次重启时把超长停机时间混入测速平均）。
 *         【应该在哪使用】周期性定时任务，在 my_bldc_control.c 的 BLDC_CtrlOnTim6UpdateIsr() (TIM6 1ms中断)中调用。
 * @param  无
 * @retval 无
 */
void HALL_DrvWatchdog1ms(void)
{
    uint32_t u32Primask = __get_PRIMASK();
    __disable_irq();

    if (s_tHallCtx.u16TimeoutMs < HALL_STOP_TIMEOUT_MS) /* 若累计无跳变时间尚未达到500ms */
    {
        s_tHallCtx.u16TimeoutMs++; /* 超时毫秒计数器加1 */
    }
    else if ((s_tHallCtx.i32SpeedRpm != 0) || (s_tHallCtx.u32TotalSteps != 0UL)) /* 超时后确保转速与步数彻底归零 */
    {
        s_tHallCtx.i32SpeedRpm   = 0;     /* 强制将对外输出机械转速归零 (0 RPM) */
        s_tHallCtx.u32TotalSteps = 0UL;   /* 清零连续步数计数，确保下次重启首步不计入周期平均 */
        s_tHallCtx.u8FilterIdx   = 0U;    /* 复位环形缓存写索引 */
        s_tHallCtx.bFilterFull   = false; /* 清除缓冲区满标志 */
    }

    if (u32Primask == 0UL)
    {
        __enable_irq();
    }
}

/**
 * @brief  获取当前滤波后的电机实时转速 (RPM)
 * @note   【代码用处】读取经过6步滑动平均与IIR低通滤波平滑后的机械转速值。
 *         【应该在哪使用】外部状态查询接口：1) get_adc.c 中用于判断电机是否处于0 RPM静止状态以触发电流归零保护；
 *         2) main.c 主循环中读取转速并发送至 VOFA+ 上位机显示；3) 后续闭环速度PID控制器作为反馈输入。
 * @param  无
 * @retval int32_t 电机当前机械转速 (单位：RPM，停转时严格为 0)
 */
int32_t HALL_DrvGetSpeedRpm(void)
{
    return s_tHallCtx.i32SpeedRpm; /* 返回上下文中保存的最新平滑机械转速 */
}

