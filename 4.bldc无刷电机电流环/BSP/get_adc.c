/**
 ******************************************************************************
 * @file    get_adc.c
 * @author  猴子爱编程
 * @version V8.7.0 (Commutation Step-Peak Envelope & Pure Square-Wave Edition)
 * @date    2026-11-15
 * @brief   支持TIM1_CH4(OC4REF)波谷中心对称采样与60度步进峰值包络跟踪的ADC驱动源文件
 * @details
 * ============================================================================
 * 【BLDC 三相电流、母线电压与板载温度完整采样及解算步骤说明】
 * ============================================================================
 *
 * 步骤 1：上电静态高精度 Q8 零偏标定 (ADC_DrvInit -> ADC_DrvCalibrateZeroOffset)
 *   - 在电机未启动、上下桥臂功率MOS管全关断的静态条件下，临时屏蔽 ADC1 的 TIM1_CC4
 *     外部硬件触发，切换为软件触发 (JSWSTART)；
 *   - 连续触发 32 次预热采样并丢弃（排空内部采样保持电容残留电荷），随后连续采集
 *     256 次有效样本直接累加，自然形成 Q8 定点格式零点基准 (LSB * 256，精确到 1/256 LSB)；
 *   - 校验零点是否落在合法硬件偏置窗口 [1350, 1750] LSB 内（理论 1.25V 对应 1551 LSB），
 *     校验通过后恢复 TIM1_CC4 上升沿硬件触发并开启 JEOC 注入转换完成中断。
 *
 * 步骤 2：TIM1_CH4 (OC4REF, CCR4=180) 20kHz 跨波谷中心对称硬件触发
 *   - TIM1 工作于 20kHz 中心对齐模式 (ARR = 4199)，上桥臂 PWM 导通脉冲的正中心位于
 *     计数器波谷 CNT = 0 处（此时上管完全导通稳定，远离功率管开关边沿振铃噪声）；
 *   - TIM1_CH4 配置为 PWM Mode 1 且 CCR4 = 180：当计数器向下计数经过 CNT = 180 时，
 *     OC4REF 产生 0 -> 1 上升沿，硬件自动触发 ADC1 注入组 3 个通道 (Rank1~3: U/V/W) 顺序转换；
 *   - 3 通道总转换耗时恰好为 360 TIM1 ticks (2.14us)，使采样窗口严格以 CNT = 0 为中心
 *     左右对称（前 180 ticks 在下降沿，后 180 ticks 在上升沿），至上升沿 CNT ≈ 180 时
 *     转换完成并进入 HAL_ADCEx_InjectedConvCpltCallback() -> ADC_DrvInjectedConvIsr()。
 *
 * 步骤 3：Q8 零点扣除、静态底噪死区抑制与毫安物理量定点换算
 *   - 读取注入数据寄存器 JDR1(U相)、JDR2(V相)、JDR3(W相) 原始 12 位码值；
 *   - 减去四舍五入后的上电 Q8 零偏基准 ((OffsetQ8 + 128) >> 8) 得到净差值 Diff_LSB；
 *   - 对处于 [-2, +2] LSB (约 ±13.4mA) 以内的微小波动执行死区归零，彻底消除静止态底噪；
 *   - 根据 20mΩ 采样电阻与 6 倍运放增益，通过定点公式 (Diff_LSB * 6875) >> 10 换算为实时相电流(mA)。
 *
 * 步骤 4：运行工况双模式分流（主动 PWM 驱动模式 vs 被动滑行 / CCR=0 手拨模式）
 *   - 【被动 / CCR=0 / 手拨转子模式】：当驱动芯片禁用(PF10=0)或占空比 CCR=0 全桥关断时，
 *     不强制抹零电流，而是直接采集三相采样电阻上的真实感应电流，经 1/4 一阶 IIR 滤波输出
 *     Iu/Iv/Iw，并由基尔霍夫电流定律 Ic = (|Iu| + |Iv| + |Iw|) / 2 实时解算回路电流；
 *   - 【主动 PWM 六步换相驱动模式】：当 PF10=1、步序有效(1~6)且 CCR>0 时，进入步骤 5~7。
 *
 * 步骤 5：60° 换相边界步峰结算、转速自适应换相消隐与延迟 1 拍确认
 *   - 每次检测到 60° 换相步序切换时，先检查刚结束步序内的最大有效峰值 i32StepMaxMa：
 *     若低于当前包络保持值（如加速浪涌回落或负载减轻），则在换相边界按 2:1 权重平滑下调包络；
 *   - 随后根据当前转速启动 4~12 个 PWM 周期 (200~600us) 的自适应换相消隐，屏蔽换相瞬间
 *     电感续流尖峰；同时采用延迟 1 拍确认机制 (i32PendingSampleMa)，防止换相前最后一拍
 *     临界样本混入滤波器。
 *
 * 步骤 6：3 点中值滤波 + 扇区内锁峰抗凹坑保持 + 16 点滑动平均
 *   - 根据当前导通的下桥臂引脚掩码 (PB13/PB14/PB15) 提取对应导通相的下桥臂电流；
 *   - 先经 3 点中值滤波器剔除孤立单点开关毛刺；
 *   - 在每个 60° 导通扇区内部执行“锁峰抗凹坑保持”：遇到上升沿限幅(+45mA/拍)快速跟踪，
 *     遇到扇区中点反电动势峰值引起的电流凹坑时保持包络平顶不变，彻底消除低速与调速过程中的
 *     波浪锯齿畸变；
 *   - 最后送入 16 点环形滑动平均窗口平滑输出极为平直的等效母线回路电流 Ic。
 *
 * 步骤 7：三相纯粹方波相电流同源重构 (Iu / Iv / Iw)
 *   - 以平直无凹坑的回路电流 Ic 作为幅值基准，严格按照当前导通桥臂状态重构出顶部平直、
 *     边沿陡峭的三相单极性（或双极性）标准方波相电流。
 *
 * 步骤 8：ADC2 规则组 + DMA 1ms 周期后台解算母线电压与温度 (ADC_DrvProcessRegularTask)
 *   - ADC2 在后台通过 DMA 循环搬运母线分压通道与 NTC 热敏电阻通道；
 *   - 由 TIM6 1ms 中断定期调用 ADC_DrvProcessRegularTask()，执行 1/8 一阶 IIR 低通滤波、
 *     1:25 分压还原及 Steinhart-Hart 对数方程计算，实时更新 Vbus(mV) 与 Temp(°C)。
 * ============================================================================
 * @note    编码格式：UTF-8（ARM Compiler 5 严格零警告版本）
 ******************************************************************************
 */

#include "get_adc.h"         /* 引入本模块头文件（宏定义、上下文结构体与接口声明） */
#include "my_get_hall.h"     /* 引入霍尔测速接口 HALL_DrvGetSpeedRpm()，用于转速自适应消隐计算 */
#include "my_bldc_control.h" /* 引入BLDC控制层引脚宏及当前导通步序查询接口 BLDC_CtrlGetActiveStep() */
#include <math.h>            /* 引入标准数学库 logf()，用于NTC热敏电阻B值方程对数温度解算 */

static AdcDrvCtx_t s_tAdcCtx = {0}; /* 定义模块私有ADC运行上下文静态实例，上电自动清零 */

/* ======================== 内部静态滤波与校准算法函数 ====================== */

/**
 * @brief  三点中值滤波器（剔除孤立尖峰毛刺或单点异常跌落）
 * @note   【代码用处】对输入的3个连续采样值排序取中间值，能100%滤除持续1个PWM周期的偶发EMI尖峰。
 *         【应该在哪使用】仅限本文件内部由 ADC_PrvPushMedian3() 调用。
 * @param  a: 窗口内第1个样本
 * @param  b: 窗口内第2个样本
 * @param  c: 窗口内第3个样本
 * @retval int32_t 三个样本中的中间值
 */
static inline int32_t ADC_PrvMedian3(int32_t a, int32_t b, int32_t c)
{
    int32_t i32Max = (a > b) ? ((a > c) ? a : c) : ((b > c) ? b : c); /* 找出a,b,c中的最大值 */
    int32_t i32Min = (a < b) ? ((a < c) ? a : c) : ((b < c) ? b : c); /* 找出a,b,c中的最小值 */
    return (a + b + c) - i32Max - i32Min;                             /* 总和减去最大值与最小值即得中值 */
}

/**
 * @brief  向3点中值窗口推入新样本并返回当前中值滤波结果
 * @note   【代码用处】维护长度为3的滑动历史队列；若窗口刚复位为空(u8MedCnt==0)，首拍直接用新样本
 *         填满3个位置，避免初始0值把首拍正常电流拉低。
 *         【应该在哪使用】仅限本文件内部在 ADC_DrvInjectedConvIsr()中调用。
 * @param  i32NewVal: 最新确认的单拍有效相电流样本 (单位：mA)
 * @retval int32_t 中值滤波后的相电流值 (单位：mA)
 */
static inline int32_t ADC_PrvPushMedian3(int32_t i32NewVal)
{
    if (s_tAdcCtx.u8MedCnt == 0U) /* 若中值窗口处于初始空状态 */
    {
        s_tAdcCtx.ai32MedBuf[0] = i32NewVal; /* 3个历史槽位全部预填充为首拍样本值 */
        s_tAdcCtx.ai32MedBuf[1] = i32NewVal;
        s_tAdcCtx.ai32MedBuf[2] = i32NewVal;
        s_tAdcCtx.u8MedCnt      = 1U;        /* 标记已填充1个有效样本 */
        return i32NewVal;                    /* 直接返回首拍样本，无启动滞后 */
    }

    s_tAdcCtx.ai32MedBuf[0] = s_tAdcCtx.ai32MedBuf[1]; /* 历史样本依次左移滑动 */
    s_tAdcCtx.ai32MedBuf[1] = s_tAdcCtx.ai32MedBuf[2];
    s_tAdcCtx.ai32MedBuf[2] = i32NewVal;               /* 写入最新样本至队尾 */
    if (s_tAdcCtx.u8MedCnt < 3U)                       /* 饱和递增有效样本计数至3 */
    {
        s_tAdcCtx.u8MedCnt++;
    }
    return ADC_PrvMedian3(s_tAdcCtx.ai32MedBuf[0], s_tAdcCtx.ai32MedBuf[1], s_tAdcCtx.ai32MedBuf[2]);
}

/**
 * @brief  根据当前电机实时转速(RPM)动态计算60度换相后的最佳消隐PWM周期数
 * @note   【代码用处】低速(<=1000RPM)时相电流小、电感关断续流极快，仅消隐4个周期(200us)防止步首平台；
 *         高速(>=3500RPM)时相电流大、续流时间长，线性增加至12个周期(600us)彻底避开换相振铃。
 *         【应该在哪使用】仅限本文件内部在 ADC_DrvInjectedConvIsr() 检测到换相步序变化时调用。
 * @param  无
 * @retval uint8_t 需要跳过的PWM周期数 (范围：4 ~ 12)
 */
static uint8_t ADC_PrvCalcAdaptiveBlanking(void)
{
    int32_t i32Rpm = HALL_DrvGetSpeedRpm(); /* 获取当前实时机械转速(RPM) */

    if (i32Rpm <= 1000L) /* 低速段：返回最小消隐周期数 4 (200us) */
    {
        return ADC_BLANKING_MIN_CYCLES;
    }
    if (i32Rpm >= 3500L) /* 高速段：返回最大消隐周期数 12 (600us) */
    {
        return ADC_BLANKING_MAX_CYCLES;
    }

    /* 中速过渡段(1000 ~ 3500 RPM)：按转速比例线性插值计算消隐周期数 */
    uint32_t u32Span  = (uint32_t)(i32Rpm - 1000L);
    uint32_t u32Range = (uint32_t)(ADC_BLANKING_MAX_CYCLES - ADC_BLANKING_MIN_CYCLES);
    return (uint8_t)(ADC_BLANKING_MIN_CYCLES + ((u32Span * u32Range) / 2500UL));
}

/**
 * @brief  根据当前转速计算超低速兜底微下垂分频周期（20kHz PWM基准）
 * @note   【代码用处】当电机处于极低速或堵转临界态（单步耗时超过15ms/300个PWM周期）长期不发生换相时，
 *         提供缓慢兜底下垂分频，防止包络永久锁死。
 *         【应该在哪使用】仅限本文件内部在 ADC_DrvInjectedConvIsr() 步内采样超过300点时调用。
 * @param  无
 * @retval uint16_t 每次包络减1mA所需等待的PWM周期数 (2 ~ 40)
 */
static uint16_t ADC_PrvCalcDroopDivisor(void)
{
    int32_t i32Rpm = HALL_DrvGetSpeedRpm(); /* 读取当前转速 */
    if (i32Rpm < 150L)                      /* 限制最低计算基准转速为150RPM，防止除零 */
    {
        i32Rpm = 150L;
    }

    /* 单步60度电角度耗时(us) = 5,000,000 / RPM；折合 50us PWM周期数 = 100,000 / RPM */
    uint32_t u32PwmCyclesPerStep = 100000UL / (uint32_t)i32Rpm;
    uint32_t u32Divisor          = u32PwmCyclesPerStep / 10UL; /* 每步最多微下垂约10mA */

    if (u32Divisor < 2U) /* 下限钳位为2个PWM周期 */
    {
        u32Divisor = 2U;
    }
    else if (u32Divisor > 40U) /* 上限钳位为40个PWM周期 */
    {
        u32Divisor = 40U;
    }
    return (uint16_t)u32Divisor;
}

/**
 * @brief  清空全部电流滤波器状态与输出缓存
 * @note   【代码用处】将中值窗口、步进峰值包络、16点滑动平均队列及对外输出的电流变量全部归零。
 *         【应该在哪使用】仅限本文件内部在 ADC_DrvInit() 上电初始化时调用。
 * @param  无
 * @retval 无
 */
static void ADC_PrvResetCurrentFilters(void)
{
    for (uint8_t i = 0U; i < ADC_AVG_WINDOW_SIZE; i++) /* 清空16点滑动平均环形缓冲区 */
    {
        s_tAdcCtx.ai32AvgWin[i] = 0L;
    }
    s_tAdcCtx.ai32MedBuf[0]       = 0L;    /* 清空3点中值窗口 */
    s_tAdcCtx.ai32MedBuf[1]       = 0L;
    s_tAdcCtx.ai32MedBuf[2]       = 0L;
    s_tAdcCtx.u8MedCnt            = 0U;    /* 中值有效样本数归零 */
    s_tAdcCtx.i32EnvHoldMa        = 0L;    /* 抗凹坑上包络保持值归零 */
    s_tAdcCtx.i32StepMaxMa        = 0L;    /* 步内最大峰值归零 */
    s_tAdcCtx.u16StepValidSamples = 0U;    /* 步内有效样本计数归零 */
    s_tAdcCtx.u16DroopTickCnt     = 0U;    /* 兜底下垂分频计数归零 */
    s_tAdcCtx.u32LastActiveCcr    = 0UL;   /* 上一拍CCR记录归零 */
    s_tAdcCtx.bDecelResync        = false; /* 清除减速重同步标志 */
    s_tAdcCtx.u8WinIdx            = 0U;    /* 滑动窗口写索引归零 */
    s_tAdcCtx.bWinFull            = false; /* 滑动窗口满标志清除 */
    s_tAdcCtx.u8BlankingCnt       = 0U;    /* 换相消隐倒计时归零 */
    s_tAdcCtx.u8LastActiveStep    = 0U;    /* 上一拍步序归零 */
    s_tAdcCtx.u32LastLowPins      = 0UL;   /* 上一拍下桥臂掩码归零 */
    s_tAdcCtx.i32PendingSampleMa  = 0L;    /* 延迟1拍候选样本归零 */
    s_tAdcCtx.bPendingValid       = false; /* 候选样本有效标志清除 */
    s_tAdcCtx.i32CurrUmA          = 0L;    /* 对外输出U相电流归零 */
    s_tAdcCtx.i32CurrVmA          = 0L;    /* 对外输出V相电流归零 */
    s_tAdcCtx.i32CurrWmA          = 0L;    /* 对外输出W相电流归零 */
    s_tAdcCtx.i32LoopCurrIcmA     = 0L;    /* 对外输出回路电流Ic归零 */
}

/**
 * @brief  校验上电校准零点是否在合法区间(1350~1750 LSB)，返回Q8定点格式(LSB * 256)
 * @note   【代码用处】防止上电瞬间功率板未供电或偏置异常导致错误的零点基准被锁入系统；
 *         若超出合法范围则安全回退至理论默认值 1551 * 256。
 *         【应该在哪使用】仅限本文件内部由 ADC_DrvCalibrateZeroOffset() 调用。
 * @param  u32OffsetQ8: 256次有效采样累加得到的Q8定点零点值
 * @retval uint32_t 校验通过或安全回退后的Q8定点零点值
 */
static uint32_t ADC_PrvValidateOffsetQ8(uint32_t u32OffsetQ8)
{
    uint16_t u16Lsb = (uint16_t)(u32OffsetQ8 >> 8U); /* 右移8位还原为平均单次ADC码值(LSB) */
    if ((u16Lsb >= ADC_OFFSET_MIN_VALID) && (u16Lsb <= ADC_OFFSET_MAX_VALID)) /* 检查是否处于1350~1750合法窗口 */
    {
        return u32OffsetQ8; /* 校准值合法，直接保留完整Q8精度返回 */
    }
    return ((uint32_t)ADC_DEFAULT_OFFSET_LSB << 8U); /* 异常则回退为理论1.25V偏置码值(1551<<8) */
}

/**
 * @brief  根据NTC热敏电阻分压值(mV)解算摄氏度温度(°C)
 * @note   【代码用处】基于上拉4.7kΩ分压电路与10kΩ(25°C, B=3380K) NTC热敏电阻参数，
 *         通过 Steinhart-Hart B值对数方程实时解算功率板温度。
 *         【应该在哪使用】仅限本文件内部由 ADC_DrvProcessRegularTask() 每1ms调用。
 * @param  u16TempMv: 滤波后的NTC分压点电压 (单位：mV)
 * @retval float 功率板摄氏温度 (单位：°C，传感器开路或短路异常时默认返回25.0°C)
 */
static float ADC_PrvCalcNtcTempCelsius(uint16_t u16TempMv)
{
    if ((u16TempMv < 50U) || (u16TempMv >= 3250U)) /* 若分压值接近0V(短路)或3.3V(断路) */
    {
        return 25.0f; /* 安全兜底返回常温25.0°C */
    }

    /* 由分压公式 V_temp = 3300 * Rt / (4.7k + Rt) 反推当前NTC阻值 Rt (单位：kΩ) */
    float fRtKohm = 4.7f * ((float)(3300U - u16TempMv)) / ((float)u16TempMv);
    /* 代入B值方程：1/T = 1/T25 + ln(Rt / R25) / B，其中 T25 = 298.15K, R25 = 10kΩ, B = 3380K */
    float fInvT   = (1.0f / 298.15f) + (logf(fRtKohm / 10.0f) / 3380.0f);
    return (1.0f / fInvT) - 273.15f; /* 开尔文温度转摄氏度 */
}

/* ======================== 对外接口实现 =================================== */

/**
 * @brief  执行256点高精度Q8静态零偏标定
 * @note   【代码用处】在功率管全关断状态下，自动完成32次预热+256次软件触发采样，标定U/V/W三相
 *         运放偏置零点。IN8/IN6/IN3采样时间(3 Cycles)与JOFR1~3=0已由CubeMX在MX_ADC1_Init()中配置。
 *         【应该在哪使用】在 ADC_DrvInit() 初始化阶段自动调用，也可在电机确认停机时手动重校准。
 * @param  无
 * @retval 无
 */
void ADC_DrvCalibrateZeroOffset(void)
{
    __HAL_ADC_ENABLE(&hadc1); /* 确保ADC1外设已上电使能 */
    for (volatile uint32_t d = 0UL; d < 10000UL; d++) { __NOP(); } /* 短暂延时等待ADC内部模拟基准稳定 */

    /* 备份CR2中的外部注入触发配置(TIM1_CC4上升沿)，并临时清零切换为软件触发模式 */
    uint32_t u32JextBackup = hadc1.Instance->CR2 & (ADC_CR2_JEXTEN | ADC_CR2_JEXTSEL);
    hadc1.Instance->CR2 &= ~(ADC_CR2_JEXTEN | ADC_CR2_JEXTSEL);

    uint32_t u32SumU     = 0UL; /* U相256次采样累加器 */
    uint32_t u32SumV     = 0UL; /* V相256次采样累加器 */
    uint32_t u32SumW     = 0UL; /* W相256次采样累加器 */
    uint16_t u16ValidCnt = 0U;  /* 有效采样成功次数计数器 */

    /* 连续执行 32次预热采样 + 256次正式校准采样 */
    for (uint16_t i = 0U; i < (ADC_WARMUP_SAMPLES + ADC_CALIB_SAMPLES); i++)
    {
        __HAL_ADC_CLEAR_FLAG(&hadc1, ADC_FLAG_JEOC | ADC_FLAG_JSTRT); /* 清除注入转换完成与启动标志 */
        hadc1.Instance->CR2 |= ADC_CR2_JSWSTART;                      /* 置位JSWSTART启动一次3通道软件注入转换 */

        uint32_t u32Timeout = 6000UL; /* 防止硬件异常死锁的超时计数器 */
        while (((hadc1.Instance->SR & ADC_SR_JEOC) == 0UL) && (u32Timeout > 0UL))
        {
            u32Timeout--; /* 等待JEOC注入组转换完成标志置位 */
        }

        if (u32Timeout > 0UL) /* 若在超时前成功完成转换 */
        {
            uint16_t u16U = (uint16_t)(hadc1.Instance->JDR1 & 0x0FFFU); /* 读取U相原始12位码值 */
            uint16_t u16V = (uint16_t)(hadc1.Instance->JDR2 & 0x0FFFU); /* 读取V相原始12位码值 */
            uint16_t u16W = (uint16_t)(hadc1.Instance->JDR3 & 0x0FFFU); /* 读取W相原始12位码值 */

            if (i >= ADC_WARMUP_SAMPLES) /* 跳过前32次预热样本，仅累加后256次正式样本 */
            {
                u32SumU += u16U;
                u32SumV += u16V;
                u32SumW += u16W;
                u16ValidCnt++;
            }
        }
    }

    if (u16ValidCnt == ADC_CALIB_SAMPLES) /* 若256次采样全部有效完成 */
    {
        /* 256次累加和本身即为 LSB * 256 (Q8定点格式)，经合法范围校验后存入上下文 */
        s_tAdcCtx.u32OffsetQ8_U = ADC_PrvValidateOffsetQ8(u32SumU);
        s_tAdcCtx.u32OffsetQ8_V = ADC_PrvValidateOffsetQ8(u32SumV);
        s_tAdcCtx.u32OffsetQ8_W = ADC_PrvValidateOffsetQ8(u32SumW);
        s_tAdcCtx.bCalibDone    = true; /* 置位零偏标定完成标志 */
    }

    __HAL_ADC_CLEAR_FLAG(&hadc1, ADC_FLAG_JEOC | ADC_FLAG_JSTRT); /* 清除校准期间残留的状态标志位 */
    MODIFY_REG(hadc1.Instance->CR2, ADC_CR2_JEXTEN | ADC_CR2_JEXTSEL, u32JextBackup); /* 恢复TIM1_CC4硬件触发配置 */
}

/**
 * @brief  初始化ADC1注入组与ADC2规则组DMA采样
 * @note   【代码用处】完成默认参数装载、256点上电零偏标定、开启ADC1注入转换中断及ADC2后台DMA循环采集。
 *         【应该在哪使用】系统上电初始化阶段，由 my_bldc_control.c 的 BLDC_CtrlInit() 自动调用。
 * @param  无
 * @retval 无
 */
void ADC_DrvInit(void)
{
    /* 先装载理论默认零偏基准(1551<<8)，防止校准未完成前被读取 */
    s_tAdcCtx.u32OffsetQ8_U  = ((uint32_t)ADC_DEFAULT_OFFSET_LSB << 8U);
    s_tAdcCtx.u32OffsetQ8_V  = ((uint32_t)ADC_DEFAULT_OFFSET_LSB << 8U);
    s_tAdcCtx.u32OffsetQ8_W  = ((uint32_t)ADC_DEFAULT_OFFSET_LSB << 8U);
    s_tAdcCtx.bCalibDone     = false;
    s_tAdcCtx.u32BusVoltMv   = 0UL;
    s_tAdcCtx.u16TempVoltMv  = 0U;
    s_tAdcCtx.fBoardTempDegC = 25.0f;

    ADC_PrvResetCurrentFilters(); /* 清空全部电流滤波器窗口与输出状态 */

    /* 1. 执行上电静态零电流基准标定 */
    ADC_DrvCalibrateZeroOffset();

    /* 2. 配置ADC全局中断优先级并启动ADC1注入组硬件触发中断转换 */
    (void)HAL_ADCEx_InjectedStart_IT(&hadc1);

    /* 3. 启动ADC2规则组连续DMA采样（通道0:母线电压 + 通道1:NTC温度），并关闭DMA完成中断避免频繁打断CPU */
    if (hadc2.DMA_Handle != NULL)
    {
        (void)HAL_ADC_Start_DMA(&hadc2, s_tAdcCtx.au32Adc2DmaBuf, 2UL);
        __HAL_DMA_DISABLE_IT(hadc2.DMA_Handle, DMA_IT_TC | DMA_IT_HT);
    }
    else
    {
        (void)HAL_ADC_Start(&hadc2);
    }
}

/**
 * @brief  ADC1注入组转换完成中断回调（20kHz波谷对称采样 + 60度步进峰值包络 + 纯粹方波重构）
 * @note   【代码用处】在每个PWM周期波谷转换完成后实时解算三相相电流Iu/Iv/Iw与平直回路电流Ic，
 *         兼顾主动驱动下的纯粹方波重构与CCR=0停机状态下手拨电机的感应电流检测。
 *         【应该在哪使用】在 main.c 的 HAL_ADCEx_InjectedConvCpltCallback() 中当 hadc->Instance == ADC1 时调用。
 * @param  无
 * @retval 无
 */
void ADC_DrvInjectedConvIsr(void)
{
    /* 读取ADC1注入组3个通道的最新12位转换结果 */
    uint16_t u16RawU = (uint16_t)(hadc1.Instance->JDR1 & 0x0FFFU);
    uint16_t u16RawV = (uint16_t)(hadc1.Instance->JDR2 & 0x0FFFU);
    uint16_t u16RawW = (uint16_t)(hadc1.Instance->JDR3 & 0x0FFFU);

    if ((u16RawU == 0U) && (u16RawV == 0U) && (u16RawW == 0U)) /* 防御性检查：若全为0说明ADC未就绪 */
    {
        return;
    }

    /* ==================== 1. 扣除上电标定Q8零点并计算实时物理相电流 ==================== */
    /* +128UL实现Q8定点数右移8位时的四舍五入，消除定点截断带来的0.5 LSB系统偏差 */
    int32_t i32DiffU = (int32_t)u16RawU - (int32_t)((s_tAdcCtx.u32OffsetQ8_U + 128UL) >> 8U);
    int32_t i32DiffV = (int32_t)u16RawV - (int32_t)((s_tAdcCtx.u32OffsetQ8_V + 128UL) >> 8U);
    int32_t i32DiffW = (int32_t)u16RawW - (int32_t)((s_tAdcCtx.u32OffsetQ8_W + 128UL) >> 8U);

    /* 静态零点死区抑制：±2 LSB (约±13.4mA) 以内的微弱运放热噪声直接归零 */
    if ((i32DiffU >= -ADC_ZERO_DEADBAND_LSB) && (i32DiffU <= ADC_ZERO_DEADBAND_LSB)) { i32DiffU = 0L; }
    if ((i32DiffV >= -ADC_ZERO_DEADBAND_LSB) && (i32DiffV <= ADC_ZERO_DEADBAND_LSB)) { i32DiffV = 0L; }
    if ((i32DiffW >= -ADC_ZERO_DEADBAND_LSB) && (i32DiffW <= ADC_ZERO_DEADBAND_LSB)) { i32DiffW = 0L; }

    /* 按 (Diff_LSB * 6875) >> 10 定点换算为真实物理相电流(单位：mA) */
    int32_t i32MeasUmA = (i32DiffU * ADC_CURR_SCALE_NUM) >> ADC_CURR_SCALE_SHIFT;
    int32_t i32MeasVmA = (i32DiffV * ADC_CURR_SCALE_NUM) >> ADC_CURR_SCALE_SHIFT;
    int32_t i32MeasWmA = (i32DiffW * ADC_CURR_SCALE_NUM) >> ADC_CURR_SCALE_SHIFT;

    /* ==================== 2. 判定主动PWM驱动模式 vs 被动/零占空比模式 ==================== */
    bool     bDriverEnabled = ((BLDC_SD_PORT->ODR & BLDC_SD_PIN) != 0UL); /* 检查PF10驱动使能脚是否为高电平 */
    uint8_t  u8CurrStep     = BLDC_CtrlGetActiveStep();                   /* 获取当前导通步序(1~6，0为全关断) */
    uint32_t u32LowPins     = BLDC_LOW_PORT->ODR & BLDC_LOW_ALL_PINS;     /* 读取当前导通的下桥臂引脚掩码 */
    uint32_t u32CurrCcr     = TIM1->CCR1 | TIM1->CCR2 | TIM1->CCR3;       /* 读取当前生效的上桥臂PWM比较值 */
    bool     bActiveDriven  = (bDriverEnabled && (u8CurrStep != 0U) && (u32LowPins != 0UL) && (u32CurrCcr > 0UL));

    if (!bActiveDriven)
    {
        /* 被动自由滑行 / CCR=0 / 手拨转子模式：复位主动包络状态，直接实时测量三相采样电阻感应电流 */
        s_tAdcCtx.i32EnvHoldMa        = 0L;
        s_tAdcCtx.i32StepMaxMa        = 0L;
        s_tAdcCtx.u16StepValidSamples = 0U;
        s_tAdcCtx.u16DroopTickCnt     = 0U;
        s_tAdcCtx.u32LastActiveCcr    = 0UL;
        s_tAdcCtx.bDecelResync        = false;
        s_tAdcCtx.bPendingValid       = false;
        s_tAdcCtx.u8LastActiveStep    = 0U;
        s_tAdcCtx.u32LastLowPins      = 0UL;

        int32_t i32AbsU = (i32MeasUmA < 0L) ? -i32MeasUmA : i32MeasUmA; /* 取三相感应电流绝对值幅值 */
        int32_t i32AbsV = (i32MeasVmA < 0L) ? -i32MeasVmA : i32MeasVmA;
        int32_t i32AbsW = (i32MeasWmA < 0L) ? -i32MeasWmA : i32MeasWmA;

#if (ADC_THREE_PHASE_BIPOLAR_MODE == 1U)
        s_tAdcCtx.i32CurrUmA = ((s_tAdcCtx.i32CurrUmA * 3L) + i32MeasUmA) >> 2U; /* 1/4一阶IIR平滑双极性感应电流 */
        s_tAdcCtx.i32CurrVmA = ((s_tAdcCtx.i32CurrVmA * 3L) + i32MeasVmA) >> 2U;
        s_tAdcCtx.i32CurrWmA = ((s_tAdcCtx.i32CurrWmA * 3L) + i32MeasWmA) >> 2U;
#else
        s_tAdcCtx.i32CurrUmA = ((s_tAdcCtx.i32CurrUmA * 3L) + i32AbsU) >> 2U;    /* 1/4一阶IIR平滑单极性感应电流 */
        s_tAdcCtx.i32CurrVmA = ((s_tAdcCtx.i32CurrVmA * 3L) + i32AbsV) >> 2U;
        s_tAdcCtx.i32CurrWmA = ((s_tAdcCtx.i32CurrWmA * 3L) + i32AbsW) >> 2U;
#endif
        /* 根据基尔霍夫电流定律(Iu+Iv+Iw=0)，等效回路电流 Ic = (|Iu| + |Iv| + |Iw|) / 2 */
        int32_t i32RawIc = (i32AbsU + i32AbsV + i32AbsW) >> 1U;
        s_tAdcCtx.i32LoopCurrIcmA = ((s_tAdcCtx.i32LoopCurrIcmA * 3L) + i32RawIc) >> 2U;
        return;
    }

    /* 检测是否发生占空比下调（减速）：置位bDecelResync以便下一有效样本立即对齐新占空比下的较低电流 */
    if ((s_tAdcCtx.u32LastActiveCcr > 0UL) && (u32CurrCcr < s_tAdcCtx.u32LastActiveCcr))
    {
        s_tAdcCtx.bDecelResync        = true;
        s_tAdcCtx.i32StepMaxMa        = 0L;
        s_tAdcCtx.u16StepValidSamples = 0U;
    }
    s_tAdcCtx.u32LastActiveCcr = u32CurrCcr; /* 更新上一拍生效CCR记录 */

    /* ==================== 3. 60度换相边界：结算上一步峰值包络并开启新步消隐 ==================== */
    if ((u8CurrStep != s_tAdcCtx.u8LastActiveStep) || (u32LowPins != s_tAdcCtx.u32LastLowPins))
    {
        /* 若刚结束的60度扇区内已采集到至少2个有效样本，且其最高峰值低于当前包络保持值，
         * 则在换相边界按 2:1 权重平滑下调包络，既能跟随浪涌回落或负载减轻，又保证扇区内部绝对平直无波浪 */
        if ((s_tAdcCtx.u16StepValidSamples >= 2U) && (s_tAdcCtx.i32StepMaxMa > 0L))
        {
            if (s_tAdcCtx.i32StepMaxMa < s_tAdcCtx.i32EnvHoldMa)
            {
                s_tAdcCtx.i32EnvHoldMa = ((s_tAdcCtx.i32EnvHoldMa * 2L) + s_tAdcCtx.i32StepMaxMa) / 3L;
            }
        }

        s_tAdcCtx.i32StepMaxMa        = 0L;                          /* 清零新一步的步内峰值记录 */
        s_tAdcCtx.u16StepValidSamples = 0U;                          /* 清零新一步的有效样本计数 */
        s_tAdcCtx.u16DroopTickCnt     = 0U;                          /* 清零超低速兜底下垂计数 */
        s_tAdcCtx.u8LastActiveStep    = u8CurrStep;                  /* 更新当前导通步序记录 */
        s_tAdcCtx.u32LastLowPins      = u32LowPins;                  /* 更新当前下桥臂导通掩码记录 */
        s_tAdcCtx.bPendingValid       = false;                       /* 丢弃换相前最后一拍未确认的临界样本 */
        s_tAdcCtx.u8BlankingCnt       = ADC_PrvCalcAdaptiveBlanking(); /* 装载转速自适应换相消隐周期数 */
    }
    else if (s_tAdcCtx.u8BlankingCnt > 0U) /* 若仍处于换相后的消隐期内 */
    {
        s_tAdcCtx.u8BlankingCnt--; /* 递减消隐倒计时，期间维持原包络输出不变 */
    }
    else
    {
        /* ==================== 4. 提取当前导通下桥臂相电流 ==================== */
        int32_t i32RawActiveMa = 0L;
        if ((u32LowPins & BLDC_LOW_U_PIN) != 0UL)      /* 若当前U相下桥臂(PB13)恒通 */
        {
            i32RawActiveMa = i32MeasUmA;
        }
        else if ((u32LowPins & BLDC_LOW_V_PIN) != 0UL) /* 若当前V相下桥臂(PB14)恒通 */
        {
            i32RawActiveMa = i32MeasVmA;
        }
        else if ((u32LowPins & BLDC_LOW_W_PIN) != 0UL) /* 若当前W相下桥臂(PB15)恒通 */
        {
            i32RawActiveMa = i32MeasWmA;
        }

        if (i32RawActiveMa < 0L) /* 统一规范化为正极性母线回路电流幅值 */
        {
            i32RawActiveMa = -i32RawActiveMa;
        }

        /* ==================== 5. 延迟1拍确认 + 3点中值 + 步内锁峰抗凹坑保持 ==================== */
        if (s_tAdcCtx.bPendingValid) /* 仅当上一拍样本未紧邻换相边沿（本拍仍未换相）时才确认有效 */
        {
            int32_t i32MedMa = ADC_PrvPushMedian3(s_tAdcCtx.i32PendingSampleMa); /* 推入3点中值滤波器滤除孤立毛刺 */

            /* 更新当前60度换相扇区内的最大有效峰值与有效样本点数 */
            if (i32MedMa > s_tAdcCtx.i32StepMaxMa)
            {
                s_tAdcCtx.i32StepMaxMa = i32MedMa;
            }
            if (s_tAdcCtx.u16StepValidSamples < 60000U)
            {
                s_tAdcCtx.u16StepValidSamples++;
            }

            /* 包络更新核心状态机 */
            if ((s_tAdcCtx.i32EnvHoldMa == 0L) || s_tAdcCtx.bDecelResync)
            {
                /* 首次起步或刚发生占空比下调：直接对齐当前有效中值电流，消除减速滞后 */
                s_tAdcCtx.i32EnvHoldMa = i32MedMa;
                s_tAdcCtx.i32StepMaxMa = i32MedMa;
                s_tAdcCtx.bDecelResync = false;
            }
            else if (i32MedMa >= s_tAdcCtx.i32EnvHoldMa)
            {
                /* 上升沿：限制单拍最大跃升(+45mA/50us)抑制残余尖峰，并以 1/4 一阶IIR快速跟踪平顶 */
                int32_t i32CappedUp = (i32MedMa > (s_tAdcCtx.i32EnvHoldMa + 45L))
                                      ? (s_tAdcCtx.i32EnvHoldMa + 45L)
                                      : i32MedMa;
                s_tAdcCtx.i32EnvHoldMa    = ((s_tAdcCtx.i32EnvHoldMa * 3L) + i32CappedUp) >> 2U;
                s_tAdcCtx.u16DroopTickCnt = 0U;
            }
            else if (s_tAdcCtx.u16StepValidSamples > 300U)
            {
                /* 仅当单个60度扇区持续超过15ms(300拍，对应超低速<250RPM)时才启用极慢兜底微下垂；
                 * 正常运转时扇区内部完全锁定包络平顶，100%免疫扇区中点反电动势凹坑 */
                uint16_t u16Div = ADC_PrvCalcDroopDivisor();
                s_tAdcCtx.u16DroopTickCnt++;
                if (s_tAdcCtx.u16DroopTickCnt >= u16Div)
                {
                    s_tAdcCtx.u16DroopTickCnt = 0U;
                    if (s_tAdcCtx.i32EnvHoldMa > i32MedMa)
                    {
                        s_tAdcCtx.i32EnvHoldMa--;
                    }
                }
            }

            /* 将抗凹坑包络值推入16点滑动平均环形队列，平滑换相边界的微小台阶 */
            s_tAdcCtx.ai32AvgWin[s_tAdcCtx.u8WinIdx] = s_tAdcCtx.i32EnvHoldMa;
            s_tAdcCtx.u8WinIdx++;
            if (s_tAdcCtx.u8WinIdx >= ADC_AVG_WINDOW_SIZE)
            {
                s_tAdcCtx.u8WinIdx = 0U;
                s_tAdcCtx.bWinFull = true;
            }

            uint8_t u8Cnt  = s_tAdcCtx.bWinFull ? ADC_AVG_WINDOW_SIZE : s_tAdcCtx.u8WinIdx;
            int32_t i32Sum = 0L;
            for (uint8_t i = 0U; i < u8Cnt; i++)
            {
                i32Sum += s_tAdcCtx.ai32AvgWin[i];
            }
            s_tAdcCtx.i32LoopCurrIcmA = i32Sum / (int32_t)u8Cnt; /* 输出平直的等效母线回路电流Ic */
        }

        s_tAdcCtx.i32PendingSampleMa = i32RawActiveMa; /* 暂存本拍样本，留待下一拍确认未发生换相后再入队 */
        s_tAdcCtx.bPendingValid      = true;
    }

    /* ==================== 6. 同源重构纯粹三相方波相电流 ==================== */
    {
        int32_t i32CleanIc = s_tAdcCtx.i32LoopCurrIcmA; /* 取平直的回路电流Ic作为方波幅值基准 */

#if (ADC_THREE_PHASE_BIPOLAR_MODE == 1U)
        /* 双极性模式：上桥臂导通相输出 +Ic，下桥臂恒通相输出 -Ic，悬空相输出 0 */
        if (TIM1->CCR1 > 0UL)                          { s_tAdcCtx.i32CurrUmA =  i32CleanIc; }
        else if ((u32LowPins & BLDC_LOW_U_PIN) != 0UL) { s_tAdcCtx.i32CurrUmA = -i32CleanIc; }
        else                                           { s_tAdcCtx.i32CurrUmA =  0L;         }

        if (TIM1->CCR2 > 0UL)                          { s_tAdcCtx.i32CurrVmA =  i32CleanIc; }
        else if ((u32LowPins & BLDC_LOW_V_PIN) != 0UL) { s_tAdcCtx.i32CurrVmA = -i32CleanIc; }
        else                                           { s_tAdcCtx.i32CurrVmA =  0L;         }

        if (TIM1->CCR3 > 0UL)                          { s_tAdcCtx.i32CurrWmA =  i32CleanIc; }
        else if ((u32LowPins & BLDC_LOW_W_PIN) != 0UL) { s_tAdcCtx.i32CurrWmA = -i32CleanIc; }
        else                                           { s_tAdcCtx.i32CurrWmA =  0L;         }
#else
        /* 单极性正方波模式：当前导通的下桥臂对应相输出 +Ic，其余两相输出 0 */
        s_tAdcCtx.i32CurrUmA = ((u32LowPins & BLDC_LOW_U_PIN) != 0UL) ? i32CleanIc : 0L;
        s_tAdcCtx.i32CurrVmA = ((u32LowPins & BLDC_LOW_V_PIN) != 0UL) ? i32CleanIc : 0L;
        s_tAdcCtx.i32CurrWmA = ((u32LowPins & BLDC_LOW_W_PIN) != 0UL) ? i32CleanIc : 0L;
#endif
    }
}

/**
 * @brief  TIM6 1ms中断定期更新直流母线电压与NTC功率板温度
 * @note   【代码用处】从ADC2的DMA循环缓冲区提取母线分压与NTC分压原始码值，经一阶低通滤波后解算
 *         实时母线电压Vbus(mV)与功率板摄氏温度Temp(°C)。
 *         【应该在哪使用】在 my_bldc_control.c 的 BLDC_CtrlOnTim6UpdateIsr() (TIM6 1ms中断)中调用。
 * @param  无
 * @retval 无
 */
void ADC_DrvProcessRegularTask(void)
{
    uint16_t u16RawVbus  = 0U;
    uint16_t u16RawVtemp = 0U;

    /* 兼容DMA按32位字独立搬运(au32Adc2DmaBuf[0]/[1])或半字打包搬运两种CubeMX配置格式 */
    if (hadc2.DMA_Handle != NULL)
    {
        if (s_tAdcCtx.au32Adc2DmaBuf[1] != 0UL)
        {
            u16RawVbus  = (uint16_t)(s_tAdcCtx.au32Adc2DmaBuf[0] & 0x0FFFU); /* 通道0：母线电压原始码值 */
            u16RawVtemp = (uint16_t)(s_tAdcCtx.au32Adc2DmaBuf[1] & 0x0FFFU); /* 通道1：NTC温度原始码值 */
        }
        else
        {
            u16RawVbus  = (uint16_t)(s_tAdcCtx.au32Adc2DmaBuf[0] & 0x0FFFU);
            u16RawVtemp = (uint16_t)((s_tAdcCtx.au32Adc2DmaBuf[0] >> 16U) & 0x0FFFU);
        }
    }
    else
    {
        u16RawVbus = (uint16_t)(hadc2.Instance->DR & 0x0FFFU); /* 未启用DMA时直接读取规则数据寄存器DR */
    }

    /* 换算实际直流母线电压(mV)：Vbus = Raw * 3300mV * 25(分压比) / 4095 */
    uint32_t u32VbusMv = ((uint32_t)u16RawVbus * (uint32_t)ADC_VREF_MV * ADC_VBUS_DIV_RATIO)
                         / (uint32_t)ADC_FULL_SCALE_MAX;
    /* 换算NTC分压点电压(mV)：Vtemp = Raw * 3300mV / 4095 */
    uint16_t u16TempMv = (uint16_t)(((uint32_t)u16RawVtemp * (uint32_t)ADC_VREF_MV)
                         / (uint32_t)ADC_FULL_SCALE_MAX);

    if (s_tAdcCtx.u32BusVoltMv == 0UL) /* 首次采样直接赋初值，避免从0爬升的滤波延迟 */
    {
        s_tAdcCtx.u32BusVoltMv  = u32VbusMv;
        s_tAdcCtx.u16TempVoltMv = u16TempMv;
    }
    else
    {
        /* 执行 alpha = 1/8 一阶IIR低通滤波抑制电源纹波 */
        s_tAdcCtx.u32BusVoltMv  = ((s_tAdcCtx.u32BusVoltMv * 7UL) + u32VbusMv) >> 3U;
        s_tAdcCtx.u16TempVoltMv = (uint16_t)((((uint32_t)s_tAdcCtx.u16TempVoltMv * 7UL) + u16TempMv) >> 3U);
    }

    /* 根据滤波后的NTC分压值解算实时功率板摄氏温度(°C) */
    s_tAdcCtx.fBoardTempDegC = ADC_PrvCalcNtcTempCelsius(s_tAdcCtx.u16TempVoltMv);
}

/**
 * @brief  同步获取三相方波相电流 (单位：mA)
 * @note   【代码用处】对外提供经过抗凹坑滤波重构后的U/V/W三相实时相电流。
 *         【应该在哪使用】在 main.c 主循环 500us 遥测任务中调用并发送至 VOFA+ 上位机。
 * @param  pi32U: U相电流输出指针 (可传NULL忽略)
 * @param  pi32V: V相电流输出指针 (可传NULL忽略)
 * @param  pi32W: W相电流输出指针 (可传NULL忽略)
 * @retval 无
 */
void ADC_DrvGetPhaseCurrentmA(int32_t *pi32U, int32_t *pi32V, int32_t *pi32W)
{
    if (pi32U != NULL) { *pi32U = s_tAdcCtx.i32CurrUmA; }
    if (pi32V != NULL) { *pi32V = s_tAdcCtx.i32CurrVmA; }
    if (pi32W != NULL) { *pi32W = s_tAdcCtx.i32CurrWmA; }
}

/**
 * @brief  获取可用于电流环PID的平直等效母线回路电流Ic (单位：mA，>= 0)
 * @note   【代码用处】返回经过步进峰值包络与16点滑动平均后的平滑母线电流Ic。
 *         【应该在哪使用】在 main.c 遥测上报以及后续电流闭环PID控制器中作为电流反馈输入调用。
 * @param  无
 * @retval int32_t 等效母线回路电流Ic (单位：mA)
 */
int32_t ADC_DrvGetLoopCurrentIcmA(void)
{
    return s_tAdcCtx.i32LoopCurrIcmA;
}

/**
 * @brief  获取驱动板实时直流母线电压 (单位：mV)
 * @note   【代码用处】读取经过1/8一阶IIR滤波后的母线电压毫伏值（如 24000 表示 24.00V）。
 *         【应该在哪使用】在 main.c 遥测上报或欠压/过压保护逻辑中调用。
 * @param  无
 * @retval uint32_t 直流母线电压 (单位：mV)
 */
uint32_t ADC_DrvGetBusVoltagemV(void)
{
    return s_tAdcCtx.u32BusVoltMv;
}

/**
 * @brief  获取NTC温度传感器滤波后分压值 (单位：mV)
 * @note   【代码用处】读取NTC热敏电阻引脚处的实时模拟分压电压，便于硬件故障诊断。
 *         【应该在哪使用】外部诊断或校准调试时按需调用。
 * @param  无
 * @retval uint16_t NTC分压电压 (单位：mV)
 */
uint16_t ADC_DrvGetTempVoltagemV(void)
{
    return s_tAdcCtx.u16TempVoltMv;
}

/**
 * @brief  获取驱动板当前功率级摄氏温度 (单位：°C)
 * @note   【代码用处】返回根据NTC热敏电阻实时解算的摄氏度温度值。
 *         【应该在哪使用】在 main.c 遥测上报或功率板过温保护逻辑中调用。
 * @param  无
 * @retval float 功率板摄氏温度 (单位：°C)
 */
float ADC_DrvGetTempCelsius(void)
{
    return s_tAdcCtx.fBoardTempDegC;
}

/**
 * @brief  获取规范化U相实时相电流 (单位：mA)
 * @note   【代码用处】直接读取经过抗凹坑包络与方波重构后的U相实时电流值。
 *         【应该在哪使用】需要单独读取U相电流的监控、保护或遥测逻辑中调用。
 * @param  无
 * @retval int32_t U相实时相电流 (单位：mA)
 */
int32_t GET_Iu(void)
{
    return s_tAdcCtx.i32CurrUmA;
}

/**
 * @brief  获取规范化V相实时相电流 (单位：mA)
 * @note   【代码用处】直接读取经过抗凹坑包络与方波重构后的V相实时电流值。
 *         【应该在哪使用】需要单独读取V相电流的监控、保护或遥测逻辑中调用。
 * @param  无
 * @retval int32_t V相实时相电流 (单位：mA)
 */
int32_t GET_Iv(void)
{
    return s_tAdcCtx.i32CurrVmA;
}

/**
 * @brief  获取规范化W相实时相电流 (单位：mA)
 * @note   【代码用处】直接读取经过抗凹坑包络与方波重构后的W相实时电流值。
 *         【应该在哪使用】需要单独读取W相电流的监控、保护或遥测逻辑中调用。
 * @param  无
 * @retval int32_t W相实时相电流 (单位：mA)
 */
int32_t GET_Iw(void)
{
    return s_tAdcCtx.i32CurrWmA;
}

