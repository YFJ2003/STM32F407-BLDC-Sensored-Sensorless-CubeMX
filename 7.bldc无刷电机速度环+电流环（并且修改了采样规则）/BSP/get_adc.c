/**
 ******************************************************************************
 * @file    get_adc.c
 * @author  猴子爱编程
 * @version V9.1.0 (True Step-Peak Envelope & Low-Current Anti-Notch Edition)
 * @date    2026-11-16
 * @brief   支持TIM1_CH4(OC4REF)动态单通道波谷对称采样与全工况无凹坑包络重构的ADC驱动源文件
 * @details
 * ============================================================================
 * 【BLDC 三相电流、母线电压与板载温度完整采样及解算步骤说明】
 * ============================================================================
 *
 * 步骤 1：上电静态高精度 Q8 零偏标定 (ADC_DrvInit -> ADC_DrvCalibrateZeroOffset)
 *   - 在电机未启动、上下桥臂功率MOS管全关断的静态条件下，临时屏蔽 ADC1 的 TIM1_CC4
 *     外部硬件触发并配置 JSQR 为三相扫描模式 (IN8 -> IN6 -> IN3)，切换为软件触发 (JSWSTART)；
 *   - 连续触发 32 次预热采样并丢弃（排空内部采样保持电容残留电荷），随后连续采集
 *     256 次有效样本直接累加，自然形成 Q8 定点格式零点基准 (LSB * 256，精确到 1/256 LSB)；
 *   - 校验零点是否落在合法硬件偏置窗口 [1350, 1750] LSB 内（理论 1.25V 对应 1551 LSB），
 *     校验通过后恢复 TIM1_CC4 上升沿硬件触发并开启 JEOC 注入转换完成中断。
 *
 * 步骤 2：TIM1_CH4 (OC4REF) 20kHz 跨波谷中心对称硬件触发（主动单通道 / 被动三通道自适应）
 *   - TIM1 工作于 20kHz 中心对齐模式 (ARR = 4199)，上桥臂 PWM 导通脉冲的正中心位于
 *     计数器波谷 CNT = 0 处（此时上管完全导通稳定，远离功率管开关边沿振铃噪声）；
 *   - 【主动 PWM 驱动模式】：仅对当前下桥臂恒通相 (PB13=IN8 / PB14=IN6 / PB15=IN3) 执行
 *     单通道注入转换 (JL=0, 结果存入 JDR1)。单通道总转换耗时仅 120 TIM1 ticks (0.71us)，
 *     配置 CCR4 = 60 使采样窗口严格以 CNT = 0 为中心左右对称（前 60 ticks 在下降沿，
 *     后 60 ticks 在上升沿）；
 *   - 【被动滑行 / CCR=0 模式】：连续 2 拍确认非主动驱动后切回三通道扫描模式 (JL=2, CCR4 = 180)，
 *     同步采集三相采样电阻上的感应电流，同时免疫换相期间 3us 死区导致的单拍 CCR=0 假象。
 *
 * 步骤 3：Q8 零点扣除、静态底噪死区抑制与毫安物理量定点换算
 *   - 主动模式下读取 JDR1 原始 12 位码值，扣除对应导通相四舍五入后的上电 Q8 零偏基准
 *     ((OffsetQ8 + 128) >> 8) 得到净差值 Diff_LSB；
 *   - 对处于 [-2, +2] LSB (约 ±13.4mA) 以内的微小波动执行死区归零，彻底消除静止态底噪；
 *   - 根据 20mΩ 采样电阻与 6 倍运放增益，通过定点公式 (Diff_LSB * 6875) >> 10 换算为实时相电流(mA)。
 *
 * 步骤 4：60° 换相边界真峰值结算与双向换相隔离
 *   - 每次检测到 60° 步序切换时，先结算刚结束的 60° 扇区内捕获到的最大有效峰值 i32StepMaxMa：
 *     若低于当前包络超过 12mA（真实降流/减载），则按 3:1 权重平滑下调包络；若仅在 12mA
 *     三相硬件容差范围内，则保持平顶不变；
 *   - 随后启动 4~12 个 PWM 周期 (200~600us) 的自适应换相消隐，并丢弃换相前最后一拍未确认
 *     临界样本 (i32PendingSampleMa)，双向隔离换相尖峰。
 *
 * 步骤 5：5 点中值滤波 + 锁峰抗凹坑包络 + 64 点滑动平均 + Q8 精度一阶 IIR 低通
 *   - 先经 5 点中值滤波器剔除连续 2 拍以内的偶发 EMI 尖峰毛刺；
 *   - 在 60° 扇区内部执行“锁峰抗凹坑保持”：上升沿限幅 +10mA/拍 + 1/16 平滑跟进；扇区中点
 *     反电动势峰值引起的电流凹坑期间保持平顶锁定（即使低速触发兜底下垂，下限也严格钳位在
 *     当前扇区已捕获的最高峰值 i32StepMaxMa，绝不跌入波谷）；
 *   - 再依次经过 64 点滑动平均 (3.2ms) 与 Q8 精度一阶 IIR 低通滤波 (alpha = 1/32)，输出平稳无失真
 *     的母线回路电流 Ic 与同源重构的三相标准方波相电流。
 *
 * 步骤 6：ADC2 规则组 + DMA 1ms 周期后台解算母线电压与温度 (ADC_DrvProcessRegularTask)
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
 * @brief  向5点中值窗口推入新样本并返回当前中值滤波结果
 * @note   【代码用处】维护长度为5的滑动历史队列并排序取中间第3个值，可100%滤除连续2个PWM周期的
 *         偶发EMI尖峰毛刺；若窗口刚复位为空(u8MedCnt==0)，首拍直接填满5个位置消除启动滞后。
 *         【应该在哪使用】仅限本文件内部在 ADC_DrvInjectedConvIsr() 中调用。
 * @param  i32NewVal: 最新确认的单拍有效相电流样本 (单位：mA)
 * @retval int32_t 5点中值滤波后的相电流值 (单位：mA)
 */
static int32_t ADC_PrvPushMedian5(int32_t i32NewVal)
{
    if (s_tAdcCtx.u8MedCnt == 0U) /* 若中值窗口处于初始空状态 */
    {
        for (uint8_t i = 0U; i < ADC_MEDIAN_WINDOW_SIZE; i++)
        {
            s_tAdcCtx.ai32MedBuf[i] = i32NewVal;
        }
        s_tAdcCtx.u8MedCnt = 1U;
        return i32NewVal;
    }

    for (uint8_t i = 0U; i < (ADC_MEDIAN_WINDOW_SIZE - 1U); i++) /* 历史样本依次左移滑动 */
    {
        s_tAdcCtx.ai32MedBuf[i] = s_tAdcCtx.ai32MedBuf[i + 1U];
    }
    s_tAdcCtx.ai32MedBuf[ADC_MEDIAN_WINDOW_SIZE - 1U] = i32NewVal; /* 写入最新样本至队尾 */

    if (s_tAdcCtx.u8MedCnt < ADC_MEDIAN_WINDOW_SIZE)
    {
        s_tAdcCtx.u8MedCnt++;
    }

    /* 拷贝5个样本至局部数组并执行快速插入排序取中位数 */
    int32_t ai32Sort[ADC_MEDIAN_WINDOW_SIZE];
    for (uint8_t i = 0U; i < ADC_MEDIAN_WINDOW_SIZE; i++)
    {
        ai32Sort[i] = s_tAdcCtx.ai32MedBuf[i];
    }

    for (uint8_t i = 1U; i < ADC_MEDIAN_WINDOW_SIZE; i++)
    {
        int32_t i32Key = ai32Sort[i];
        uint8_t u8Pos  = i;
        while ((u8Pos > 0U) && (ai32Sort[u8Pos - 1U] > i32Key))
        {
            ai32Sort[u8Pos] = ai32Sort[u8Pos - 1U];
            u8Pos--;
        }
        ai32Sort[u8Pos] = i32Key;
    }

    return ai32Sort[ADC_MEDIAN_WINDOW_SIZE / 2U]; /* 返回排序后的中间值 (索引2) */
}

/**
 * @brief  根据当前下桥臂导通掩码解析目标采样ADC1通道编号及对应Q8零偏基准
 * @note   【代码用处】将导通的PB13/PB14/PB15映射为IN8/IN6/IN3，供单通道动态切换与零点扣除使用。
 *         【应该在哪使用】仅限本文件内部由 ADC_DrvInjectedConvIsr() 调用。
 * @param  u32LowPins: 当前下桥臂GPIO导通引脚掩码
 * @param  pu8Ch: 输出目标ADC1通道编号
 * @param  pu32OffsetQ8: 输出对应相的Q8零偏基准
 * @retval 无
 */
static inline void ADC_PrvSelectPhaseByLowPins(uint32_t u32LowPins, uint8_t *pu8Ch, uint32_t *pu32OffsetQ8)
{
    if ((u32LowPins & BLDC_LOW_U_PIN) != 0UL)
    {
        *pu8Ch        = ADC_CH_PHASE_U;
        *pu32OffsetQ8 = s_tAdcCtx.u32OffsetQ8_U;
    }
    else if ((u32LowPins & BLDC_LOW_V_PIN) != 0UL)
    {
        *pu8Ch        = ADC_CH_PHASE_V;
        *pu32OffsetQ8 = s_tAdcCtx.u32OffsetQ8_V;
    }
    else
    {
        *pu8Ch        = ADC_CH_PHASE_W;
        *pu32OffsetQ8 = s_tAdcCtx.u32OffsetQ8_W;
    }
}

/**
 * @brief  计算主动单通道模式下的波谷对称触发点CCR4（兼容极窄PWM脉冲）
 * @note   【代码用处】常规占空比下返回60(120 ticks窗口中心)；当CCR<80时适当下调防止采样滑出导通脉冲。
 *         【应该在哪使用】仅限本文件内部由 ADC_DrvInjectedConvIsr() 调用。
 * @param  u32CurrCcr: 当前生效的上桥臂PWM比较值CCR
 * @retval uint16_t 适配单通道采样的TIM1->CCR4触发点
 */
static inline uint16_t ADC_PrvCalcSingleChCcr4(uint32_t u32CurrCcr)
{
    if ((u32CurrCcr > 0UL) && (u32CurrCcr < (uint32_t)BLDC_ADC_TRIG_SAFE_MIN_CCR))
    {
        return (u32CurrCcr > 20UL) ? (uint16_t)(u32CurrCcr - 15UL) : 10U;
    }
    return BLDC_ADC_TRIG_SYMMETRIC_CCR4;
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
 * @brief  根据当前转速计算低速扇区内向扇区峰值看齐的兜底下垂分频周期（20kHz PWM基准）
 * @note   【代码用处】当电机处于低速状态（单步超过4ms/80个PWM周期）且新降流后的扇区峰值低于旧包络时，
 *         提供平滑下垂分频使包络逐步收敛至当前扇区最高峰值 i32StepMaxMa。
 *         【应该在哪使用】仅限本文件内部在 ADC_DrvInjectedConvIsr() 步内采样超过80点时调用。
 * @param  无
 * @retval uint16_t 每次包络减1mA所需等待的PWM周期数 (2 ~ 12)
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
    uint32_t u32Divisor          = u32PwmCyclesPerStep / 25UL;

    if (u32Divisor < 2U) /* 下限钳位为2个PWM周期 */
    {
        u32Divisor = 2U;
    }
    else if (u32Divisor > 12U) /* 上限钳位为12个PWM周期，保证低速降流响应敏捷 */
    {
        u32Divisor = 12U;
    }
    return (uint16_t)u32Divisor;
}

/**
 * @brief  清空全部电流滤波器状态与输出缓存
 * @note   【代码用处】将中值窗口、步进峰值包络、64点滑动平均队列、Q8-IIR状态及输出变量全部归零。
 *         【应该在哪使用】仅限本文件内部在 ADC_DrvInit() 上电初始化时调用。
 * @param  无
 * @retval 无
 */
static void ADC_PrvResetCurrentFilters(void)
{
    for (uint8_t i = 0U; i < ADC_AVG_WINDOW_SIZE; i++) /* 清空64点滑动平均环形缓冲区 */
    {
        s_tAdcCtx.ai32AvgWin[i] = 0L;
    }
    for (uint8_t i = 0U; i < ADC_MEDIAN_WINDOW_SIZE; i++) /* 清空5点中值窗口 */
    {
        s_tAdcCtx.ai32MedBuf[i] = 0L;
    }
    s_tAdcCtx.bSingleChMode       = false;          /* 默认初始化为三通道扫描模式 */
    s_tAdcCtx.u8ConfiguredCh      = ADC_CH_PHASE_U; /* 默认通道记录为U相 */
    s_tAdcCtx.u8InactiveCnt       = 0U;             /* 非主动驱动消抖计数归零 */
    s_tAdcCtx.u8MedCnt            = 0U;             /* 中值有效样本数归零 */
    s_tAdcCtx.i32EnvHoldMa        = 0L;             /* 抗凹坑上包络保持值归零 */
    s_tAdcCtx.i32StepMaxMa        = 0L;             /* 步内最大峰值归零 */
    s_tAdcCtx.u16StepValidSamples = 0U;             /* 步内有效样本计数归零 */
    s_tAdcCtx.u16DroopTickCnt     = 0U;             /* 低速兜底下垂分频计数归零 */
    s_tAdcCtx.u8WinIdx            = 0U;             /* 滑动窗口写索引归零 */
    s_tAdcCtx.bWinFull            = false;          /* 滑动窗口满标志清除 */
    s_tAdcCtx.i32LoopCurrQ8       = 0L;             /* Q8定点IIR滤波累加器归零 */
    s_tAdcCtx.u8BlankingCnt       = 0U;             /* 换相消隐倒计时归零 */
    s_tAdcCtx.u8LastActiveStep    = 0U;             /* 上一拍步序归零 */
    s_tAdcCtx.u32LastLowPins      = 0UL;            /* 上一拍下桥臂掩码归零 */
    s_tAdcCtx.i32PendingSampleMa  = 0L;             /* 延迟1拍候选样本归零 */
    s_tAdcCtx.bPendingValid       = false;          /* 候选样本有效标志清除 */
    s_tAdcCtx.i32CurrUmA          = 0L;             /* 对外输出U相电流归零 */
    s_tAdcCtx.i32CurrVmA          = 0L;             /* 对外输出V相电流归零 */
    s_tAdcCtx.i32CurrWmA          = 0L;             /* 对外输出W相电流归零 */
    s_tAdcCtx.i32LoopCurrIcmA     = 0L;             /* 对外输出回路电流Ic归零 */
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
 * @note   【代码用处】在功率管全关断状态下，自动配置三通道扫描序列完成32次预热+256次软件触发采样，
 *         同步标定U/V/W三相运放偏置零点。标定完成后置于三通道待机模式等待运行切换。
 *         【应该在哪使用】在 ADC_DrvInit() 初始化阶段自动调用，也可在电机确认停机时手动重校准。
 * @param  无
 * @retval 无
 */
void ADC_DrvCalibrateZeroOffset(void)
{
    __HAL_ADC_ENABLE(&hadc1); /* 确保ADC1外设已上电使能 */
    for (volatile uint32_t d = 0UL; d < 10000UL; d++) { __NOP(); } /* 短暂延时等待ADC内部模拟基准稳定 */

    /* 备份CR2外部注入触发配置(TIM1_CC4上升沿)，临时切换为软件触发模式，并装载三通道扫描序列 */
    uint32_t u32JextBackup = hadc1.Instance->CR2 & (ADC_CR2_JEXTEN | ADC_CR2_JEXTSEL);
    hadc1.Instance->CR2   &= ~(ADC_CR2_JEXTEN | ADC_CR2_JEXTSEL);
    hadc1.Instance->JSQR   = ADC_JSQR_SCAN3_UVW;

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

    /* 标定结束后初始处于停机被动模式，保持三通道扫描序列与CCR4=180并恢复TIM1_CC4触发 */
    hadc1.Instance->JSQR     = ADC_JSQR_SCAN3_UVW;
    s_tAdcCtx.bSingleChMode  = false;
    s_tAdcCtx.u8ConfiguredCh = ADC_CH_PHASE_U;
    TIM1->CCR4               = BLDC_ADC_TRIG_SCAN3_CCR4;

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
 * @brief  ADC1注入组转换完成中断回调（20kHz动态单通道波谷对称采样 + 真峰值包络平滑 + 方波重构）
 * @note   【代码用处】主动PWM驱动下对当前下桥臂导通相执行单通道波谷对称采样(CCR4=60, 窗口120 ticks)，
 *         完全以60度扇区真峰值作为包络基准，消除小电流闭环调节时的平底凹坑失真。
 *         【应该在哪使用】在 main.c 的 HAL_ADCEx_InjectedConvCpltCallback() 中当 hadc->Instance == ADC1 时调用。
 * @param  无
 * @retval 无
 */
void ADC_DrvInjectedConvIsr(void)
{
    /* ==================== 1. 判定主动PWM驱动模式 vs 被动/零占空比模式 ==================== */
    bool     bDriverEnabled = ((BLDC_SD_PORT->ODR & BLDC_SD_PIN) != 0UL); /* 检查PF10驱动使能脚是否为高电平 */
    uint8_t  u8CurrStep     = BLDC_CtrlGetActiveStep();                   /* 获取当前导通步序(1~6，0为全关断) */
    uint32_t u32LowPins     = BLDC_LOW_PORT->ODR & BLDC_LOW_ALL_PINS;     /* 读取当前导通的下桥臂引脚掩码 */
    uint32_t u32CurrCcr     = TIM1->CCR1 | TIM1->CCR2 | TIM1->CCR3;       /* 读取当前生效的上桥臂PWM比较值 */
    bool     bActiveDriven  = (bDriverEnabled && (u8CurrStep != 0U) && (u32LowPins != 0UL) && (u32CurrCcr > 0UL));

    if (!bActiveDriven)
    {
        /* 连续确认消抖：若驱动仍使能且步序有效，仅因换相3us死区导致单拍CCR=0，直接保持原输出不复位滤波器 */
        if (bDriverEnabled && (u8CurrStep != 0U) && (s_tAdcCtx.u8InactiveCnt < ADC_INACTIVE_DEBOUNCE_CYCLES))
        {
            s_tAdcCtx.u8InactiveCnt++;
            return;
        }

        /* 确认进入被动自由滑行 / CCR=0 / 手拨转子模式：复位主动包络与平滑滤波器状态 */
        s_tAdcCtx.i32EnvHoldMa        = 0L;
        s_tAdcCtx.i32StepMaxMa        = 0L;
        s_tAdcCtx.u16StepValidSamples = 0U;
        s_tAdcCtx.u16DroopTickCnt     = 0U;
        s_tAdcCtx.bPendingValid       = false;
        s_tAdcCtx.u8MedCnt            = 0U;
        s_tAdcCtx.u8WinIdx            = 0U;
        s_tAdcCtx.bWinFull            = false;
        s_tAdcCtx.i32LoopCurrQ8       = 0L;
        s_tAdcCtx.u8LastActiveStep    = 0U;
        s_tAdcCtx.u32LastLowPins      = 0UL;

        /* 若刚从主动单通道模式退出，先切回三通道扫描序列并等待下一拍50us后读取完整三相数据 */
        if (s_tAdcCtx.bSingleChMode)
        {
            hadc1.Instance->JSQR    = ADC_JSQR_SCAN3_UVW;
            TIM1->CCR4              = BLDC_ADC_TRIG_SCAN3_CCR4;
            s_tAdcCtx.bSingleChMode = false;
            return;
        }

        /* 读取三通道扫描结果 JDR1(U)、JDR2(V)、JDR3(W) */
        uint16_t u16RawU = (uint16_t)(hadc1.Instance->JDR1 & 0x0FFFU);
        uint16_t u16RawV = (uint16_t)(hadc1.Instance->JDR2 & 0x0FFFU);
        uint16_t u16RawW = (uint16_t)(hadc1.Instance->JDR3 & 0x0FFFU);

        if ((u16RawU == 0U) && (u16RawV == 0U) && (u16RawW == 0U))
        {
            return;
        }

        int32_t i32DiffU = (int32_t)u16RawU - (int32_t)((s_tAdcCtx.u32OffsetQ8_U + 128UL) >> 8U);
        int32_t i32DiffV = (int32_t)u16RawV - (int32_t)((s_tAdcCtx.u32OffsetQ8_V + 128UL) >> 8U);
        int32_t i32DiffW = (int32_t)u16RawW - (int32_t)((s_tAdcCtx.u32OffsetQ8_W + 128UL) >> 8U);

        if ((i32DiffU >= -ADC_ZERO_DEADBAND_LSB) && (i32DiffU <= ADC_ZERO_DEADBAND_LSB)) { i32DiffU = 0L; }
        if ((i32DiffV >= -ADC_ZERO_DEADBAND_LSB) && (i32DiffV <= ADC_ZERO_DEADBAND_LSB)) { i32DiffV = 0L; }
        if ((i32DiffW >= -ADC_ZERO_DEADBAND_LSB) && (i32DiffW <= ADC_ZERO_DEADBAND_LSB)) { i32DiffW = 0L; }

        int32_t i32MeasUmA = (i32DiffU * ADC_CURR_SCALE_NUM) >> ADC_CURR_SCALE_SHIFT;
        int32_t i32MeasVmA = (i32DiffV * ADC_CURR_SCALE_NUM) >> ADC_CURR_SCALE_SHIFT;
        int32_t i32MeasWmA = (i32DiffW * ADC_CURR_SCALE_NUM) >> ADC_CURR_SCALE_SHIFT;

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

    s_tAdcCtx.u8InactiveCnt = 0U; /* 处于主动驱动状态，清零非主动消抖计数器 */

    /* ==================== 2. 解析当前导通下桥臂对应的目标采样通道与Q8零偏 ==================== */
    uint8_t  u8TargetCh        = ADC_CH_PHASE_U;
    uint32_t u32TargetOffsetQ8 = s_tAdcCtx.u32OffsetQ8_U;
    ADC_PrvSelectPhaseByLowPins(u32LowPins, &u8TargetCh, &u32TargetOffsetQ8);

    /* ==================== 3. 60度换相边界：结算上一步真峰值包络并开启新步消隐 ==================== */
    if ((u8CurrStep != s_tAdcCtx.u8LastActiveStep) || (u32LowPins != s_tAdcCtx.u32LastLowPins))
    {
        /* 结算刚结束的60度扇区真峰值：若低于当前包络超过12mA(真实降流/减载)，按3:1权重平滑下调；
         * 若差值在12mA以内（三相硬件增益微小容差），则保持包络平顶不动，避免换相步间轻微台阶 */
        if ((s_tAdcCtx.u16StepValidSamples >= 2U) && (s_tAdcCtx.i32StepMaxMa > 0L))
        {
            if ((s_tAdcCtx.i32EnvHoldMa - s_tAdcCtx.i32StepMaxMa) > ADC_ENV_PHASE_TOL_MA)
            {
                s_tAdcCtx.i32EnvHoldMa = ((s_tAdcCtx.i32EnvHoldMa * 3L) + s_tAdcCtx.i32StepMaxMa + 2L) >> 2U;
            }
        }

        s_tAdcCtx.i32StepMaxMa        = 0L;                            /* 清零新60度步序的峰值记录 */
        s_tAdcCtx.u16StepValidSamples = 0U;                            /* 清零新60度步序的有效样本计数 */
        s_tAdcCtx.u16DroopTickCnt     = 0U;                            /* 清零低速兜底下垂计数 */
        s_tAdcCtx.u8LastActiveStep    = u8CurrStep;                    /* 更新当前导通步序记录 */
        s_tAdcCtx.u32LastLowPins      = u32LowPins;                    /* 更新当前下桥臂导通掩码记录 */
        s_tAdcCtx.bPendingValid       = false;                         /* 丢弃换相前最后一拍未确认的临界样本 */
        s_tAdcCtx.u8BlankingCnt       = ADC_PrvCalcAdaptiveBlanking(); /* 装载转速自适应换相消隐周期数 */
    }
    else if (s_tAdcCtx.u8BlankingCnt > 0U) /* 若仍处于换相后的消隐期内 */
    {
        s_tAdcCtx.u8BlankingCnt--; /* 递减消隐倒计时，期间维持原包络输出不变 */
    }
    else if (s_tAdcCtx.bSingleChMode && (s_tAdcCtx.u8ConfiguredCh == u8TargetCh))
    {
        /* ==================== 4. 读取当前导通相单通道转换结果(JDR1)并换算为mA ==================== */
        uint16_t u16RawActive = (uint16_t)(hadc1.Instance->JDR1 & 0x0FFFU);
        if (u16RawActive > 0U)
        {
            /* +128UL实现Q8定点数右移8位时的四舍五入，消除定点截断带来的0.5 LSB系统偏差 */
            int32_t i32DiffActive = (int32_t)u16RawActive - (int32_t)((u32TargetOffsetQ8 + 128UL) >> 8U);

            /* 静态零点死区抑制：±2 LSB (约±13.4mA) 以内的微弱运放热噪声直接归零 */
            if ((i32DiffActive >= -ADC_ZERO_DEADBAND_LSB) && (i32DiffActive <= ADC_ZERO_DEADBAND_LSB))
            {
                i32DiffActive = 0L;
            }

            /* 按 (Diff_LSB * 6875) >> 10 定点换算为真实物理相电流(单位：mA) */
            int32_t i32RawActiveMa = (i32DiffActive * ADC_CURR_SCALE_NUM) >> ADC_CURR_SCALE_SHIFT;
            if (i32RawActiveMa < 0L) /* 统一规范化为正极性母线回路电流幅值 */
            {
                i32RawActiveMa = -i32RawActiveMa;
            }

            /* ==================== 5. 延迟1拍确认 + 5点中值 + 步内锁峰抗凹坑保持 ==================== */
            if (s_tAdcCtx.bPendingValid) /* 仅当上一拍样本未紧邻换相边沿（本拍仍未换相）时才确认有效 */
            {
                int32_t i32MedMa = ADC_PrvPushMedian5(s_tAdcCtx.i32PendingSampleMa); /* 5点中值滤除连续2拍内毛刺 */

                /* 更新当前60度换相扇区内的最大有效峰值与有效样本点数 */
                if (i32MedMa > s_tAdcCtx.i32StepMaxMa)
                {
                    s_tAdcCtx.i32StepMaxMa = i32MedMa;
                }
                if (s_tAdcCtx.u16StepValidSamples < 60000U)
                {
                    s_tAdcCtx.u16StepValidSamples++;
                }

                /* 包络更新核心状态机（完全以扇区真峰值为基准，彻底免疫扇区中点反电动势波谷） */
                if (s_tAdcCtx.i32EnvHoldMa == 0L)
                {
                    /* 首次起步：直接对齐当前有效中值电流并初始化滤波状态，消除启动爬升滞后 */
                    s_tAdcCtx.i32EnvHoldMa  = i32MedMa;
                    s_tAdcCtx.i32StepMaxMa  = i32MedMa;
                    s_tAdcCtx.i32LoopCurrQ8 = (i32MedMa << 8U);
                }
                else if (i32MedMa >= s_tAdcCtx.i32EnvHoldMa)
                {
                    /* 上升沿：限制单拍最大跃升(+10mA/50us)抑制相间波动，并以 1/16 四舍五入一阶IIR平滑跟进 */
                    int32_t i32CappedUp = (i32MedMa > (s_tAdcCtx.i32EnvHoldMa + ADC_ENV_UP_SLEW_MAX_MA))
                                          ? (s_tAdcCtx.i32EnvHoldMa + ADC_ENV_UP_SLEW_MAX_MA)
                                          : i32MedMa;
                    s_tAdcCtx.i32EnvHoldMa    = ((s_tAdcCtx.i32EnvHoldMa * 15L) + i32CappedUp + 8L) >> 4U;
                    s_tAdcCtx.u16DroopTickCnt = 0U;
                }
                else if ((s_tAdcCtx.u16StepValidSamples > ADC_DROOP_START_SAMPLES) &&
                         ((s_tAdcCtx.i32EnvHoldMa - s_tAdcCtx.i32StepMaxMa) > ADC_ENV_PHASE_TOL_MA))
                {
                    /* 低速工况(单步超过4ms)且新降流后本扇区峰值确实低于旧包络时，
                     * 仅向本扇区已捕获的最高峰值 i32StepMaxMa 缓慢收敛，绝不跌入反电动势中点波谷 */
                    uint16_t u16Div = ADC_PrvCalcDroopDivisor();
                    s_tAdcCtx.u16DroopTickCnt++;
                    if (s_tAdcCtx.u16DroopTickCnt >= u16Div)
                    {
                        s_tAdcCtx.u16DroopTickCnt = 0U;
                        if (s_tAdcCtx.i32EnvHoldMa > s_tAdcCtx.i32StepMaxMa)
                        {
                            s_tAdcCtx.i32EnvHoldMa--;
                        }
                    }
                }

                /* ==================== 6. 64点滑动平均 + Q8精度一阶IIR低通滤波 ==================== */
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
                int32_t i32AvgMa = i32Sum / (int32_t)u8Cnt;

                /* 使用Q8定点格式执行 alpha = 1/32 一阶IIR滤波，彻底消除整数移位截断死区 */
                if (s_tAdcCtx.i32LoopCurrQ8 == 0L)
                {
                    s_tAdcCtx.i32LoopCurrQ8 = (i32AvgMa << 8U);
                }
                else
                {
                    s_tAdcCtx.i32LoopCurrQ8 += (((i32AvgMa << 8U) - s_tAdcCtx.i32LoopCurrQ8) >> ADC_LOOP_IIR_SHIFT);
                }
                s_tAdcCtx.i32LoopCurrIcmA = (s_tAdcCtx.i32LoopCurrQ8 + 128L) >> 8U; /* 四舍五入还原为平滑回路电流Ic */
            }

            s_tAdcCtx.i32PendingSampleMa = i32RawActiveMa; /* 暂存本拍样本，留待下一拍确认未发生换相后再入队 */
            s_tAdcCtx.bPendingValid      = true;
        }
    }

    /* ==================== 7. 同源重构纯粹三相方波相电流 ==================== */
    {
        int32_t i32CleanIc = s_tAdcCtx.i32LoopCurrIcmA; /* 取高度平直的回路电流Ic作为方波幅值基准 */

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

    /* ==================== 8. 中断末尾安全更新下一拍的单通道JSQR与CCR4触发点 ==================== */
    /* 此时本次ADC注入转换已彻底完成，距离下一个波谷触发约49us，更新JSQR无任何硬件竞争风险 */
    hadc1.Instance->JSQR     = ADC_JSQR_SINGLE_CH(u8TargetCh);
    s_tAdcCtx.u8ConfiguredCh = u8TargetCh;
    s_tAdcCtx.bSingleChMode  = true;
    TIM1->CCR4               = ADC_PrvCalcSingleChCcr4(u32CurrCcr);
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
 * @note   【代码用处】返回经过多级平滑滤波后的母线电流Ic。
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

