/**
 ******************************************************************************
 * @file    get_adc.c
 * @author  猴子爱编程
 * @version V10.1.0 (Full-Speed Flat-Top Square Wave & Low-Latency Edition)
 * @date    2026-12-01
 * @brief   支持TIM1_CH4(OC4REF)动态单通道波谷对称采样与全速段抗凹坑方波重构的ADC驱动源文件
 * @note    编码格式：UTF-8（ARM Compiler 5 严格零警告版本）
 *          模块功能：
 *          1. 上电静态256点Q8定点零偏校准（排除功率管微弱偏置误差）；
 *          2. TIM1_CH4 (OC4REF) 20kHz跨波谷中心对称触发，动态切换U/V/W导通相单通道注入采样；
 *          3. 区分正常旋转(Speed > 50 RPM)与真堵转(Speed <= 50 RPM)：低速正常旋转时即使单步超过
 *             2ms也严格保持60°扇区真峰值不衰减，仅在60°换相边界结算，消除低速波形凹坑；
 *          4. 3点排序网络中值 + 双向快速包络 + 8点O(1)均线 + 变步长Q8-IIR，保持<0.35ms低延迟；
 *          5. TIM6 1ms中断后台解算ADC2 DMA母线电压与NTC温度。
 ******************************************************************************
 */

#include "get_adc.h"         /* 引入本模块头文件（宏定义、上下文结构体与接口声明） */
#include "My_Sensorless.h"   /* 引入无感转速与单步周期查询接口 SL_DrvGetSpeedRpm / SL_DrvGetAvgStepMs */
#include "my_bldc_control.h" /* 引入BLDC控制层引脚宏及当前导通步序查询接口 BLDC_CtrlGetActiveStep() */
#include <math.h>            /* 引入标准数学库 logf()，用于NTC热敏电阻B值方程对数温度解算 */

static AdcDrvCtx_t s_tAdcCtx = {0}; /* 定义模块私有ADC运行上下文静态实例，上电自动清零 */

/* 内部辅助宏：两整数比较交换，用于3元素无循环排序网络 */
#define ADC_SWAP_I32(a, b) do { if ((a) > (b)) { int32_t t = (a); (a) = (b); (b) = t; } } while (0)

/* ======================== 内部静态滤波与校准算法函数 ====================== */

/**
 * @brief  向3点中值窗口推入新样本并返回当前中值滤波结果（3次比较交换排序网络）
 * @caller 被 ADC_DrvInjectedConvIsr() 调用，用于滤除单周期PWM开关耦合尖峰毛刺。
 * @param  i32NewVal: 最新确认的单拍有效相电流样本 (单位：mA)
 * @retval int32_t 3点中值滤波后的相电流值 (单位：mA)
 */
static inline int32_t ADC_PrvPushMedian3(int32_t i32NewVal)
{
    if (s_tAdcCtx.u8MedCnt == 0U) /* 若中值窗口处于初始空状态，直接填满消除启动滞后 */
    {
        s_tAdcCtx.ai32MedBuf[0] = i32NewVal;
        s_tAdcCtx.ai32MedBuf[1] = i32NewVal;
        s_tAdcCtx.ai32MedBuf[2] = i32NewVal;
        s_tAdcCtx.u8MedCnt      = 1U;
        return i32NewVal;
    }

    /* 历史样本左移滑动并写入最新样本至队尾 */
    s_tAdcCtx.ai32MedBuf[0] = s_tAdcCtx.ai32MedBuf[1];
    s_tAdcCtx.ai32MedBuf[1] = s_tAdcCtx.ai32MedBuf[2];
    s_tAdcCtx.ai32MedBuf[2] = i32NewVal;

    /* 拷贝至寄存器局部变量，通过3步排序网络直接求出3元素中位数 d1 */
    int32_t d0 = s_tAdcCtx.ai32MedBuf[0];
    int32_t d1 = s_tAdcCtx.ai32MedBuf[1];
    int32_t d2 = s_tAdcCtx.ai32MedBuf[2];

    ADC_SWAP_I32(d0, d1);
    ADC_SWAP_I32(d1, d2);
    ADC_SWAP_I32(d0, d1);

    return d1; /* 返回排序后的中间第2个值 */
}

/**
 * @brief  根据当前下桥臂导通掩码解析目标采样ADC1通道编号及对应Q8零偏基准
 * @caller 被 ADC_DrvInjectedConvIsr() 调用。
 * @param  u32LowPins: 当前下桥臂GPIO导通引脚掩码 (PB13/PB14/PB15)
 * @param  pu8Ch: 输出目标ADC1通道编号 (8/6/3)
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
 * @caller 被 ADC_DrvInjectedConvIsr() 调用。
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
 * @brief  根据无感模块解算的实时机械转速与单步耗时动态计算60度换相后的最佳消隐PWM周期数
 * @note   保证高速下消隐窗口不超过当前单步周期数的 1/3，确保每步至少保留 2/3 有效采样区。
 * @caller 被 ADC_DrvInjectedConvIsr() 在检测到换相步序变化时调用。
 * @param  无
 * @retval uint8_t 需要跳过的PWM周期数
 */
static uint8_t ADC_PrvCalcAdaptiveBlanking(void)
{
    float   fRpm    = SL_DrvGetSpeedRpm();
    float   fStepMs = SL_DrvGetAvgStepMs();
    uint8_t u8Blank;

    if (fRpm <= 1000.0f)
    {
        u8Blank = ADC_BLANKING_MIN_CYCLES; /* 4 cycles = 200us */
    }
    else if (fRpm >= 3500.0f)
    {
        u8Blank = ADC_BLANKING_MAX_CYCLES; /* 8 cycles = 400us */
    }
    else
    {
        float fRatio = (fRpm - 1000.0f) / 2500.0f;
        float fSpan  = (float)(ADC_BLANKING_MAX_CYCLES - ADC_BLANKING_MIN_CYCLES);
        u8Blank = (uint8_t)((float)ADC_BLANKING_MIN_CYCLES + (fRatio * fSpan));
    }

    /* 高速动态上限钳位：消隐期不超过当前单步总PWM周期数的1/3 */
    if (fStepMs > 0.1f)
    {
        uint32_t u32StepCycles = (uint32_t)(fStepMs * 20.0f); /* 20kHz载波每ms包含20个PWM周期 */
        uint8_t  u8MaxAllowed  = (uint8_t)(u32StepCycles / 3UL);
        if (u8MaxAllowed < 2U)
        {
            u8MaxAllowed = 2U;
        }
        if (u8Blank > u8MaxAllowed)
        {
            u8Blank = u8MaxAllowed;
        }
    }

    return u8Blank;
}

/**
 * @brief  清空全部电流滤波器状态与输出缓存
 * @caller 被 ADC_DrvInit() 调用。
 * @param  无
 * @retval 无
 */
static void ADC_PrvResetCurrentFilters(void)
{
    for (uint8_t i = 0U; i < ADC_AVG_WINDOW_SIZE; i++)
    {
        s_tAdcCtx.ai32AvgWin[i] = 0L;
    }
    for (uint8_t i = 0U; i < ADC_MEDIAN_WINDOW_SIZE; i++)
    {
        s_tAdcCtx.ai32MedBuf[i] = 0L;
    }
    s_tAdcCtx.bSingleChMode       = false;
    s_tAdcCtx.u8ConfiguredCh      = ADC_CH_PHASE_U;
    s_tAdcCtx.u8InactiveCnt       = 0U;
    s_tAdcCtx.u8MedCnt            = 0U;
    s_tAdcCtx.i32EnvHoldMa        = 0L;
    s_tAdcCtx.i32StepMaxMa        = 0L;
    s_tAdcCtx.i32SubWinMaxMa      = 0L;
    s_tAdcCtx.u16SubWinSamples    = 0U;
    s_tAdcCtx.u16StepValidSamples = 0U;
    s_tAdcCtx.i32AvgSumMa         = 0L;
    s_tAdcCtx.u8WinIdx            = 0U;
    s_tAdcCtx.bWinFull            = false;
    s_tAdcCtx.i32LoopCurrQ8       = 0L;
    s_tAdcCtx.u16LastTempMv       = 0U;
    s_tAdcCtx.u8BlankingCnt       = 0U;
    s_tAdcCtx.u8LastActiveStep    = 0U;
    s_tAdcCtx.u32LastLowPins      = 0UL;
    s_tAdcCtx.i32PendingSampleMa  = 0L;
    s_tAdcCtx.bPendingValid       = false;
    s_tAdcCtx.i32CurrUmA          = 0L;
    s_tAdcCtx.i32CurrVmA          = 0L;
    s_tAdcCtx.i32CurrWmA          = 0L;
    s_tAdcCtx.i32LoopCurrIcmA     = 0L;
}

/**
 * @brief  校验上电校准零点是否在合法区间(1350~1750 LSB)，返回Q8定点格式(LSB * 256)
 * @caller 被 ADC_DrvCalibrateZeroOffset() 调用。
 * @param  u32OffsetQ8: 256次有效采样累加得到的Q8定点零点值
 * @retval uint32_t 校验通过或安全回退后的Q8定点零点值
 */
static uint32_t ADC_PrvValidateOffsetQ8(uint32_t u32OffsetQ8)
{
    uint16_t u16Lsb = (uint16_t)(u32OffsetQ8 >> 8U);
    if ((u16Lsb >= ADC_OFFSET_MIN_VALID) && (u16Lsb <= ADC_OFFSET_MAX_VALID))
    {
        return u32OffsetQ8;
    }
    return ((uint32_t)ADC_DEFAULT_OFFSET_LSB << 8U);
}

/**
 * @brief  根据NTC热敏电阻分压值(mV)解算摄氏度温度(°C)
 * @caller 被 ADC_DrvProcessRegularTask() 在分压值变化时调用。
 * @param  u16TempMv: 滤波后的NTC分压点电压 (单位：mV)
 * @retval float 功率板摄氏温度 (单位：°C，异常时返回25.0°C)
 */
static float ADC_PrvCalcNtcTempCelsius(uint16_t u16TempMv)
{
    if ((u16TempMv < 50U) || (u16TempMv >= 3250U))
    {
        return 25.0f;
    }

    float fRtKohm = 4.7f * ((float)(3300U - u16TempMv)) / ((float)u16TempMv);
    float fInvT   = (1.0f / 298.15f) + (logf(fRtKohm / 10.0f) / 3380.0f);
    return (1.0f / fInvT) - 273.15f;
}

/* ======================== 对外接口实现 =================================== */

/**
 * @brief  执行256点高精度Q8静态零偏标定
 * @details 在功率桥全关断静态条件下完成32次预热与256次三通道软件注入转换，锁存U/V/W零偏基准。
 * @caller 被 ADC_DrvInit() 调用，也可在停机状态下手动调用重校准。
 * @param  无
 * @retval 无
 */
void ADC_DrvCalibrateZeroOffset(void)
{
    __HAL_ADC_ENABLE(&hadc1);
    for (volatile uint32_t d = 0UL; d < 10000UL; d++) { __NOP(); }

    uint32_t u32JextBackup = hadc1.Instance->CR2 & (ADC_CR2_JEXTEN | ADC_CR2_JEXTSEL);
    hadc1.Instance->CR2   &= ~(ADC_CR2_JEXTEN | ADC_CR2_JEXTSEL);
    hadc1.Instance->JSQR   = ADC_JSQR_SCAN3_UVW;

    uint32_t u32SumU     = 0UL;
    uint32_t u32SumV     = 0UL;
    uint32_t u32SumW     = 0UL;
    uint16_t u16ValidCnt = 0U;

    for (uint16_t i = 0U; i < (ADC_WARMUP_SAMPLES + ADC_CALIB_SAMPLES); i++)
    {
        __HAL_ADC_CLEAR_FLAG(&hadc1, ADC_FLAG_JEOC | ADC_FLAG_JSTRT);
        hadc1.Instance->CR2 |= ADC_CR2_JSWSTART;

        uint32_t u32Timeout = 6000UL;
        while (((hadc1.Instance->SR & ADC_SR_JEOC) == 0UL) && (u32Timeout > 0UL))
        {
            u32Timeout--;
        }

        if (u32Timeout > 0UL)
        {
            uint16_t u16U = (uint16_t)(hadc1.Instance->JDR1 & 0x0FFFU);
            uint16_t u16V = (uint16_t)(hadc1.Instance->JDR2 & 0x0FFFU);
            uint16_t u16W = (uint16_t)(hadc1.Instance->JDR3 & 0x0FFFU);

            if (i >= ADC_WARMUP_SAMPLES)
            {
                u32SumU += u16U;
                u32SumV += u16V;
                u32SumW += u16W;
                u16ValidCnt++;
            }
        }
    }

    if (u16ValidCnt == ADC_CALIB_SAMPLES)
    {
        s_tAdcCtx.u32OffsetQ8_U = ADC_PrvValidateOffsetQ8(u32SumU);
        s_tAdcCtx.u32OffsetQ8_V = ADC_PrvValidateOffsetQ8(u32SumV);
        s_tAdcCtx.u32OffsetQ8_W = ADC_PrvValidateOffsetQ8(u32SumW);
        s_tAdcCtx.bCalibDone    = true;
    }

    hadc1.Instance->JSQR     = ADC_JSQR_SCAN3_UVW;
    s_tAdcCtx.bSingleChMode  = false;
    s_tAdcCtx.u8ConfiguredCh = ADC_CH_PHASE_U;
    TIM1->CCR4               = BLDC_ADC_TRIG_SCAN3_CCR4;

    __HAL_ADC_CLEAR_FLAG(&hadc1, ADC_FLAG_JEOC | ADC_FLAG_JSTRT);
    MODIFY_REG(hadc1.Instance->CR2, ADC_CR2_JEXTEN | ADC_CR2_JEXTSEL, u32JextBackup);
}

/**
 * @brief  初始化ADC1注入组中断与ADC2规则组循环DMA采样
 * @caller 在 main.c 的 USER CODE BEGIN 2 中紧跟 BLDC_CtrlInit() 调用。
 * @param  无
 * @retval 无
 */
void ADC_DrvInit(void)
{
    s_tAdcCtx.u32OffsetQ8_U  = ((uint32_t)ADC_DEFAULT_OFFSET_LSB << 8U);
    s_tAdcCtx.u32OffsetQ8_V  = ((uint32_t)ADC_DEFAULT_OFFSET_LSB << 8U);
    s_tAdcCtx.u32OffsetQ8_W  = ((uint32_t)ADC_DEFAULT_OFFSET_LSB << 8U);
    s_tAdcCtx.bCalibDone     = false;
    s_tAdcCtx.u32BusVoltMv   = 0UL;
    s_tAdcCtx.u16TempVoltMv  = 0U;
    s_tAdcCtx.fBoardTempDegC = 25.0f;

    ADC_PrvResetCurrentFilters();
    ADC_DrvCalibrateZeroOffset();

    (void)HAL_ADCEx_InjectedStart_IT(&hadc1);

    (void)HAL_ADC_Start_DMA(&hadc2, s_tAdcCtx.au32Adc2DmaBuf, 2UL);
    __HAL_DMA_DISABLE_IT(hadc2.DMA_Handle, DMA_IT_TC | DMA_IT_HT);
}

/**
 * @brief  ADC1注入组转换完成中断回调（20kHz动态单通道波谷对称采样 + 全速段抗凹坑方波重构）
 * @caller 在 main.c 的 HAL_ADCEx_InjectedConvCpltCallback() 中当 hadc->Instance == ADC1 时调用。
 * @param  无
 * @retval 无
 */
void ADC_DrvInjectedConvIsr(void)
{
    /* ==================== 1. 判定主动PWM驱动模式 vs 被动/零占空比模式 ==================== */
    bool     bDriverEnabled = ((BLDC_SD_PORT->ODR & BLDC_SD_PIN) != 0UL);
    uint8_t  u8CurrStep     = BLDC_CtrlGetActiveStep();
    uint32_t u32LowPins     = BLDC_LOW_PORT->ODR & BLDC_LOW_ALL_PINS;
    uint32_t u32CurrCcr     = TIM1->CCR1 | TIM1->CCR2 | TIM1->CCR3;
    bool     bActiveDriven  = (bDriverEnabled && (u8CurrStep != 0U) && (u32LowPins != 0UL) && (u32CurrCcr > 0UL));

    if (!bActiveDriven)
    {
        if (bDriverEnabled && (u8CurrStep != 0U) && (s_tAdcCtx.u8InactiveCnt < ADC_INACTIVE_DEBOUNCE_CYCLES))
        {
            s_tAdcCtx.u8InactiveCnt++;
            return;
        }

        s_tAdcCtx.bPendingValid       = false;
        s_tAdcCtx.i32StepMaxMa        = 0L;
        s_tAdcCtx.i32SubWinMaxMa      = 0L;
        s_tAdcCtx.u16SubWinSamples    = 0U;
        s_tAdcCtx.u16StepValidSamples = 0U;

        if (s_tAdcCtx.bSingleChMode)
        {
            hadc1.Instance->JSQR    = ADC_JSQR_SCAN3_UVW;
            TIM1->CCR4              = BLDC_ADC_TRIG_SCAN3_CCR4;
            s_tAdcCtx.bSingleChMode = false;
            return;
        }

        if (bDriverEnabled)
        {
            s_tAdcCtx.i32EnvHoldMa    >>= 1U;
            s_tAdcCtx.i32LoopCurrQ8   >>= 1U;
            s_tAdcCtx.i32LoopCurrIcmA   = (s_tAdcCtx.i32LoopCurrQ8 + 128L) >> 8U;
            s_tAdcCtx.i32CurrUmA      >>= 1U;
            s_tAdcCtx.i32CurrVmA      >>= 1U;
            s_tAdcCtx.i32CurrWmA      >>= 1U;
            return;
        }

        /* 真正停机(PF10=0)：彻底复位主动包络状态，切换为三通道感应电流观测模式 */
        s_tAdcCtx.i32EnvHoldMa     = 0L;
        s_tAdcCtx.u8MedCnt         = 0U;
        s_tAdcCtx.i32AvgSumMa      = 0L;
        s_tAdcCtx.u8WinIdx         = 0U;
        s_tAdcCtx.bWinFull         = false;
        s_tAdcCtx.i32LoopCurrQ8    = 0L;
        s_tAdcCtx.u8LastActiveStep = 0U;
        s_tAdcCtx.u32LastLowPins   = 0UL;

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

        int32_t i32AbsU = (i32MeasUmA < 0L) ? -i32MeasUmA : i32MeasUmA;
        int32_t i32AbsV = (i32MeasVmA < 0L) ? -i32MeasVmA : i32MeasVmA;
        int32_t i32AbsW = (i32MeasWmA < 0L) ? -i32MeasWmA : i32MeasWmA;

#if (ADC_THREE_PHASE_BIPOLAR_MODE == 1U)
        s_tAdcCtx.i32CurrUmA = (s_tAdcCtx.i32CurrUmA + i32MeasUmA) >> 1U;
        s_tAdcCtx.i32CurrVmA = (s_tAdcCtx.i32CurrVmA + i32MeasVmA) >> 1U;
        s_tAdcCtx.i32CurrWmA = (s_tAdcCtx.i32CurrWmA + i32MeasWmA) >> 1U;
#else
        s_tAdcCtx.i32CurrUmA = (s_tAdcCtx.i32CurrUmA + i32AbsU) >> 1U;
        s_tAdcCtx.i32CurrVmA = (s_tAdcCtx.i32CurrVmA + i32AbsV) >> 1U;
        s_tAdcCtx.i32CurrWmA = (s_tAdcCtx.i32CurrWmA + i32AbsW) >> 1U;
#endif
        int32_t i32RawIc = (i32AbsU + i32AbsV + i32AbsW) >> 1U;
        s_tAdcCtx.i32LoopCurrIcmA = (s_tAdcCtx.i32LoopCurrIcmA + i32RawIc) >> 1U;
        return;
    }

    s_tAdcCtx.u8InactiveCnt = 0U;

    /* ==================== 2. 解析当前导通下桥臂对应的目标采样通道与Q8零偏 ==================== */
    uint8_t  u8TargetCh        = ADC_CH_PHASE_U;
    uint32_t u32TargetOffsetQ8 = s_tAdcCtx.u32OffsetQ8_U;
    ADC_PrvSelectPhaseByLowPins(u32LowPins, &u8TargetCh, &u32TargetOffsetQ8);

    /* ==================== 3. 60度换相边界：结算上一步真峰值包络并开启新步消隐 ==================== */
    if ((u8CurrStep != s_tAdcCtx.u8LastActiveStep) || (u32LowPins != s_tAdcCtx.u32LastLowPins))
    {
        /* 仅在60度换相边界结算刚结束扇区的真峰值，保证整个60度导通期间方波顶部完全平直无凹坑 */
        if ((s_tAdcCtx.u16StepValidSamples >= 2U) && (s_tAdcCtx.i32StepMaxMa > 0L))
        {
            int32_t i32DropMa = s_tAdcCtx.i32EnvHoldMa - s_tAdcCtx.i32StepMaxMa;
            if (i32DropMa > ADC_ENV_FAST_SLEW_ERR_MA)
            {
                s_tAdcCtx.i32EnvHoldMa = (s_tAdcCtx.i32EnvHoldMa + s_tAdcCtx.i32StepMaxMa + 1L) >> 1U;
            }
            else if (i32DropMa > ADC_ENV_PHASE_TOL_MA)
            {
                s_tAdcCtx.i32EnvHoldMa = ((s_tAdcCtx.i32EnvHoldMa * 3L) + s_tAdcCtx.i32StepMaxMa + 2L) >> 2U;
            }
        }

        s_tAdcCtx.i32StepMaxMa        = 0L;
        s_tAdcCtx.i32SubWinMaxMa      = 0L;
        s_tAdcCtx.u16SubWinSamples    = 0U;
        s_tAdcCtx.u16StepValidSamples = 0U;
        s_tAdcCtx.u8LastActiveStep    = u8CurrStep;
        s_tAdcCtx.u32LastLowPins      = u32LowPins;
        s_tAdcCtx.bPendingValid       = false;
        s_tAdcCtx.u8BlankingCnt       = ADC_PrvCalcAdaptiveBlanking();
    }
    else if (s_tAdcCtx.u8BlankingCnt > 0U)
    {
        s_tAdcCtx.u8BlankingCnt--;
    }
    else if (s_tAdcCtx.bSingleChMode && (s_tAdcCtx.u8ConfiguredCh == u8TargetCh))
    {
        /* ==================== 4. 读取当前导通相单通道转换结果(JDR1)并换算为mA ==================== */
        uint16_t u16RawActive = (uint16_t)(hadc1.Instance->JDR1 & 0x0FFFU);
        if (u16RawActive > 0U)
        {
            int32_t i32DiffActive = (int32_t)u16RawActive - (int32_t)((u32TargetOffsetQ8 + 128UL) >> 8U);

            if ((i32DiffActive >= -ADC_ZERO_DEADBAND_LSB) && (i32DiffActive <= ADC_ZERO_DEADBAND_LSB))
            {
                i32DiffActive = 0L;
            }

            int32_t i32RawActiveMa = (i32DiffActive * ADC_CURR_SCALE_NUM) >> ADC_CURR_SCALE_SHIFT;
            if (i32RawActiveMa < 0L)
            {
                i32RawActiveMa = -i32RawActiveMa;
            }

            /* ==================== 5. 延迟1拍确认 + 3点中值 + 全速段抗凹坑包络跟踪 ==================== */
            if (s_tAdcCtx.bPendingValid)
            {
                int32_t i32MedMa   = ADC_PrvPushMedian3(s_tAdcCtx.i32PendingSampleMa);
                bool    bStallMode = (SL_DrvGetSpeedRpm() <= ADC_STALL_SPEED_THRESH_RPM);

                if (i32MedMa > s_tAdcCtx.i32StepMaxMa)
                {
                    s_tAdcCtx.i32StepMaxMa = i32MedMa;
                }
                if (i32MedMa > s_tAdcCtx.i32SubWinMaxMa)
                {
                    s_tAdcCtx.i32SubWinMaxMa = i32MedMa;
                }
                if (s_tAdcCtx.u16StepValidSamples < 60000U)
                {
                    s_tAdcCtx.u16StepValidSamples++;
                }

                /* 仅在真堵转/预定位(转速<=50 RPM，长期无换相)下才每2ms刷新子窗口峰值，
                 * 正常低速旋转(如300 RPM单步15.8ms)时严格保持步峰，彻底杜绝反电动势波谷凹坑 */
                if (bStallMode)
                {
                    s_tAdcCtx.u16SubWinSamples++;
                    if (s_tAdcCtx.u16SubWinSamples >= ADC_STALL_PEAK_REFRESH_CYCLES)
                    {
                        s_tAdcCtx.i32StepMaxMa     = s_tAdcCtx.i32SubWinMaxMa;
                        s_tAdcCtx.i32SubWinMaxMa   = i32MedMa;
                        s_tAdcCtx.u16SubWinSamples = 0U;
                    }
                }

                /* 包络更新核心状态机 */
                if (s_tAdcCtx.i32EnvHoldMa == 0L)
                {
                    s_tAdcCtx.i32EnvHoldMa  = i32MedMa;
                    s_tAdcCtx.i32StepMaxMa  = i32MedMa;
                    s_tAdcCtx.i32LoopCurrQ8 = (i32MedMa << 8U);
                }
                else if (i32MedMa >= s_tAdcCtx.i32EnvHoldMa)
                {
                    int32_t i32RiseMa = i32MedMa - s_tAdcCtx.i32EnvHoldMa;
                    if (i32RiseMa > ADC_ENV_FAST_SLEW_ERR_MA)
                    {
                        /* 大幅跃升(>60mA，真实加速/加载)：1/2权重极速追赶 */
                        s_tAdcCtx.i32EnvHoldMa = (s_tAdcCtx.i32EnvHoldMa + i32MedMa + 1L) >> 1U;
                    }
                    else
                    {
                        /* 小幅波动(<=60mA)：1/4权重快速跟进同时保持平顶 */
                        s_tAdcCtx.i32EnvHoldMa = ((s_tAdcCtx.i32EnvHoldMa * 3L) + i32MedMa + 2L) >> 2U;
                    }
                }
                else if (bStallMode && (s_tAdcCtx.u16StepValidSamples > ADC_STALL_PEAK_REFRESH_CYCLES) &&
                         (s_tAdcCtx.i32EnvHoldMa > s_tAdcCtx.i32StepMaxMa))
                {
                    /* 仅在真堵转状态下允许步内向下收敛包络，防止堵转峰值锁死 */
                    s_tAdcCtx.i32EnvHoldMa = ((s_tAdcCtx.i32EnvHoldMa * 3L) + s_tAdcCtx.i32StepMaxMa + 2L) >> 2U;
                }

                /* ==================== 6. O(1) 8点滑动平均 + 变步长Q8一阶IIR低通滤波 ==================== */
                if (s_tAdcCtx.bWinFull)
                {
                    s_tAdcCtx.i32AvgSumMa -= s_tAdcCtx.ai32AvgWin[s_tAdcCtx.u8WinIdx];
                }
                s_tAdcCtx.ai32AvgWin[s_tAdcCtx.u8WinIdx] = s_tAdcCtx.i32EnvHoldMa;
                s_tAdcCtx.i32AvgSumMa += s_tAdcCtx.i32EnvHoldMa;

                s_tAdcCtx.u8WinIdx++;
                if (s_tAdcCtx.u8WinIdx >= ADC_AVG_WINDOW_SIZE)
                {
                    s_tAdcCtx.u8WinIdx = 0U;
                    s_tAdcCtx.bWinFull = true;
                }

                int32_t i32Cnt      = s_tAdcCtx.bWinFull ? (int32_t)ADC_AVG_WINDOW_SIZE : (int32_t)s_tAdcCtx.u8WinIdx;
                int32_t i32AvgMa    = s_tAdcCtx.i32AvgSumMa / i32Cnt;
                int32_t i32TargetQ8 = (i32AvgMa << 8U);

                if (s_tAdcCtx.i32LoopCurrQ8 == 0L)
                {
                    s_tAdcCtx.i32LoopCurrQ8 = i32TargetQ8;
                }
                else
                {
                    int32_t i32ErrQ8    = i32TargetQ8 - s_tAdcCtx.i32LoopCurrQ8;
                    int32_t i32AbsErrMa = ((i32ErrQ8 < 0L) ? -i32ErrQ8 : i32ErrQ8) >> 8U;
                    uint8_t u8IirShift;

                    if (i32AbsErrMa > ADC_ENV_FAST_SLEW_ERR_MA)
                    {
                        u8IirShift = ADC_IIR_SHIFT_TRANSIENT; /* >60mA大阶跃：alpha=1/2 */
                    }
                    else if (i32AbsErrMa > ADC_ENV_MED_SLEW_ERR_MA)
                    {
                        u8IirShift = ADC_IIR_SHIFT_MEDIUM;    /* 20~60mA过渡：alpha=1/4 */
                    }
                    else
                    {
                        u8IirShift = ADC_IIR_SHIFT_STEADY;    /* <=20mA稳态：alpha=1/16 */
                    }

                    s_tAdcCtx.i32LoopCurrQ8 += (i32ErrQ8 >> u8IirShift);
                }
                s_tAdcCtx.i32LoopCurrIcmA = (s_tAdcCtx.i32LoopCurrQ8 + 128L) >> 8U;
            }

            s_tAdcCtx.i32PendingSampleMa = i32RawActiveMa;
            s_tAdcCtx.bPendingValid      = true;
        }
    }

    /* ==================== 7. 同源重构纯粹三相方波相电流 ==================== */
    {
        int32_t i32CleanIc = s_tAdcCtx.i32LoopCurrIcmA;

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
    hadc1.Instance->JSQR     = ADC_JSQR_SINGLE_CH(u8TargetCh);
    s_tAdcCtx.u8ConfiguredCh = u8TargetCh;
    s_tAdcCtx.bSingleChMode  = true;
    TIM1->CCR4               = ADC_PrvCalcSingleChCcr4(u32CurrCcr);
}

/**
 * @brief  TIM6 1ms中断定期更新直流母线电压与NTC功率板温度
 * @caller 在 my_bldc_control.c 的 BLDC_CtrlOnTim6UpdateIsr() (TIM6 1ms中断)中调用。
 * @param  无
 * @retval 无
 */
void ADC_DrvProcessRegularTask(void)
{
    uint16_t u16RawVbus  = 0U;
    uint16_t u16RawVtemp = 0U;

    if (s_tAdcCtx.au32Adc2DmaBuf[1] != 0UL)
    {
        u16RawVbus  = (uint16_t)(s_tAdcCtx.au32Adc2DmaBuf[0] & 0x0FFFU);
        u16RawVtemp = (uint16_t)(s_tAdcCtx.au32Adc2DmaBuf[1] & 0x0FFFU);
    }
    else
    {
        u16RawVbus  = (uint16_t)(s_tAdcCtx.au32Adc2DmaBuf[0] & 0x0FFFU);
        u16RawVtemp = (uint16_t)((s_tAdcCtx.au32Adc2DmaBuf[0] >> 16U) & 0x0FFFU);
    }

    uint32_t u32VbusMv = ((uint32_t)u16RawVbus * (uint32_t)ADC_VREF_MV * ADC_VBUS_DIV_RATIO)
                         / (uint32_t)ADC_FULL_SCALE_MAX;
    uint16_t u16TempMv = (uint16_t)(((uint32_t)u16RawVtemp * (uint32_t)ADC_VREF_MV)
                         / (uint32_t)ADC_FULL_SCALE_MAX);

    if (s_tAdcCtx.u32BusVoltMv == 0UL)
    {
        s_tAdcCtx.u32BusVoltMv  = u32VbusMv;
        s_tAdcCtx.u16TempVoltMv = u16TempMv;
    }
    else
    {
        s_tAdcCtx.u32BusVoltMv  = ((s_tAdcCtx.u32BusVoltMv * 3UL) + u32VbusMv + 2UL) >> 2U;
        s_tAdcCtx.u16TempVoltMv = (uint16_t)((((uint32_t)s_tAdcCtx.u16TempVoltMv * 3UL) + u16TempMv + 2UL) >> 2U);
    }

    if (s_tAdcCtx.u16TempVoltMv != s_tAdcCtx.u16LastTempMv)
    {
        s_tAdcCtx.u16LastTempMv  = s_tAdcCtx.u16TempVoltMv;
        s_tAdcCtx.fBoardTempDegC = ADC_PrvCalcNtcTempCelsius(s_tAdcCtx.u16TempVoltMv);
    }
}

/**
 * @brief  获取规范化U相实时相电流 (单位：mA)
 */
int32_t GET_Iu(void)
{
    return s_tAdcCtx.i32CurrUmA;
}

/**
 * @brief  获取规范化V相实时相电流 (单位：mA)
 */
int32_t GET_Iv(void)
{
    return s_tAdcCtx.i32CurrVmA;
}

/**
 * @brief  获取规范化W相实时相电流 (单位：mA)
 */
int32_t GET_Iw(void)
{
    return s_tAdcCtx.i32CurrWmA;
}

/**
 * @brief  获取可用于电流环PID的平直等效母线回路电流Ic (单位：mA，>= 0)
 */
int32_t ADC_DrvGetLoopCurrentIcmA(void)
{
    return s_tAdcCtx.i32LoopCurrIcmA;
}

/**
 * @brief  获取驱动板实时直流母线电压 (单位：mV)
 */
uint32_t ADC_DrvGetBusVoltagemV(void)
{
    return s_tAdcCtx.u32BusVoltMv;
}

/**
 * @brief  获取驱动板实时直流母线电压 (单位：V，float)
 */
float ADC_DrvGetBusVoltageV(void)
{
    return (float)s_tAdcCtx.u32BusVoltMv / 1000.0f;
}

/**
 * @brief  获取驱动板当前功率级摄氏温度 (单位：°C，float)
 */
float ADC_DrvGetTempCelsius(void)
{
    return s_tAdcCtx.fBoardTempDegC;
}

