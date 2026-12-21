/**
 ******************************************************************************
 * @file    get_adc.c
 * @author  猴子爱编程
 * @version V8.3.0 (CubeMX-Aligned & Deduplicated Edition)
 * @date    2026-11-15
 * @brief   支持TIM1_CH4(OC4REF)波谷中心对称采样、自适应消隐与抗凹坑滤波的ADC驱动源文件
 * @note    编码格式：UTF-8（复用my_bldc_control.h引脚宏，移除与CubeMX重复的SMPR2/JOFR/SCAN/JEXT配置）
 ******************************************************************************
 */

#include "get_adc.h"
#include "my_get_hall.h"
#include "my_bldc_control.h"
#include <math.h>

static AdcDrvCtx_t s_tAdcCtx = {0};

/* ======================== 内部静态滤波与校准算法函数 ====================== */

/**
 * @brief  三点中值滤波器（剔除孤立尖峰或单点跌落干扰）
 */
static inline int32_t ADC_PrvMedian3(int32_t a, int32_t b, int32_t c)
{
    int32_t i32Max = (a > b) ? ((a > c) ? a : c) : ((b > c) ? b : c);
    int32_t i32Min = (a < b) ? ((a < c) ? a : c) : ((b < c) ? b : c);
    return (a + b + c) - i32Max - i32Min;
}

/**
 * @brief  向3点中值窗口推入新样本并返回当前中值滤波结果
 */
static inline int32_t ADC_PrvPushMedian3(int32_t *pi32Buf, int32_t i32NewVal)
{
    pi32Buf[0] = pi32Buf[1];
    pi32Buf[1] = pi32Buf[2];
    pi32Buf[2] = i32NewVal;
    return ADC_PrvMedian3(pi32Buf[0], pi32Buf[1], pi32Buf[2]);
}

/**
 * @brief  根据当前电机实时转速(RPM)动态计算60度换相后的最佳消隐PWM周期数
 */
static uint8_t ADC_PrvCalcAdaptiveBlanking(void)
{
    int32_t i32Rpm = HALL_DrvGetSpeedRpm();

    if (i32Rpm <= 1200L)
    {
        return ADC_BLANKING_MAX_CYCLES;
    }
    if (i32Rpm >= 3200L)
    {
        return ADC_BLANKING_MIN_CYCLES;
    }

    uint32_t u32Span = (uint32_t)(3200L - i32Rpm);
    return (uint8_t)(ADC_BLANKING_MIN_CYCLES + ((u32Span * 20UL) / 2000UL));
}

/**
 * @brief  清空全部电流滤波器状态并将输出电流强制归零
 */
static void ADC_PrvResetCurrentFilters(void)
{
    for (uint8_t i = 0U; i < 3U; i++)
    {
        s_tAdcCtx.ai32MedBuf[i] = 0L;
    }
    for (uint8_t i = 0U; i < ADC_AVG_WINDOW_SIZE; i++)
    {
        s_tAdcCtx.ai32AvgWin[i] = 0L;
    }
    s_tAdcCtx.u8WinIdx           = 0U;
    s_tAdcCtx.bWinFull           = false;
    s_tAdcCtx.u8BlankingCnt      = 0U;
    s_tAdcCtx.u8LastActiveStep   = 0U;
    s_tAdcCtx.u32LastLowPins     = 0UL;
    s_tAdcCtx.i32PendingSampleMa = 0L;
    s_tAdcCtx.bPendingValid      = false;
    s_tAdcCtx.i32CurrUmA         = 0L;
    s_tAdcCtx.i32CurrVmA         = 0L;
    s_tAdcCtx.i32CurrWmA         = 0L;
    s_tAdcCtx.i32LoopCurrIcmA    = 0L;
}

/**
 * @brief  校验校准零点是否在合法区间(1350~1750 LSB)，返回Q8定点格式(LSB * 256)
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
 * @brief  执行256点高精度Q8零偏标定
 * @note   IN8/IN6/IN3采样时间(3 Cycles)与JOFR1~3=0已由CubeMX在MX_ADC1_Init()中配置完成
 */
void ADC_DrvCalibrateZeroOffset(void)
{
    __HAL_ADC_ENABLE(&hadc1);
    for (volatile uint32_t d = 0UL; d < 10000UL; d++) { __NOP(); }

    /* 仅备份并临时屏蔽外部注入触发位，切换为软件触发执行校准 */
    uint32_t u32JextBackup = hadc1.Instance->CR2 & (ADC_CR2_JEXTEN | ADC_CR2_JEXTSEL);
    hadc1.Instance->CR2 &= ~(ADC_CR2_JEXTEN | ADC_CR2_JEXTSEL);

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

    __HAL_ADC_CLEAR_FLAG(&hadc1, ADC_FLAG_JEOC | ADC_FLAG_JSTRT);
    MODIFY_REG(hadc1.Instance->CR2, ADC_CR2_JEXTEN | ADC_CR2_JEXTSEL, u32JextBackup);
}

/**
 * @brief  初始化ADC1注入组与ADC2规则组DMA采样
 * @note   SCAN模式、TIM1_CC4上升沿触发源均已由CubeMX在MX_ADC1_Init()中配置完成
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

    /* 1. 执行上电静态零电流基准标定 */
    ADC_DrvCalibrateZeroOffset();

    /* 2. 使能ADC中断并启动注入组转换 */
    HAL_NVIC_SetPriority(ADC_IRQn, 2U, 0U);
    HAL_NVIC_EnableIRQ(ADC_IRQn);
    (void)HAL_ADCEx_InjectedStart_IT(&hadc1);

    /* 3. 启动ADC2规则组连续采样（母线电压 + NTC温度） */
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
 * @brief  ADC1注入组转换完成中断回调（20kHz波谷中心对称采样 + 转速自适应消隐 + 抗凹坑包络滤波）
 */
void ADC_DrvInjectedConvIsr(void)
{
    uint16_t u16RawU = (uint16_t)(hadc1.Instance->JDR1 & 0x0FFFU);
    uint16_t u16RawV = (uint16_t)(hadc1.Instance->JDR2 & 0x0FFFU);
    uint16_t u16RawW = (uint16_t)(hadc1.Instance->JDR3 & 0x0FFFU);

    if ((u16RawU == 0U) && (u16RawV == 0U) && (u16RawW == 0U))
    {
        return;
    }

    /* ==================== 1. 停机与零转速判别 ==================== */
    bool bDriverEnabled = ((BLDC_SD_PORT->ODR & BLDC_SD_PIN) != 0UL);
    bool bMotorSpinning = (HALL_DrvGetSpeedRpm() > 0L);

    if (!bDriverEnabled)
    {
        if ((u16RawU >= ADC_OFFSET_MIN_VALID) && (u16RawU <= ADC_OFFSET_MAX_VALID))
        {
            s_tAdcCtx.u32OffsetQ8_U = ((s_tAdcCtx.u32OffsetQ8_U * 127UL) + ((uint32_t)u16RawU << 8U)) >> 7U;
        }
        if ((u16RawV >= ADC_OFFSET_MIN_VALID) && (u16RawV <= ADC_OFFSET_MAX_VALID))
        {
            s_tAdcCtx.u32OffsetQ8_V = ((s_tAdcCtx.u32OffsetQ8_V * 127UL) + ((uint32_t)u16RawV << 8U)) >> 7U;
        }
        if ((u16RawW >= ADC_OFFSET_MIN_VALID) && (u16RawW <= ADC_OFFSET_MAX_VALID))
        {
            s_tAdcCtx.u32OffsetQ8_W = ((s_tAdcCtx.u32OffsetQ8_W * 127UL) + ((uint32_t)u16RawW << 8U)) >> 7U;
        }
        ADC_PrvResetCurrentFilters();
        return;
    }

    if (!bMotorSpinning)
    {
        ADC_PrvResetCurrentFilters();
        return;
    }

    /* ==================== 2. 转速自适应换相消隐 ==================== */
    uint8_t  u8CurrStep = BLDC_CtrlGetActiveStep();
    uint32_t u32LowPins = BLDC_LOW_PORT->ODR & BLDC_LOW_ALL_PINS;
    bool     bHasPwm    = ((TIM1->CCR1 > 0UL) || (TIM1->CCR2 > 0UL) || (TIM1->CCR3 > 0UL));

    if ((u8CurrStep == 0U) || (u32LowPins == 0UL) || (!bHasPwm))
    {
        s_tAdcCtx.bPendingValid = false;
        s_tAdcCtx.u8BlankingCnt = ADC_PrvCalcAdaptiveBlanking();
        return;
    }

    if ((u8CurrStep != s_tAdcCtx.u8LastActiveStep) || (u32LowPins != s_tAdcCtx.u32LastLowPins))
    {
        s_tAdcCtx.u8LastActiveStep = u8CurrStep;
        s_tAdcCtx.u32LastLowPins   = u32LowPins;
        s_tAdcCtx.bPendingValid    = false;
        s_tAdcCtx.u8BlankingCnt    = ADC_PrvCalcAdaptiveBlanking();
        goto UPDATE_PHASE_OUTPUTS;
    }

    if (s_tAdcCtx.u8BlankingCnt > 0U)
    {
        s_tAdcCtx.u8BlankingCnt--;
        goto UPDATE_PHASE_OUTPUTS;
    }

    /* ==================== 3. 提取当前导通下桥臂相电流 ==================== */
    int32_t i32DiffU = (int32_t)u16RawU - (int32_t)((s_tAdcCtx.u32OffsetQ8_U + 128UL) >> 8U);
    int32_t i32DiffV = (int32_t)u16RawV - (int32_t)((s_tAdcCtx.u32OffsetQ8_V + 128UL) >> 8U);
    int32_t i32DiffW = (int32_t)u16RawW - (int32_t)((s_tAdcCtx.u32OffsetQ8_W + 128UL) >> 8U);

    if ((i32DiffU >= -ADC_ZERO_DEADBAND_LSB) && (i32DiffU <= ADC_ZERO_DEADBAND_LSB)) { i32DiffU = 0L; }
    if ((i32DiffV >= -ADC_ZERO_DEADBAND_LSB) && (i32DiffV <= ADC_ZERO_DEADBAND_LSB)) { i32DiffV = 0L; }
    if ((i32DiffW >= -ADC_ZERO_DEADBAND_LSB) && (i32DiffW <= ADC_ZERO_DEADBAND_LSB)) { i32DiffW = 0L; }

    int32_t i32RawActiveMa = 0L;
    if ((u32LowPins & BLDC_LOW_U_PIN) != 0UL)
    {
        i32RawActiveMa = (i32DiffU * ADC_CURR_SCALE_NUM) >> ADC_CURR_SCALE_SHIFT;
    }
    else if ((u32LowPins & BLDC_LOW_V_PIN) != 0UL)
    {
        i32RawActiveMa = (i32DiffV * ADC_CURR_SCALE_NUM) >> ADC_CURR_SCALE_SHIFT;
    }
    else if ((u32LowPins & BLDC_LOW_W_PIN) != 0UL)
    {
        i32RawActiveMa = (i32DiffW * ADC_CURR_SCALE_NUM) >> ADC_CURR_SCALE_SHIFT;
    }

    if (i32RawActiveMa < 0L)
    {
        i32RawActiveMa = -i32RawActiveMa;
    }

    /* ==================== 4. 延迟1拍确认 + 中值 + 非对称抗凹坑包络滤波 ==================== */
    if (s_tAdcCtx.bPendingValid)
    {
        int32_t i32MedMa = ADC_PrvPushMedian3(s_tAdcCtx.ai32MedBuf, s_tAdcCtx.i32PendingSampleMa);

        if (s_tAdcCtx.bWinFull && (s_tAdcCtx.i32LoopCurrIcmA > 50L))
        {
            if (i32MedMa < (s_tAdcCtx.i32LoopCurrIcmA - 4L))
            {
                i32MedMa = s_tAdcCtx.i32LoopCurrIcmA - 4L;
            }
            else if (i32MedMa > (s_tAdcCtx.i32LoopCurrIcmA + 60L))
            {
                i32MedMa = s_tAdcCtx.i32LoopCurrIcmA + 60L;
            }
        }

        s_tAdcCtx.ai32AvgWin[s_tAdcCtx.u8WinIdx] = i32MedMa;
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
        int32_t i32WinAvg = i32Sum / (int32_t)u8Cnt;

        if (s_tAdcCtx.i32LoopCurrIcmA == 0L)
        {
            s_tAdcCtx.i32LoopCurrIcmA = i32WinAvg;
        }
        else if (i32WinAvg >= s_tAdcCtx.i32LoopCurrIcmA)
        {
            s_tAdcCtx.i32LoopCurrIcmA = ((s_tAdcCtx.i32LoopCurrIcmA * 3L) + i32WinAvg) >> 2U;
        }
        else
        {
            s_tAdcCtx.i32LoopCurrIcmA = ((s_tAdcCtx.i32LoopCurrIcmA * 15L) + i32WinAvg) >> 4U;
        }
    }

    s_tAdcCtx.i32PendingSampleMa = i32RawActiveMa;
    s_tAdcCtx.bPendingValid      = true;

UPDATE_PHASE_OUTPUTS:
    /* ==================== 5. 同源重构三相方波相电流 ==================== */
    {
        int32_t i32CleanIc = s_tAdcCtx.i32LoopCurrIcmA;

#if (ADC_THREE_PHASE_BIPOLAR_MODE == 1U)
        if (TIM1->CCR1 > 0UL)                       { s_tAdcCtx.i32CurrUmA =  i32CleanIc; }
        else if ((u32LowPins & BLDC_LOW_U_PIN) != 0UL) { s_tAdcCtx.i32CurrUmA = -i32CleanIc; }
        else                                        { s_tAdcCtx.i32CurrUmA =  0L;         }

        if (TIM1->CCR2 > 0UL)                       { s_tAdcCtx.i32CurrVmA =  i32CleanIc; }
        else if ((u32LowPins & BLDC_LOW_V_PIN) != 0UL) { s_tAdcCtx.i32CurrVmA = -i32CleanIc; }
        else                                        { s_tAdcCtx.i32CurrVmA =  0L;         }

        if (TIM1->CCR3 > 0UL)                       { s_tAdcCtx.i32CurrWmA =  i32CleanIc; }
        else if ((u32LowPins & BLDC_LOW_W_PIN) != 0UL) { s_tAdcCtx.i32CurrWmA = -i32CleanIc; }
        else                                        { s_tAdcCtx.i32CurrWmA =  0L;         }
#else
        s_tAdcCtx.i32CurrUmA = ((u32LowPins & BLDC_LOW_U_PIN) != 0UL) ? i32CleanIc : 0L;
        s_tAdcCtx.i32CurrVmA = ((u32LowPins & BLDC_LOW_V_PIN) != 0UL) ? i32CleanIc : 0L;
        s_tAdcCtx.i32CurrWmA = ((u32LowPins & BLDC_LOW_W_PIN) != 0UL) ? i32CleanIc : 0L;
#endif
    }
}

/**
 * @brief  TIM6 1ms中断定期更新直流母线电压与NTC功率板温度（含零速电流清零兜底）
 */
void ADC_DrvProcessRegularTask(void)
{
    if (HALL_DrvGetSpeedRpm() == 0L)
    {
        ADC_PrvResetCurrentFilters();
    }

    uint16_t u16RawVbus  = 0U;
    uint16_t u16RawVtemp = 0U;

    if (hadc2.DMA_Handle != NULL)
    {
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
    }
    else
    {
        u16RawVbus = (uint16_t)(hadc2.Instance->DR & 0x0FFFU);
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
        s_tAdcCtx.u32BusVoltMv  = ((s_tAdcCtx.u32BusVoltMv * 7UL) + u32VbusMv) >> 3U;
        s_tAdcCtx.u16TempVoltMv = (uint16_t)((((uint32_t)s_tAdcCtx.u16TempVoltMv * 7UL) + u16TempMv) >> 3U);
    }

    s_tAdcCtx.fBoardTempDegC = ADC_PrvCalcNtcTempCelsius(s_tAdcCtx.u16TempVoltMv);
}

/**
 * @brief  获取三相方波相电流(mA)
 */
void ADC_DrvGetPhaseCurrentmA(int32_t *pi32U, int32_t *pi32V, int32_t *pi32W)
{
    if (pi32U != NULL) { *pi32U = s_tAdcCtx.i32CurrUmA; }
    if (pi32V != NULL) { *pi32V = s_tAdcCtx.i32CurrVmA; }
    if (pi32W != NULL) { *pi32W = s_tAdcCtx.i32CurrWmA; }
}

/**
 * @brief  获取可用于电流环PID的平直等效母线电流Ic(mA，>= 0)
 */
int32_t ADC_DrvGetLoopCurrentIcmA(void)
{
    return s_tAdcCtx.i32LoopCurrIcmA;
}

/**
 * @brief  获取驱动板实时母线电压(mV)
 */
uint32_t ADC_DrvGetBusVoltagemV(void)
{
    return s_tAdcCtx.u32BusVoltMv;
}

/**
 * @brief  获取NTC温度传感器分压值(mV)
 */
uint16_t ADC_DrvGetTempVoltagemV(void)
{
    return s_tAdcCtx.u16TempVoltMv;
}

/**
 * @brief  获取驱动板当前摄氏温度(°C)
 */
float ADC_DrvGetTempCelsius(void)
{
    return s_tAdcCtx.fBoardTempDegC;
}


