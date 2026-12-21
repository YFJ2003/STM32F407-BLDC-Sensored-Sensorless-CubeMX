/**
 * @file    get_adc.c
 * @brief   ADC1 注入组单通道同步采样 + 60°扇区抗凹坑包络 + 多级低延迟数字滤波
 * @note    增加单拍满量程尖峰毛刺消抖 (railCount)，避免开关瞬间 EMI 尖峰触发误保护。
 */
#include "get_adc.h"
#include "adc.h"
#include "my_bldc_control.h"
#include "tim.h"
#include <math.h>
#include <string.h>

/* STM32F407 ADC1 注入通道号（对应 PB0, PA6, PA3） */
enum
{
    CH_U = 8,
    CH_V = 6,
    CH_W = 3
};

#define SCAN_UVW       ((2UL << 20U) | (CH_U << 5U) | (CH_V << 10U) | (CH_W << 15U))
#define SWAP_I32(a, b) do { if ((a) > (b)) { int32_t t = (a); (a) = (b); (b) = t; } } while (0)

static struct
{
    volatile uint32_t dmaPair;  /*!< ADC2 规则组 DMA 双通道缓存（低16位母线电压，高16位温度） */
    uint32_t offsetQ8[3];       /*!< Q8 定点三相静态零偏码值 */
    uint8_t lastStep;           /*!< 上一拍换相步号 */
    uint8_t blank;              /*!< 换相消隐剩余 PWM 周期数 */
    uint8_t channel;            /*!< 当前注入采样通道 */
    uint8_t overCount;          /*!< 峰值过流连续确认计数 */
    uint8_t railCount;          /*!< ADC 满量程/零码连续异常计数（抗单拍开关毛刺） */
    uint8_t inactiveCnt;        /*!< 软件死区保持计数 */
    bool single;                /*!< 当前是否处于单通道高频同步采样模式 */

    /* 1 拍边界延迟确认与 3 点排序网络中值 */
    int32_t pendingSampleMa;
    bool pendingValid;
    int32_t medBuf[3];
    uint8_t medCnt;

    /* 60° 扇区抗凹坑包络、低速子窗口刷新与 8 点 O(1) 滑动平均 */
    int32_t envHoldMa;
    int32_t stepMaxMa;
    int32_t subWinMaxMa;
    uint16_t subWinSamples;
    uint16_t stepValidSamples;
    int32_t avgWin[ADC_AVG_WINDOW_SIZE];
    int32_t avgSumMa;
    uint8_t winIdx;
    bool winFull;
    int32_t filteredQ8;

    volatile uint32_t lastValid; /*!< 最近一次有效采样 TIM5 时间戳 [us] */
    volatile int32_t currentMa;  /*!< 供电流闭环使用的平滑母线幅值电流 [mA] */
    volatile uint32_t busMv;     /*!< 滤波后的母线电压 [mV] */
    volatile float tempC;        /*!< 功率板 NTC 温度 [℃] */
    volatile int32_t currUmA;    /*!< 重构 U 相电流 [mA] */
    volatile int32_t currVmA;    /*!< 重构 V 相电流 [mA] */
    volatile int32_t currWmA;    /*!< 重构 W 相电流 [mA] */
} adc;

/** @brief 复位所有数字滤波器状态 */
static void ResetFilters(void)
{
    memset(adc.avgWin, 0, sizeof(adc.avgWin));
    adc.medBuf[0]        = 0;
    adc.medBuf[1]        = 0;
    adc.medBuf[2]        = 0;
    adc.medCnt           = 0U;
    adc.pendingSampleMa  = 0;
    adc.pendingValid     = false;
    adc.envHoldMa        = 0;
    adc.stepMaxMa        = 0;
    adc.subWinMaxMa      = 0;
    adc.subWinSamples    = 0U;
    adc.stepValidSamples = 0U;
    adc.avgSumMa         = 0;
    adc.winIdx           = 0U;
    adc.winFull          = false;
    adc.filteredQ8       = 0;
    adc.currentMa        = 0;
    adc.currUmA          = 0;
    adc.currVmA          = 0;
    adc.currWmA          = 0;
    adc.lastStep         = 0U;
    adc.blank            = 0U;
    adc.inactiveCnt      = 0U;
    adc.railCount        = 0U;
}

/** @brief 上电静态三相运放零偏自动校准 */
static bool Calibrate(void)
{
    uint32_t sum[3]  = {0U};
    uint32_t trigger = ADC1->CR2 & (ADC_CR2_JEXTEN | ADC_CR2_JEXTSEL);
    bool ok          = true;

    ADC1->CR2 &= ~(ADC_CR2_JEXTEN | ADC_CR2_JEXTSEL);
    __HAL_ADC_ENABLE(&hadc1);
    HAL_Delay(1U);
    ADC1->JSQR = SCAN_UVW;

    for (uint32_t i = 0U; i < (ADC_WARMUP_SAMPLES + ADC_CALIB_SAMPLES); ++i)
    {
        uint32_t start = HAL_GetTick();
        __HAL_ADC_CLEAR_FLAG(&hadc1, ADC_FLAG_JEOC | ADC_FLAG_JSTRT);
        ADC1->CR2 |= ADC_CR2_JSWSTART;
        while ((ADC1->SR & ADC_SR_JEOC) == 0U)
        {
            if ((HAL_GetTick() - start) >= ((ADC_STALE_US + 999U) / 1000U))
            {
                ok = false;
                break;
            }
        }
        if (!ok)
        {
            break;
        }
        if (i >= ADC_WARMUP_SAMPLES)
        {
            sum[0] += ADC1->JDR1 & 0x0FFFU;
            sum[1] += ADC1->JDR2 & 0x0FFFU;
            sum[2] += ADC1->JDR3 & 0x0FFFU;
        }
    }

    for (uint8_t i = 0U; i < 3U; ++i)
    {
        uint32_t code = (sum[i] + ADC_CALIB_SAMPLES / 2U) / ADC_CALIB_SAMPLES;
        if ((code < ADC_OFFSET_MIN_VALID) || (code > ADC_OFFSET_MAX_VALID))
        {
            adc.offsetQ8[i] = (uint32_t)ADC_DEFAULT_OFFSET_LSB << 8U;
            ok              = false;
        }
        else
        {
            adc.offsetQ8[i] = (sum[i] << 8U) / ADC_CALIB_SAMPLES;
        }
    }

    ADC1->JSQR = SCAN_UVW;
    adc.single = false;
    TIM1->CCR4 = BLDC_ADC_TRIG_SCAN3_CCR4;
    __HAL_ADC_CLEAR_FLAG(&hadc1, ADC_FLAG_JEOC | ADC_FLAG_JSTRT);
    MODIFY_REG(ADC1->CR2, ADC_CR2_JEXTEN | ADC_CR2_JEXTSEL, trigger);
    return ok;
}

BldcFault_e ADC_DrvInit(void)
{
    ResetFilters();
    TIM1->CCR4 = BLDC_ADC_TRIG_SYMMETRIC_CCR4;
    if (!Calibrate())
    {
        return BLDC_FAULT_OFFSET;
    }
    if ((HAL_ADCEx_InjectedStart_IT(&hadc1) != HAL_OK) ||
        (HAL_ADC_Start_DMA(&hadc2, (uint32_t *)&adc.dmaPair, 2U) != HAL_OK))
    {
        return BLDC_FAULT_ADC_INIT;
    }
    __HAL_DMA_DISABLE_IT(hadc2.DMA_Handle, DMA_IT_TC | DMA_IT_HT);
    return BLDC_FAULT_NONE;
}

/** @brief 原始 ADC 码值转换为无符号电流幅值 [mA]（连续多拍满量程才报硬件轨异常） */
static int32_t Magnitude(uint32_t raw, uint8_t phase)
{
    int32_t offsetLsb = (int32_t)((adc.offsetQ8[phase] + 128UL) >> 8U);
    int32_t delta     = (int32_t)raw - offsetLsb;
    uint32_t diff     = (uint32_t)((delta < 0) ? -delta : delta);

    if ((raw == 0U) || (raw >= ADC_FULL_SCALE_MAX))
    {
        if (++adc.railCount >= ADC_RAIL_TRIP_SAMPLES)
        {
            BLDC_CtrlTrip(BLDC_FAULT_ADC_RAIL, (int32_t)((diff * ADC_MA_Q10) >> 10U));
        }
        return adc.currentMa; /* 单拍尖峰毛刺保持上一拍有效值，防止误触发保护 */
    }
    adc.railCount = 0U;

    return (diff <= ADC_ZERO_DEADBAND_LSB) ? 0 : (int32_t)((diff * ADC_MA_Q10 + 512U) >> 10U);
}

/** @brief 原始峰值电流快速过流保护检查 */
static inline void CheckPeak(int32_t ma)
{
    if (ma < (int32_t)CURR_LOOP_DEFAULT_OC_FAULT_MA)
    {
        adc.overCount = 0U;
    }
    else if (++adc.overCount >= ADC_PEAK_TRIP_SAMPLES)
    {
        BLDC_CtrlTrip(BLDC_FAULT_OVERCURRENT, ma);
    }
}

/** @brief 3 点排序网络中值滤波器，消除孤立采样尖峰 */
static inline int32_t PushMedian3(int32_t newVal)
{
    if (adc.medCnt == 0U)
    {
        adc.medBuf[0] = newVal;
        adc.medBuf[1] = newVal;
        adc.medBuf[2] = newVal;
        adc.medCnt    = 1U;
        return newVal;
    }
    adc.medBuf[0] = adc.medBuf[1];
    adc.medBuf[1] = adc.medBuf[2];
    adc.medBuf[2] = newVal;

    int32_t d0 = adc.medBuf[0];
    int32_t d1 = adc.medBuf[1];
    int32_t d2 = adc.medBuf[2];
    SWAP_I32(d0, d1);
    SWAP_I32(d1, d2);
    SWAP_I32(d0, d1);
    return d1;
}

/** @brief 动态计算单通道波谷同步触发点 CCR4 */
static inline uint16_t CalcSingleChCcr4(uint32_t activeCcr)
{
    if ((activeCcr > 0UL) && (activeCcr < (uint32_t)BLDC_ADC_TRIG_SAFE_MIN_CCR))
    {
        return (activeCcr > 20UL) ? (uint16_t)(activeCcr - 15UL) : 10U;
    }
    return BLDC_ADC_TRIG_SYMMETRIC_CCR4;
}

/** @brief 根据实时转速动态计算采样消隐周期数 */
static uint8_t CalcAdaptiveBlanking(const SlStatus_t *st)
{
    float rpm   = st->speedRpm;
    uint8_t blk = ADC_BLANK_MIN_CYCLES;

    if (rpm >= 3500.0f)
    {
        blk = ADC_BLANK_MAX_CYCLES;
    }
    else if (rpm > 1000.0f)
    {
        float ratio = (rpm - 1000.0f) / 2500.0f;
        float span  = (float)(ADC_BLANK_MAX_CYCLES - ADC_BLANK_MIN_CYCLES);
        blk         = (uint8_t)((float)ADC_BLANK_MIN_CYCLES + ratio * span);
    }

    if (st->stepUs > 100UL)
    {
        uint32_t stepCycles = st->stepUs / BLDC_CURRENT_TICK_US;
        uint8_t maxAllowed  = (uint8_t)(stepCycles / 3UL);
        if (maxAllowed < 2U)
        {
            maxAllowed = 2U;
        }
        if (blk > maxAllowed)
        {
            blk = maxAllowed;
        }
    }
    return blk;
}

/** @brief 重构三相交流方波电流供遥测观察 */
static void SyncThreePhaseSquareWave(uint32_t odr, int32_t cleanIc)
{
#if ADC_THREE_PHASE_BIPOLAR_MODE
    adc.currUmA = (TIM1->CCR1 > 0UL) ? cleanIc : (((odr & PM1_PWM_UL_Pin) != 0UL) ? -cleanIc : 0);
    adc.currVmA = (TIM1->CCR2 > 0UL) ? cleanIc : (((odr & PM1_PWM_VL_Pin) != 0UL) ? -cleanIc : 0);
    adc.currWmA = (TIM1->CCR3 > 0UL) ? cleanIc : (((odr & PM1_PWM_WL_Pin) != 0UL) ? -cleanIc : 0);
#else
    adc.currUmA = ((odr & PM1_PWM_UL_Pin) != 0UL) ? cleanIc : 0;
    adc.currVmA = ((odr & PM1_PWM_VL_Pin) != 0UL) ? cleanIc : 0;
    adc.currWmA = ((odr & PM1_PWM_WL_Pin) != 0UL) ? cleanIc : 0;
#endif
}

/** @brief 60° 扇区抗凹坑包络 + 8 点滑动平均 + 变步长 Q8-IIR 滤波 */
static void ProcessConfirmedSample(int32_t rawMa, bool stallMode)
{
    int32_t medMa = PushMedian3(rawMa);

    if (medMa > adc.stepMaxMa)    { adc.stepMaxMa = medMa; }
    if (medMa > adc.subWinMaxMa)  { adc.subWinMaxMa = medMa; }
    if (adc.stepValidSamples < 60000U)
    {
        adc.stepValidSamples++;
    }

    if (stallMode)
    {
        if (++adc.subWinSamples >= ADC_STALL_PEAK_REFRESH_CYCLES)
        {
            adc.stepMaxMa     = adc.subWinMaxMa;
            adc.subWinMaxMa   = medMa;
            adc.subWinSamples = 0U;
        }
    }

    if (adc.envHoldMa == 0)
    {
        adc.envHoldMa  = medMa;
        adc.stepMaxMa  = medMa;
        adc.filteredQ8 = medMa << 8U;
    }
    else if (medMa >= adc.envHoldMa)
    {
        int32_t riseMa = medMa - adc.envHoldMa;
        adc.envHoldMa  = (riseMa > ADC_ENV_FAST_SLEW_ERR_MA)
                             ? ((adc.envHoldMa + medMa + 1) >> 1)
                             : ((adc.envHoldMa * 3 + medMa + 2) >> 2);
    }
    else if (stallMode && (adc.stepValidSamples > ADC_STALL_PEAK_REFRESH_CYCLES) && (adc.envHoldMa > adc.stepMaxMa))
    {
        adc.envHoldMa = (adc.envHoldMa * 3 + adc.stepMaxMa + 2) >> 2;
    }

    if (adc.winFull)
    {
        adc.avgSumMa -= adc.avgWin[adc.winIdx];
    }
    adc.avgWin[adc.winIdx] = adc.envHoldMa;
    adc.avgSumMa          += adc.envHoldMa;

    if (++adc.winIdx >= ADC_AVG_WINDOW_SIZE)
    {
        adc.winIdx  = 0U;
        adc.winFull = true;
    }

    int32_t cnt      = adc.winFull ? (int32_t)ADC_AVG_WINDOW_SIZE : (int32_t)adc.winIdx;
    int32_t avgMa    = adc.avgSumMa / cnt;
    int32_t targetQ8 = avgMa << 8U;

    if (adc.filteredQ8 == 0)
    {
        adc.filteredQ8 = targetQ8;
    }
    else
    {
        int32_t errQ8    = targetQ8 - adc.filteredQ8;
        int32_t absErrMa = ((errQ8 < 0) ? -errQ8 : errQ8) >> 8U;
        uint8_t shift    = (absErrMa > ADC_ENV_FAST_SLEW_ERR_MA)
                               ? ADC_IIR_SHIFT_TRANSIENT
                               : ((absErrMa > ADC_ENV_MED_SLEW_ERR_MA) ? ADC_IIR_SHIFT_MEDIUM : ADC_IIR_SHIFT_STEADY);
        adc.filteredQ8  += (errQ8 >> shift);
    }

    adc.currentMa = (adc.filteredQ8 + 128) >> 8U;
}

/** @brief ADC1 注入转换完成中断服务函数 */
void ADC_DrvInjectedConvIsr(void)
{
    const SlStatus_t *st = SL_DrvStatus();
    uint8_t step         = BLDC_CtrlGetActiveStep();
    uint32_t odr         = GPIOB->ODR;
    uint32_t lows        = odr & (PM1_PWM_UL_Pin | PM1_PWM_VL_Pin | PM1_PWM_WL_Pin);
    uint32_t duty        = TIM1->CCR1 | TIM1->CCR2 | TIM1->CCR3;

    if (step == 0U)
    {
        if ((st->step != 0U) && (adc.inactiveCnt < ADC_INACTIVE_DEBOUNCE_CYCLES))
        {
            adc.inactiveCnt++;
            return;
        }

        adc.pendingValid     = false;
        adc.stepMaxMa        = 0;
        adc.subWinMaxMa      = 0;
        adc.subWinSamples    = 0U;
        adc.stepValidSamples = 0U;

        if (adc.single)
        {
            ADC1->JSQR = SCAN_UVW;
            TIM1->CCR4 = BLDC_ADC_TRIG_SCAN3_CCR4;
            adc.single = false;
            return;
        }

        if (st->state == SL_STATE_BOOT)
        {
            int32_t u  = Magnitude(ADC1->JDR1 & 0x0FFFU, 0U);
            int32_t v  = Magnitude(ADC1->JDR2 & 0x0FFFU, 1U);
            int32_t w  = Magnitude(ADC1->JDR3 & 0x0FFFU, 2U);
            int32_t uv = (u > v) ? u : v;
            CheckPeak((uv > w) ? uv : w);
            adc.lastValid = TIM5->CNT;
        }

        if (st->step == 0U)
        {
            ResetFilters();
            if (st->state != SL_STATE_BOOT)
            {
                adc.overCount = 0U;
            }
        }
        return;
    }

    if ((lows == 0U) || ((lows & (lows - 1U)) != 0U))
    {
        return;
    }

    adc.inactiveCnt = 0U;
    uint8_t phase   = ((lows & PM1_PWM_UL_Pin) != 0U) ? 0U : (((lows & PM1_PWM_VL_Pin) != 0U) ? 1U : 2U);
    uint8_t channel = (phase == 0U) ? CH_U : ((phase == 1U) ? CH_V : CH_W);

    /* 换相瞬间结算上一扇区真峰值并切换至新导通下管采样通道 */
    if ((step != adc.lastStep) || !adc.single || (channel != adc.channel))
    {
        if ((adc.stepValidSamples >= 2U) && (adc.stepMaxMa > 0))
        {
            int32_t dropMa = adc.envHoldMa - adc.stepMaxMa;
            if (dropMa > ADC_ENV_FAST_SLEW_ERR_MA)
            {
                adc.envHoldMa = (adc.envHoldMa + adc.stepMaxMa + 1) >> 1;
            }
            else if (dropMa > ADC_ENV_PHASE_TOL_MA)
            {
                adc.envHoldMa = (adc.envHoldMa * 3 + adc.stepMaxMa + 2) >> 2;
            }
        }

        adc.stepMaxMa        = 0;
        adc.subWinMaxMa      = 0;
        adc.subWinSamples    = 0U;
        adc.stepValidSamples = 0U;
        adc.pendingValid     = false;
        adc.lastStep         = step;
        adc.channel          = channel;
        adc.blank            = CalcAdaptiveBlanking(st);
        adc.single           = true;

        ADC1->JSQR = (uint32_t)channel << 15U;
        TIM1->CCR4 = CalcSingleChCcr4(duty);
        SyncThreePhaseSquareWave(odr, adc.currentMa);
        return;
    }

    if (adc.blank > 0U)
    {
        --adc.blank;
        SyncThreePhaseSquareWave(odr, adc.currentMa);
        return;
    }

    if (duty == 0U)
    {
        adc.pendingValid = false;
        adc.envHoldMa   >>= 1;
        adc.filteredQ8  >>= 1;
        adc.currentMa     = (adc.filteredQ8 + 128) >> 8U;
        SyncThreePhaseSquareWave(odr, adc.currentMa);
        adc.lastValid     = TIM5->CNT;
        return;
    }

    {
        uint32_t raw   = ADC1->JDR1 & 0x0FFFU;
        int32_t ma     = Magnitude(raw, phase);
        bool stallMode = (st->speedRpm <= ADC_STALL_SPEED_THRESH_RPM);

        CheckPeak(ma);
        adc.lastValid = TIM5->CNT;

        /* 延迟 1 拍确认，自动丢弃换相前最后一拍残缺脉冲 */
        if (adc.pendingValid)
        {
            ProcessConfirmedSample(adc.pendingSampleMa, stallMode);
        }
        adc.pendingSampleMa = ma;
        adc.pendingValid    = true;

        TIM1->CCR4 = CalcSingleChCcr4(duty);
        SyncThreePhaseSquareWave(odr, adc.currentMa);
    }
}

/** @brief 后台低频规则采样任务：更新母线电压与功率板温度 */
void ADC_DrvProcessRegularTask(void)
{
    uint32_t pair   = adc.dmaPair;
    uint32_t mv     = (pair & ADC_FULL_SCALE_MAX) * ADC_VREF_MV * ADC_VBUS_DIV_RATIO / ADC_FULL_SCALE_MAX;
    uint32_t tempMv = ((pair >> 16U) & ADC_FULL_SCALE_MAX) * ADC_VREF_MV / ADC_FULL_SCALE_MAX;

    adc.busMv = (adc.busMv == 0U) ? mv : ((adc.busMv * 3U + mv + 2U) / 4U);
    if ((tempMv > 0U) && (tempMv < ADC_VREF_MV))
    {
        float rt  = 4.7f * (float)(ADC_VREF_MV - tempMv) / (float)tempMv;
        adc.tempC = 1.0f / (1.0f / 298.15f + logf(rt / 10.0f) / 3380.0f) - 273.15f;
    }
    else
    {
        adc.tempC = -273.15f;
    }
}

int32_t GET_Iu(void)                  { return adc.currUmA; }
int32_t GET_Iv(void)                  { return adc.currVmA; }
int32_t GET_Iw(void)                  { return adc.currWmA; }
uint32_t ADC_DrvLastValidUs(void)     { return adc.lastValid; }
int32_t ADC_DrvGetLoopCurrentIcmA(void) { return adc.currentMa; }
float ADC_DrvGetBusVoltageV(void)     { return (float)adc.busMv * 0.001f; }
float ADC_DrvGetTempCelsius(void)     { return adc.tempC; }


