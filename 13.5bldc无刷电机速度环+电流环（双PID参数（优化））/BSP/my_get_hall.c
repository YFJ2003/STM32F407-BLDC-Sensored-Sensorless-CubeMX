/**
 ******************************************************************************
 * @file    my_get_hall.c
 * @author  猴子爱编程
 * @version V5.7.0 (Float Sub-RPM Resolution & Spike-Free Trimmed-Mean Edition)
 * @date    2026-12-01
 * @brief   两对磁极BLDC电机霍尔消抖检测与TIM5无延迟浮点/整型实时测速驱动源文件
 * @note    编码格式：UTF-8（采用6步去极值平均、硬件FPU浮点IIR滤波与1.5倍周期容差衰减）
 ******************************************************************************
 */

#include "my_get_hall.h"

static HallDrvCtx_t s_tHallCtx = {0};

static inline uint8_t HALL_PrvReadRaw(void)
{
    return (uint8_t)((HALL_PORT->IDR >> 10U) & 0x07U);
}

static inline uint32_t HALL_PrvGetTimeUs(void)
{
    return (htim5.Instance == TIM5) ? TIM5->CNT : (HAL_GetTick() * 1000UL);
}

static inline void HALL_PrvResetFilterState(void)
{
    s_tHallCtx.fSpeedRpm     = 0.0f;
    s_tHallCtx.u32TotalSteps = 0UL;
    s_tHallCtx.u8FilterIdx   = 0U;
    s_tHallCtx.bFilterFull   = false;
}

/**
 * @brief  根据距离上次有效跳变的已流逝时间，计算当前物理允许的最大瞬时浮点转速
 */
static float HALL_PrvCalcBoundedSpeedF(float fCachedRpm, uint32_t u32TotalSteps, uint32_t u32LastEdgeUs)
{
    if ((fCachedRpm <= 0.0f) || (u32TotalSteps == 0UL))
    {
        return 0.0f;
    }

    uint32_t u32ElapsedUs = HALL_PrvGetTimeUs() - u32LastEdgeUs;
    if (u32ElapsedUs >= HALL_STOP_TIMEOUT_US)
    {
        return 0.0f;
    }

    float fExpectedStepUs = HALL_RPM_NUMERATOR_F / fCachedRpm;
    float fDecayStartUs   = fExpectedStepUs * 1.5f;

    if ((float)u32ElapsedUs > fDecayStartUs)
    {
        float fPhysicalMaxRpm = (HALL_RPM_NUMERATOR_F * 1.5f) / (float)u32ElapsedUs;
        if (fCachedRpm > fPhysicalMaxRpm)
        {
            return fPhysicalMaxRpm;
        }
    }

    return fCachedRpm;
}

/**
 * @brief  根据6步周期缓存计算并平滑电机实时浮点转速（去极值平均 + 急减速清窗）
 */
static void HALL_PrvUpdateSpeed(uint32_t u32LatestDeltaUs)
{
    uint8_t u8Cnt = s_tHallCtx.bFilterFull ? HALL_FILTER_DEPTH : s_tHallCtx.u8FilterIdx;
    if (u8Cnt == 0U)
    {
        return;
    }

    uint64_t u64SumUs = 0ULL;
    uint32_t u32MaxUs = 0UL;
    uint32_t u32MinUs = 0xFFFFFFFFUL;

    for (uint8_t i = 0U; i < u8Cnt; i++)
    {
        uint32_t u32Val = s_tHallCtx.au32PeriodBuf[i];
        u64SumUs += u32Val;
        if (u32Val > u32MaxUs) { u32MaxUs = u32Val; }
        if (u32Val < u32MinUs) { u32MinUs = u32Val; }
    }

    uint32_t u32AvgUs = (u8Cnt >= 4U)
                        ? (uint32_t)((u64SumUs - (uint64_t)u32MaxUs - (uint64_t)u32MinUs) / (uint64_t)(u8Cnt - 2U))
                        : (uint32_t)(u64SumUs / (uint64_t)u8Cnt);

    if ((u8Cnt > 1U) && (u32LatestDeltaUs > (u32AvgUs * 2UL)))
    {
        s_tHallCtx.au32PeriodBuf[0] = u32LatestDeltaUs;
        s_tHallCtx.u8FilterIdx      = 1U;
        s_tHallCtx.bFilterFull      = false;
        u32AvgUs                    = u32LatestDeltaUs;
    }

    if (u32AvgUs > 0UL)
    {
        float fRawRpm = HALL_RPM_NUMERATOR_F / (float)u32AvgUs;
        if (s_tHallCtx.fSpeedRpm <= 0.0f)
        {
            s_tHallCtx.fSpeedRpm = fRawRpm;
        }
        else if (fRawRpm < s_tHallCtx.fSpeedRpm)
        {
            s_tHallCtx.fSpeedRpm = (s_tHallCtx.fSpeedRpm + fRawRpm) * 0.5f;
        }
        else
        {
            s_tHallCtx.fSpeedRpm = (s_tHallCtx.fSpeedRpm * 0.75f) + (fRawRpm * 0.25f);
        }
    }
}

uint8_t HALL_DrvReadStablePort(void)
{
    for (uint8_t u8Retry = 0U; u8Retry < 5U; u8Retry++)
    {
        uint8_t s1 = HALL_PrvReadRaw();
        for (volatile uint32_t i = 0UL; i < 15UL; i++) { __NOP(); }
        uint8_t s2 = HALL_PrvReadRaw();
        for (volatile uint32_t i = 0UL; i < 15UL; i++) { __NOP(); }
        uint8_t s3 = HALL_PrvReadRaw();

        if ((s1 == s2) && (s2 == s3) && (s1 >= 1U) && (s1 <= 6U))
        {
            return s1;
        }
    }
    return s_tHallCtx.u8CurrSector;
}

void HALL_DrvInit(void)
{
    uint8_t u8InitHall = HALL_PrvReadRaw();
    s_tHallCtx = (HallDrvCtx_t){0};
    s_tHallCtx.u8CurrSector = ((u8InitHall >= 1U) && (u8InitHall <= 6U)) ? u8InitHall : 1U;

    if (htim5.Instance == TIM5)
    {
        TIM5->CNT = 0UL;
        (void)HAL_TIM_IC_Start_IT(&htim5, TIM_CHANNEL_1);
        (void)HAL_TIM_IC_Start_IT(&htim5, TIM_CHANNEL_2);
        (void)HAL_TIM_IC_Start_IT(&htim5, TIM_CHANNEL_3);
    }
}

void HALL_DrvSyncSector(uint8_t u8Sector)
{
    if ((u8Sector >= 1U) && (u8Sector <= 6U))
    {
        s_tHallCtx.u8CurrSector = u8Sector;
    }
}

bool HALL_DrvCheckEdge(uint8_t *pu8OutNewSector)
{
    uint32_t u32NowUs     = HALL_PrvGetTimeUs();
    uint8_t  u8StableHall = HALL_DrvReadStablePort();
    if ((u8StableHall < 1U) || (u8StableHall > 6U))
    {
        return false;
    }

    uint32_t u32Primask = __get_PRIMASK();
    __disable_irq();

    if (u8StableHall == s_tHallCtx.u8CurrSector)
    {
        if (u32Primask == 0UL) { __enable_irq(); }
        return false;
    }

    uint32_t u32DeltaUs = u32NowUs - s_tHallCtx.u32LastEdgeUs;

    if ((s_tHallCtx.u32TotalSteps > 0UL) && (u32DeltaUs < HALL_MIN_STEP_INTERVAL_US))
    {
        if (u32Primask == 0UL) { __enable_irq(); }
        return false;
    }

    if ((s_tHallCtx.u32TotalSteps > 0UL) && (u32DeltaUs >= HALL_STOP_TIMEOUT_US))
    {
        HALL_PrvResetFilterState();
    }

    s_tHallCtx.u8CurrSector  = u8StableHall;
    s_tHallCtx.u32LastEdgeUs = u32NowUs;
    s_tHallCtx.u32TotalSteps++;
    s_tHallCtx.u16TimeoutMs  = 0U;

    if ((s_tHallCtx.u32TotalSteps > 1UL) && (u32DeltaUs > 0UL))
    {
        s_tHallCtx.au32PeriodBuf[s_tHallCtx.u8FilterIdx++] = u32DeltaUs;
        if (s_tHallCtx.u8FilterIdx >= HALL_FILTER_DEPTH)
        {
            s_tHallCtx.u8FilterIdx = 0U;
            s_tHallCtx.bFilterFull = true;
        }
        HALL_PrvUpdateSpeed(u32DeltaUs);
    }

    if (u32Primask == 0UL)
    {
        __enable_irq();
    }

    if (pu8OutNewSector != NULL)
    {
        *pu8OutNewSector = u8StableHall;
    }
    return true;
}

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
            s_tHallCtx.fSpeedRpm    = HALL_PrvCalcBoundedSpeedF(s_tHallCtx.fSpeedRpm,
                                                                s_tHallCtx.u32TotalSteps,
                                                                s_tHallCtx.u32LastEdgeUs);
        }
    }
    else if (s_tHallCtx.fSpeedRpm > 0.0f)
    {
        s_tHallCtx.fSpeedRpm = 0.0f;
    }

    if (u32Primask == 0UL)
    {
        __enable_irq();
    }
}

float HALL_DrvGetSpeedRpmF(void)
{
    uint32_t u32Primask = __get_PRIMASK();
    __disable_irq();

    float    fRpm          = s_tHallCtx.fSpeedRpm;
    uint32_t u32TotalSteps = s_tHallCtx.u32TotalSteps;
    uint32_t u32LastEdgeUs = s_tHallCtx.u32LastEdgeUs;

    if (u32Primask == 0UL)
    {
        __enable_irq();
    }

    return HALL_PrvCalcBoundedSpeedF(fRpm, u32TotalSteps, u32LastEdgeUs);
}

int32_t HALL_DrvGetSpeedRpm(void)
{
    float fRpm = HALL_DrvGetSpeedRpmF();
    return (fRpm > 0.0f) ? (int32_t)(fRpm + 0.5f) : 0L;
}

