/**
 * @file    my_bldc_control.c
 * @brief   BLDC 顶层控制协调器：TIM5(20us) 换相调度 + TIM7(50us) 双闭环 + TIM6(1ms) 看门狗
 * @note    1. 移除易在轻载/低占空比下误触发的 BLDC_FAULT_NO_CURRENT 保护。
 *          2. 优化 PrimeSpeed() 无扰切入逻辑，消除开环切闭环瞬间的转速上冲与转矩跌落。
 *          3. 新增运行时动态调节闭环最大负载电流与强拖起步电流接口。
 */
#include "my_bldc_control.h"
#include "My_Current_Loop.h"
#include "My_Speed_Loop.h"
#include "get_adc.h"
#include "tim.h"

#define LOW_PINS (PM1_PWM_UL_Pin | PM1_PWM_VL_Pin | PM1_PWM_WL_Pin)

typedef struct
{
    volatile uint32_t *high; /*!< 上桥 PWM 比较寄存器指针 */
    uint16_t low;            /*!< 下桥导通 GPIO 引脚掩码 */
} Bridge_t;

static const Bridge_t bridge[7] = {
    {NULL, 0U},
    {&TIM1->CCR1, PM1_PWM_WL_Pin}, /* 步1: U+ W- */
    {&TIM1->CCR2, PM1_PWM_UL_Pin}, /* 步2: V+ U- */
    {&TIM1->CCR2, PM1_PWM_WL_Pin}, /* 步3: V+ W- */
    {&TIM1->CCR3, PM1_PWM_VL_Pin}, /* 步4: W+ V- */
    {&TIM1->CCR1, PM1_PWM_VL_Pin}, /* 步5: U+ V- */
    {&TIM1->CCR3, PM1_PWM_UL_Pin}  /* 步6: W+ U- */
};

static struct
{
    volatile bool running;
    bool ready;
    volatile SlDir_e request;
    volatile uint32_t target;
    volatile uint8_t step;
    volatile uint16_t duty;
    volatile uint16_t command;
    volatile uint32_t lastFast;
    volatile uint32_t lastPi;
    uint32_t seenFast;
    uint32_t seenPi;
    uint32_t fastStaleMs;
    uint32_t piStaleMs;
    volatile BldcSnapshot_t first;
    uint32_t offSince;
    uint16_t unloadCcr;
    uint8_t speedDiv;
    bool primed;
    volatile bool limited;
    uint32_t maxLoadCurrentMa; /*!< 可动态调节的闭环最大输出电流 [mA] */
    uint32_t openBaseMa;       /*!< 可动态调节的强拖起步基础电流 [mA] */
    uint32_t openMaxMa;        /*!< 可动态调节的强拖补流上限 [mA] */
    CurrentLoop_Ctx_t current;
    SpeedLoop_Ctx_t speed;
} motor;

/** @brief 读取三相硬件反电势比较器原始电平 (U/V/W = bit0/1/2) */
static inline uint8_t RawZero(void)
{
    return (uint8_t)((PM1_ZEROU_GPIO_Port->IDR & (PM1_ZEROU_Pin | PM1_ZEROV_Pin | PM1_ZEROW_Pin)) / PM1_ZEROU_Pin);
}

/** @brief 控制栅极驱动芯片使能引脚 (SD) */
static inline void Gate(bool enable)
{
    PM1_CTRL_SD_GPIO_Port->BSRR = enable ? (uint32_t)PM1_CTRL_SD_Pin : ((uint32_t)PM1_CTRL_SD_Pin << 16U);
}

/** @brief 立即关断全桥六只功率管 */
static void AllOff(void)
{
    TIM1->CCR1  = 0U;
    TIM1->CCR2  = 0U;
    TIM1->CCR3  = 0U;
    GPIOB->BSRR = (uint32_t)LOW_PINS << 16U;
    motor.step  = 0U;
    motor.duty  = 0U;
}

/** @brief 硬件级紧急关断（供故障保护与异常中断调用） */
void BLDC_CtrlEmergencyOff(void)
{
    Gate(false);
    AllOff();
}

static void StopLocked(void)
{
    motor.running = false;
    BLDC_CtrlEmergencyOff();
    motor.command = 0U;
    motor.target  = 0U;
    SL_DrvStop();
}

static void Capture(BldcSnapshot_t *s, uint8_t raw)
{
    s->motion     = *SL_DrvStatus();
    s->requested  = motor.request;
    s->targetRpm  = motor.target;
    s->timeMs     = HAL_GetTick();
    s->stateMs    = (s->motion.state == SL_STATE_IDLE) ? 0U : ((TIM5->CNT - s->motion.stateSince) / 1000U);
    s->currentMa  = ADC_DrvGetLoopCurrentIcmA();
    s->dutyCcr    = motor.duty;
    s->activeStep = motor.step;
    s->raw        = raw;
    s->fault      = BLDC_FAULT_NONE;
}

/** @brief 锁定首故障快照并立刻切断功率级 */
void BLDC_CtrlTrip(BldcFault_e fault, int32_t currentMa)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    if (motor.first.fault == BLDC_FAULT_NONE)
    {
        BldcSnapshot_t snapshot;
        uint8_t raw = RawZero();
        Gate(false);
        Capture(&snapshot, raw);
        snapshot.fault     = fault;
        snapshot.currentMa = currentMa;
        motor.first        = snapshot;
        StopLocked();
    }
    __set_PRIMASK(mask);
}

void BLDC_CtrlReadSnapshot(BldcSnapshot_t *out)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    if (motor.first.fault != BLDC_FAULT_NONE)
    {
        *out = motor.first;
    }
    else
    {
        Capture(out, RawZero());
    }
    __set_PRIMASK(mask);
}

void BLDC_CtrlClearFaults(void)
{
    if (!motor.running && motor.ready)
    {
        CurrentLoop_ClearFault(&motor.current);
        SpeedLoop_ClearFault(&motor.speed);
        motor.first = (BldcSnapshot_t){.fault = BLDC_FAULT_NONE};
    }
}

void BLDC_CtrlStop(void)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    StopLocked();
    __set_PRIMASK(mask);
}

void BLDC_CtrlInit(void)
{
    BldcFault_e adcStatus;
    BLDC_CtrlStop();

    motor.request          = SL_DIR_CW;
    motor.maxLoadCurrentMa = CURR_LOOP_DEFAULT_MAX_TARGET_MA;
    motor.openBaseMa       = SL_OPEN_MA;
    motor.openMaxMa        = SL_OPEN_MAX_MA;

    CurrentLoop_Init(&motor.current, BLDC_CURR_LOOP_DT_SEC, (uint16_t)(TIM1->ARR + 1U),
                     (float)motor.maxLoadCurrentMa);
    SpeedLoop_Init(&motor.speed, BLDC_SPEED_LOOP_DT_SEC, SPEED_LOOP_DEFAULT_MAX_RPM,
                   (float)motor.maxLoadCurrentMa);

    TIM5->CNT = 0U;
    if ((HAL_TIM_Base_Start(&htim5) != HAL_OK) ||
        (HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1) != HAL_OK) ||
        (HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2) != HAL_OK) ||
        (HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3) != HAL_OK) ||
        (HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_4) != HAL_OK))
    {
        BLDC_CtrlTrip(BLDC_FAULT_TIMER, 0);
        return;
    }

    adcStatus = ADC_DrvInit();
    if (adcStatus != BLDC_FAULT_NONE)
    {
        BLDC_CtrlTrip(adcStatus, 0);
        return;
    }

    __HAL_TIM_CLEAR_FLAG(&htim5, TIM_FLAG_CC1);
    TIM5->CCR1 = TIM5->CNT + SL_CTRL_TICK_US;
    __HAL_TIM_CLEAR_FLAG(&htim6, TIM_FLAG_UPDATE);
    __HAL_TIM_CLEAR_FLAG(&htim7, TIM_FLAG_UPDATE);

    if ((HAL_TIM_OC_Start_IT(&htim5, TIM_CHANNEL_1) != HAL_OK) ||
        (HAL_TIM_Base_Start_IT(&htim7) != HAL_OK) ||
        (HAL_TIM_Base_Start_IT(&htim6) != HAL_OK))
    {
        BLDC_CtrlTrip(BLDC_FAULT_TIMER, 0);
        return;
    }
    motor.ready = true;
}

void BLDC_CtrlSetTargetSpeedRpm(uint32_t rpm)
{
    if (rpm == 0U)
    {
        BLDC_CtrlStop();
    }
    else if (motor.running)
    {
        motor.target = (rpm < SPEED_LOOP_DEFAULT_MAX_RPM) ? rpm : SPEED_LOOP_DEFAULT_MAX_RPM;
    }
}

/** @brief 运行中动态调节闭环最大负载电流（即实时调整电机最大输出转矩）[mA] */
void BLDC_CtrlSetMaxCurrentMa(uint32_t maxMa)
{
    if (maxMa < 300U)
    {
        maxMa = 300U;
    }
    if (maxMa >= CURR_LOOP_DEFAULT_OC_FAULT_MA)
    {
        maxMa = CURR_LOOP_DEFAULT_OC_FAULT_MA - 200U;
    }
    motor.maxLoadCurrentMa = maxMa;
    CurrentLoop_SetMaxTargetMa(&motor.current, (float)maxMa);
    SpeedLoop_SetMaxOutputCurrentMa(&motor.speed, (float)maxMa);
}

/** @brief 运行前/中动态调节强拖起步基础电流与自动补流上限 [mA] */
void BLDC_CtrlSetOpenLoopCurrentMa(uint32_t baseMa, uint32_t maxMa)
{
    if (baseMa < 200U)
    {
        baseMa = 200U;
    }
    if (maxMa < baseMa)
    {
        maxMa = baseMa;
    }
    if (maxMa > motor.maxLoadCurrentMa)
    {
        maxMa = motor.maxLoadCurrentMa;
    }
    motor.openBaseMa = baseMa;
    motor.openMaxMa  = maxMa;
}

void BLDC_CtrlStart(SlDir_e dir, uint32_t rpm)
{
    if (!motor.ready || motor.running || (motor.first.fault != BLDC_FAULT_NONE) || (rpm == 0U))
    {
        return;
    }
    CurrentLoop_SetEnable(&motor.current, false);
    SpeedLoop_SetEnable(&motor.speed, false);
    motor.command     = 0U;
    motor.primed      = false;
    motor.request     = dir;
    motor.target      = (rpm < SPEED_LOOP_DEFAULT_MAX_RPM) ? rpm : SPEED_LOOP_DEFAULT_MAX_RPM;
    motor.fastStaleMs = 0U;
    motor.piStaleMs   = 0U;
    SL_DrvStart(dir, TIM5->CNT, RawZero());
    motor.running = true;
}

void BLDC_CtrlSetDirection(SlDir_e dir)
{
    motor.request = dir;
}

/** @brief 非阻塞硬件死区换相执行：先全关断，满足死区时间后再开通目标相 */
static void ApplyStep(uint32_t now, uint8_t step, uint16_t ccr)
{
    if ((motor.step != 0U) && (motor.step != step))
    {
        AllOff();
        motor.offSince = TIM5->CNT;
        return;
    }
    if (motor.step == 0U)
    {
        if ((now - motor.offSince) < BLDC_DEADTIME_US)
        {
            return;
        }
        GPIOB->BSRR = bridge[step].low;
        motor.step  = step;
    }
    *bridge[step].high = ccr;
    motor.duty         = ccr;
}

/** @brief TIM5 (20us) 高速换相与反电势检测中断服务函数 */
void BLDC_CtrlOnTim5OcIsr(void)
{
    uint32_t now                  = TIM5->CNT;
    const volatile SlStatus_t *sl = SL_DrvStatus();
    SlState_e oldState            = sl->state;
    uint8_t raw;
    BldcFault_e fault;

    motor.lastFast = now;
    if (!motor.running)
    {
        return;
    }

    raw = RawZero();
    SL_DrvRequestReverse(motor.request, now, raw);

    if ((oldState == SL_STATE_BOOT) &&
        ((now - sl->stateSince) >= SL_BOOT_CHARGE_US) &&
        ((now - ADC_DrvLastValidUs()) >= SL_BOOT_CHARGE_US))
    {
        BLDC_CtrlTrip(BLDC_FAULT_ADC_STALE, ADC_DrvGetLoopCurrentIcmA());
        return;
    }

    fault = SL_DrvTick(now, raw, motor.target, motor.limited);
    if (fault != BLDC_FAULT_NONE)
    {
        BLDC_CtrlTrip(fault, ADC_DrvGetLoopCurrentIcmA());
        return;
    }

    if (sl->state != oldState)
    {
        if (sl->state == SL_STATE_UNLOAD)
        {
            motor.unloadCcr = motor.command;
        }
        if (sl->step == 0U)
        {
            motor.command = 0U;
            if (sl->state != SL_STATE_BOOT_GAP)
            {
                Gate(false);
            }
            AllOff();
            motor.offSince = TIM5->CNT;
            if (sl->state == SL_STATE_BOOT)
            {
                GPIOB->BSRR = LOW_PINS;
                Gate(true);
            }
        }
    }

    if (sl->step != 0U)
    {
        uint16_t ccr = motor.command;
        if (sl->state == SL_STATE_UNLOAD)
        {
            uint32_t total = SL_REVERSE_UNLOAD_MS * 1000UL;
            ccr            = (uint16_t)((uint32_t)motor.unloadCcr * (total - (now - sl->stateSince)) / total);
        }
        ApplyStep(now, sl->step, ccr);
    }
}

/**
 * @brief 无感切入闭环时的速度环无扰预装载 (Bumpless Transfer)
 * @note  融合当前强拖电流与实测平滑电流作为积分起点，同步对齐斜坡转速，
 *        消除开环切闭环瞬间的转矩跌落或转速上冲。
 */
static void PrimeSpeed(float rpm)
{
    SpeedLoop_Ctx_t *s = &motor.speed;
    float targetMa     = motor.current.fRampedTargetMa;
    float measuredMa   = motor.current.fFilteredCurrMa;
    /* 取实测电流与指令电流的加权平滑值，避免强拖高电流导致切闭环瞬间飞升 */
    float initial      = (measuredMa < targetMa) ? (0.7f * measuredMa + 0.3f * targetMa) : targetMa;

    SpeedLoop_SetEnable(s, true);
    s->fFilteredSpeedRpm   = rpm;
    s->fRampedTargetRpm    = rpm;
    s->fOutputCurrentMa    = initial;
    s->tPid.accumulated    = initial;
    s->tPid.output         = initial;
    s->tPid.feedback_prev  = rpm;
    s->tPid.feedback_prev2 = rpm;
    s->tPid.initialized    = 1U;
    motor.speedDiv         = 0U;
    motor.primed           = true;
}

static inline float Ramp(float from, float to, uint32_t ageUs, uint32_t durationMs)
{
    uint32_t end = durationMs * 1000UL;
    return (ageUs >= end) ? to : (from + (to - from) * (float)ageUs / (float)end);
}

/** @brief 计算强拖阶段随时间与补流量平滑放开的占空比上限 */
static float OpenCap(uint32_t ageUs, uint32_t boostMa)
{
    float base     = Ramp(SL_ALIGN_DUTY_PCT, SL_OPEN_BASE_PCT, ageUs, SL_OPEN_RAMP_MS);
    uint32_t span  = (motor.openMaxMa > motor.openBaseMa) ? (motor.openMaxMa - motor.openBaseMa) : 1U;
    float ratio    = (float)boostMa / (float)span;
    if (ratio > 1.0f)
    {
        ratio = 1.0f;
    }
    return base + (float)(SL_OPEN_DUTY_PCT - SL_OPEN_BASE_PCT) * ratio;
}

/** @brief 闭环双环协同解算 */
static float RunSpeed(const SlStatus_t *s, uint32_t ageUs)
{
    if (!motor.primed)
    {
        PrimeSpeed(s->speedRpm);
    }
    if (++motor.speedDiv >= BLDC_SPEED_DIV)
    {
        motor.speedDiv = 0U;
        SpeedLoop_SetTargetRpm(&motor.speed, (float)motor.target);
        CurrentLoop_SetTargetMa(&motor.current, SpeedLoop_Update(&motor.speed, s->speedRpm));
    }
    if (s->speedRpm >= CURR_LOOP_HIGH_SPD_ENTER_RPM)
    {
        CurrentLoop_SelectParamSet(&motor.current, 2U);
    }
    else if (s->speedRpm < CURR_LOOP_HIGH_SPD_EXIT_RPM)
    {
        CurrentLoop_SelectParamSet(&motor.current, 1U);
    }
    return Ramp(OpenCap(SL_OPEN_RAMP_MS * 1000UL, s->boostMa), BLDC_RUN_DUTY_PCT, ageUs, SL_HANDOFF_RAMP_MS);
}

/** @brief TIM7 (50us) 电流内环与速度外环中断服务函数 */
void BLDC_CtrlOnTim7UpdateIsr(void)
{
    uint32_t now = TIM5->CNT;
    uint32_t mask;
    uint32_t age;
    SlStatus_t s;
    float cap;
    int32_t ma;
    uint16_t output;

    motor.lastPi = now;
    if (!motor.running)
    {
        return;
    }

    mask = __get_PRIMASK();
    __disable_irq();
    s   = *SL_DrvStatus();
    now = TIM5->CNT;
    __set_PRIMASK(mask);

    age = now - s.stateSince;
    ma  = ADC_DrvGetLoopCurrentIcmA();

    if (s.step == 0U)
    {
        CurrentLoop_SetEnable(&motor.current, false);
        SpeedLoop_SetEnable(&motor.speed, false);
        motor.primed  = false;
        motor.limited = false;
        return;
    }
    if (s.state == SL_STATE_UNLOAD)
    {
        return;
    }

    CurrentLoop_SetEnable(&motor.current, true);

    if (s.state == SL_STATE_ALIGN)
    {
        cap = Ramp(SL_ALIGN_START_PCT, SL_ALIGN_DUTY_PCT, age, SL_ALIGN_RAMP_MS);
        CurrentLoop_SetTargetMa(&motor.current, SL_ALIGN_MA);
        if (!motor.current.tPid.initialized && (motor.current.tPid.Ki > 0.0f) && (ma < (int32_t)SL_ALIGN_MA))
        {
            motor.current.tPid.integral =
                (float)(TIM1->ARR + 1U) * (0.01f * SL_ALIGN_START_PCT) / motor.current.tPid.Ki;
        }
    }
    else if (s.state == SL_STATE_OPEN_RAMP)
    {
        float base = Ramp(SL_ALIGN_MA, (float)motor.openBaseMa, age, SL_OPEN_RAMP_MS);
        CurrentLoop_SetTargetMa(&motor.current, base + (float)s.boostMa);
        cap = OpenCap(age, s.boostMa);
    }
    else
    {
        cap = RunSpeed(&s, age);
        if (SpeedLoop_IsFault(&motor.speed))
        {
            BLDC_CtrlTrip(BLDC_FAULT_OVERSPEED, ma);
            return;
        }
    }

    motor.current.tPid.output_max = cap * (float)(TIM1->ARR + 1U) * 0.01f;
    output                        = CurrentLoop_Update(&motor.current, (float)ma);

    if (CurrentLoop_IsFault(&motor.current))
    {
        BLDC_CtrlTrip(BLDC_FAULT_OVERCURRENT, ma);
        return;
    }

    mask = __get_PRIMASK();
    __disable_irq();
    if (motor.running && (SL_DrvStatus()->state == s.state))
    {
        motor.limited = (s.state == SL_STATE_OPEN_RAMP) &&
                        (((float)output + 1.0f) >= motor.current.tPid.output_max) &&
                        ((motor.current.fFilteredCurrMa * 100.0f) <
                         (motor.current.fRampedTargetMa * (100U - SL_OPEN_CURRENT_TOL_PCT)));
        motor.command = output;
    }
    __set_PRIMASK(mask);
}

/** @brief TIM6 (1ms) 独立看门狗与后台慢任务中断（已剔除轻载易误报的无电流故障） */
void BLDC_CtrlOnTim6UpdateIsr(void)
{
    if (motor.running)
    {
        uint32_t fast  = motor.lastFast;
        uint32_t pi    = motor.lastPi;
        uint32_t valid = ADC_DrvLastValidUs();
        uint32_t since = SL_DrvStatus()->stateSince;
        uint32_t now   = TIM5->CNT;

        motor.fastStaleMs = (fast == motor.seenFast) ? (motor.fastStaleMs + 1U) : 0U;
        motor.piStaleMs   = (pi == motor.seenPi) ? (motor.piStaleMs + 1U) : 0U;
        motor.seenFast    = fast;
        motor.seenPi      = pi;

        if ((motor.fastStaleMs >= CTRL_WATCHDOG_MS) || (motor.piStaleMs >= CTRL_WATCHDOG_MS))
        {
            BLDC_CtrlTrip(BLDC_FAULT_TIMER, ADC_DrvGetLoopCurrentIcmA());
        }
        else if ((SL_DrvStatus()->step != 0U) && ((now - valid) > ADC_STALE_US) && ((now - since) > ADC_STALE_US))
        {
            BLDC_CtrlTrip(BLDC_FAULT_ADC_STALE, ADC_DrvGetLoopCurrentIcmA());
        }
    }
    ADC_DrvProcessRegularTask();
}

BldcFault_e BLDC_CtrlFault(void)                { return motor.first.fault; }
bool BLDC_CtrlIsRunning(void)                   { return motor.running; }
uint32_t BLDC_CtrlGetTargetSpeedRpm(void)       { return motor.target; }
uint8_t BLDC_CtrlGetActiveStep(void)            { return motor.step; }
float BLDC_CtrlGetActiveDutyPercent(void)       { return (float)motor.duty * 100.0f / (float)(TIM1->ARR + 1U); }
float BLDC_CtrlGetRampedSpeedRpm(void)          { return (motor.running && (SL_DrvStatus()->state == SL_STATE_CLOSED_LOOP)) ? motor.speed.fRampedTargetRpm : 0.0f; }
float BLDC_CtrlGetTargetCurrentMa(void)         { return (motor.running && (SL_DrvStatus()->step != 0U) && (SL_DrvStatus()->state != SL_STATE_UNLOAD)) ? motor.current.fRampedTargetMa : 0.0f; }


