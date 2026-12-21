/*
 * Host regression using production commutation, ADC, PI and fault logic.
 * Synthetic GPIO events test timing and sequencing, not motor dynamics.
 */
#include "tim.h"
#include "my_bldc_control.h"
#include "get_adc.h"
#include "My_Speed_Loop.h"
#include "My_Current_Loop.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

Timer pwm, clockUs;
Port portB, sd, zc;
Adc ain;
static const volatile SlStatus_t *s;
static uint32_t ticks;
static uint32_t stepStart;
static uint32_t phase = 50U;
static uint32_t input = 1551U;
static bool samples   = true;
static bool noise;
static bool stimulus = true;
static bool fast     = true;
static bool independent;
static uint8_t rotorRaw;
static uint8_t rotorIndex;
static uint32_t rotorDue;
static uint32_t rotorPeriod;
static uint32_t rotorFloor;
static uint32_t passed;

static void Pass(const char *what)
{
    printf("PASS %02lu  %s\n", (unsigned long)++passed, what);
}

static void UpdatePort(Port *p)
{
    p->ODR  = (p->ODR | (p->BSRR & 65535U)) & ~(p->BSRR >> 16U);
    p->BSRR = 0U;
}

static uint8_t EdgeInput(void)
{
    static const uint8_t masks[] = {0, 2, 4, 1, 1, 4, 2};
    static const bool rise[]     = {false, true, true, false, true, false, false};
    uint32_t elapsed             = clockUs.CNT - stepStart;
    uint32_t period              = s->stepUs;
    uint32_t crossing            = period * phase / 100U + SL_HW_FILTER_LAG_US;
    uint8_t step                 = s->step;
    bool post                    = elapsed >= crossing;
    if (independent)
    {
        /* Independent CW rotor. Successive crossings toggle V,U,W,V,U,W. */
        static const uint8_t masksCw[] = {2, 1, 4, 2, 1, 4};
        if ((int32_t)(clockUs.CNT - rotorDue) >= 0)
        {
            rotorRaw ^= masksCw[rotorIndex];
            rotorIndex = (uint8_t)((rotorIndex + 1U) % 6U);
            if (rotorPeriod > rotorFloor)
            {
                rotorPeriod -= rotorPeriod / 80U;
                if (rotorPeriod < rotorFloor)
                    rotorPeriod = rotorFloor;
            }
            rotorDue += rotorPeriod;
        }
        return rotorRaw;
    }
    if (!step || !stimulus)
    {
        return noise ? (uint8_t)((ticks / 500U) & 7U) : 0U;
    }
    if (noise && elapsed >= period / 4U && elapsed < period / 4U + 40U)
    {
        post = true;
    }
    return (post == (rise[step] == (s->direction == SL_DIR_CW))) ? masks[step] : 0U;
}

/* 10 us scheduler, 50 kHz commutation, 20 kHz current and 1 kHz watchdog. */
static void Tick(void)
{
    uint8_t prev = s->step;
    uint32_t drive;
    ++ticks;
    clockUs.CNT += 10U;
    zc.IDR = EdgeInput() * PM1_ZEROU_Pin;
    if (ticks % 2U == 0U && fast)
    {
        BLDC_CtrlOnTim5OcIsr();
        if (prev != s->step)
        {
            stepStart = clockUs.CNT;
        }
    }
    UpdatePort(&sd);
    UpdatePort(&portB);
    drive = pwm.CCR1 | pwm.CCR2 | pwm.CCR3;
    if (drive != 0U)
    {
        assert(sd.ODR != 0U && portB.ODR != 0U && (portB.ODR & (portB.ODR - 1U)) == 0U);
        assert((pwm.CCR1 != 0U) + (pwm.CCR2 != 0U) + (pwm.CCR3 != 0U) == 1);
        assert(!(pwm.CCR1 && (portB.ODR & PM1_PWM_UL_Pin)));
        assert(!(pwm.CCR2 && (portB.ODR & PM1_PWM_VL_Pin)));
        assert(!(pwm.CCR3 && (portB.ODR & PM1_PWM_WL_Pin)));
    }
    if (s->state == SL_STATE_COAST_REVERSE || s->state == SL_STATE_COAST_START)
    {
        assert(sd.ODR == 0U && drive == 0U && portB.ODR == 0U);
    }
    if (ticks % 5U == 0U)
    {
        if (samples)
        {
            ain.JDR1 = BLDC_CtrlGetActiveStep() ? input : 1551U;
            ADC_DrvInjectedConvIsr();
        }
        BLDC_CtrlOnTim7UpdateIsr();
    }
    if (ticks % 100U == 0U)
    {
        BLDC_CtrlOnTim6UpdateIsr();
    }
    UpdatePort(&sd);
    UpdatePort(&portB);
}

static void ForUs(uint32_t us)
{
    for (uint32_t i = 0; i < us / 10U; ++i)
    {
        Tick();
    }
}

static void Wait(SlState_e state, uint32_t maxUs)
{
    uint32_t start = clockUs.CNT;
    while (s->state != state && clockUs.CNT - start < maxUs && BLDC_CtrlFault() == BLDC_FAULT_NONE)
    {
        Tick();
    }
    if (s->state != state)
    {
        fprintf(stderr, "Expected state %u, got %u, fault %u\n", state, s->state, BLDC_CtrlFault());
    }
    assert(s->state == state);
}

static void Start(SlDir_e dir)
{
    BLDC_CtrlStop();
    UpdatePort(&sd);
    UpdatePort(&portB);
    BLDC_CtrlClearFaults();
    samples     = true;
    stimulus    = true;
    fast        = true;
    phase       = 50U;
    noise       = false;
    input       = 1551U;
    independent = false;
    BLDC_CtrlStart(dir, 500U);
    Wait(SL_STATE_ALIGN, 400000U);
    ForUs(500U);
    assert(fabsf(BLDC_CtrlGetActiveDutyPercent() - SL_ALIGN_START_PCT) < 0.15f);
    ForUs(39500U);
    input = 1651U;
    ForUs(SL_ALIGN_TIME_MS * 1000U - 60000U);
    assert(s->state == SL_STATE_ALIGN);
    assert(BLDC_CtrlGetActiveDutyPercent() <= SL_ALIGN_DUTY_PCT + 0.01f);
    assert(ADC_DrvGetLoopCurrentIcmA() >= 665 && ADC_DrvGetLoopCurrentIcmA() <= 675);
}

static void Expect(BldcFault_e fault, SlState_e state)
{
    BldcSnapshot_t record;
    BLDC_CtrlReadSnapshot(&record);
    if (record.fault != fault)
    {
        fprintf(stderr, "Expected fault %u, got %u in state %u\n", fault, record.fault, record.motion.state);
    }
    assert(record.fault == fault && record.motion.state == state);
    assert(!BLDC_CtrlIsRunning() && s->state == SL_STATE_IDLE);
    assert(!(pwm.CCR1 | pwm.CCR2 | pwm.CCR3 | portB.ODR | sd.ODR));
    BLDC_CtrlStart(SL_DIR_CW, 500U);
    BLDC_CtrlTrip(BLDC_FAULT_STATE, 0);
    assert(!BLDC_CtrlIsRunning() && BLDC_CtrlFault() == fault);
}

static void StartupTests(void)
{
    for (int i = 1; i <= 2; ++i)
    {
        static const uint8_t order[2][6] = {{4, 6, 2, 3, 1, 5}, {1, 3, 2, 6, 4, 5}};
        SlDir_e dir                      = (SlDir_e)i;
        Start(dir);
        Wait(SL_STATE_OPEN_RAMP, 50000U);
        for (unsigned j = 0U; j < 6U; ++j)
        {
            assert(s->step == order[i - 1][j]);
            uint8_t st = s->step;
            while (s->step == st && BLDC_CtrlIsRunning())
                Tick();
        }
        noise = true;
        Wait(SL_STATE_CLOSED_LOOP, 900000U);
        assert(s->lockEdges >= SL_OPEN_LOCK_EDGES && s->speedRpm > 300.0f);
        assert(BLDC_CtrlGetActiveStep() == 0U); /* Break before make. */
        ForUs(100U);
        assert(BLDC_CtrlGetActiveDutyPercent() > 0.0f);
        assert(BLDC_CtrlGetActiveDutyPercent() <= SL_OPEN_DUTY_PCT + 0.2f);
        ForUs(150000U);
        assert(s->state == SL_STATE_CLOSED_LOOP && s->misses == 0);
        Pass(i == 1 ? "CCW order, noise rejection, handoff, bridge interlock"
                    : "CW order, noise rejection, handoff, bridge interlock");
    }
}

static void ReverseTests(void)
{
    noise = false;
    BLDC_CtrlSetDirection(SL_DIR_CCW);
    Wait(SL_STATE_UNLOAD, 100U);
    uint32_t start = clockUs.CNT;
    float duty     = BLDC_CtrlGetActiveDutyPercent();
    ForUs(13000U);
    assert(BLDC_CtrlGetActiveDutyPercent() <= duty);
    Wait(SL_STATE_COAST_REVERSE, 15000U);
    assert(clockUs.CNT - start <= 25100U);
    ForUs(180000U);
    BLDC_CtrlSetDirection(SL_DIR_CW);
    ForUs(100000U);
    BLDC_CtrlSetDirection(SL_DIR_CCW);
    Wait(SL_STATE_BOOT, 80000U);
    assert(s->direction == SL_DIR_CCW);
    input = 1551U;
    Wait(SL_STATE_ALIGN, 3000U);
    ForUs(40000U);
    input = 1651U;
    Wait(SL_STATE_CLOSED_LOOP, 1000000U);
    assert(s->direction == SL_DIR_CCW);
    Pass("unload, quiet coast, latest direction wins, CCW reacquisition");
    BLDC_CtrlSetDirection(SL_DIR_CW);
    Wait(SL_STATE_COAST_REVERSE, 30000U);
    noise = true;
    ForUs(3600000U);
    Expect(BLDC_FAULT_COAST, SL_STATE_COAST_REVERSE);
    Pass("persistent motion blocks reversal and latches 11 in coast");
}

static void EdgeTests(void)
{
    Start(SL_DIR_CW);
    stimulus = false;
    ForUs(780000U);
    Expect(BLDC_FAULT_NO_EDGE, SL_STATE_OPEN_RAMP);
    Pass("static comparator cannot lock, startup timeout 31");
    BldcSnapshot_t freeze;
    BLDC_CtrlReadSnapshot(&freeze);
    assert(freeze.stateMs == SL_OPEN_NO_EDGE_MS && freeze.motion.lockEdges == 0U);
    assert(freeze.motion.validEdges == 0U && !freeze.motion.toggleMask && !freeze.motion.pullCount);
    assert(freeze.motion.lastResult == 1U || freeze.motion.lastResult == 2U);
    BLDC_CtrlClearFaults();
    BLDC_CtrlReadSnapshot(&freeze);
    assert(freeze.fault == BLDC_FAULT_NONE && freeze.motion.lastResult == 0U);
    Pass("fault 31 keeps open-loop diagnostics until operator clears them");
    Start(SL_DIR_CCW);
    phase = 26U;
    ForUs(1600000U);
    Expect(BLDC_FAULT_SYNC, SL_STATE_OPEN_RAMP);
    Pass("out-of-lock phase cannot transfer, startup timeout 32");
    Start(SL_DIR_CCW);
    phase = 78U;
    Wait(SL_STATE_OPEN_RAMP, 40000U);
    ForUs(210000U);
    assert(s->boostMa > 0 && s->boostMa <= SL_OPEN_MAX_MA - SL_OPEN_MA);
    assert(s->state == SL_STATE_OPEN_RAMP && s->lockEdges == 0U);
    phase = 50U;
    Wait(SL_STATE_CLOSED_LOOP, 900000U);
    Pass("late edges request bounded current assistance then recover");
    stimulus = false;
    ForUs(70000U);
    Expect(BLDC_FAULT_LOST, SL_STATE_CLOSED_LOOP);
    Pass("loss of synchronization stops drive and retains 41");
    Start(SL_DIR_CW);
    Wait(SL_STATE_CLOSED_LOOP, 1000000U);
    stimulus     = false;
    uint32_t old = s->stepUs;
    ForUs(old + 150U);
    assert(s->misses == 1U);
    stimulus = true;
    ForUs(old);
    assert(s->misses == 0U && s->stepUs < old * 11U / 10U);
    Pass("one missing crossing recovers without halving speed");
}

/* Once the ramp reaches acquisition speed the GPIO clock is independent
 * of subsequent step changes, including phase trim and transfer. */
static void FreeRunningCapture(void)
{
    static const uint8_t code[] = {1U, 3U, 2U, 6U, 4U, 5U};
    for (uint32_t first = 1200U; first <= 8400U; first += 7200U)
    {
        Start(SL_DIR_CW);
        Wait(SL_STATE_OPEN_RAMP, 40000U);
        stimulus = false;
        while (s->state == SL_STATE_OPEN_RAMP && s->stepUs > SL_OPEN_MAX_LOCK_STEP_US)
            Tick();
        assert(s->state == SL_STATE_OPEN_RAMP);
        for (rotorIndex = 0; rotorIndex < 6U; ++rotorIndex)
        {
            if (code[rotorIndex] == s->step)
                break;
        }
        assert(rotorIndex < 6U);
        rotorRaw    = code[rotorIndex];
        rotorPeriod = rotorFloor = 10000U;
        rotorDue                 = clockUs.CNT + first + SL_HW_FILTER_LAG_US;
        independent              = true;
        Wait(SL_STATE_CLOSED_LOOP, 450000U);
        ForUs(1200000U);
        assert(s->state == SL_STATE_CLOSED_LOOP && s->misses == 0U);
        assert(fabsf(s->speedRpm - 500.0f) < 2.0f && s->toggleMask == 7U);
        independent = false;
        Pass(first == 1200U ? "free-running clock, early first edge, 120 steps at 500 rpm"
                            : "free-running clock, late first edge, 120 steps at 500 rpm");
    }
}

static void TimingTests(void)
{
    static const uint8_t order[] = {1, 3, 2, 6, 4, 5};
    static const uint8_t pre[]   = {1, 3, 2, 6, 4, 5};
    Start(SL_DIR_CW);
    Wait(SL_STATE_CLOSED_LOOP, 900000U);
    for (rotorIndex = 0; rotorIndex < 6; ++rotorIndex)
    {
        if (order[rotorIndex] == s->step)
            break;
    }
    assert(rotorIndex < 6U);
    rotorRaw    = pre[rotorIndex];
    rotorPeriod = s->stepUs;
    rotorDue    = clockUs.CNT + rotorPeriod / 2U + SL_HW_FILTER_LAG_US;
    rotorFloor  = 10000U;
    independent = true;
    ForUs(750000U);
    assert(s->state == SL_STATE_CLOSED_LOOP && fabsf(s->speedRpm - 500.0f) < 2.0f);
    Pass("independent BEMF clock, 10000 us gives 500 mechanical rpm");
    rotorFloor = 625U;
    BLDC_CtrlSetTargetSpeedRpm(8000U);
    ForUs(1400000U);
    assert(s->state == SL_STATE_CLOSED_LOOP && fabsf(s->speedRpm - 8000.0f) < 160.0f);
    Pass("independent BEMF acceleration to 625 us / 8000 rpm");
    rotorFloor = 500U;
    ForUs(90000U);
    Expect(BLDC_FAULT_OVERSPEED, SL_STATE_CLOSED_LOOP);
    independent = false;
    Pass("independent BEMF at 10000 rpm trips 88 with closed-loop snapshot");
}

static void ProtectionTests(void)
{
    Start(SL_DIR_CW);
    input = 3100U;
    ForUs(1000U);
    Expect(BLDC_FAULT_OVERCURRENT, SL_STATE_ALIGN);
    Pass("raw overcurrent during alignment, first fault kept");
    Start(SL_DIR_CW);
    Wait(SL_STATE_OPEN_RAMP, 40000U);
    input = 4095U;
    ForUs(2000U);
    Expect(BLDC_FAULT_ADC_RAIL, SL_STATE_OPEN_RAMP);
    Pass("saturated ADC during open loop");
    Start(SL_DIR_CW);
    samples = false;
    ForUs(4000U);
    Expect(BLDC_FAULT_ADC_STALE, SL_STATE_ALIGN);
    Pass("missing current samples block drive");
    Start(SL_DIR_CW);
    fast = false;
    ForUs(4000U);
    Expect(BLDC_FAULT_TIMER, SL_STATE_ALIGN);
    Pass("missing TIM5 service trips watchdog");
    Start(SL_DIR_CW);
    BLDC_CtrlStop();
    ForUs(100000U);
    assert(!BLDC_CtrlIsRunning() && BLDC_CtrlFault() == BLDC_FAULT_NONE);
    assert(portB.ODR == 0U && sd.ODR == 0U);
    Pass("operator stop cancels start, all outputs off");
    SpeedLoop_Ctx_t speed;
    SpeedLoop_Init(&speed, BLDC_SPEED_LOOP_DT_SEC, SPEED_LOOP_DEFAULT_MAX_RPM, CURR_LOOP_DEFAULT_MAX_TARGET_MA);
    SpeedLoop_SetEnable(&speed, true);
    for (int i = 0; i < (int)SPEED_LOOP_OS_DEBOUNCE_TICKS; ++i)
    {
        SpeedLoop_Update(&speed, SPEED_LOOP_DEFAULT_OS_FAULT_RPM + 1.0f);
    }
    assert(SpeedLoop_IsFault(&speed));
    Pass("speed-loop overspeed counter");
    Start(SL_DIR_CW);
    input = 1551U;
    ForUs(170000U);
    Expect(BLDC_FAULT_NO_CURRENT, SL_STATE_OPEN_RAMP);
    Pass("commanded drive without current, fault 64");
    Start(SL_DIR_CW);
    for (int i = 0; i < 4; ++i)
        BLDC_CtrlOnTim6UpdateIsr();
    UpdatePort(&sd);
    UpdatePort(&portB);
    Expect(BLDC_FAULT_TIMER, SL_STATE_ALIGN);
    Pass("watchdog runs even when the TIM5 time base freezes");
    BLDC_CtrlClearFaults();
    BLDC_CtrlStart(SL_DIR_CCW, 500U);
    samples = false;
    ForUs(370000U);
    Expect(BLDC_FAULT_ADC_STALE, SL_STATE_BOOT);
    Pass("missing precharge samples inhibit alignment");
    ain.JDR1 = 101U;
    assert(ADC_DrvInit() == BLDC_FAULT_OFFSET);
    Pass("out-of-range ADC zero offset rejected");
}

int main(void)
{
    pwm.ARR  = 4199U;
    ain.JDR1 = ain.JDR2 = ain.JDR3 = 1551U;
    ain.SR                         = ADC_SR_JEOC;
    s                              = SL_DrvStatus();
    BLDC_CtrlInit();
    clockUs.CNT = 0xFFF40000U;
    StartupTests();
    assert(clockUs.CNT < 2000000U);
    Pass("32-bit TIM5 wraps during startup");
    ReverseTests();
    EdgeTests();
    FreeRunningCapture();
    TimingTests();
    ProtectionTests();
    printf("%lu tests passed\n", (unsigned long)passed);
    return 0;
}
