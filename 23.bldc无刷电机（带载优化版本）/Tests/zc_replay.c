/*
 * Compare the detector on repeatable digital inputs. Only the fault-frame
 * fields come from VOFA. These are synthetic GPIO traces, not scope captures.
 */
#include "My_Sensorless.h"
#include <assert.h>
#include <stdio.h>

typedef enum
{
    CLEAN,
    RIPPLE,
    EARLY,
    POST_ONLY,
    FLAT,
    REVERSED
} Trace;
static const uint8_t floating[] = {0, 2, 4, 1, 1, 4, 2};
static const uint8_t beforeCw[] = {0, 1, 2, 3, 4, 5, 6};

static void Replay(Trace pattern, SlDir_e dir)
{
    const volatile SlStatus_t *s = SL_DrvStatus();
    BldcFault_e fault            = BLDC_FAULT_NONE;
    uint32_t now = 0, stepStart = 0, openStart = 0, openSteps = 0, runSteps = 0;
    int32_t slip = -12; /* virtual rotor leads a newly driven sector by 12% */
    SL_DrvStart(dir, now, 0);
    for (; now < 2700000U; now += SL_CTRL_TICK_US)
    {
        uint8_t step    = s->step;
        uint8_t mask    = floating[step];
        uint8_t pre     = beforeCw[step] ^ (dir == SL_DIR_CW ? 0U : mask);
        uint32_t t      = now - stepStart;
        uint32_t period = s->stepUs;
        bool crossed    = t >= period / 2U + SL_HW_FILTER_LAG_US;
        if (pattern == RIPPLE && (t / SL_CTRL_TICK_US) % 5U == 2U)
            crossed = !crossed;
        if (pattern == EARLY)
            crossed = (int32_t)t >= (int32_t)period * slip / 100 + (int32_t)SL_HW_FILTER_LAG_US;
        if (pattern == POST_ONLY)
            crossed = true;
        if (pattern == REVERSED)
            crossed = !crossed;
        uint8_t raw   = pattern == FLAT ? 1U : (pre ^ (crossed ? mask : 0U));
        SlState_e old = s->state;
        fault         = SL_DrvTick(now, raw, 500U, false);
        if (fault != BLDC_FAULT_NONE)
            break;
        if (step != s->step)
        {
            if (pattern == EARLY && old == SL_STATE_OPEN_RAMP && period <= SL_OPEN_MAX_LOCK_STEP_US)
            {
                /* Earlier switching moves the following zero into the observation window. */
                slip += ((int32_t)period - (int32_t)t) * 100 / (int32_t)period;
                if (slip > 50)
                    slip = 50;
            }
            if (s->state == SL_STATE_OPEN_RAMP)
            {
                if (openSteps++ == 0U)
                    openStart = now;
            }
            if (s->state == SL_STATE_CLOSED_LOOP && ++runSteps >= 18U)
                break;
            stepStart = now;
        }
    }
    printf("trace=%d dir=%u fault=%u stage=%u step=%u T=%lu phase=%u lock=%u openSteps=%lu elapsed=%lu ms "
           "runSteps=%lu\n",
           pattern, (unsigned)dir, (unsigned)fault, (unsigned)s->state, s->step, (unsigned long)s->stepUs,
           s->phasePct, s->lockEdges, (unsigned long)openSteps, (unsigned long)((now - openStart) / 1000U),
           (unsigned long)runSteps);
#ifdef R1_BASELINE
    if (pattern == RIPPLE || pattern == EARLY || pattern == POST_ONLY || pattern == FLAT)
    {
        assert(fault == BLDC_FAULT_NO_EDGE && s->phasePct == 0 && s->stepUs == 10000U);
        assert((now - openStart) == 720000U && s->boostMa == 800U);
        if (dir == SL_DIR_CW)
            assert(s->step == 5U);
    }
#else
    printf("  toggles=%u valid=%u result=%u pulls=%u\n", s->toggleMask, s->validEdges, s->lastResult, s->pullCount);
    if (pattern == CLEAN || pattern == RIPPLE || pattern == EARLY)
    {
        assert(!fault && runSteps >= 18U && s->lockEdges >= SL_OPEN_LOCK_EDGES);
        assert(s->validEdges >= SL_OPEN_LOCK_EDGES && s->lastResult == 7U && s->toggleMask == 7U);
        if (pattern == EARLY)
            assert(s->pullCount > 0U);
        else
            assert(s->pullCount == 0U);
    }
    else
    {
        assert(!runSteps && fault == BLDC_FAULT_NO_EDGE && !s->validEdges);
        assert(now - openStart == SL_OPEN_NO_EDGE_MS * 1000UL);
        if (pattern == FLAT)
            assert(!s->pullCount && !s->toggleMask);
        if (pattern == REVERSED)
            assert(s->toggleMask == 7U && s->lastResult == 3U);
        if (pattern == POST_ONLY)
            assert(s->pullCount == SL_PULL_MAX_STEPS && s->lastResult == 1U);
    }
#endif
    SL_DrvStop();
}

int main(void)
{
    for (int n = CLEAN; n <= REVERSED; ++n)
    {
        Replay((Trace)n, SL_DIR_CW);
        Replay((Trace)n, SL_DIR_CCW);
    }
    return 0;
}
