/**
 * @file    My_Sensorless.c
 * @brief   六步无感 BLDC 反电势过零检测、自适应强拖与无扰切换状态机
 */
#include "My_Sensorless.h"
#include <string.h>

/** @brief 六步换相与比较器过零规则表 */
typedef struct
{
    uint8_t mask;    /*!< 浮空相掩码 (U=1, V=2, W=4) */
    uint8_t cwLevel; /*!< 顺时针方向过零后的期望比较器电平 */
    uint8_t cwNext;  /*!< 顺时针下一步步号 */
    uint8_t ccwNext; /*!< 逆时针下一步步号 */
} StepRule_t;

static const StepRule_t rules[7] = {
    {0U, 0U, 0U, 0U},
    {2U, 2U, 3U, 5U}, /* 步1: U+ W-，V 悬空上升 */
    {4U, 4U, 6U, 3U}, /* 步2: V+ U-，W 悬空上升 */
    {1U, 0U, 2U, 1U}, /* 步3: V+ W-，U 悬空下降 */
    {1U, 1U, 5U, 6U}, /* 步4: W+ V-，U 悬空上升 */
    {4U, 0U, 1U, 4U}, /* 步5: U+ V-，W 悬空下降 */
    {2U, 0U, 4U, 2U}  /* 步6: W+ U-，V 悬空下降 */
};

static volatile SlStatus_t status;

/** @brief 内部私有工作变量 */
static struct
{
    SlDir_e requested;      /*!< 目标请求方向 */
    uint32_t stepStart;     /*!< 当前步换相开始时刻 [us] */
    uint32_t prevPeriod;    /*!< 上一步强拖指令周期 [us] */
    uint32_t blankUs;       /*!< 当前步换相消隐时长 [us] */
    uint32_t lastEdge;      /*!< 最近一次有效过零时刻 [us] */
    uint32_t filteredUs;    /*!< 一阶低通滤波后的换相周期 [us] */
    uint32_t dueUs;         /*!< 本步计划换相等待时长 [us] */
    uint32_t openCount;     /*!< 强拖累计步数 */
    uint32_t absent;        /*!< 强拖连续缺边步数 */
    uint32_t stableSince;   /*!< 滑行比较器保持稳定起始时刻 [us] */
    uint16_t history;       /*!< 比较器采样移位寄存器（最高支持16位滑窗） */
    uint8_t window;         /*!< 当前滑窗已填充样本数 */
    uint8_t votes;          /*!< 滑窗内命中目标电平的票数 */
    uint8_t lastRaw;        /*!< 上一拍原始比较器三位编码 */
    uint8_t postSectors;    /*!< 连续检测到“过零后电平”的扇区数 */
    SlObservation_e result; /*!< 当前扇区观测结论 */
    uint32_t observations;  /*!< 当前扇区消隐后采样次数 */
    uint32_t matching;      /*!< 当前扇区完整三位码匹配次数 */
    bool armed;             /*!< 已确认过零前电平，武装等待过零跳变 */
    bool sawPre;            /*!< 本步曾见过过零前电平 */
    bool sawPost;           /*!< 本步曾见过过零后电平 */
    bool searchChecked;     /*!< 本步是否已执行过开环相位搜索判定 */
    bool pulled;            /*!< 本步是否触发了提前相位搜索 */
    uint16_t coastCount;    /*!< 滑行阶段新电平连续确认计数 */
    uint8_t stableRaw;      /*!< 滑行阶段确认的稳定比较器编码 */
    uint8_t candidate;      /*!< 滑行阶段候选跳变编码 */
    bool hasLast;           /*!< 是否已有历史有效过零时间戳 */
    bool captured;          /*!< 本步是否已捕获有效过零 */
    bool transfer;          /*!< 是否满足切入闭环条件 */
} sl;

/** @brief 无符号 32 位区间限幅 */
static inline uint32_t Limit(uint32_t val, uint32_t low, uint32_t high)
{
    return (val < low) ? low : ((val > high) ? high : val);
}

/** @brief 根据当前步号和方向查询下一步号 */
static inline uint8_t NextStep(void)
{
    const StepRule_t *rule = &rules[status.step];
    return (status.direction == SL_DIR_CW) ? rule->cwNext : rule->ccwNext;
}

/** @brief 切换状态并记录进入时间戳 */
static inline void Enter(SlState_e state, uint32_t now)
{
    status.stateSince = now;
    status.state      = state;
}

/** @brief 初始化滑行/起动状态机上下文 */
static void BeginCoast(SlState_e state, SlDir_e dir, uint32_t now, uint8_t raw)
{
    memset(&sl, 0, sizeof(sl));
    status           = (SlStatus_t){.state = SL_STATE_IDLE};
    sl.requested     = dir;
    sl.stableRaw     = raw;
    sl.stableSince   = now;
    status.direction = dir;
    Enter(state, now);
}

/** @brief 启动无感状态机（冷启动走短时静置，避免浮空相工频干扰误报超时） */
void SL_DrvStart(SlDir_e dir, uint32_t now, uint8_t raw)
{
    BeginCoast(SL_STATE_COAST_START, dir, now, raw);
}

/** @brief 立即停止并复位状态机为空闲 */
void SL_DrvStop(void)
{
    status = (SlStatus_t){.state = SL_STATE_IDLE};
}

/** @brief 运行中异步请求换向 */
void SL_DrvRequestReverse(SlDir_e dir, uint32_t now, uint8_t raw)
{
    if ((dir == sl.requested) || (status.state == SL_STATE_IDLE))
    {
        return;
    }
    sl.requested = dir;
    switch (status.state)
    {
        case SL_STATE_CLOSED_LOOP:
            /* 闭环运行中先线性卸荷，再进入自由滑行 */
            Enter(SL_STATE_UNLOAD, now);
            break;
        case SL_STATE_UNLOAD:
            break;
        case SL_STATE_COAST_REVERSE:
        case SL_STATE_COAST_START:
        case SL_STATE_BOOT:
        case SL_STATE_BOOT_GAP:
            status.direction = dir;
            break;
        default:
            BeginCoast(SL_STATE_COAST_REVERSE, dir, now, raw);
            break;
    }
}

/**
 * @brief 滑行与静稳检测节拍处理
 * @note  1. 冷启动 (COAST_START)：仅需短时静置 SL_START_SETTLE_MS 即可进入自举预充，
 *           彻底避免全桥关断时浮空绕组受杂散干扰导致虚假比较器跳变而锁死。
 *        2. 运行中换向 (COAST_REVERSE)：等待反电势停止跳变；若超时仍未完全静止，
 *           平滑切入自举预充而非锁定故障，提升系统可用性。
 */
static BldcFault_e CoastTick(uint32_t now, uint8_t raw)
{
    uint32_t elapsed = now - status.stateSince;

    if (status.state == SL_STATE_COAST_START)
    {
        if (elapsed >= (SL_START_SETTLE_MS * 1000UL))
        {
            Enter(SL_STATE_BOOT, now);
        }
        return BLDC_FAULT_NONE;
    }

    /* 运行中换向：消抖监测反电势编码变化 */
    if (raw == sl.stableRaw)
    {
        sl.coastCount = 0U;
    }
    else
    {
        if (raw != sl.candidate)
        {
            sl.candidate  = raw;
            sl.coastCount = 0U;
        }
        if (++sl.coastCount >= SL_COAST_EDGE_SAMPLES)
        {
            sl.stableRaw   = raw;
            sl.stableSince = now;
            sl.coastCount  = 0U;
        }
    }

    if ((elapsed >= SL_COAST_MIN_MS * 1000UL) &&
        (raw == sl.stableRaw) &&
        ((now - sl.stableSince) >= SL_COAST_QUIET_MS * 1000UL))
    {
        Enter(SL_STATE_BOOT, now);
    }
    else if (elapsed >= SL_COAST_TIMEOUT_MS * 1000UL)
    {
        /* 达到最大滑行时间后平滑过渡至预充，避免因比较器微弱噪声触发致命故障 */
        Enter(SL_STATE_BOOT, now);
    }
    return BLDC_FAULT_NONE;
}

/** @brief 推进至下一个换相扇区并重置本步过零检测滑窗 */
static void Advance(uint32_t now)
{
    status.step      = NextStep();
    sl.stepStart     = now;
    sl.blankUs       = (status.state == SL_STATE_OPEN_RAMP)
                           ? SL_OPEN_BLANK_US
                           : Limit(status.stepUs / SL_BLANK_DIV, SL_BLANK_MIN_US, SL_BLANK_MAX_US);
    sl.history       = 0U;
    sl.window        = 0U;
    sl.votes         = 0U;
    sl.observations  = 0U;
    sl.matching      = 0U;
    sl.armed         = false;
    sl.sawPre        = false;
    sl.sawPost       = false;
    sl.searchChecked = false;
    sl.pulled        = false;
    sl.captured      = false;
    sl.result        = SL_OBS_NONE;
    sl.dueUs         = status.stepUs;
}

/** @brief 计算当前方向过零后的期望完整三位比较器编码 */
static inline uint8_t PostCode(void)
{
    return (status.direction == SL_DIR_CW) ? (status.step ^ rules[status.step].mask) : status.step;
}

/**
 * @brief 多数表决滑窗反电势过零检测
 * @note  先确认过零前电平建立 (armed)，再确认过零后电平多数表决通过，
 *        最后扣除硬件 RC 延迟与数字滑窗群延迟，反推出真实物理过零时刻。
 */
static bool ReadEdge(uint32_t now, uint8_t raw, uint32_t *edge)
{
    const StepRule_t *rule = &rules[status.step];
    uint8_t expected       = (status.direction == SL_DIR_CW) ? rule->cwLevel : (rule->mask ^ rule->cwLevel);
    uint8_t n              = (status.stepUs < SL_HIGH_SPEED_STEP_US) ? SL_DEBOUNCE_TICKS_HIGH : SL_DEBOUNCE_TICKS_NORMAL;
    uint8_t need           = (uint8_t)(n - n / 3U);
    uint8_t match          = ((raw & rule->mask) == expected) ? 1U : 0U;
    bool opening           = (status.state == SL_STATE_OPEN_RAMP);
    uint32_t age;

    if (sl.captured || ((now - sl.stepStart) < sl.blankUs))
    {
        return false;
    }

    if (opening)
    {
        if ((sl.observations != 0U) && (((sl.lastRaw ^ raw) & rule->mask) != 0U))
        {
            status.toggleMask |= rule->mask;
        }
        sl.lastRaw = raw;
        ++sl.observations;
        if (raw == PostCode())
        {
            ++sl.matching;
        }
    }

    /* 更新滑动窗口计票（孤立毛刺不会清空历史状态，抗干扰能力强） */
    if (sl.window == n)
    {
        sl.votes -= (uint8_t)((sl.history >> (n - 1U)) & 1U);
    }
    else
    {
        ++sl.window;
    }
    sl.history = (uint16_t)((sl.history << 1U) | match);
    sl.votes  += match;

    if (sl.window < n)
    {
        return false;
    }

    /* 阶段 1：确认过零前电平 */
    if (sl.votes <= (n - need))
    {
        sl.armed  = true;
        sl.sawPre = true;
        return false;
    }

    /* 阶段 2：确认过零后电平 */
    if (sl.votes < need)
    {
        return false;
    }
    sl.sawPost = true;
    if (!sl.armed)
    {
        return false;
    }
    sl.armed = false;

    /* 回推真实物理过零时刻 */
    *edge = now - SL_HW_FILTER_LAG_US - ((uint32_t)need * SL_CTRL_TICK_US - SL_CTRL_TICK_US / 2U);
    age   = *edge - sl.stepStart;

    /* 缺边惯性预测后的恢复拍适当放宽窗口下限，加速重锁定 */
    uint8_t minPct = opening ? SL_OPEN_PHASE_MIN_PCT
                             : ((status.misses > 0U) ? (SL_PHASE_MIN_PCT / 2U) : SL_PHASE_MIN_PCT);
    uint8_t maxPct = opening ? SL_OPEN_PHASE_MAX_PCT : SL_PHASE_MAX_PCT;

    if ((age > (now - sl.stepStart)) || (age < (status.stepUs * minPct / 100U)))
    {
        sl.result = SL_OBS_TOO_EARLY;
        return false;
    }
    if (age > (status.stepUs * maxPct / 100U))
    {
        sl.result = SL_OBS_TOO_LATE;
        return false;
    }
    return true;
}

/** @brief 强拖阶段若连续检测到消隐前已过零，有限次提前换相以拉回锁相窗口 */
static void SeekPhase(uint32_t now)
{
    uint32_t searchUs = status.stepUs * (100U - SL_PULL_ADVANCE_PCT) / 100U;
    if (sl.searchChecked || sl.captured || ((now - sl.stepStart) < searchUs))
    {
        return;
    }
    sl.searchChecked = true;
    if (sl.sawPre || !sl.sawPost || ((sl.matching * 100U) < (sl.observations * SL_PULL_MATCH_PCT)))
    {
        sl.postSectors = 0U;
        return;
    }
    if (sl.postSectors < SL_PULL_VERIFY_STEPS)
    {
        ++sl.postSectors;
    }
    if ((sl.postSectors == SL_PULL_VERIFY_STEPS) &&
        (status.stepUs <= SL_OPEN_MAX_LOCK_STEP_US) &&
        (status.pullCount < SL_PULL_MAX_STEPS))
    {
        ++status.pullCount;
        sl.pulled = true;
        sl.dueUs  = searchUs;
    }
}

/** @brief 汇总当前扇区观测结果供诊断遥测 */
static SlObservation_e SectorResult(void)
{
    if (sl.captured)              { return SL_OBS_ACCEPTED; }
    if (sl.pulled)                { return SL_OBS_PHASE_SEARCH; }
    if (sl.result != SL_OBS_NONE) { return sl.result; }
    if (!sl.sawPre && sl.sawPost) { return SL_OBS_ONLY_AFTER; }
    if (sl.sawPre && !sl.sawPost) { return SL_OBS_ONLY_BEFORE; }
    return SL_OBS_NO_SEQUENCE;
}

/** @brief 校验相邻两次过零的时间间隔是否在容差范围内 */
static inline bool ValidPeriod(uint32_t dt, uint32_t expected, uint32_t tolPct)
{
    return (dt >= (expected * (100U - tolPct) / 100U)) &&
           (dt <= (expected * (100U + tolPct) / 100U));
}

/** @brief 保存有效过零事件并更新滤波换相周期与机械转速 */
static void SaveEdge(uint32_t edge, uint32_t measuredUs)
{
    uint32_t phase = edge - sl.stepStart;
    if (measuredUs != 0U)
    {
        if (sl.filteredUs == 0U)
        {
            sl.filteredUs = measuredUs;
        }
        else
        {
            int32_t err   = (int32_t)measuredUs - (int32_t)sl.filteredUs;
            sl.filteredUs = (uint32_t)((int32_t)sl.filteredUs + err / (int32_t)SL_PERIOD_FILTER_DIV);
        }
        status.speedRpm = (float)SL_RPM_NUMERATOR / (float)sl.filteredUs;
    }
    sl.lastEdge     = edge;
    sl.hasLast      = true;
    sl.captured     = true;
    status.phasePct = (uint8_t)(phase * 100U / status.stepUs);
}

/** @brief 强拖阶段有效过零处理：相位修剪对齐 + 连续合格边沿锁相判据 */
static void OpenEdge(uint32_t edge)
{
    uint32_t dt      = edge - sl.lastEdge;
    bool periodKnown = sl.hasLast;

    if (periodKnown && !ValidPeriod(dt, sl.prevPeriod, SL_OPEN_PERIOD_TOL_PCT))
    {
        status.lockEdges = 0U;
        sl.result        = SL_OBS_BAD_PERIOD;
        return;
    }

    if ((status.stepUs <= SL_OPEN_MAX_LOCK_STEP_US) && (sl.prevPeriod > SL_OPEN_MAX_LOCK_STEP_US))
    {
        /* 进入锁相区时清除早期低速大周期历史，防止拉偏首拍闭环测速 */
        sl.filteredUs = 0U;
    }

    SaveEdge(edge, periodKnown ? dt : 0U);
    sl.postSectors = 0U;
    if (status.validEdges < 255U)
    {
        ++status.validEdges;
    }

    /* 在锁相区间内平滑修剪本步换相时刻，使切闭环瞬间相位精准对齐 */
    if (status.stepUs <= SL_OPEN_MAX_LOCK_STEP_US)
    {
        uint32_t ideal = (edge - sl.stepStart) + status.stepUs / 2U;
        uint32_t limit = status.stepUs * SL_OPEN_TRIM_PCT / 100U;
        sl.dueUs       = Limit(ideal, status.stepUs - limit, status.stepUs + limit);
    }

    if (periodKnown &&
        (status.stepUs <= SL_OPEN_MAX_LOCK_STEP_US) &&
        (status.phasePct >= (50U - SL_OPEN_PHASE_TOL_PCT)) &&
        (status.phasePct <= (50U + SL_OPEN_PHASE_TOL_PCT)))
    {
        ++status.lockEdges;
        if ((status.lockEdges >= SL_OPEN_LOCK_EDGES) && (sl.filteredUs != 0U))
        {
            sl.transfer = true;
        }
    }
    else
    {
        status.lockEdges = 0U;
    }
}

/** @brief 强拖平滑加速曲线与带载自适应补流 */
static void AdaptOpen(uint32_t targetRpm, bool limited)
{
    uint32_t period  = status.stepUs;
    uint32_t floorUs = Limit(SL_RPM_NUMERATOR / targetRpm, SL_OPEN_MIN_STEP_US, SL_OPEN_MAX_LOCK_STEP_US);
    /* 纯比例指数平滑减步长，避免末端固定偏置造成速度突跳 */
    uint32_t accel   = period / SL_OPEN_ACCEL_DIV;
    if (accel < 15U)
    {
        accel = 15U;
    }

    bool late     = sl.captured && (status.phasePct > (50U + SL_OPEN_PHASE_DEADBAND_PCT));
    bool postOnly = !sl.sawPre && sl.sawPost && ((sl.matching * 100U) >= (sl.observations * SL_PULL_MATCH_PCT));

    if (!sl.captured && (sl.openCount >= SL_OPEN_OBSERVE_STEP))
    {
        ++sl.absent;
        sl.hasLast       = false;
        sl.filteredUs    = 0U;
        status.speedRpm  = 0.0f;
        status.lockEdges = 0U;
    }
    else
    {
        sl.absent = 0U;
    }

    /* 过零滞后或连续缺边时，自动阶梯增加补流，增强带载起转能力 */
    if (!postOnly && (late || (sl.absent >= SL_OPEN_BOOST_MISSES)))
    {
        status.boostMa = Limit(status.boostMa + SL_OPEN_BOOST_MA, 0U, SL_OPEN_MAX_MA - SL_OPEN_MA);
    }

    if (limited || (late && (period > SL_OPEN_MAX_LOCK_STEP_US)))
    {
        accel /= 2U;
    }

    if ((status.lockEdges == 0U) && !(sl.captured && (period <= SL_OPEN_MAX_LOCK_STEP_US)))
    {
        period = (period > accel) ? (period - accel) : floorUs;
    }

    sl.prevPeriod = status.stepUs;
    status.stepUs = Limit(period, floorUs, SL_OPEN_INIT_STEP_US);
    ++sl.openCount;
}

/** @brief 开环强拖主节拍处理 */
static BldcFault_e OpenTick(uint32_t now, uint8_t raw, uint32_t targetRpm, bool limited)
{
    uint32_t edge;

    /* 统一单一强拖总超时检查，避免重载起转中途误触发短超时 */
    if ((now - status.stateSince) >= (SL_OPEN_TIMEOUT_MS * 1000UL))
    {
        return BLDC_FAULT_SYNC;
    }

    if (sl.openCount >= SL_OPEN_OBSERVE_STEP)
    {
        if (ReadEdge(now, raw, &edge))
        {
            OpenEdge(edge);
        }
        SeekPhase(now);
    }

    if ((now - sl.stepStart) >= sl.dueUs)
    {
        if (sl.openCount >= SL_OPEN_OBSERVE_STEP)
        {
            status.lastResult = SectorResult();
        }
        if (sl.transfer)
        {
            /* 无感切入闭环：直接继承滤波后的准确换相周期 */
            status.stepUs = sl.filteredUs;
            Enter(SL_STATE_CLOSED_LOOP, now);
        }
        else
        {
            AdaptOpen(targetRpm, limited);
        }
        Advance(now);
    }
    return BLDC_FAULT_NONE;
}

/** @brief 闭环运行主节拍处理（支持多步抗干扰惯性预测换相） */
static BldcFault_e RunTick(uint32_t now, uint8_t raw)
{
    uint32_t edge;

    if (ReadEdge(now, raw, &edge))
    {
        uint32_t dt = (edge - sl.lastEdge) / ((uint32_t)status.misses + 1U);
        if (ValidPeriod(dt, status.stepUs, SL_RUN_PERIOD_TOL_PCT))
        {
            SaveEdge(edge, dt);
            status.misses = 0U;
            status.stepUs = sl.filteredUs;
            sl.dueUs      = (edge - sl.stepStart) + sl.filteredUs / 2U;
        }
    }

    if ((now - sl.stepStart) >= sl.dueUs)
    {
        if (!sl.captured)
        {
            if (status.state == SL_STATE_UNLOAD)
            {
                BeginCoast(SL_STATE_COAST_REVERSE, sl.requested, now, raw);
                return BLDC_FAULT_NONE;
            }
            if (status.misses >= SL_MAX_PREDICTED_STEPS)
            {
                return BLDC_FAULT_LOST;
            }
            ++status.misses;
        }
        Advance(now);
    }
    return BLDC_FAULT_NONE;
}

/** @brief 无感状态机 20us 主调度入口 */
BldcFault_e SL_DrvTick(uint32_t now, uint8_t raw, uint32_t targetRpm, bool limited)
{
    uint32_t age = now - status.stateSince;

    if ((status.step > 6U) ||
        ((status.step == 0U) && ((status.state == SL_STATE_ALIGN) ||
                                 (status.state == SL_STATE_OPEN_RAMP) ||
                                 (status.state == SL_STATE_CLOSED_LOOP) ||
                                 (status.state == SL_STATE_UNLOAD))) ||
        ((status.state != SL_STATE_IDLE) && (targetRpm == 0U)))
    {
        return BLDC_FAULT_STATE;
    }

    switch (status.state)
    {
        case SL_STATE_IDLE:
            break;

        case SL_STATE_COAST_START:
        case SL_STATE_COAST_REVERSE:
            return CoastTick(now, raw);

        case SL_STATE_BOOT:
            if (age >= SL_BOOT_CHARGE_US)
            {
                Enter(SL_STATE_BOOT_GAP, now);
            }
            break;

        case SL_STATE_BOOT_GAP:
            if (age >= SL_BOOT_GAP_US)
            {
                status.step = SL_ALIGN_STEP;
                Enter(SL_STATE_ALIGN, now);
            }
            break;

        case SL_STATE_ALIGN:
            if (age >= (SL_ALIGN_TIME_MS * 1000UL))
            {
                status.stepUs = SL_OPEN_INIT_STEP_US;
                sl.openCount  = 1U;
                Enter(SL_STATE_OPEN_RAMP, now);
                Advance(now);
            }
            break;

        case SL_STATE_OPEN_RAMP:
            return OpenTick(now, raw, targetRpm, limited);

        case SL_STATE_UNLOAD:
            if (age >= (SL_REVERSE_UNLOAD_MS * 1000UL))
            {
                BeginCoast(SL_STATE_COAST_REVERSE, sl.requested, now, raw);
                break;
            }
            return RunTick(now, raw);

        case SL_STATE_CLOSED_LOOP:
            return RunTick(now, raw);

        default:
            return BLDC_FAULT_STATE;
    }
    return BLDC_FAULT_NONE;
}

/** @brief 获取状态机只读状态指针 */
const volatile SlStatus_t *SL_DrvStatus(void)
{
    return &status;
}

