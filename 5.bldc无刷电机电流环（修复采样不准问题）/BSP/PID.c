/**
 * @file    PID.c
 * @brief   通用数字 PID 控制器（位置式 / 增量式、微分先行、前馈、抗饱和）
 * @author
 * @date    2026-11-17
 * @version V1.3
 *
 * @details
 * ============================================================================
 * 【本次修改重点】
 * 1. 增量式 PID：取消积分分离，始终计算 Ki×error×dt；通过累计输出限幅抗饱和。
 * 2. 增量式 PID：首拍比例历史误差设为 0，使首次误差可以建立比例输出，避免仅靠积分起步。
 * 3. 两种模式：微分只对反馈值计算；首拍预装反馈历史，避免首次微分冲击。
 * 4. 位置式 PID：保留积分分离、积分状态限幅和输出饱和时冻结同向积分。
 * 5. 两种模式：保留前馈、输出限幅和已有的全部外部调用接口。
 * 6. 修复原附件中 PID_Init() 重复定义的问题，补齐其余公共函数。
 *
 * 【使用注意】
 * - PID_SetSampleTime() 必须与实际调用 PID_Compute() 的周期一致。
 * - 位置式的 integral_limit 限制的是 Σ(e×dt)，不是 Ki×Σ(e×dt)；
 *   当 integral_limit 为 0 时，位置式无法积累积分。
 * - 增量式的 accumulated 是整体反馈控制输出，不是独立积分状态；
 *   输出钳位有助于抗积分饱和，但无法自动补偿下游执行器的额外限幅。
 * - 首拍加入比例输出可能产生阶跃；速度环建议配合目标转速斜坡及电流限幅。
 * - PID_Reset()/PID_SetMode() 不是无扰动切换，运行中切换前应做好安全处理。
 * ============================================================================
 */

#include "PID.h"     /* 引入 PID 类型和接口声明 */
#include <stddef.h>  /* 提供 NULL 空指针宏 */
#include <string.h>  /* 提供 memset() 结构体清零函数 */

/* ========================================== 1. 内部辅助函数 ========================================== */

/**
 * @brief   将浮点数限制在 [min, max] 区间内
 * @param   value   需要限幅的数值
 * @param   min     允许的最小值
 * @param   max     允许的最大值
 * @return  限幅后的数值（调用方保证 max >= min）
 */
static float PID_Clamp(float value, float min, float max)
{
    // 【步骤 1】超过上限时，直接返回上限
    if (value > max)
    {
        return max;                                   // 限制控制输出不能大于 max
    }

    // 【步骤 2】低于下限时，直接返回下限
    if (value < min)
    {
        return min;                                   // 限制控制输出不能小于 min
    }

    // 【步骤 3】处于合法范围时，保持原数值
    return value;                                     // 没有触发限幅，原样返回
}

/* ========================================== 2. PID 初始化 ========================================== */

/**
 * @brief   初始化一个 PID 控制器实例
 * @param   pid         PID 结构体指针
 * @param   Kp          比例增益
 * @param   Ki          积分增益（内部运算乘以 dt）
 * @param   Kd          微分增益（内部运算除以 dt）
 * @param   out_max     输出上限（应大于 out_min）
 * @param   out_min     输出下限
 * @param   int_limit   位置式积分状态上限（0 表示禁止位置式积分）
 * @note    默认位置式、dt=1 秒、前馈为零、积分分离关闭
 */
void PID_Init(PID_Controller *pid, float Kp, float Ki, float Kd,
              float out_max, float out_min, float int_limit)
{
    // 【步骤 1】检查指针是否有效
    if (pid == NULL)
    {
        return;                                        // 空指针时直接退出，避免非法内存访问
    }

    // 【步骤 2】清空所有控制参数与历史状态
    memset(pid, 0, sizeof(PID_Controller));            // 初始化之后所有状态从零开始

    // 【步骤 3】写入比例、积分、微分系数
    pid->Kp = Kp;                                      // 比例增益
    pid->Ki = Ki;                                      // 积分增益
    pid->Kd = Kd;                                      // 微分增益

    // 【步骤 4】设置默认运行模式及输出范围
    pid->mode = PID_MODE_POSITIONAL;                   // 默认位置式 PID
    pid->output_max = out_max;                         // 设置输出最大值
    pid->output_min = out_min;                         // 设置输出最小值
    pid->integral_limit = (int_limit > 0.0f) ? int_limit : 0.0f; // 负数无效，按 0 处理

    // 【步骤 5】初始化辅助功能参数
    pid->Kff = 0.0f;                                  // 默认关闭前馈
    pid->integral_sep = 0.0f;                         // 默认关闭位置式积分分离
    pid->dt = 1.0f;                                   // 默认周期 1 秒，实际使用时必须改成真实控制周期
}

/* ========================================== 3. PID 主计算函数 ========================================== */

/**
 * @brief   执行一拍 PID 控制计算
 * @param   pid     PID 结构体指针
 * @param   target  当前目标值
 * @param   actual  当前反馈值
 * @return  经过输出限幅后的 PID 控制量
 */
float PID_Compute(PID_Controller *pid, float target, float actual)
{
    float error;                                       // 本次误差 e(k)
    float ff_term;                                     // 前馈输出 Kff × target

    // 【步骤 1】检查 PID 指针与控制周期
    if (pid == NULL)
    {
        return 0.0f;                                  // 空指针时安全返回零
    }
    if (pid->dt <= 0.0f)
    {
        return pid->output;                           // 无效周期时保留原输出，避免除以零
    }

    // 【步骤 2】计算本次误差，并保存实时参数
    error = target - actual;                           // e(k) = 目标值 - 实际反馈值
    pid->target = target;                              // 保存当前目标，供外部读取和调试
    pid->actual = actual;                              // 保存当前反馈，供外部读取和调试
    pid->error = error;                                // 保存当前误差，供外部读取和调试

    // 【步骤 3】初始化首次执行时的历史数据
    if (pid->initialized == 0U)
    {
        /* 增量式首拍要保留 Kp×error 的比例输出：上一拍误差按 0 处理。
           若初始化成 error，则首次 ΔP=0，在积分很小或 Ki=0 时可能没有启动输出。
           注意：首拍 P 输出是有意允许的，因此目标误差很大时可能出现控制阶跃。 */
        if (pid->mode == PID_MODE_INCREMENTAL)
        {
            pid->error_prev = 0.0f;                   // 首拍比例增量 = Kp×[error-0]
            pid->error_prev2 = 0.0f;                  // 第二历史误差也预装为 0
        }
        else
        {
            pid->error_prev = error;                  // 位置式比例项直接用当前误差，无需建立误差增量
            pid->error_prev2 = error;                 // 保持历史误差记录一致
        }

        pid->feedback_prev = actual;                   // 上拍反馈设为当前反馈，使首拍 D 项为零
        pid->feedback_prev2 = actual;                  // 上两拍反馈也设为当前反馈，使首拍二阶差分为零
        pid->initialized = 1U;                        // 标记历史状态已经初始化
    }

    // 【步骤 4】计算目标值前馈（两种模式共用）
    ff_term = pid->Kff * target;                       // 计算前馈量；Kff=0 表示关闭前馈

    // 【步骤 5】按照 mode 分别执行增量式和位置式 PID
    if (pid->mode == PID_MODE_INCREMENTAL)
    {
        float p_delta;                                // 本拍比例输出增量 ΔP
        float i_delta;                                // 本拍积分输出增量 ΔI
        float d_delta;                                // 本拍微分输出增量 ΔD
        float delta;                                  // 本拍总输出增量 Δu

        // 【步骤 5.1 - 增量式】计算比例增量：ΔP = Kp×[e(k)-e(k-1)]
        p_delta = pid->Kp * (error - pid->error_prev); // 误差变大则通常增加输出，误差变小则通常减小输出

        // 【步骤 5.2 - 增量式】计算积分增量：ΔI = Ki×e(k)×dt
        i_delta = pid->Ki * error * pid->dt;           // 增量式不执行积分分离，始终允许积分调节

        // 【步骤 5.3 - 增量式】计算微分增量（微分先行，只对反馈进行运算）
        d_delta = -pid->Kd *
                  (actual - 2.0f * pid->feedback_prev + pid->feedback_prev2) / pid->dt;
        // ΔD = -Kd×[y(k)-2y(k-1)+y(k-2)]/dt；设 Kd=0 时为增量式 PI

        // 【步骤 5.4 - 增量式】将 P/I/D 三项相加，得到本次需要调整的输出增量
        delta = p_delta + i_delta + d_delta;           // Δu(k) = ΔP(k) + ΔI(k) + ΔD(k)

        // 【步骤 5.5 - 增量式】累加本次增量，并执行累计输出抗饱和限幅
        pid->accumulated = PID_Clamp(
            pid->accumulated + delta,                   // u_fb(k) = u_fb(k-1) + Δu(k)
            pid->output_min - ff_term,                 // 反馈部分下限：最终下限减去前馈
            pid->output_max - ff_term);                // 反馈部分上限：最终上限减去前馈

        // 【步骤 5.6 - 增量式】叠加前馈，再对最终输出进行安全限幅
        pid->output = PID_Clamp(
            pid->accumulated + ff_term,                // 最终输出 = 反馈累加输出 + 前馈输出
            pid->output_min,                          // 最终输出下限
            pid->output_max);                         // 最终输出上限
    }
    else
    {
        float p_term;                                 // 位置式比例输出 P(k)
        float d_term;                                 // 位置式微分输出 D(k)
        float integral;                               // 试算的本拍积分状态 Σ(e×dt)
        float output;                                 // 试算的本拍总输出

        // 【步骤 5.1 - 位置式】计算比例输出和反馈微分输出
        p_term = pid->Kp * error;                      // P(k) = Kp×e(k)
        d_term = -pid->Kd *
                 (actual - pid->feedback_prev) / pid->dt;
        // D(k) = -Kd×[y(k)-y(k-1)]/dt；不对目标值微分，减少设定值冲击

        // 【步骤 5.2 - 位置式】检查积分分离条件，决定本拍是否累加积分
        integral = pid->integral;                     // 先取上一拍积分状态，避免直接修改旧值
        if ((pid->integral_sep <= 0.0f) ||             // 条件1：积分分离关闭，允许积分
            ((error <= pid->integral_sep) &&
             (error >= -pid->integral_sep)) ||         // 条件2：误差处在阈值内，允许积分
            ((error * integral) < 0.0f))               // 条件3：误差与旧积分反向，允许反向消除旧积分
        {
            integral += error * pid->dt;              // 积分状态加上本次误差面积 e(k)×dt
        }

        // 【步骤 5.3 - 位置式】独立限制积分状态，防止积分量无限增大
        integral = PID_Clamp(
            integral,
            -pid->integral_limit,                     // 积分状态最小允许值
             pid->integral_limit);                    // 积分状态最大允许值；limit=0 则积分始终为 0

        // 【步骤 5.4 - 位置式】试算未限幅的 P+I+D+FF 总输出
        output = p_term + pid->Ki * integral + d_term + ff_term;

        // 【步骤 5.5 - 位置式】检测输出饱和并冻结继续推向饱和侧的积分
        if (((output > pid->output_max) && (error > 0.0f)) ||
            ((output < pid->output_min) && (error < 0.0f)))
        {
            integral = pid->integral;                 // 撤销本次积分改变量，恢复上一拍积分状态
            output = p_term + pid->Ki * integral + d_term + ff_term; // 用冻结积分后的结果重算输出
        }

        // 【步骤 5.6 - 位置式】保存最终积分状态，并执行总输出限幅
        pid->integral = integral;                      // 保存下一拍继续使用的积分状态
        pid->output = PID_Clamp(
            output,
            pid->output_min,
            pid->output_max);                         // 将最终输出约束到允许区间
    }

    // 【步骤 6】将当前误差和反馈滚动保存，供下一次 PID 计算使用
    pid->feedback_prev2 = pid->feedback_prev;         // 原上一拍反馈变为上两拍反馈
    pid->feedback_prev = actual;                       // 本次反馈保存为下一拍的上一拍反馈
    pid->error_prev2 = pid->error_prev;                // 原上一拍误差变为上两拍误差
    pid->error_prev = error;                           // 本次误差保存为下一拍的上一拍误差

    // 【步骤 7】返回已经限幅的本次控制输出
    return pid->output;                                // 增量式可用作电流目标，位置式可用作占空比等
}

/* ========================================== 4. PID 状态复位 ========================================== */

/**
 * @brief   清除 PID 的动态状态，不改变控制增益、模式和各种配置
 * @note    不会自动关闭外部 PWM 或功率桥臂；运行中复位会导致输出重新建立
 */
void PID_Reset(PID_Controller *pid)
{
    // 【步骤 1】检查指针是否有效
    if (pid == NULL)
    {
        return;                                        // 空指针安全退出
    }

    // 【步骤 2】清零实时目标、反馈、误差和输出
    pid->target = 0.0f;                               // 清除上一次目标快照
    pid->actual = 0.0f;                               // 清除上一次反馈快照
    pid->error = 0.0f;                                // 清除当前误差
    pid->output = 0.0f;                               // 清除最近一次 PID 总输出

    // 【步骤 3】清零两种控制算法的历史累加状态
    pid->integral = 0.0f;                             // 位置式积分清零
    pid->accumulated = 0.0f;                          // 增量式反馈输出累加器清零

    // 【步骤 4】清零误差与反馈历史，防止沿用旧控制周期记录
    pid->error_prev = 0.0f;                           // 上一拍误差清零
    pid->error_prev2 = 0.0f;                          // 上两拍误差清零
    pid->feedback_prev = 0.0f;                        // 上一拍反馈清零
    pid->feedback_prev2 = 0.0f;                       // 上两拍反馈清零
    pid->initialized = 0U;                            // 下次计算重新执行首拍历史预装
}

/* ========================================== 5. PID 参数配置接口 ========================================== */

/**
 * @brief   选择位置式或增量式 PID
 * @note    切换会重置 PID 历史输出，运行中使用须注意可能产生输出跳变
 */
void PID_SetMode(PID_Controller *pid, PID_Mode_t mode)
{
    // 【步骤 1】检查指针和模式参数是否有效
    if (pid == NULL)
    {
        return;                                        // 空指针安全退出
    }
    if ((mode != PID_MODE_POSITIONAL) && (mode != PID_MODE_INCREMENTAL))
    {
        return;                                        // 非法模式参数直接忽略
    }

    // 【步骤 2】写入新模式并清除旧控制器历史
    pid->mode = mode;                                  // 写入目标控制模式
    PID_Reset(pid);                                    // 与原接口保持一致：调用该函数会重置 PID 状态
}

/**
 * @brief   在线调整比例、积分、微分增益
 * @note    参数直接在下一次 PID_Compute() 生效，历史状态不清零
 */
void PID_SetTunings(PID_Controller *pid, float Kp, float Ki, float Kd)
{
    // 【步骤 1】检查 PID 实例
    if (pid == NULL)
    {
        return;                                        // 无效实例不执行修改
    }

    // 【步骤 2】更新三个增益参数
    pid->Kp = Kp;                                      // 修改比例增益
    pid->Ki = Ki;                                      // 修改积分增益
    pid->Kd = Kd;                                      // 修改微分增益
}

/**
 * @brief   动态设置 PID 最终输出上下限
 * @note    修改后立即钳位当前累计输出；要求 out_max > out_min
 */
void PID_SetOutputLimits(PID_Controller *pid, float out_max, float out_min)
{
    float ff_term;                                     // 当前目标值对应的前馈量

    // 【步骤 1】检查指针及输出范围
    if ((pid == NULL) || (out_max <= out_min))
    {
        return;                                        // 无效参数不改变原设置
    }

    // 【步骤 2】更新输出限幅参数
    pid->output_max = out_max;                         // 保存新的上限
    pid->output_min = out_min;                         // 保存新的下限

    // 【步骤 3】同步修正当前保存的控制状态，避免旧状态超出新范围
    ff_term = pid->Kff * pid->target;                  // 计算目前保存的前馈输出
    pid->accumulated = PID_Clamp(
        pid->accumulated,
        pid->output_min - ff_term,
        pid->output_max - ff_term);                    // 增量式反馈累加输出立即缩回新范围
    pid->output = PID_Clamp(
        pid->output,
        pid->output_min,
        pid->output_max);                              // 最近一次输出也必须满足新限幅
}

/**
 * @brief   设置前馈系数 Kff，前馈输出 = Kff × target
 * @note    运行中更改 Kff 可能导致下一周期输出跳变，需配合系统控制流程
 */
void PID_SetFeedforward(PID_Controller *pid, float Kff)
{
    // 【步骤 1】检查指针是否有效
    if (pid == NULL)
    {
        return;                                        // 空指针安全退出
    }

    // 【步骤 2】修改前馈增益
    pid->Kff = Kff;                                    // 前馈直接按目标值计算，设为 0 表示关闭
}

/**
 * @brief   设置 PID 的实际执行周期（单位：秒）
 * @note    dt 应与实际调用 PID_Compute() 的周期相同，不能直接填 PWM 周期代替控制周期
 */
void PID_SetSampleTime(PID_Controller *pid, float dt_s)
{
    // 【步骤 1】检查指针及采样周期是否有效
    if ((pid == NULL) || (dt_s <= 0.0f))
    {
        return;                                        // 周期不合法时保持旧设置
    }

    // 【步骤 2】写入控制周期
    pid->dt = dt_s;                                    // 后续积分乘 dt，微分除 dt
}

/**
 * @brief   设置积分分离阈值（仅影响位置式 PID）
 * @param   threshold  >0：阈值有效；<=0：关闭积分分离
 * @note    增量式 PID 始终忽略 integral_sep，避免大误差阶段丢失积分增量
 */
void PID_SetIntegralSeparation(PID_Controller *pid, float threshold)
{
    // 【步骤 1】检查指针是否有效
    if (pid == NULL)
    {
        return;                                        // 空指针安全退出
    }

    // 【步骤 2】保存积分分离阈值
    pid->integral_sep = (threshold > 0.0f) ? threshold : 0.0f; // 仅位置式执行积分分离
}

/* ========================================== 6. PID 只读查询接口 ========================================== */

/**
 * @brief   读取最近一次控制器输出，不触发新的 PID 计算
 */
float PID_GetOutput(const PID_Controller *pid)
{
    // 【步骤 1】空指针时返回零，有效指针则返回保存的输出值
    return (pid != NULL) ? pid->output : 0.0f;
}

/**
 * @brief   读取最近一次 PID 误差，误差定义为 target - actual
 */
float PID_GetError(const PID_Controller *pid)
{
    // 【步骤 1】空指针时返回零，有效指针则返回保存的误差值
    return (pid != NULL) ? pid->error : 0.0f;
}


