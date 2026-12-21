/**
 * @file    PID.c
 * @brief   PID控制函数
 * @author  
 * @date    2026-09-22
 * @version V1.1
 *
 * @note    实现两种数字 PID 算法，通过 PID_SetMode() 切换。
 *          两种模式的 Kp/Ki/Kd 含义一致（Ki、Kd 已按控制周期 dt 折算），切换模式无需重新整定。
 *          D 项均作用在反馈值上（D-on-measurement），目标值突变不会产生微分尖峰。
 *
 *          位置式 PID 公式：
 *            u(k) = Kp×e(k) + Ki×Σ[e×dt] - Kd×[y(k)-y(k-1)]/dt + Kff×target
 *            适合：电流环、速度环（有物理阻尼 / 内环兜底）
 *            抗饱和：积分限幅 + 输出饱和且误差同向时冻结积分 + 可选积分分离
 *
 *          增量式 PID 公式：
 *            Δu(k) = Kp×[e(k)-e(k-1)] + Ki×e(k)×dt - Kd×[y(k)-2y(k-1)+y(k-2)]/dt
 *            u(k)  = u(k-1) + Δu(k)   （累加值钳位，输出 = 累加值 + Kff×target）
 *            适合：位置单环（输出累加自带保持力）
 *
 *          两者共用同一套历史数据和输出限幅机制。
 */

#include "PID.h"
#include <string.h> /* memset, NULL */

static float PID_Clamp(float value, float min, float max)
{
    if (value > max)
        return max;
    if (value < min)
        return min;
    return value;
}

/**
 * @brief   初始化 PID 控制器（默认位置式）
 * @note    配置PID的基本参数，在结构体指针中配置kp、ki、kd、输出上限、输出下限、积分限幅值等参数
 *          默认控制周期 dt = 1.0 s，积分分离关闭，需要时再调用 PID_SetSampleTime / PID_SetIntegralSeparation
 *
 * @return  无
 */
void PID_Init(PID_Controller *pid, float Kp, float Ki, float Kd,
              float out_max, float out_min, float int_limit)
{
    if (pid == NULL)
        return;

    memset(pid, 0, sizeof(PID_Controller)); /* 清零所有内部状态 */

    pid->Kp = Kp;                    /* 比例系数 */
    pid->Ki = Ki;                    /* 积分系数 */
    pid->Kd = Kd;                    /* 微分系数 */
    pid->mode = PID_MODE_POSITIONAL; /* 默认位置式 */
    pid->output_max = out_max;       /* 输出上限 */
    pid->output_min = out_min;       /* 输出下限 */
    pid->integral_limit = int_limit; /* 积分限幅值 */
    pid->integral_sep = 0.0f;        /* 积分分离默认关闭 */
    pid->dt = 1.0f;                  /* 默认控制周期 1 s */
}

/**
 * @brief   执行一次 PID 计算（自动根据 mode 选择算法）
 * @param   pid     PID 控制器结构体指针
 * @param   target  当前设定目标值
 * @param   actual  当前反馈值
 * @note    位置式：PID_MODE_POSITIONAL，增量式：PID_MODE_INCREMENTAL，输出始终限幅在 [output_min, output_max]
 * @return  输出后的PID计算值
 */
float PID_Compute(PID_Controller *pid, float target, float actual)
{
    if (pid == NULL)
        return 0.0f;

    float error = target - actual; /* 误差 = 给定 - 反馈 */

    pid->target = target; /* 记录设定值 */
    pid->actual = actual; /* 记录反馈值 */
    pid->error = error;   /* 保存当前误差，供调试验证 */

    /* 复位后的第一拍：用当前值预装历史，避免微分/比例冲击 */
    if (!pid->initialized)
    {
        pid->error_prev = error;
        pid->error_prev2 = error;
        pid->feedback_prev = actual;
        pid->feedback_prev2 = actual;
        pid->initialized = 1U;
    }

    float ff_term = pid->Kff * target; /* 前馈：两种模式共用，不参与积分 */

    if (pid->mode == PID_MODE_INCREMENTAL)
    {
        /* 积分分离：误差过大时不累加 Ki 项（只让 Kp、Kd 起作用），避免加速阶段积累过多、到速后过冲；
         * 但累加值与误差反号时允许继续累加，帮助回收 */
        float ki_delta = pid->Ki * error * pid->dt;
        if ((pid->integral_sep > 0.0f) &&
            (error > pid->integral_sep || error < -pid->integral_sep) &&
            ((error * pid->accumulated) >= 0.0f))
        {
            ki_delta = 0.0f;
        }

        float delta = pid->Kp * (error - pid->error_prev) +
                      ki_delta -
                      pid->Kd * (actual - 2.0f * pid->feedback_prev + pid->feedback_prev2) / pid->dt;

        /* 累加值只承担反馈部分，钳位到“扣除前馈后”的输出范围，防止输出饱和后继续累加（windup） */
        pid->accumulated = PID_Clamp(pid->accumulated + delta,
                                     pid->output_min - ff_term,
                                     pid->output_max - ff_term);
        pid->output = PID_Clamp(pid->accumulated + ff_term, pid->output_min, pid->output_max);
    }
    else
    {
        float p_term = pid->Kp * error;
        float d_term = -pid->Kd * (actual - pid->feedback_prev) / pid->dt;

        /* 积分分离：误差过大时暂停积分增长，但允许积分往回收 */
        float integral = pid->integral;
        if ((pid->integral_sep <= 0.0f) ||
            (error <= pid->integral_sep && error >= -pid->integral_sep) ||
            ((error * integral) < 0.0f))
        {
            integral += error * pid->dt;
        }
        integral = PID_Clamp(integral, -pid->integral_limit, pid->integral_limit);

        float output = p_term + pid->Ki * integral + d_term + ff_term;

        /* 输出饱和且误差仍推向饱和方向时，丢弃本拍积分（抗饱和） */
        if ((output > pid->output_max && error > 0.0f) ||
            (output < pid->output_min && error < 0.0f))
        {
            integral = pid->integral;
            output = p_term + pid->Ki * integral + d_term + ff_term;
        }

        pid->integral = integral;
        pid->output = PID_Clamp(output, pid->output_min, pid->output_max);
    }

    /* 更新误差/反馈历史 */
    pid->feedback_prev2 = pid->feedback_prev;
    pid->feedback_prev = actual;
    pid->error_prev2 = pid->error_prev;
    pid->error_prev = error;

    return pid->output; // 返回输出值
}

/**
 * @brief   重置 PID 控制器内部数据
 * @param   pid     PID 控制器结构体指针
 * @note    清除输出、积分、误差与反馈历史，保留 Kp/Ki/Kd、模式、限幅、dt 等配置
 * @return  void
 */
void PID_Reset(PID_Controller *pid)
{
    if (pid == NULL)
        return;

    pid->output = 0.0f;         /* 输出清零 */
    pid->integral = 0.0f;       /* 积分累加清零（位置式） */
    pid->accumulated = 0.0f;    /* 增量累加清零（增量式） */
    pid->error = 0.0f;          /* 当前误差 */
    pid->error_prev = 0.0f;     /* 上一次误差 */
    pid->error_prev2 = 0.0f;    /* 上上次误差 */
    pid->feedback_prev = 0.0f;  /* 上一次反馈值 */
    pid->feedback_prev2 = 0.0f; /* 上上次反馈值 */
    pid->initialized = 0U;      /* 下一次计算重新预装历史 */
}

/**
 * @brief   切换 PID 模式（位置式 ↔ 增量式）
 * @param   pid     PID 控制器结构体指针
 * @param   mode    位置式：PID_MODE_POSITIONAL，增量式：PID_MODE_INCREMENTAL
 * @note    默认是位置式；切换后会重置内部状态（输出、积分、历史），Kp/Ki/Kd 与限幅保持不变
 * @return  void
 */
void PID_SetMode(PID_Controller *pid, PID_Mode_t mode)
{
    if (pid == NULL)
        return;

    pid->mode = mode;
    PID_Reset(pid);
}

/**
 * @brief   运行状态下修改PID的kp，ki，kd
 * @return  void
 */
void PID_SetTunings(PID_Controller *pid, float Kp, float Ki, float Kd)
{
    if (pid == NULL)
        return;
    pid->Kp = Kp;
    pid->Ki = Ki;
    pid->Kd = Kd;
}

/**
 * @brief 运行时修改输出限幅
 * @note  位置式/增量式输出都会钳位在 [out_min, out_max]
 */
void PID_SetOutputLimits(PID_Controller *pid, float out_max, float out_min)
{
    if (pid == NULL)
        return;
    pid->output_max = out_max;
    pid->output_min = out_min;
}

/**
 * @brief 设置前馈系数（输出 += Kff × target，0 表示关闭）
 */
void PID_SetFeedforward(PID_Controller *pid, float Kff)
{
    if (pid == NULL)
        return;
    pid->Kff = Kff;
}

/**
 * @brief 设置控制周期（秒）
 * @note  Ki、Kd 按该周期折算；dt_s <= 0 时忽略
 */
void PID_SetSampleTime(PID_Controller *pid, float dt_s)
{
    if (pid == NULL || dt_s <= 0.0f)
        return;
    pid->dt = dt_s;
}

/**
 * @brief 设置积分分离阈值（<=0 关闭）
 */
void PID_SetIntegralSeparation(PID_Controller *pid, float threshold)
{
    if (pid == NULL)
        return;
    pid->integral_sep = threshold;
}

/**
 * @brief 获取当前输出值（不执行计算）
 * @note 返回当前实际输出值，指针为空返回 0
 */
float PID_GetOutput(const PID_Controller *pid)
{
    return pid ? pid->output : 0.0f;
}

/**
 * @brief 获取当前误差（不执行计算）
 */
float PID_GetError(const PID_Controller *pid)
{
    return pid ? pid->error : 0.0f;//返回当前误差，PID为空返回0
}

