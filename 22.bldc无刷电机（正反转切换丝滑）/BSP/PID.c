/**
 ******************************************************************************
 * @file    PID.c
 * @brief   通用数字 PID 控制器实现文件（支持位置式/增量式、比例先行 I-P、无扰模式切换）
 * @author  
 * @date    2026-11-28
 * @version V1.3
 * @note    编码格式：UTF-8（ARM Compiler 5 严格零警告版本）
 *
 * @details
 * ============================================================================
 * 【数字 PID 算法特性与双模式说明】
 * ============================================================================
 * 1. 参数量纲一致性：
 *    - 支持位置式（PID_MODE_POSITIONAL）与增量式（PID_MODE_INCREMENTAL）两种模式，
 *      Kp、Ki、Kd 物理含义完全一致。
 *    - PID_SetMode() 在初始化阶段切换会复位状态；在运行中切换会自动执行无扰动状态换算。
 * 2. 比例先行（P-on-Measurement / I-P）与微分先行（D-on-Measurement）：
 *    - 微分项 D 始终仅作用于反馈测量值 y(k)，消除设定值突变带来的微分尖峰。
 *    - 比例项 P 可通过 PID_SetPOnMeasurement() 在线切换：
 *      * enable == 0：标准误差比例（位置式 Kp×e(k)；增量式 Kp×[e(k)-e(k-1)]）
 *      * enable == 1：比例先行 I-P（位置式 -Kp×y(k)；增量式 -Kp×[y(k)-y(k-1)]），
 *        消除闭环传递函数零点，显著抑制高速阶跃过冲并保持强反馈阻尼。
 * 3. 前馈补偿通道（Feedforward）：
 *    - 两种模式共用独立前馈项 u_ff(k) = Kff × target，不参与误差积分累积。
 * ============================================================================
 ******************************************************************************
 */

#include "PID.h"
#include <string.h>

/* ======================== 内部静态辅助函数 ================================ */

/**
 * @brief   数值限幅辅助函数
 */
static float PID_Clamp(float value, float min, float max)
{
    if (value > max)
    {
        return max;
    }
    if (value < min)
    {
        return min;
    }
    return value;
}

/* ======================== 对外控制接口实现 ================================ */

/**
 * @brief   初始化 PID 控制器（默认位置式、标准误差比例 P-on-Error、dt = 1.0s）
 */
void PID_Init(PID_Controller *pid, float Kp, float Ki, float Kd,
              float out_max, float out_min, float int_limit)
{
    if (pid == NULL)
    {
        return;
    }

    memset(pid, 0, sizeof(PID_Controller));

    pid->Kp               = Kp;
    pid->Ki               = Ki;
    pid->Kd               = Kd;
    pid->Kff              = 0.0f;
    pid->mode             = PID_MODE_POSITIONAL;
    pid->p_on_measurement = 0U;

    pid->output_max       = out_max;
    pid->output_min       = out_min;
    pid->integral_limit   = (int_limit >= 0.0f) ? int_limit : -int_limit;
    pid->integral_sep     = 0.0f;
    pid->dt               = 1.0f;
}

/**
 * @brief   执行单拍 PID 核心计算（自动适配位置式/增量式与 P-on-Error/P-on-Measurement）
 */
float PID_Compute(PID_Controller *pid, float target, float actual)
{
    if ((pid == NULL) || (pid->dt <= 0.0f))
    {
        return 0.0f;
    }

    /* 【步骤 1】计算当前误差并保存采样快照 */
    float error = target - actual;
    pid->target = target;
    pid->actual = actual;
    pid->error  = error;

    /* 【步骤 2】冷启动或复位后的首拍历史状态预装（消除首拍比例/微分冲击） */
    if (pid->initialized == 0U)
    {
        pid->error_prev     = error;
        pid->error_prev2    = error;
        pid->feedback_prev  = actual;
        pid->feedback_prev2 = actual;
        pid->initialized    = 1U;
    }

    /* 【步骤 3】计算独立前馈分量 */
    float ff_term = pid->Kff * target;

    /* 【步骤 4】根据工作模式执行对应控制律 */
    if (pid->mode == PID_MODE_INCREMENTAL)
    {
        /* 4.1 比例增量项：支持标准误差比例与比例先行(I-P) */
        float p_delta = (pid->p_on_measurement != 0U)
                        ? (-pid->Kp * (actual - pid->feedback_prev))
                        : (pid->Kp * (error - pid->error_prev));

        /* 4.2 积分增量项（支持可选同向积分分离） */
        float ki_delta = pid->Ki * error * pid->dt;
        if ((pid->integral_sep > 0.0f) &&
            ((error > pid->integral_sep) || (error < -pid->integral_sep)) &&
            ((error * pid->accumulated) >= 0.0f))
        {
            ki_delta = 0.0f;
        }

        /* 4.3 微分增量项（微分先行：仅对反馈值做二阶差分） */
        float d_delta = -pid->Kd * (actual - 2.0f * pid->feedback_prev + pid->feedback_prev2) / pid->dt;

        /* 4.4 累加增量并执行扣除前馈后的动态抗饱和钳位 */
        float delta = p_delta + ki_delta + d_delta;
        pid->accumulated = PID_Clamp(pid->accumulated + delta,
                                     pid->output_min - ff_term,
                                     pid->output_max - ff_term);

        /* 4.5 合成前馈分量并对总输出限幅 */
        pid->output = PID_Clamp(pid->accumulated + ff_term, pid->output_min, pid->output_max);
    }
    else
    {
        /* 4.1 比例项与微分项：支持比例先行(I-P)与微分先行 */
        float p_term = (pid->p_on_measurement != 0U)
                       ? (-pid->Kp * actual)
                       : (pid->Kp * error);
        float d_term = -pid->Kd * (actual - pid->feedback_prev) / pid->dt;

        /* 4.2 积分分离判断与积分项累加 */
        float integral = pid->integral;
        if ((pid->integral_sep <= 0.0f) ||
            ((error <= pid->integral_sep) && (error >= -pid->integral_sep)) ||
            ((error * integral) < 0.0f))
        {
            integral += error * pid->dt;
        }
        integral = PID_Clamp(integral, -pid->integral_limit, pid->integral_limit);

        /* 4.3 试算未限幅前的总控制输出 */
        float output = p_term + pid->Ki * integral + d_term + ff_term;

        /* 4.4 遇限削弱抗积分饱和（输出已饱和且误差继续推向饱和侧时冻结积分） */
        if (((output > pid->output_max) && (error > 0.0f)) ||
            ((output < pid->output_min) && (error < 0.0f)))
        {
            integral = pid->integral;
            output   = p_term + pid->Ki * integral + d_term + ff_term;
        }

        /* 4.5 保存本拍最终积分状态并限幅输出 */
        pid->integral = integral;
        pid->output   = PID_Clamp(output, pid->output_min, pid->output_max);
    }

    /* 【步骤 5】滚动更新历史误差与历史反馈队列 */
    pid->feedback_prev2 = pid->feedback_prev;
    pid->feedback_prev  = actual;
    pid->error_prev2    = pid->error_prev;
    pid->error_prev     = error;

    return pid->output;
}

/**
 * @brief   重置 PID 内部动态状态（保留增益、模式、比例先行标志、限幅与 dt 配置）
 */
void PID_Reset(PID_Controller *pid)
{
    if (pid == NULL)
    {
        return;
    }

    pid->output         = 0.0f;
    pid->integral       = 0.0f;
    pid->accumulated    = 0.0f;
    pid->error          = 0.0f;
    pid->error_prev     = 0.0f;
    pid->error_prev2    = 0.0f;
    pid->feedback_prev  = 0.0f;
    pid->feedback_prev2 = 0.0f;
    pid->initialized    = 0U;
}

/**
 * @brief   切换 PID 控制模式（位置式 <-> 增量式）
 * @note    1. 若目标模式与当前模式相同，直接返回不清空状态；
 *          2. 若尚未开始运算（初始化阶段），切换模式并清空历史状态；
 *          3. 若正在闭环运行中切换模式，自动在 integral 与 accumulated 间无扰动换算，避免输出跌零。
 */
void PID_SetMode(PID_Controller *pid, PID_Mode_t mode)
{
    if (pid == NULL)
    {
        return;
    }

    /* 校验模式合法性（避免无符号枚举 < 0 比较触发 ARMCC5 警告） */
    if ((mode != PID_MODE_POSITIONAL) && (mode != PID_MODE_INCREMENTAL))
    {
        return;
    }

    /* 模式未变化时直接返回，防止误复位正在运行的状态 */
    if (pid->mode == mode)
    {
        return;
    }

    /* 尚未开始计算（初始化配置阶段）：直接切换并复位 */
    if (pid->initialized == 0U)
    {
        pid->mode = mode;
        PID_Reset(pid);
        return;
    }

    /* 运行中切换模式：执行无扰动内部状态映射 */
    float ff_term = pid->Kff * pid->target;

    if (mode == PID_MODE_INCREMENTAL)
    {
        /* 位置式 -> 增量式：将当前扣除前馈后的有效输出平滑继承到累加器 */
        pid->accumulated = PID_Clamp(pid->output - ff_term,
                                     pid->output_min - ff_term,
                                     pid->output_max - ff_term);
        pid->integral    = 0.0f;
    }
    else
    {
        /* 增量式 -> 位置式：反算当前稳态所需积分初值，使 p_term + Ki*integral + ff_term 连续 */
        float p_term = (pid->p_on_measurement != 0U)
                       ? (-pid->Kp * pid->actual)
                       : (pid->Kp * pid->error);
        if (pid->Ki > 1e-6f)
        {
            pid->integral = PID_Clamp((pid->output - p_term - ff_term) / pid->Ki,
                                      -pid->integral_limit,
                                      pid->integral_limit);
        }
        else
        {
            pid->integral = 0.0f;
        }
        pid->accumulated = 0.0f;
    }

    pid->mode = mode;
}

/**
 * @brief   配置比例项作用对象（0-标准误差比例 P-on-Error，非0-比例先行 I-P）
 * @note    增量式模式下切换天然无扰动；位置式运行中切换会自动补偿积分状态以防输出跳变
 */
void PID_SetPOnMeasurement(PID_Controller *pid, unsigned char enable)
{
    if (pid == NULL)
    {
        return;
    }

    unsigned char new_flag = (enable != 0U) ? 1U : 0U;
    if (pid->p_on_measurement == new_flag)
    {
        return;
    }

    /* 位置式运行中在线切换时，通过补偿积分项抵消 Kp*target 跳变实现无扰切换 */
    if ((pid->initialized != 0U) &&
        (pid->mode == PID_MODE_POSITIONAL) &&
        (pid->Ki > 1e-6f))
    {
        float delta_int = (pid->Kp * pid->target) / pid->Ki;
        if (new_flag != 0U)
        {
            pid->integral = PID_Clamp(pid->integral + delta_int,
                                      -pid->integral_limit,
                                      pid->integral_limit);
        }
        else
        {
            pid->integral = PID_Clamp(pid->integral - delta_int,
                                      -pid->integral_limit,
                                      pid->integral_limit);
        }
    }

    pid->p_on_measurement = new_flag;
}

/**
 * @brief   在线修改 PID 比例、积分、微分增益参数
 */
void PID_SetTunings(PID_Controller *pid, float Kp, float Ki, float Kd)
{
    if (pid == NULL)
    {
        return;
    }

    pid->Kp = Kp;
    pid->Ki = Ki;
    pid->Kd = Kd;
}

/**
 * @brief   在线修改控制器输出上下限
 */
void PID_SetOutputLimits(PID_Controller *pid, float out_max, float out_min)
{
    if (pid == NULL)
    {
        return;
    }

    pid->output_max = out_max;
    pid->output_min = out_min;
}

/**
 * @brief   设置目标值前馈控制系数
 */
void PID_SetFeedforward(PID_Controller *pid, float Kff)
{
    if (pid == NULL)
    {
        return;
    }

    pid->Kff = Kff;
}

/**
 * @brief   设置 PID 控制采样周期（单位：秒）
 */
void PID_SetSampleTime(PID_Controller *pid, float dt_s)
{
    if ((pid == NULL) || (dt_s <= 0.0f))
    {
        return;
    }

    pid->dt = dt_s;
}

/**
 * @brief   设置积分分离误差阈值（<= 0 关闭）
 */
void PID_SetIntegralSeparation(PID_Controller *pid, float threshold)
{
    if (pid == NULL)
    {
        return;
    }

    pid->integral_sep = threshold;
}

/**
 * @brief   读取最近一次计算得到的输出值
 */
float PID_GetOutput(const PID_Controller *pid)
{
    return (pid != NULL) ? pid->output : 0.0f;
}

/**
 * @brief   读取最近一次计算得到的控制误差
 */
float PID_GetError(const PID_Controller *pid)
{
    return (pid != NULL) ? pid->error : 0.0f;
}

