#ifndef __PID_H
#define __PID_H

#ifdef __cplusplus
extern "C"
{
#endif

/* ========================================== 1. 结构体声明 ========================================== */

/* （1）PID 模式选择枚举 */
typedef enum
{
    PID_MODE_POSITIONAL  = 0, /* 位置式：每拍直接计算 P + I + D + FF 的总输出 */
    PID_MODE_INCREMENTAL = 1  /* 增量式：每拍计算 ΔP + ΔI + ΔD，再累加成总输出 */
} PID_Mode_t;

/* （2）PID 配置参数与运行状态结构体 */
typedef struct
{
    /* ---- 第一部分：用户可调参数 ---- */
    float Kp; /* 比例系数：位置式作用于误差，增量式作用于误差变化量 */
    float Ki; /* 积分系数：两种模式均在计算时乘以 dt，单位为输出/(误差·秒) */
    float Kd; /* 微分系数：两种模式均在计算时除以 dt，微分只作用于反馈值 */
    float Kff;/* 前馈系数：前馈输出 = Kff × target；默认 0 表示关闭 */

    PID_Mode_t mode; /* PID_MODE_POSITIONAL：位置式；PID_MODE_INCREMENTAL：增量式 */

    float output_max;     /* 最终输出上限：必须大于 output_min，两种模式均有效 */
    float output_min;     /* 最终输出下限：例如速度环目标电流可设置为 -4A ～ +4A */
    float integral_limit; /* 位置式积分状态 Σ(e×dt) 的绝对限幅；设为 0 表示禁止积分累加 */
    float integral_sep;   /* 仅位置式有效：大误差暂停同向积分；<=0 关闭；增量式始终忽略 */
    float dt;             /* 实际 PID 控制周期（秒）：默认 1.0s，使用前必须设置成真实值 */

    /* ---- 第二部分：目标值与反馈值 ---- */
    float target; /* 当前目标设定值：例如目标转速 RPM */
    float actual; /* 当前实际反馈值：例如霍尔测得的转速 RPM */

    /* ---- 第三部分：PID 内部动态状态，用户不应直接修改 ---- */
    float error;          /* 当前误差 e(k) = target - actual */
    float error_prev;     /* 上一拍误差 e(k-1)，增量式比例增量使用 */
    float error_prev2;    /* 上两拍误差 e(k-2)，保留历史记录 */
    float feedback_prev;  /* 上一拍反馈 y(k-1)，位置式 D / 增量式 D 使用 */
    float feedback_prev2; /* 上两拍反馈 y(k-2)，增量式微分增量使用 */
    float output;         /* 本次 PID 计算后，经过最终限幅的总输出 */
    float integral;       /* 位置式专用积分状态 Σ(e×dt)，受 integral_limit 限制 */
    float accumulated;    /* 增量式专用反馈累加输出；按输出范围减去前馈后限幅 */
    unsigned char initialized; /* 0：下一次计算初始化历史值；1：历史值已建立 */
} PID_Controller;

/* ========================================== 2. 函数声明 ========================================== */

/* 【1】初始化：默认位置式、dt=1.0s、Kff=0、积分分离关闭；要求 out_max > out_min */
void PID_Init(PID_Controller *pid, float Kp, float Ki, float Kd,
              float out_max, float out_min, float int_limit);

/* 【2】控制计算：传入目标值和实际值，返回本周期最终输出（pid 为 NULL 时返回 0） */
float PID_Compute(PID_Controller *pid, float target, float actual);

/* 【3】复位：清空累计输出、积分和历史数据，保留增益、模式、限幅、前馈及 dt */
void PID_Reset(PID_Controller *pid);

/* 【4】切换位置式/增量式：调用时会复位状态，切换后首拍可能产生新的比例输出 */
void PID_SetMode(PID_Controller *pid, PID_Mode_t mode);

/* 【5】在线更新增益：不会自动清零积分或历史状态 */
void PID_SetTunings(PID_Controller *pid, float Kp, float Ki, float Kd);

/* 【6】动态修改最终输出上下限：无效区间 out_max <= out_min 时忽略 */
void PID_SetOutputLimits(PID_Controller *pid, float out_max, float out_min);

/* 【7】设置目标前馈 Kff：0 表示关闭；增量模式会为前馈预留输出空间 */
void PID_SetFeedforward(PID_Controller *pid, float Kff);

/* 【8】设置实际控制周期（秒）：必须 > 0，且必须等于实际调用 PID_Compute 的周期 */
void PID_SetSampleTime(PID_Controller *pid, float dt_s);

/* 【9】设置积分分离阈值：仅位置式有效；<= 0 关闭；增量式不再执行积分分离 */
void PID_SetIntegralSeparation(PID_Controller *pid, float threshold);

/* 【10】读取最近一次的 PID 最终输出，不会重新计算 */
float PID_GetOutput(const PID_Controller *pid);

/* 【11】读取最近一次的 PID 误差 = target - actual，不会重新计算 */
float PID_GetError(const PID_Controller *pid);

#ifdef __cplusplus
}
#endif

#endif /* __PID_H */



