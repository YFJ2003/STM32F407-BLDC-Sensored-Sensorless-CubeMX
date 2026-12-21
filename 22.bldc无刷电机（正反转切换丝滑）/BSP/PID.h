/**
 ******************************************************************************
 * @file    PID.h
 * @brief   通用数字 PID 控制器头文件（支持位置式/增量式、比例先行 I-P、微分先行、前馈与抗饱和）
 * @author  
 * @date    2026-11-28
 * @version V1.3
 * @note    编码格式：UTF-8（ARM Compiler 5 严格零警告版本）
 *
 *          使用流程说明：
 *          1. 定义 PID_Controller 结构体实例；
 *          2. 调用 PID_Init() 初始化基础增益与输出限幅；
 *          3. 按实际需求调用 PID_SetSampleTime()、PID_SetMode()、
 *             PID_SetPOnMeasurement()、PID_SetFeedforward() 等可选配置接口；
 *          4. 在固定周期定时器中断或控制任务中周期性调用 PID_Compute() 获取控制量。
 ******************************************************************************
 */

#ifndef __PID_H
#define __PID_H

#ifdef __cplusplus
extern "C" {
#endif

/* ========================================== 1. 枚举与结构体定义 ========================================== */

/**
 * @brief   PID 控制算法工作模式枚举
 * @note    两种模式的 Kp/Ki/Kd 物理含义一致，切换模式无需重新整定参数
 */
typedef enum {
    PID_MODE_POSITIONAL  = 0,   /**< 位置式 PID：u(k) = P_term + Ki×Σ[e×dt] - Kd×[y(k)-y(k-1)]/dt + Kff×target */
    PID_MODE_INCREMENTAL = 1    /**< 增量式 PID：Δu(k) = P_delta + Ki×e(k)×dt - Kd×[y(k)-2y(k-1)+y(k-2)]/dt */
} PID_Mode_t;

/**
 * @brief   PID 控制器核心实例结构体
 * @note    包含用户配置参数、实时输入输出变量以及内部历史状态队列；多路控制时每路独立实例化即可
 */
typedef struct
{
    /* ---- 第一部分：用户可调核心参数与限幅配置 ---- */
    float Kp;                       /**< 比例系数：决定对偏差或反馈变化的即时响应力度 */
    float Ki;                       /**< 积分系数：决定消除稳态误差的速度（单位：输出/(误差·秒)，计算时已乘以 dt） */
    float Kd;                       /**< 微分系数：决定抑制超调与振荡的阻尼力度（单位：输出/(反馈变化率/秒)，计算时已除以 dt） */
    float Kff;                      /**< 前馈系数：输出直接叠加 Kff×target，不经过积分器（默认 0 关闭） */

    PID_Mode_t    mode;             /**< 当前控制模式：PID_MODE_POSITIONAL（位置式）或 PID_MODE_INCREMENTAL（增量式） */
    unsigned char p_on_measurement; /**< 比例项作用对象：0-标准误差比例(P-on-Error)，1-比例先行(P-on-Measurement / I-P) */

    float output_max;               /**< 控制器总输出上限 */
    float output_min;               /**< 控制器总输出下限 */
    float integral_limit;           /**< 积分项限幅阈值：限制位置式积分累加值 Σ(e×dt) 的最大幅值 */
    float integral_sep;             /**< 积分分离阈值：当 |e(k)| > integral_sep 且同向时暂停积分；<= 0 关闭 */
    float dt;                       /**< 控制采样周期（单位：秒）：默认 1.0f，实际使用需通过 PID_SetSampleTime() 设置 */

    /* ---- 第二部分：实时目标值与反馈值快照 ---- */
    float target;                   /**< 当前拍设定的目标期望值（Setpoint） */
    float actual;                   /**< 当前拍传感器采集的实际反馈值（Process Variable / Measurement） */

    /* ---- 第三部分：控制器内部动态状态与历史队列（由算法自动维护） ---- */
    float error;                    /**< 当前拍控制偏差：e(k) = target - actual */
    float error_prev;               /**< 上一拍控制偏差：e(k-1) */
    float error_prev2;              /**< 上两拍控制偏差：e(k-2) */
    float feedback_prev;            /**< 上一拍实际反馈值：y(k-1) */
    float feedback_prev2;           /**< 上两拍实际反馈值：y(k-2) */
    float output;                   /**< 当前拍最终计算并限幅后的控制器输出值 */
    float integral;                 /**< 位置式专用：带限幅的积分累加值 Σ[e(k)×dt] */
    float accumulated;              /**< 增量式专用：反馈控制部分的历史输出累加值 */
    unsigned char initialized;      /**< 首拍初始化标志：0-未预装历史状态，1-已正常运行 */
} PID_Controller;

/* ========================================== 2. 对外接口函数声明 ========================================== */

void  PID_Init(PID_Controller *pid, float Kp, float Ki, float Kd,
               float out_max, float out_min, float int_limit);
float PID_Compute(PID_Controller *pid, float target, float actual);
void  PID_Reset(PID_Controller *pid);
void  PID_SetMode(PID_Controller *pid, PID_Mode_t mode);
void  PID_SetPOnMeasurement(PID_Controller *pid, unsigned char enable);
void  PID_SetTunings(PID_Controller *pid, float Kp, float Ki, float Kd);
void  PID_SetOutputLimits(PID_Controller *pid, float out_max, float out_min);
void  PID_SetFeedforward(PID_Controller *pid, float Kff);
void  PID_SetSampleTime(PID_Controller *pid, float dt_s);
void  PID_SetIntegralSeparation(PID_Controller *pid, float threshold);
float PID_GetOutput(const PID_Controller *pid);
float PID_GetError(const PID_Controller *pid);

#ifdef __cplusplus
}
#endif

#endif /* __PID_H */

