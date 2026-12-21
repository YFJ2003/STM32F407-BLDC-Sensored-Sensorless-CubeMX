#ifndef __PID_H
#define __PID_H

#ifdef __cplusplus
extern "C" {
#endif
// ==========================================结构体声明==========================================
// （1）PID模式选择结构
typedef enum {
    PID_MODE_POSITIONAL  = 0,   /**< 位置式：u(k) = Kp×e(k) + Ki×Σe×dt - Kd×[y(k)-y(k-1)]/dt */
    PID_MODE_INCREMENTAL = 1    /**< 增量式：Δu = Kp×[e(k)-e(k-1)] + Ki×e(k)×dt - Kd×[y(k)-2y(k-1)+y(k-2)]/dt */
} PID_Mode_t;


// （2）PID配置参数结构体
typedef struct
{
    /* ---- 用户可调参数 ---- */
    float Kp;           /**< 比例系数                                          */
    float Ki;           /**< 积分系数（单位：输出/(误差·秒)，已按 dt 折算）     */
    float Kd;           /**< 微分系数（单位：输出/(反馈变化/秒)）               */
    float Kff;          /**< 前馈系数：输出 += Kff×target，目标一变输出立即到位，反馈只修正剩余误差 */

    PID_Mode_t mode;    /**< 控制模式：位置式 or 增量式                        */

    float output_max;   /**< 输出上限（两种模式都会钳位）                      */
    float output_min;   /**< 输出下限                                          */
    float integral_limit; /**< 积分累加值 Σe×dt 的幅值限制（位置式防积分饱和）   */
    float integral_sep;   /**< 积分分离阈值：|e| 超过它时暂停积分增长，<=0 表示关闭 */
    float dt;             /**< 控制周期（秒），默认 1.0，请用 PID_SetSampleTime 设置 */

    /* ---- 目标值与反馈值 ---- */
    float target;       /**< 设定目标值                                        */
    float actual;       /**< 当前实际值                                        */

    /* ---- 内部状态 ---- */
    float error;        /**< 当前拍误差 e(k)                                   */
    float error_prev;   /**< 上一拍误差 e(k-1)，增量式比例项需要                */
    float error_prev2;  /**< 前两拍误差 e(k-2)                                  */
    float feedback_prev;  /**< 上一拍实测值 y(k-1)，D-on-measurement 需要         */
    float feedback_prev2; /**< 前两拍实测值 y(k-2)，增量式 D 项需要               */
    float output;       /**< 当前控制器输出值                                  */
    float integral;     /**< 积分累加值 Σe(k)×dt，带限幅（位置式）              */
    float accumulated;  /**< 增量式输出累加值（带输出限幅）                    */
    unsigned char initialized; /**< 0：下一次计算时用当前值预装历史，避免首拍微分冲击 */

} PID_Controller;

// ==========================================函数声明==========================================
void PID_Init(PID_Controller *pid, float Kp, float Ki, float Kd,
              float out_max, float out_min, float int_limit);//用来配置PID的各种参数（默认位置式、dt=1、关闭积分分离）

float PID_Compute(PID_Controller *pid, float target, float actual);//计算PID的输出值，确定目标值和实际值，返回输出值

void PID_Reset(PID_Controller *pid);//重置 PID 的数据（保留 Kp/Ki/Kd、模式、限幅、dt）

void PID_SetMode(PID_Controller *pid, PID_Mode_t mode);//设置PID的模式，增量式还是位置式（会重置内部状态）

void PID_SetTunings(PID_Controller *pid, float Kp, float Ki, float Kd);//运行状态下，修改KP、KI、KD的值

void PID_SetOutputLimits(PID_Controller *pid, float out_max, float out_min);//运行状态下，修改PID的输出限幅

void PID_SetFeedforward(PID_Controller *pid, float Kff);//设置前馈系数（默认 0，关闭）

void PID_SetSampleTime(PID_Controller *pid, float dt_s);//设置控制周期（秒），dt_s<=0 时忽略

void PID_SetIntegralSeparation(PID_Controller *pid, float threshold);//设置积分分离阈值，<=0 关闭

float PID_GetOutput(const PID_Controller *pid);//获取当前计算实际输出值

float PID_GetError(const PID_Controller *pid);//获取当前误差

#ifdef __cplusplus
}
#endif

#endif /* __PID_H */


