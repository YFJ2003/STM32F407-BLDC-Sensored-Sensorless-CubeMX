/**
 ******************************************************************************
 * @file    My_Speed_Loop.h
 * @author  猴子爱编程
 * @version V1.7.0 (Zero-Overshoot I-P Damped & Bumpless Mode-Switch Edition)
 * @date    2026-12-01
 * @brief   BLDC电机转速闭环控制模块头文件（全速段比例先行I-P防过冲 + 高速>=2000RPM强抗扰）
 * @note    编码格式：UTF-8（ARM Compiler 5 严格零警告版本）
 ******************************************************************************
 */

#ifndef MY_SPEED_LOOP_H
#define MY_SPEED_LOOP_H

#ifdef __cplusplus
extern "C" {
#endif

#include "PID.h"
#include <stdint.h>
#include <stdbool.h>

/* ============================ 默认参数配置宏 ============================== */
/* 第 1 套参数：低速段 (目标转速 < 2000 RPM)，比例先行 I-P 强阻尼防启动过冲 */
#define SPEED_LOOP_DEFAULT_KP              1.60f    /*!< 第1套比例系数 Kp (mA / RPM，提供充足速度阻尼抑制过冲) */
#define SPEED_LOOP_DEFAULT_KI              6.50f    /*!< 第1套积分系数 Ki (mA / (RPM·s)，兼顾平滑跟踪与快速收流) */
#define SPEED_LOOP_DEFAULT_KD              0.00f    /*!< 第1套微分系数 Kd */
#define SPEED_LOOP_LOW_SPD_P_ON_MEAS       1U       /*!< 第1套开启比例先行(I-P)，消除斜坡前冲，接近目标自动收流 */
#define SPEED_LOOP_DEFAULT_RAMP_RPM_TICK   0.30f    /*!< 低速段斜坡加速度：0.30 RPM/拍 (5kHz下等效 1500 RPM/s) */
#define SPEED_LOOP_DEFAULT_LPF_ALPHA       0.35f    /*!< 低速段霍尔实测转速一阶IIR低通滤波系数 (降低相位滞后) */

/* 第 2 套参数：高速段 (目标转速 >= 2000 RPM)，快响应强抗扰比例先行 I-P（Ti = Kp/Ki = 0.20s） */
#define SPEED_LOOP_HIGH_SPD_THRESHOLD_RPM  2000.0f  /*!< 参数切换阈值：目标转速 >= 2000 RPM 实时启用第2套参数 */
#define SPEED_LOOP_HIGH_SPD_KP             3.20f    /*!< 第2套比例系数 Kp (增强负载冲击瞬间刚度与阻尼) */
#define SPEED_LOOP_HIGH_SPD_KI             16.00f   /*!< 第2套积分系数 Ki (大幅缩短高速加速时间，加快带载掉速回拉) */
#define SPEED_LOOP_HIGH_SPD_KD             0.00f    /*!< 第2套微分系数 Kd (I-P已有速度阻尼，无需引入霍尔微分噪声) */
#define SPEED_LOOP_HIGH_SPD_P_ON_MEAS      1U       /*!< 第2套开启比例先行(I-P)，提速同时不引入设定值阶跃过冲 */
#define SPEED_LOOP_HIGH_SPD_RAMP_RPM_TICK  1.00f    /*!< 高速段斜坡加速度：1.00 RPM/拍 (5kHz下等效 5000 RPM/s) */
#define SPEED_LOOP_HIGH_SPD_LPF_ALPHA      0.35f    /*!< 高速段霍尔测速滤波系数 (降低相位滞后，加快抗扰响应) */

#define SPEED_LOOP_DEFAULT_MAX_RPM         5000.0f  /*!< 默认允许设定的最大目标转速上限：5000 RPM */
#define SPEED_LOOP_DEFAULT_MAX_CURR_MA     3800.0f  /*!< 默认速度环最大输出电流限幅：3800 mA (保留高速加速与重载裕量) */
#define SPEED_LOOP_DEFAULT_OS_FAULT_RPM    6500.0f  /*!< 默认软件超速保护触发阈值：6500 RPM */
#define SPEED_LOOP_OS_DEBOUNCE_TICKS       25U      /*!< 软件超速连续确认拍数 (25 * 200us = 5ms，防偶发毛刺误触发) */
#define SPEED_LOOP_DEFAULT_INT_SEP_RPM     0.0f     /*!< 增量式默认关闭积分分离 */
#define SPEED_LOOP_HOT_SWITCH_MAX_CURR_MA  450.0f   /*!< 带速切换进入速度环时的最大初始电流偏置钳位 (mA)，防切模猛冲 */

/* ============================ 速度环 PID 参数组结构体 ===================== */
typedef struct
{
    float   fKp;               /*!< 比例系数 Kp */
    float   fKi;               /*!< 积分系数 Ki */
    float   fKd;               /*!< 微分系数 Kd */
    uint8_t u8POnMeasurement;  /*!< 0-标准PI, 1-比例先行I-P */
    float   fRampStepRpmTick;  /*!< 本参数组对应的转速斜坡步进 (RPM/拍) */
    float   fLpfAlpha;         /*!< 本参数组对应的测速低通滤波系数 */
} SpeedLoop_PidParam_t;

/* ============================ 速度环运行上下文结构体 ====================== */
typedef struct
{
    PID_Controller       tPid;

    /* 双套 PID 参数调度管理 */
    SpeedLoop_PidParam_t tParamLowSpd;        /*!< 第1套参数（目标转速 <  fGainSwitchRpm） */
    SpeedLoop_PidParam_t tParamHighSpd;       /*!< 第2套参数（目标转速 >= fGainSwitchRpm） */
    float                fGainSwitchRpm;      /*!< 切换转速阈值（默认 2000.0f RPM） */
    uint8_t              u8ActiveParamSet;    /*!< 当前激活的参数组编号：1 或 2 */

    /* 运行状态与保护标志 */
    bool                 bEnabled;
    bool                 bOverSpeedFault;
    uint8_t              u8OsDebounceCnt;

    /* 目标规划与量程限幅参数 */
    float                fTargetSpeedRpm;
    float                fRampedTargetRpm;
    float                fMaxTargetSpeedRpm;
    float                fOverSpeedLimitRpm;
    float                fRampStepRpmPerTick;

    /* 反馈预处理与输出缓存 */
    float                fLpfAlpha;
    float                fFilteredSpeedRpm;
    float                fMaxOutputCurrentMa;
    float                fOutputCurrentMa;
} SpeedLoop_Ctx_t;

/* ============================ 对外接口声明 ================================ */
void    SpeedLoop_Init(SpeedLoop_Ctx_t *ptCtx, float fDtSec, float fMaxTargetRpm, float fMaxOutCurrentMa);
void    SpeedLoop_SetEnable(SpeedLoop_Ctx_t *ptCtx, bool bEnable);
void    SpeedLoop_SetTargetRpm(SpeedLoop_Ctx_t *ptCtx, float fTargetRpm);
void    SpeedLoop_SetTunings(SpeedLoop_Ctx_t *ptCtx, float fKp, float fKi, float fKd);
void    SpeedLoop_SetHighSpeedTunings(SpeedLoop_Ctx_t *ptCtx, float fKp, float fKi, float fKd, float fSwitchRpm);
void    SpeedLoop_ConfigFilterAndRamp(SpeedLoop_Ctx_t *ptCtx, float fRampStepRpmTick, float fLpfAlpha);
void    SpeedLoop_SetIntegralSeparation(SpeedLoop_Ctx_t *ptCtx, float fSepThreshold);
void    SpeedLoop_SetFeedforward(SpeedLoop_Ctx_t *ptCtx, float fKff);
void    SpeedLoop_SetOverSpeedLimit(SpeedLoop_Ctx_t *ptCtx, float fFaultLimitRpm);
void    SpeedLoop_ClearFault(SpeedLoop_Ctx_t *ptCtx);
float   SpeedLoop_Update(SpeedLoop_Ctx_t *ptCtx, float fFeedbackSpeedRpm);

/* ============================ 只读状态查询接口 ============================ */
float   SpeedLoop_GetTargetRpm(const SpeedLoop_Ctx_t *ptCtx);
uint8_t SpeedLoop_GetActiveParamSet(const SpeedLoop_Ctx_t *ptCtx);
float   SpeedLoop_GetOutputCurrentMa(const SpeedLoop_Ctx_t *ptCtx);
float   SpeedLoop_GetRampedTargetRpm(const SpeedLoop_Ctx_t *ptCtx);
float   SpeedLoop_GetFilteredSpeedRpm(const SpeedLoop_Ctx_t *ptCtx);
float   SpeedLoop_GetErrorRpm(const SpeedLoop_Ctx_t *ptCtx);
bool    SpeedLoop_IsEnabled(const SpeedLoop_Ctx_t *ptCtx);
bool    SpeedLoop_IsFault(const SpeedLoop_Ctx_t *ptCtx);

#ifdef __cplusplus
}
#endif

#endif /* MY_SPEED_LOOP_H */

