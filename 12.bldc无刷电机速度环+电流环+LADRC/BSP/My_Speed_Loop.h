/**
 ******************************************************************************
 * @file    My_Speed_Loop.h
 * @author  猴子爱编程
 * @version V2.0.0 (1st-Order LADRC Speed Outer Loop Edition)
 * @date    2026-11-26
 * @brief   BLDC电机转速闭环控制模块头文件（速度外环：一阶LADRC自抗扰控制，输出目标电流mA）
 * @note    编码格式：UTF-8（ARM Compiler 5 严格零警告版本）
 *          1. 本模块仅依赖 LADRC.h，不直接耦合霍尔定时器或 PWM 外设句柄，实现硬件解耦；
 *          2. 底层采用【一阶 LADRC（二阶 LESO）】控制律：
 *             - z1 无相位滞后跟踪平滑机械转速 (RPM)；
 *             - z2 实时估计负载转矩、机械阻尼与内环滞后组成的等效总扰动加速度 (RPM/s)；
 *             - I_out(k) = Clamp(([wc * (TargetRpm - z1) - z2] / b0), 0.0f, I_max)
 *          3. 执行节奏由外部定时器调度（如 TIM7 50us 中断 4分频 = 200us / 5kHz），
 *             初始化时必须传入与实际调度间隔严格一致的物理控制周期 fDtSec（单位：秒）；
 *          4. 输入为霍尔实测转速（RPM），输出为电流内环所需的目标母线回路电流（mA）。
 ******************************************************************************
 */

#ifndef MY_SPEED_LOOP_H
#define MY_SPEED_LOOP_H

#ifdef __cplusplus
extern "C" {
#endif

#include "LADRC.h"   /* 引入一阶线性自抗扰算法库结构体与接口声明 */
#include <stdint.h>  /* 引入标准定宽整型定义 */
#include <stdbool.h> /* 引入标准布尔类型定义 */

/* ============================ 默认参数配置宏 ============================== */
/* 说明：以下默认参数适配 200us (5kHz) 速度外环调度周期与 2 对极霍尔 BLDC，
 *       实际调试时可通过 SpeedLoop_SetLadrcParams() 在线微调。 */
/* 修改 My_Speed_Loop.h 中的默认参数宏 */
#define SPEED_LOOP_DEFAULT_WC             16.0f    /*!< 控制器带宽：由 12.0f 提升至 15.0f */
#define SPEED_LOOP_DEFAULT_WO             55.0f    /*!< 观测器带宽：由 40.0f 提升至 55.0f，加快起步后 z2 释放 */
#define SPEED_LOOP_DEFAULT_B0             115.0f   /*!< 控制增益标称值：由 90.0f 增至 115.0f，压低 breakaway 电流峰 */


#define SPEED_LOOP_DEFAULT_LPF_ALPHA      0.30f    /*!< 霍尔测速滤波系数：由 0.65f 调回 0.30f，抑制低速 60° 量化台阶 */
#define SPEED_LOOP_DEFAULT_MAX_RPM        5000.0f  /*!< 默认允许设定的最大目标转速上限：5000 RPM */
#define SPEED_LOOP_DEFAULT_MAX_CURR_MA    3000.0f  /*!< 默认速度环最大输出电流限幅：3000 mA (必须 <= 电流内环上限) */
#define SPEED_LOOP_DEFAULT_OS_FAULT_RPM   6500.0f  /*!< 默认软件超速保护触发阈值：6500 RPM */
#define SPEED_LOOP_OS_DEBOUNCE_TICKS      5U       /*!< 软件超速连续确认拍数 (200us周期下 5拍 = 1ms) */

#define SPEED_LOOP_DEFAULT_RAMP_RPM_TICK  0.5f     /*!< 默认目标转速斜坡加速度：0.5 RPM/拍 (200us周期下等效 2500 RPM/s) */
#define SPEED_LOOP_DEFAULT_LPF_ALPHA      0.65f    /*!< 霍尔实测转速一阶IIR滤波系数 (LESO自带平滑滤波，可设较高值减少滞后) */

/* ============================ 速度环运行上下文结构体 ====================== */
typedef struct
{
    LADRC_1st_t tLadrc;               /*!< 底层一阶 LADRC 控制器实例 (二阶 LESO + 扰动前馈抵消) */

    /* 运行状态与保护标志 */
    bool        bEnabled;             /*!< 速度闭环使能标志 (true:闭环运行, false:失能输出0mA) */
    bool        bOverSpeedFault;      /*!< 软件超速故障锁存标志 (true:已触发超速保护, false:正常) */
    uint8_t     u8OsDebounceCnt;      /*!< 超速连续超限计数器 */

    /* 目标规划与量程限幅参数 */
    float       fTargetSpeedRpm;      /*!< 用户设定的原始目标转速 (单位：RPM，>= 0) */
    float       fRampedTargetRpm;     /*!< 经过斜坡加减速规划后的当前拍实际跟踪目标转速 (单位：RPM) */
    float       fMaxTargetSpeedRpm;   /*!< 允许设定的最大目标转速安全上限 (单位：RPM) */
    float       fOverSpeedLimitRpm;   /*!< 软件超速保护触发转速阈值 (单位：RPM) */
    float       fRampStepRpmPerTick;  /*!< 每控制周期允许的目标转速最大变化步长 (单位：RPM/拍，<=0表示无斜坡) */

    /* 反馈预处理与输出缓存 */
    float       fLpfAlpha;            /*!< 实测转速一阶低通滤波系数 (范围 (0.0f, 1.0f]) */
    float       fFilteredSpeedRpm;    /*!< 一阶低通滤波后的当前拍反馈转速 (单位：RPM) */
    float       fErrorRpm;            /*!< 当前拍转速跟踪误差 (RampedTarget - FilteredSpeed，单位：RPM) */
    float       fMaxOutputCurrentMa;  /*!< 输出目标电流上限 (单位：mA，必须 <= 电流内环最大允许电流) */
    float       fOutputCurrentMa;     /*!< 当前控制周期最终输出给电流内环的目标电流 (单位：mA) */
} SpeedLoop_Ctx_t;

/* ============================ 对外接口声明 ================================ */

void  SpeedLoop_Init(SpeedLoop_Ctx_t *ptCtx, float fDtSec, float fMaxTargetRpm, float fMaxOutCurrentMa);
void  SpeedLoop_SetEnable(SpeedLoop_Ctx_t *ptCtx, bool bEnable);
void  SpeedLoop_SetTargetRpm(SpeedLoop_Ctx_t *ptCtx, float fTargetRpm);
void  SpeedLoop_SetLadrcParams(SpeedLoop_Ctx_t *ptCtx, float fWc, float fWo, float fB0);
void  SpeedLoop_SetTunings(SpeedLoop_Ctx_t *ptCtx, float fKp, float fKi, float fKd);
void  SpeedLoop_ConfigFilterAndRamp(SpeedLoop_Ctx_t *ptCtx, float fRampStepRpmTick, float fLpfAlpha);
void  SpeedLoop_SetIntegralSeparation(SpeedLoop_Ctx_t *ptCtx, float fSepThreshold);
void  SpeedLoop_SetFeedforward(SpeedLoop_Ctx_t *ptCtx, float fKff);
void  SpeedLoop_SetOverSpeedLimit(SpeedLoop_Ctx_t *ptCtx, float fFaultLimitRpm);
void  SpeedLoop_ClearFault(SpeedLoop_Ctx_t *ptCtx);
float SpeedLoop_Update(SpeedLoop_Ctx_t *ptCtx, float fFeedbackSpeedRpm);

/* ============================ 只读状态查询接口 ============================ */
float SpeedLoop_GetOutputCurrentMa(const SpeedLoop_Ctx_t *ptCtx);
float SpeedLoop_GetRampedTargetRpm(const SpeedLoop_Ctx_t *ptCtx);
float SpeedLoop_GetFilteredSpeedRpm(const SpeedLoop_Ctx_t *ptCtx);
float SpeedLoop_GetEstimatedSpeedRpm(const SpeedLoop_Ctx_t *ptCtx);
float SpeedLoop_GetDisturbance(const SpeedLoop_Ctx_t *ptCtx);
float SpeedLoop_GetErrorRpm(const SpeedLoop_Ctx_t *ptCtx);
bool  SpeedLoop_IsEnabled(const SpeedLoop_Ctx_t *ptCtx);
bool  SpeedLoop_IsFault(const SpeedLoop_Ctx_t *ptCtx);

#ifdef __cplusplus
}
#endif

#endif /* MY_SPEED_LOOP_H */

