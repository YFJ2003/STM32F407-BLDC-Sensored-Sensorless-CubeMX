/**
 ******************************************************************************
 * @file    My_Current_Loop.h
 * @author  猴子爱编程
 * @version V2.0.0 (Positional PI + Vbus/Back-EMF/Resistance Feedforward Edition)
 * @date    2026-11-26
 * @brief   BLDC电机单向母线回路电流闭环控制模块头文件（电流内环：复合前馈+位置式PI，输出PWM CCR）
 * @note    编码格式：UTF-8（ARM Compiler 5 严格零警告版本）
 *          1. 本模块仅依赖 PID.h，不直接耦合 ADC、PWM 定时器或 HAL 库外设句柄；
 *          2. 采用【物理前馈 + 位置式 PI】复合控制律：
 *             CCR_ff(k) = ((Ke * RPM + 2Rs * I_ref) / Vbus_mV) * MaxCcr
 *             CCR_pi(k) = Kp * e(k) + Ki * Σ[e(k) * dt]
 *             CCR(k)    = Clamp(CCR_ff(k) + CCR_pi(k), 0, MaxCcr)
 *             物理前馈承担约 85%~90% 稳态占空比并实时补偿母线电压波动，PI 仅微调建模残差。
 ******************************************************************************
 */

#ifndef MY_CURRENT_LOOP_H
#define MY_CURRENT_LOOP_H

#ifdef __cplusplus
extern "C" {
#endif

#include "PID.h"
#include <stdint.h>
#include <stdbool.h>

/* ============================ 默认参数配置宏 ============================== */
#define CURR_LOOP_DEFAULT_KP            0.020f    /*!< 默认比例系数 Kp (叠加物理前馈后适当降低比例增益防纹波) */
#define CURR_LOOP_DEFAULT_KI            20.0f     /*!< 默认积分系数 Ki (叠加物理前馈后微调剩余静差) */
#define CURR_LOOP_DEFAULT_KD            0.0f      /*!< 默认微分系数 Kd (位置式PI固定为 0.0f) */

/* 物理前馈默认标称参数（适配 24V 母线 2 对极 BLDC，可通过开环空载测试精确标定） */
#define CURR_LOOP_DEFAULT_KE_MV_RPM     4.46f    /*!< 默认线反电动势常数 Ke (单位：mV / RPM，如 3000RPM 对应 6.6V) */
#define CURR_LOOP_DEFAULT_2RS_OHM       0.35f    /*!< 默认两相串联绕组电阻 2*Rs (单位：Ω，注意 Ω * mA = mV) */
#define CURR_LOOP_DEFAULT_VBUS_MV       24000.0f  /*!< 默认额定直流母线电压兜底值 (单位：mV) */
#define CURR_LOOP_MIN_VALID_VBUS_MV     6000.0f   /*!< 有效母线电压采样最低门槛 (低于 6V 时回退额定值防除零) */

#define CURR_LOOP_DEFAULT_MAX_CCR       4200U     /*!< 默认PWM输出上限 (对应100%占空比4200 ticks) */
#define CURR_LOOP_DEFAULT_MAX_TARGET_MA 5000.0f   /*!< 默认允许设定的最大目标电流上限：5000mA (5A) */
#define CURR_LOOP_DEFAULT_OC_FAULT_MA   8500.0f   /*!< 默认软件过流保护触发阈值：8500mA (8.5A) */
#define CURR_LOOP_OC_DEBOUNCE_TICKS     20U       /*!< 软件过流连续确认拍数 (50us周期下 20拍 = 1ms) */

#define CURR_LOOP_DEFAULT_RAMP_MA_TICK  5.0f      /*!< 默认目标电流斜坡变化率：5.0mA/拍 (<=0关闭斜坡) */
#define CURR_LOOP_DEFAULT_LPF_ALPHA     1.0f      /*!< 反馈电流一阶IIR低通滤波系数 (1.0f表示直通) */

/* ============================ 电流环运行上下文结构体 ====================== */
typedef struct
{
    PID_Controller tPid;                  /*!< 底层位置式PI控制器实例 (工作在 PID_MODE_POSITIONAL 模式) */

    /* 运行状态与保护标志 */
    bool           bEnabled;              /*!< 电流闭环使能标志 (true:闭环运行, false:失能清零输出) */
    bool           bOverCurrentFault;     /*!< 软件过流故障锁存标志 (true:已触发过流保护, false:正常) */
    uint8_t        u8OcDebounceCnt;       /*!< 过流连续超限计数器 */

    /* 物理前馈参数与使能标志 */
    bool           bFeedforwardEn;        /*!< 母线电压与反电动势物理前馈使能标志 */
    float          fKeMvPerRpm;           /*!< 线反电动势常数 Ke (单位：mV / RPM) */
    float          fPhaseRes2xOhm;        /*!< 两相串联等效电阻 2*Rs (单位：Ω) */
    float          fNominalVbusMv;        /*!< 额定直流母线电压兜底值 (单位：mV) */

    /* 目标规划与量程限幅参数 */
    float          fTargetCurrentMa;      /*!< 用户/外环设定的原始目标回路电流 (单位：mA，>= 0) */
    float          fRampedTargetMa;       /*!< 经过斜坡平滑后的当前拍实际跟踪目标电流 (单位：mA) */
    float          fMaxTargetCurrentMa;   /*!< 允许设定的最大目标电流安全上限 (单位：mA) */
    float          fOverCurrentLimitMa;   /*!< 软件过流保护触发电流阈值 (单位：mA) */
    float          fRampStepMaPerTick;    /*!< 每控制周期允许的目标电流最大变化步长 (单位：mA/拍，<=0表示无斜坡) */

    /* 反馈预处理与输出缓存 */
    float          fLpfAlpha;             /*!< 反馈电流一阶低通滤波系数 (范围 (0.0f, 1.0f]) */
    float          fFilteredCurrMa;       /*!< 预处理/滤波后的当前拍反馈回路电流 (单位：mA) */
    uint16_t       u16MaxOutputCcr;       /*!< PWM比较值CCR最大输出上限 (如 4200) */
    uint16_t       u16OutputCcr;          /*!< 当前控制周期最终输出的PWM比较值CCR (0 ~ u16MaxOutputCcr) */
} CurrentLoop_Ctx_t;

/* ============================ 对外接口声明 ================================ */

void     CurrentLoop_Init(CurrentLoop_Ctx_t *ptCtx, float fDtSec, uint16_t u16MaxCcr, float fMaxTargetMa);
void     CurrentLoop_SetEnable(CurrentLoop_Ctx_t *ptCtx, bool bEnable);
void     CurrentLoop_SetTargetMa(CurrentLoop_Ctx_t *ptCtx, float fTargetMa);
void     CurrentLoop_SetTunings(CurrentLoop_Ctx_t *ptCtx, float fKp, float fKi);
void     CurrentLoop_SetFeedforwardParams(CurrentLoop_Ctx_t *ptCtx, float fKeMvPerRpm, float f2RsOhm, bool bEnable);
void     CurrentLoop_ConfigFilterAndRamp(CurrentLoop_Ctx_t *ptCtx, float fRampStepMaTick, float fLpfAlpha);
void     CurrentLoop_SetOverCurrentLimit(CurrentLoop_Ctx_t *ptCtx, float fFaultLimitMa);
void     CurrentLoop_ClearFault(CurrentLoop_Ctx_t *ptCtx);
uint16_t CurrentLoop_Update(CurrentLoop_Ctx_t *ptCtx, float fFeedbackCurrentMa, float fBusVoltageMv, float fSpeedRpm);

/* ============================ 只读状态查询接口 ============================ */
uint16_t CurrentLoop_GetOutputCcr(const CurrentLoop_Ctx_t *ptCtx);
float    CurrentLoop_GetRampedTargetMa(const CurrentLoop_Ctx_t *ptCtx);
float    CurrentLoop_GetFilteredCurrMa(const CurrentLoop_Ctx_t *ptCtx);
float    CurrentLoop_GetErrorMa(const CurrentLoop_Ctx_t *ptCtx);
bool     CurrentLoop_IsEnabled(const CurrentLoop_Ctx_t *ptCtx);
bool     CurrentLoop_IsFault(const CurrentLoop_Ctx_t *ptCtx);

#ifdef __cplusplus
}
#endif

#endif /* MY_CURRENT_LOOP_H */

