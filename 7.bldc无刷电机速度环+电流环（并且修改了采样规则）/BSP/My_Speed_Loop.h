/**
 ******************************************************************************
 * @file    My_Speed_Loop.h
 * @author  猴子爱编程
 * @version V1.0.0
 * @date    2026-11-16
 * @brief   BLDC电机转速闭环控制模块头文件（低耦合硬件无关设计，输出目标电流mA）
 * @note    编码格式：UTF-8
 *          1. 本模块仅依赖 PID.h，不直接耦合霍尔定时器或 PWM 外设句柄；
 *          2. 输入为霍尔实测转速(RPM)，输出为内环电流环所需的目标回路电流(mA)；
 *          3. 推荐挂载在 TIM6 1ms (1kHz) 定时中断中运行，与 20kHz 电流内环构成串级双闭环。
 ******************************************************************************
 */

#ifndef MY_SPEED_LOOP_H
#define MY_SPEED_LOOP_H

#ifdef __cplusplus
extern "C" {
#endif

#include "PID.h"     /* 引入通用PID算法库结构体与接口声明 */
#include <stdint.h>  /* 引入标准定宽整型定义 (uint8_t, uint16_t, int32_t 等) */
#include <stdbool.h> /* 引入标准布尔类型定义 (bool, true, false) */

/* ============================ 默认参数配置宏 ============================== */
/* 说明：以下默认参数基于 1ms (1kHz) 速度环周期估算，实际调试时可根据电机转动惯量与负载
 *       通过 SpeedLoop_SetTunings() 在线微调。 */
#define SPEED_LOOP_DEFAULT_DT_S           0.001f   /*!< 默认速度环控制周期：0.001s (1ms / 1kHz，适配TIM6中断) */
#define SPEED_LOOP_DEFAULT_KP             0.80f    /*!< 默认比例系数 Kp (单位：mA / RPM) */
#define SPEED_LOOP_DEFAULT_KI             4.00f    /*!< 默认积分系数 Ki (单位：mA / (RPM·s)) */
#define SPEED_LOOP_DEFAULT_KD             0.00f    /*!< 默认微分系数 Kd (低速霍尔测速存在量化台阶，默认设为0) */

#define SPEED_LOOP_DEFAULT_MAX_RPM        5000.0f  /*!< 默认允许设定的最大目标转速上限：5000 RPM */
#define SPEED_LOOP_DEFAULT_MAX_CURR_MA    3000.0f  /*!< 默认速度环最大输出电流限幅：3000 mA (3.0A) */
#define SPEED_LOOP_DEFAULT_OS_FAULT_RPM   6500.0f  /*!< 默认软件超速保护触发阈值：6500 RPM */
#define SPEED_LOOP_OS_DEBOUNCE_TICKS      5U       /*!< 软件超速连续确认拍数 (5拍 * 1ms = 5ms，防止霍尔毛刺误保护) */

#define SPEED_LOOP_DEFAULT_RAMP_RPM_TICK  2.5f     /*!< 默认目标转速斜坡加速度：2.5 RPM/拍 (1ms周期下等效 2500 RPM/s) */
#define SPEED_LOOP_DEFAULT_LPF_ALPHA      0.25f    /*!< 霍尔实测转速一阶IIR低通滤波系数 (平滑低速60度换相测速脉动) */
#define SPEED_LOOP_DEFAULT_INT_SEP_RPM    400.0f   /*!< 默认积分分离阈值：误差超过 400 RPM 时暂停积分累加，防止起步过冲 */

/* ============================ 速度环运行上下文结构体 ====================== */
typedef struct
{
    PID_Controller tPid;                  /*!< 底层位置式PID控制器实例 */

    /* 运行状态与保护标志 */
    bool           bEnabled;              /*!< 速度闭环使能标志 (true:闭环运行, false:失能输出0mA) */
    bool           bOverSpeedFault;       /*!< 软件超速故障锁存标志 (true:已触发超速保护, false:正常) */
    uint8_t        u8OsDebounceCnt;       /*!< 超速连续超限计数器 (达到 SPEED_LOOP_OS_DEBOUNCE_TICKS 触发保护) */

    /* 目标规划与量程限幅参数 */
    float          fTargetSpeedRpm;       /*!< 用户设定的原始目标转速 (单位：RPM，>= 0) */
    float          fRampedTargetRpm;      /*!< 经过斜坡加减速规划后的当前拍实际跟踪目标转速 (单位：RPM) */
    float          fMaxTargetSpeedRpm;    /*!< 允许设定的最大目标转速安全上限 (单位：RPM) */
    float          fOverSpeedLimitRpm;    /*!< 软件超速保护触发转速阈值 (单位：RPM) */
    float          fRampStepRpmPerTick;   /*!< 每控制周期允许的目标转速最大变化步长 (单位：RPM/拍，<=0表示无斜坡) */

    /* 反馈预处理与输出缓存 */
    float          fLpfAlpha;             /*!< 实测转速一阶低通滤波系数 (范围 (0.0f, 1.0f]) */
    float          fFilteredSpeedRpm;     /*!< 一阶低通滤波后的当前拍反馈转速 (单位：RPM) */
    float          fMaxOutputCurrentMa;   /*!< 输出目标电流上限 (单位：mA，必须 <= 电流环最大允许电流) */
    float          fOutputCurrentMa;      /*!< 当前控制周期最终输出给电流内环的目标电流 (单位：mA) */
} SpeedLoop_Ctx_t;

/* ============================ 对外接口声明 ================================ */

/**
 * @brief  初始化速度闭环控制器上下文及底层PID参数
 * @param  ptCtx            速度环上下文结构体指针
 * @param  fDtSec           控制周期 (单位：秒，如 TIM6 1ms 调用则传 0.001f；<=0 时使用默认值)
 * @param  fMaxTargetRpm    允许设定的最大目标转速上限 (单位：RPM，如 5000.0f)
 * @param  fMaxOutCurrentMa 速度环最大输出电流限幅 (单位：mA，如 3000.0f)
 * @retval 无
 */
void SpeedLoop_Init(SpeedLoop_Ctx_t *ptCtx, float fDtSec, float fMaxTargetRpm, float fMaxOutCurrentMa);

/**
 * @brief  使能或关闭速度闭环控制（状态翻转时自动清零PID积分状态，实现无冲击启停）
 * @param  ptCtx    速度环上下文结构体指针
 * @param  bEnable  true: 使能速度闭环; false: 关闭速度闭环并复位输出为0mA
 * @retval 无
 */
void SpeedLoop_SetEnable(SpeedLoop_Ctx_t *ptCtx, bool bEnable);

/**
 * @brief  设定目标机械转速 (单位：RPM，内部自动钳位在 [0, fMaxTargetSpeedRpm])
 * @param  ptCtx       速度环上下文结构体指针
 * @param  fTargetRpm  目标转速 (单位：RPM，如 1500.0f)
 * @retval 无
 */
void SpeedLoop_SetTargetRpm(SpeedLoop_Ctx_t *ptCtx, float fTargetRpm);

/**
 * @brief  在线调整速度环 PID 参数 (自动按 fMaxOutCurrentMa / Ki 重算积分状态限幅，防止积分饱和)
 * @param  ptCtx  速度环上下文结构体指针
 * @param  fKp    比例系数 Kp
 * @param  fKi    积分系数 Ki
 * @param  fKd    微分系数 Kd (低速霍尔测速建议设为 0.0f)
 * @retval 无
 */
void SpeedLoop_SetTunings(SpeedLoop_Ctx_t *ptCtx, float fKp, float fKi, float fKd);

/**
 * @brief  配置目标转速斜坡加减速速率与霍尔转速反馈滤波系数
 * @param  ptCtx             速度环上下文结构体指针
 * @param  fRampStepRpmTick  每控制周期最大转速变化量 (RPM/拍，<=0 表示禁用斜坡直接阶跃)
 * @param  fLpfAlpha         反馈转速一阶低通滤波系数 (0.05f ~ 1.0f，1.0f 表示直通不滤波)
 * @retval 无
 */
void SpeedLoop_ConfigFilterAndRamp(SpeedLoop_Ctx_t *ptCtx, float fRampStepRpmTick, float fLpfAlpha);

/**
 * @brief  配置积分分离阈值（误差超过阈值时暂停积分累加，抑制大阶跃起步超调）
 * @param  ptCtx          速度环上下文结构体指针
 * @param  fSepThreshold  积分分离转速误差阈值 (单位：RPM，<=0 表示关闭积分分离)
 * @retval 无
 */
void SpeedLoop_SetIntegralSeparation(SpeedLoop_Ctx_t *ptCtx, float fSepThreshold);

/**
 * @brief  配置摩擦/阻尼速度前馈系数 (输出电流 += Kff * RampedTargetRpm)
 * @param  ptCtx  速度环上下文结构体指针
 * @param  fKff   前馈增益系数 (单位：mA / RPM，0.0f 表示关闭)
 * @retval 无
 */
void SpeedLoop_SetFeedforward(SpeedLoop_Ctx_t *ptCtx, float fKff);

/**
 * @brief  配置软件超速保护触发阈值
 * @param  ptCtx          速度环上下文结构体指针
 * @param  fFaultLimitRpm 软件超速保护阈值 (单位：RPM)
 * @retval 无
 */
void SpeedLoop_SetOverSpeedLimit(SpeedLoop_Ctx_t *ptCtx, float fFaultLimitRpm);

/**
 * @brief  清除软件超速保护锁存标志并复位控制器状态
 * @param  ptCtx  速度环上下文结构体指针
 * @retval 无
 */
void SpeedLoop_ClearFault(SpeedLoop_Ctx_t *ptCtx);

/**
 * @brief  执行单次速度闭环控制解算（在固定周期中断或定时任务中调用）
 * @param  ptCtx             速度环上下文结构体指针
 * @param  fFeedbackSpeedRpm 当前霍尔实测转速 (单位：RPM)
 * @retval float             计算得到的目标母线回路电流 (单位：mA，范围 0.0f ~ fMaxOutputCurrentMa)
 */
float SpeedLoop_Update(SpeedLoop_Ctx_t *ptCtx, float fFeedbackSpeedRpm);

/* ============================ 只读状态查询接口 ============================ */
float SpeedLoop_GetOutputCurrentMa(const SpeedLoop_Ctx_t *ptCtx); /* 获取当前输出的目标电流(mA) */
float SpeedLoop_GetRampedTargetRpm(const SpeedLoop_Ctx_t *ptCtx); /* 获取当前斜坡跟踪目标转速(RPM) */
float SpeedLoop_GetFilteredSpeedRpm(const SpeedLoop_Ctx_t *ptCtx);/* 获取当前滤波后反馈转速(RPM) */
float SpeedLoop_GetErrorRpm(const SpeedLoop_Ctx_t *ptCtx);        /* 获取当前转速跟踪误差(RPM) */
bool  SpeedLoop_IsEnabled(const SpeedLoop_Ctx_t *ptCtx);          /* 查询速度环是否处于使能状态 */
bool  SpeedLoop_IsFault(const SpeedLoop_Ctx_t *ptCtx);            /* 查询是否触发软件超速保护 */

#ifdef __cplusplus
}
#endif

#endif /* MY_SPEED_LOOP_H */

