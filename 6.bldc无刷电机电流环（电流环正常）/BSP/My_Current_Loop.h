/**
 ******************************************************************************
 * @file    My_Current_Loop.h
 * @author  猴子爱编程
 * @version V1.1.0
 * @date    2026-11-16
 * @brief   BLDC电机单向母线回路电流闭环控制模块头文件（电流内环：位置式PI，输出PWM CCR）
 * @note    编码格式：UTF-8（ARM Compiler 5 严格零警告版本）
 *          1. 本模块仅依赖 PID.h，不直接耦合 ADC、PWM 定时器或 HAL 库外设句柄；
 *          2. 底层采用【位置式 PI】控制律（PID_MODE_POSITIONAL，Kd 固定为 0）：
 *             u(k) = Kp × e(k) + Ki × Σ[e(k) × dt] + Kff × TargetMa
 *             其中积分项直接建立维持目标电流所需的稳态占空比基准，并配置积分限幅与遇限削弱抗饱和；
 *          3. 执行节奏由外部硬件定时器中断（如 TIM7 50us / 20kHz）驱动，初始化时必须传入
 *             与定时器实际中断间隔严格一致的物理控制周期 fDtSec（单位：秒）；
 *          4. 输入为物理反馈电流（mA），输出为目标 PWM 比较值（CCR），由上层调度函数写入定时器。
 ******************************************************************************
 */

#ifndef MY_CURRENT_LOOP_H
#define MY_CURRENT_LOOP_H

#ifdef __cplusplus
extern "C" {
#endif

#include "PID.h"     /* 引入通用PID算法库结构体与接口声明 */
#include <stdint.h>  /* 引入标准定宽整型定义 (uint8_t, uint16_t, int32_t 等) */
#include <stdbool.h> /* 引入标准布尔类型定义 (bool, true, false) */

/* ============================ 默认参数配置宏 ============================== */
/* 说明：以下默认参数适配 24V 母线、TIM1 周期 4200 ticks (20kHz)、50us 电流内环中断，
 *       实际调试时可根据电机相电阻/电感通过 CurrentLoop_SetTunings() 在线微调。 */
#define CURR_LOOP_DEFAULT_KP            0.035f   /*!< 默认比例系数 Kp (降低比例高频增益，抑制95Hz换相谐振) */
#define CURR_LOOP_DEFAULT_KI            28.0f    /*!< 默认积分系数 Ki (提高积分转折频率至127Hz，快速消除稳态误差) */
#define CURR_LOOP_DEFAULT_KD            0.0f     /*!< 默认微分系数 Kd (位置式PI纯比例积分控制，固定为 0.0f) */

#define CURR_LOOP_DEFAULT_MAX_CCR       4200U    /*!< 默认PWM输出上限 (对应100%占空比4200 ticks) */
#define CURR_LOOP_DEFAULT_MAX_TARGET_MA 4000.0f  /*!< 默认允许设定的最大目标电流上限：4000mA (5A) */
#define CURR_LOOP_DEFAULT_OC_FAULT_MA   8500.0f  /*!< 默认软件过流保护触发阈值：8500mA (8.5A) */
#define CURR_LOOP_OC_DEBOUNCE_TICKS     20U      /*!< 软件过流连续确认拍数 (50us周期下 20拍 = 1ms，防止换相毛刺误保护) */

#define CURR_LOOP_DEFAULT_RAMP_MA_TICK  5.0f     /*!< 默认目标电流斜坡变化率：5.0mA/拍 (50us周期下等效 100A/s，<=0关闭斜坡) */
#define CURR_LOOP_DEFAULT_LPF_ALPHA     0.5f     /*!< 反馈电流一阶IIR低通滤波系数 (0.0~1.0，1.0表示直通不额外滤波) */

/* ============================ 电流环运行上下文结构体 ====================== */
typedef struct
{
    PID_Controller tPid;                  /*!< 底层位置式PI控制器实例 (工作在 PID_MODE_POSITIONAL 模式) */

    /* 运行状态与保护标志 */
    bool           bEnabled;              /*!< 电流闭环使能标志 (true:闭环运行, false:失能清零输出) */
    bool           bOverCurrentFault;     /*!< 软件过流故障锁存标志 (true:已触发过流保护, false:正常) */
    uint8_t        u8OcDebounceCnt;       /*!< 过流连续超限计数器 (达到 CURR_LOOP_OC_DEBOUNCE_TICKS 触发保护) */

    /* 目标规划与量程限幅参数 */
    float          fTargetCurrentMa;      /*!< 用户/外环设定的原始目标回路电流 (单位：mA，>= 0) */
    float          fRampedTargetMa;       /*!< 经过斜坡平滑后的当前拍实际跟踪目标电流 (单位：mA) */
    float          fMaxTargetCurrentMa;   /*!< 允许设定的最大目标电流安全上限 (单位：mA) */
    float          fOverCurrentLimitMa;   /*!< 软件过流保护触发电流阈值 (单位：mA) */
    float          fRampStepMaPerTick;    /*!< 每控制周期允许的目标电流最大变化步长 (单位：mA/拍，<=0表示无斜坡) */

    /* 反馈预处理与输出缓存 */
    float          fLpfAlpha;             /*!< 反馈电流一阶低通滤波系数 (范围 (0.0f, 1.0f)) */
    float          fFilteredCurrMa;       /*!< 预处理/滤波后的当前拍反馈回路电流 (单位：mA) */
    uint16_t       u16MaxOutputCcr;       /*!< PWM比较值CCR最大输出上限 (如 4200) */
    uint16_t       u16OutputCcr;          /*!< 当前控制周期最终输出的PWM比较值CCR (0 ~ u16MaxOutputCcr) */
} CurrentLoop_Ctx_t;

/* ============================ 对外接口声明 ================================ */

/**
 * @brief  初始化电流闭环控制器上下文及底层位置式PI参数
 * @param  ptCtx         电流环上下文结构体指针
 * @param  fDtSec        硬件定时器实际调用周期（单位：秒，必须 > 0.0f，如 TIM7 50us 中断传 0.00005f）
 * @param  u16MaxCcr     PWM输出比较值上限 (如 TIM1 满周期 4200)
 * @param  fMaxTargetMa  允许设定的最大目标电流上限 (单位：mA，如 5000.0f)
 * @retval 无
 */
void CurrentLoop_Init(CurrentLoop_Ctx_t *ptCtx, float fDtSec, uint16_t u16MaxCcr, float fMaxTargetMa);

/**
 * @brief  使能或关闭电流闭环控制（状态切换时自动清零位置式PI积分状态，实现无冲击启停）
 * @param  ptCtx    电流环上下文结构体指针
 * @param  bEnable  true: 使能电流闭环; false: 关闭电流闭环并复位输出为0
 * @retval 无
 */
void CurrentLoop_SetEnable(CurrentLoop_Ctx_t *ptCtx, bool bEnable);

/**
 * @brief  设定目标回路电流 (单位：mA，内部自动钳位在 [0, fMaxTargetCurrentMa])
 * @param  ptCtx      电流环上下文结构体指针
 * @param  fTargetMa  目标电流毫安值 (如 1500.0f 表示 1.5A，串级模式下由速度外环输出传入)
 * @retval 无
 */
void CurrentLoop_SetTargetMa(CurrentLoop_Ctx_t *ptCtx, float fTargetMa);

/**
 * @brief  在线调整电流环位置式 PI 参数 (自动按 MaxCcr / Ki 重算积分状态限幅，防止积分深度饱和)
 * @param  ptCtx  电流环上下文结构体指针
 * @param  fKp    比例系数 Kp
 * @param  fKi    积分系数 Ki
 * @retval 无
 */
void CurrentLoop_SetTunings(CurrentLoop_Ctx_t *ptCtx, float fKp, float fKi);


/**
 * @brief  配置目标电流斜坡速率与反馈滤波系数
 * @param  ptCtx             电流环上下文结构体指针
 * @param  fRampStepMaTick   每控制周期最大电流变化量 (mA/拍，<=0 表示禁用斜坡直接阶跃)
 * @param  fLpfAlpha         反馈电流一阶低通滤波系数 (0.05f ~ 1.0f，1.0f 表示直通不滤波)
 * @retval 无
 */
void CurrentLoop_ConfigFilterAndRamp(CurrentLoop_Ctx_t *ptCtx, float fRampStepMaTick, float fLpfAlpha);

/**
 * @brief  配置软件过流保护阈值
 * @param  ptCtx          电流环上下文结构体指针
 * @param  fFaultLimitMa  软件过流保护阈值 (单位：mA)
 * @retval 无
 */
void CurrentLoop_SetOverCurrentLimit(CurrentLoop_Ctx_t *ptCtx, float fFaultLimitMa);

/**
 * @brief  清除软件过流保护锁存标志并复位控制器全部状态
 * @param  ptCtx  电流环上下文结构体指针
 * @retval 无
 */
void CurrentLoop_ClearFault(CurrentLoop_Ctx_t *ptCtx);


/**
 * @brief  执行单次电流闭环位置式PI控制解算（在固定周期中断或定时任务中调用）
 * @param  ptCtx               电流环上下文结构体指针
 * @param  fFeedbackCurrentMa  当前实测等效回路电流 Ic (单位：mA)
 * @retval uint16_t            计算得到的目标PWM比较值 CCR (0 ~ u16MaxOutputCcr)
 */
uint16_t CurrentLoop_Update(CurrentLoop_Ctx_t *ptCtx, float fFeedbackCurrentMa);

/* ============================ 只读状态查询接口 ============================ */
uint16_t CurrentLoop_GetOutputCcr(const CurrentLoop_Ctx_t *ptCtx);    /* 获取当前输出CCR */
float    CurrentLoop_GetRampedTargetMa(const CurrentLoop_Ctx_t *ptCtx); /* 获取当前斜坡跟踪目标电流(mA) */
float    CurrentLoop_GetFilteredCurrMa(const CurrentLoop_Ctx_t *ptCtx); /* 获取当前滤波后反馈电流(mA) */
float    CurrentLoop_GetErrorMa(const CurrentLoop_Ctx_t *ptCtx);        /* 获取当前电流跟踪误差(mA) */
bool     CurrentLoop_IsEnabled(const CurrentLoop_Ctx_t *ptCtx);         /* 查询电流环是否处于使能状态 */
bool     CurrentLoop_IsFault(const CurrentLoop_Ctx_t *ptCtx);           /* 查询是否触发软件过流保护 */




#ifdef __cplusplus
}
#endif

#endif /* MY_CURRENT_LOOP_H */

