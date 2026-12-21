/**
 * @file    My_Sensorless.h
 * @brief   六步无感 BLDC 反电势过零检测与启停换向状态机接口
 * @note    所有时间戳均基于 1MHz 自由运行的 TIM5 计数器，支持 32 位无符号回绕。
 */
#ifndef MY_SENSORLESS_H
#define MY_SENSORLESS_H

#include "config.h"
#include <stdbool.h>
#include <stdint.h>

/** @brief 电机旋转方向 */
typedef enum
{
    SL_DIR_CCW = 1, /*!< 逆时针方向 */
    SL_DIR_CW  = 2  /*!< 顺时针方向 */
} SlDir_e;

/** @brief 无感控制状态机状态 */
typedef enum
{
    SL_STATE_IDLE          = 0, /*!< 空闲停机 */
    SL_STATE_COAST_REVERSE = 1, /*!< 运行中换向自由滑行减速 */
    SL_STATE_ALIGN         = 2, /*!< 转子预定位 */
    SL_STATE_OPEN_RAMP     = 3, /*!< 开环强拖加速与锁相 */
    SL_STATE_CLOSED_LOOP   = 4, /*!< 反电势过零闭环运行 */
    SL_STATE_UNLOAD        = 5, /*!< 换向前线性卸荷 */
    SL_STATE_BOOT          = 6, /*!< 下桥臂导通自举电容预充电 */
    SL_STATE_BOOT_GAP      = 7, /*!< 预充结束至定位前的全桥死区间隔 */
    SL_STATE_COAST_START   = 8  /*!< 冷启动前短时静置确认 */
} SlState_e;

/** @brief 系统统一故障编码（88/99 保留超速与过流标准编号） */
typedef enum
{
    BLDC_FAULT_NONE        = 0,
    BLDC_FAULT_COAST       = 11,
    BLDC_FAULT_NO_EDGE     = 31,
    BLDC_FAULT_SYNC        = 32, /*!< 启动强拖同步超时 */
    BLDC_FAULT_LOST        = 41, /*!< 闭环连续缺边失步 */
    BLDC_FAULT_OFFSET      = 61, /*!< 电流零偏超出有效范围 */
    BLDC_FAULT_ADC_STALE   = 62, /*!< ADC 采样停更超时 */
    BLDC_FAULT_ADC_RAIL    = 63, /*!< ADC 连续饱和/断线异常 */
    BLDC_FAULT_NO_CURRENT  = 64,
    BLDC_FAULT_ADC_INIT    = 65, /*!< ADC 外设初始化失败 */
    BLDC_FAULT_TIMER       = 71, /*!< 定时器调度停滞看门狗超时 */
    BLDC_FAULT_STATE       = 72, /*!< 状态机非法状态 */
    BLDC_FAULT_OVERSPEED   = 88, /*!< 机械转速超速保护 */
    BLDC_FAULT_OVERCURRENT = 99  /*!< 硬件/软件过流保护 */
} BldcFault_e;

/** @brief 单扇区反电势过零观测结果（用于故障诊断遥测 I31） */
typedef enum
{
    SL_OBS_NONE         = 0,
    SL_OBS_ONLY_AFTER   = 1,
    SL_OBS_ONLY_BEFORE  = 2,
    SL_OBS_NO_SEQUENCE  = 3,
    SL_OBS_TOO_EARLY    = 4,
    SL_OBS_TOO_LATE     = 5,
    SL_OBS_BAD_PERIOD   = 6,
    SL_OBS_ACCEPTED     = 7,
    SL_OBS_PHASE_SEARCH = 8
} SlObservation_e;

/** @brief 无感状态机对外只读状态快照 */
typedef struct
{
    SlState_e state;            /*!< 当前运行状态 */
    SlDir_e direction;          /*!< 当前实际换相方向 */
    uint8_t step;               /*!< 当前换相步号 (0=关断, 1..6=六步换相) */
    uint8_t lockEdges;          /*!< 强拖阶段连续合格过零边沿计数 */
    uint8_t misses;             /*!< 闭环阶段连续惯性预测换相计数 */
    uint8_t phasePct;           /*!< 最近一次有效过零在扇区中的相位百分比 (理想50%) */
    uint8_t toggleMask;         /*!< 强拖期间检测到电平翻转的浮空相掩码 (U/V/W=1/2/4) */
    uint8_t pullCount;          /*!< 已执行的开环提前相位搜索次数 */
    uint8_t validEdges;         /*!< 强拖累计捕获的有效过零总次数 */
    SlObservation_e lastResult; /*!< 上一观测扇区的判定结论 */
    uint32_t stepUs;            /*!< 当前换相周期 [us] */
    uint32_t stateSince;        /*!< 进入当前状态的 TIM5 时间戳 [us] */
    uint32_t boostMa;           /*!< 强拖带载自动补偿电流 [mA] */
    float speedRpm;             /*!< 基于实测过零间隔估算的机械转速 [RPM] */
} SlStatus_t;

void SL_DrvStart(SlDir_e dir, uint32_t now, uint8_t raw);
void SL_DrvStop(void);
void SL_DrvRequestReverse(SlDir_e dir, uint32_t now, uint8_t raw);
BldcFault_e SL_DrvTick(uint32_t now, uint8_t raw, uint32_t targetRpm, bool limited);
const volatile SlStatus_t *SL_DrvStatus(void);

#endif /* MY_SENSORLESS_H */


