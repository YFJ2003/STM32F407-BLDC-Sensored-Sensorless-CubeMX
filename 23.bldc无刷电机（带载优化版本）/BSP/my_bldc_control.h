/**
 * @file    my_bldc_control.h
 * @brief   BLDC 电机顶层控制应用接口（支持动态负载转矩调节、无感启停与故障快照）
 */
#ifndef MY_BLDC_CONTROL_H
#define MY_BLDC_CONTROL_H

#include "My_Sensorless.h"

/** @brief 电机运行与首故障冻结诊断快照 */
typedef struct
{
    BldcFault_e fault;  /*!< 故障编码 (0=正常) */
    SlStatus_t motion;  /*!< 无感状态机完整状态 */
    SlDir_e requested;  /*!< 用户请求方向 */
    uint32_t targetRpm; /*!< 目标转速 [RPM] */
    uint32_t timeMs;    /*!< 发生时刻系统滴答 [ms] */
    uint32_t stateMs;   /*!< 当前状态持续时长 [ms] */
    int32_t currentMa;  /*!< 当前采样母线电流 [mA] */
    uint16_t dutyCcr;   /*!< 当前 PWM 比较值 CCR */
    uint8_t raw;        /*!< 原始比较器三位编码 */
    uint8_t activeStep; /*!< 功率桥当前导通步号 */
} BldcSnapshot_t;

/* 基础启停与运动控制接口 */
void BLDC_CtrlInit(void);
void BLDC_CtrlStart(SlDir_e dir, uint32_t rpm);
void BLDC_CtrlStop(void);
void BLDC_CtrlSetTargetSpeedRpm(uint32_t rpm);
void BLDC_CtrlSetDirection(SlDir_e dir);
void BLDC_CtrlClearFaults(void);

/* 动态负载能力调节接口（支持运行中实时调用） */
void BLDC_CtrlSetMaxCurrentMa(uint32_t maxMa);
void BLDC_CtrlSetOpenLoopCurrentMa(uint32_t baseMa, uint32_t maxMa);

/* 底层保护与中断回调接口 */
void BLDC_CtrlTrip(BldcFault_e fault, int32_t currentMa);
void BLDC_CtrlEmergencyOff(void);
void BLDC_CtrlOnTim5OcIsr(void);
void BLDC_CtrlOnTim6UpdateIsr(void);
void BLDC_CtrlOnTim7UpdateIsr(void);

/* 只读状态查询接口 */
void BLDC_CtrlReadSnapshot(BldcSnapshot_t *out);
BldcFault_e BLDC_CtrlFault(void);
bool BLDC_CtrlIsRunning(void);
uint32_t BLDC_CtrlGetTargetSpeedRpm(void);
float BLDC_CtrlGetRampedSpeedRpm(void);
float BLDC_CtrlGetTargetCurrentMa(void);
float BLDC_CtrlGetActiveDutyPercent(void);
uint8_t BLDC_CtrlGetActiveStep(void);

#endif /* MY_BLDC_CONTROL_H */


