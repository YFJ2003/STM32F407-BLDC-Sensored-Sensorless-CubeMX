/**
 ******************************************************************************
 * @file    LADRC.h
 * @author  猴子爱编程
 * @version V1.0.0
 * @date    2026-11-26
 * @brief   通用一阶线性自抗扰控制器 (1st-Order LADRC / 2nd-Order LESO) 头文件
 * @note    编码格式：UTF-8（ARM Compiler 5 严格零警告版本；不依赖任何硬件外设头文件）
 *          1. 被控对象一阶扩张模型：dy/dt = b0 * u + f_total
 *             其中 f_total 涵盖外部负载转矩、机械阻尼、惯量摄动及内环动态滞后；
 *          2. 二阶线性扩张状态观测器 (LESO)：
 *             e  = z1 - y_meas
 *             z1 += dt * (z2 + b0 * u_last - 2 * wo * e)   [无相位滞后跟踪状态]
 *             z2 += dt * (-wo^2 * e)                        [实时估计总扰动]
 *          3. 线性误差反馈与扰动补偿律：
 *             u0 = wc * (r_target - z1)
 *             u  = Clamp((u0 - z2) / b0, out_min, out_max)
 *             u_last = u                                    [天然抗执行器饱和]
 ******************************************************************************
 */

#ifndef LADRC_H
#define LADRC_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stdbool.h>

/* ============================ LADRC 控制器结构体定义 ====================== */
typedef struct
{
    /* 核心整定参数（带宽参数化法） */
    float fWc;           /*!< 控制器带宽 wc (单位：rad/s，决定目标跟踪响应快慢，> 0) */
    float fWo;           /*!< 扩张状态观测器带宽 wo (单位：rad/s，通常取 3~5 倍 wc，> 0) */
    float fB0;           /*!< 控制增益标称值 b0 = Kt / J (单位：输出变化率 / 控制量，> 0) */
    float fDtSec;        /*!< 物理离散控制周期 dt (单位：秒，必须 > 0) */

    /* 执行器输出物理限幅 */
    float fOutMax;       /*!< 控制器最大输出上限 */
    float fOutMin;       /*!< 控制器最小输出下限 */

    /* 二阶 LESO 内部运行状态 */
    float fZ1;           /*!< 观测器状态1：跟踪滤波后的系统输出 y */
    float fZ2;           /*!< 观测器状态2：实时估计的内外部总扰动 f_total */
    float fLastU;        /*!< 上一拍经限幅后的实际执行器输出量（用于抗饱和闭环观测） */
    float fOutput;       /*!< 当前拍最终计算输出量 */
    bool  bInitialized;  /*!< 观测器首拍无冲击对齐标志 */
} LADRC_1st_t;

/* ============================ 对外接口声明 ================================ */

void  LADRC_Init(LADRC_1st_t *ptCtrl, float fWc, float fWo, float fB0, float fOutMax, float fOutMin);
void  LADRC_SetSampleTime(LADRC_1st_t *ptCtrl, float fDtSec);
void  LADRC_SetTunings(LADRC_1st_t *ptCtrl, float fWc, float fWo, float fB0);
void  LADRC_SetOutputLimits(LADRC_1st_t *ptCtrl, float fOutMin, float fOutMax);
void  LADRC_Reset(LADRC_1st_t *ptCtrl);
float LADRC_Compute(LADRC_1st_t *ptCtrl, float fTarget, float fMeas);

/* ============================ 只读状态查询接口 ============================ */
float LADRC_GetTrackedState(const LADRC_1st_t *ptCtrl);
float LADRC_GetTotalDisturbance(const LADRC_1st_t *ptCtrl);
float LADRC_GetOutput(const LADRC_1st_t *ptCtrl);

#ifdef __cplusplus
}
#endif

#endif /* LADRC_H */