/**
 ******************************************************************************
 * @file    LADRC.c
 * @author  猴子爱编程
 * @version V1.0.0
 * @date    2026-11-26
 * @brief   通用一阶线性自抗扰控制器 (1st-Order LADRC / 2nd-Order LESO) 源文件
 * @note    编码格式：UTF-8（ARM Compiler 5 严格零警告版本）
 ******************************************************************************
 */

#include "LADRC.h"
#include <stddef.h>
#include <string.h>

/* ======================== 内部私有辅助函数 ================================ */

/**
 * @brief  单精度浮点数区间钳位辅助函数
 */
static inline float LADRC_PrvClampF(float fVal, float fMin, float fMax)
{
    if (fVal > fMax)
    {
        return fMax;
    }
    if (fVal < fMin)
    {
        return fMin;
    }
    return fVal;
}

/* ======================== 对外接口实现 ==================================== */

/**
 * @brief  初始化一阶 LADRC 控制器参数与输出限幅
 * @param  ptCtrl:  LADRC 控制器上下文结构体指针
 * @param  fWc:     控制器带宽 wc (rad/s，必须 > 0)
 * @param  fWo:     观测器带宽 wo (rad/s，必须 > 0)
 * @param  fB0:     控制增益标称值 b0 (必须 > 0)
 * @param  fOutMax: 输出上限
 * @param  fOutMin: 输出下限
 * @retval 无
 */
void LADRC_Init(LADRC_1st_t *ptCtrl, float fWc, float fWo, float fB0, float fOutMax, float fOutMin)
{
    if (ptCtrl == NULL)
    {
        return;
    }

    memset(ptCtrl, 0, sizeof(LADRC_1st_t));

    ptCtrl->fWc     = (fWc > 0.1f) ? fWc : 0.1f;
    ptCtrl->fWo     = (fWo > 0.1f) ? fWo : 0.1f;
    ptCtrl->fB0     = (fB0 > 1e-4f) ? fB0 : 1.0f;
    ptCtrl->fDtSec  = 0.0002f; /* 默认 200us，初始化后需调用 LADRC_SetSampleTime() 设置真实周期 */
    ptCtrl->fOutMax = fOutMax;
    ptCtrl->fOutMin = (fOutMin <= fOutMax) ? fOutMin : fOutMax;
}

/**
 * @brief  设置物理离散控制周期 dt（单位：秒）
 */
void LADRC_SetSampleTime(LADRC_1st_t *ptCtrl, float fDtSec)
{
    if ((ptCtrl == NULL) || (fDtSec <= 0.0f))
    {
        return;
    }
    ptCtrl->fDtSec = fDtSec;
}

/**
 * @brief  在线调整 LADRC 核心参数 (wc, wo, b0)
 */
void LADRC_SetTunings(LADRC_1st_t *ptCtrl, float fWc, float fWo, float fB0)
{
    if (ptCtrl == NULL)
    {
        return;
    }

    if (fWc > 0.1f)
    {
        ptCtrl->fWc = fWc;
    }
    if (fWo > 0.1f)
    {
        ptCtrl->fWo = fWo;
    }
    if (fB0 > 1e-4f)
    {
        ptCtrl->fB0 = fB0;
    }
}

/**
 * @brief  设置控制器输出上下限
 */
void LADRC_SetOutputLimits(LADRC_1st_t *ptCtrl, float fOutMin, float fOutMax)
{
    if ((ptCtrl == NULL) || (fOutMin > fOutMax))
    {
        return;
    }
    ptCtrl->fOutMin = fOutMin;
    ptCtrl->fOutMax = fOutMax;
}

/**
 * @brief  复位二阶 LESO 观测器状态与历史执行量
 */
void LADRC_Reset(LADRC_1st_t *ptCtrl)
{
    if (ptCtrl == NULL)
    {
        return;
    }

    ptCtrl->fZ1          = 0.0f;
    ptCtrl->fZ2          = 0.0f;
    ptCtrl->fLastU       = 0.0f;
    ptCtrl->fOutput      = 0.0f;
    ptCtrl->bInitialized = false;
}

/**
 * @brief  执行单次一阶 LADRC 闭环控制解算
 * @param  ptCtrl:  LADRC 控制器上下文结构体指针
 * @param  fTarget: 当前拍目标设定值
 * @param  fMeas:   当前拍系统实测反馈值
 * @retval float    限幅后的最终控制输出量
 */
float LADRC_Compute(LADRC_1st_t *ptCtrl, float fTarget, float fMeas)
{
    if (ptCtrl == NULL)
    {
        return 0.0f;
    }

    /* 首拍无冲击接入：将观测器状态 z1 直接对齐当前实测值，避免冷启动瞬间产生虚假大误差 */
    if (!ptCtrl->bInitialized)
    {
        ptCtrl->fZ1          = fMeas;
        ptCtrl->fZ2          = 0.0f;
        ptCtrl->fLastU       = 0.0f;
        ptCtrl->bInitialized = true;
    }

    /* 1. 计算二阶 LESO 极点配置增益 (双极点配置于 -wo) */
    float fBeta1 = 2.0f * ptCtrl->fWo;
    float fBeta2 = ptCtrl->fWo * ptCtrl->fWo;

/* 2. 离散欧拉更新扩张状态观测器 (使用上一拍抗饱和后的真实输出 fLastU 驱动) */
    float fObsErr = ptCtrl->fZ1 - fMeas;
    ptCtrl->fZ1  += ptCtrl->fDtSec * (ptCtrl->fZ2 + (ptCtrl->fB0 * ptCtrl->fLastU) - (fBeta1 * fObsErr));
    ptCtrl->fZ2  += ptCtrl->fDtSec * (-fBeta2 * fObsErr);

    /* 3. 扰动估计值安全钳位（在霍尔零速破静摩盲区内限制 z2 过度蓄能，消除起步超调） */
    float fMaxDisturb = (fMeas <= 0.0f)
                        ? (ptCtrl->fB0 * 350.0f)
                        : (ptCtrl->fB0 * ((ptCtrl->fOutMax > 0.0f) ? ptCtrl->fOutMax : 5000.0f));
    ptCtrl->fZ2       = LADRC_PrvClampF(ptCtrl->fZ2, -fMaxDisturb, fMaxDisturb);
    /* 4. 线性比例误差反馈 + 总扰动前馈抵消 */
    float fU0    = ptCtrl->fWc * (fTarget - ptCtrl->fZ1);
    float fRawU  = (fU0 - ptCtrl->fZ2) / ptCtrl->fB0;
    float fClampU = LADRC_PrvClampF(fRawU, ptCtrl->fOutMin, ptCtrl->fOutMax);

    /* 5. 更新抗饱和执行量与当前输出 */
    ptCtrl->fLastU  = fClampU;
    ptCtrl->fOutput = fClampU;

    return ptCtrl->fOutput;
}

/* ======================== 只读状态查询接口实现 ============================ */

float LADRC_GetTrackedState(const LADRC_1st_t *ptCtrl)
{
    return (ptCtrl != NULL) ? ptCtrl->fZ1 : 0.0f;
}

float LADRC_GetTotalDisturbance(const LADRC_1st_t *ptCtrl)
{
    return (ptCtrl != NULL) ? ptCtrl->fZ2 : 0.0f;
}

float LADRC_GetOutput(const LADRC_1st_t *ptCtrl)
{
    return (ptCtrl != NULL) ? ptCtrl->fOutput : 0.0f;
}

