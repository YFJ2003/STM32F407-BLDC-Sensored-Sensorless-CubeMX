/**
 ******************************************************************************
 * @file    get_adc.h
 * @author  猴子爱编程
 * @version V10.1.0 (Full-Speed Flat-Top Square Wave & Low-Latency Edition)
 * @date    2026-12-01
 * @brief   支持TIM1_CH4(OC4REF)动态单通道波谷对称采样与全速段抗凹坑方波重构的ADC驱动头文件
 * @note    编码格式：UTF-8（ARM Compiler 5 严格零警告版本）
 *          CubeMX已完成的硬件前置配置（无需修改）：
 *          1. ADC1 (adc.c -> MX_ADC1_Init)：SCAN模式使能，3 Cycles采样时间，JOFR1~3=0，
 *             外部注入触发源为 TIM1_CC4 上升沿，NVIC 已使能 ADC1/2/3 全局中断(优先级2)。
 *          2. ADC2 (adc.c -> MX_ADC2_Init)：2通道规则组扫描 + DMA循环模式，关闭DMA传输中断。
 *          3. TIM1 (tim.c -> MX_TIM1_Init)：20kHz中心对齐(ARR=4199)，CH4设为 PWM Generation
 *             No Output (PWM mode 1, Pulse=60, Preload=Disable) 且 TRGO = OC4REF。
 ******************************************************************************
 */

#ifndef GET_ADC_H
#define GET_ADC_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include <stdint.h>
#include <stdbool.h>

/* ============================ 波形输出模式配置宏 ========================== */
#define ADC_THREE_PHASE_BIPOLAR_MODE    0U          /*!< 0U:单极性正方波(Iu/Iv/Iw >= 0), 1U:双极性正负方波 */

/* ============================ 相电流硬件ADC1通道映射宏 ==================== */
#define ADC_CH_PHASE_U                  8U          /*!< U相电流采样对应的ADC1通道编号 (ADC1_IN8) */
#define ADC_CH_PHASE_V                  6U          /*!< V相电流采样对应的ADC1通道编号 (ADC1_IN6) */
#define ADC_CH_PHASE_W                  3U          /*!< W相电流采样对应的ADC1通道编号 (ADC1_IN3) */

/**
 * @brief  STM32F4注入组单通道序列寄存器值生成宏 (JL=0, 1次转换使用JSQ4[19:15], 结果存入JDR1)
 */
#define ADC_JSQR_SINGLE_CH(ch)          ((uint32_t)(ch) << 15U)

/**
 * @brief  STM32F4注入组三相扫描序列寄存器值 (JL=2, 3次转换依次为JSQ2=IN8, JSQ3=IN6, JSQ4=IN3, 结果存入JDR1~3)
 */
#define ADC_JSQR_SCAN3_UVW              ((2UL << 20U) | ((uint32_t)ADC_CH_PHASE_U << 5U) | \
                                         ((uint32_t)ADC_CH_PHASE_V << 10U) | ((uint32_t)ADC_CH_PHASE_W << 15U))

/* ============================ TIM1_CH4 波谷对称采样触发点宏 =============== */
#define BLDC_ADC_TRIG_SYMMETRIC_CCR4    60U         /*!< 主动单通道波谷对称触发点CCR4 (120 ticks窗口以CNT=0为中心对称) */
#define BLDC_ADC_TRIG_SAFE_MIN_CCR      80U         /*!< 窄脉冲保护阈值：当上桥臂CCR < 80时动态下调CCR4防滑出导通区 */
#define BLDC_ADC_TRIG_SCAN3_CCR4        180U        /*!< 被动三通道扫描触发点CCR4 (360 ticks窗口以CNT=0为中心对称) */

/* ============================ ADC硬件参数与低延迟滤波宏定义 =============== */
#define ADC_FULL_SCALE_MAX              4095L       /*!< 12位ADC满量程数字量 (2^12 - 1) */
#define ADC_VREF_MV                     3300L       /*!< ADC模拟基准参考电压 VREF+：3300mV */
#define ADC_DEFAULT_OFFSET_LSB          1551U       /*!< 1.25V硬件偏置电压对应的理论ADC码值 */
#define ADC_OFFSET_MIN_VALID            1350U       /*!< 零偏校准合法下限(LSB) */
#define ADC_OFFSET_MAX_VALID            1750U       /*!< 零偏校准合法上限(LSB) */

#define ADC_WARMUP_SAMPLES              32U         /*!< 上电零偏校准前内部采样保持电容预热丢弃次数 */
#define ADC_CALIB_SAMPLES               256U        /*!< 上电静态零偏校准有效采样累加次数 */
#define ADC_ZERO_DEADBAND_LSB           2L          /*!< 静态零点底噪死区抑制阈值 (±2 LSB ≈ ±13.4mA) */

#define ADC_BLANKING_MIN_CYCLES         4U          /*!< 低速小电流换相消隐PWM周期数 (4 * 50us = 200us) */
#define ADC_BLANKING_MAX_CYCLES         8U          /*!< 高速换相消隐PWM周期数上限 (8 * 50us = 400us，兼顾高速采样窗口) */
#define ADC_INACTIVE_DEBOUNCE_CYCLES    2U          /*!< 退出主动驱动模式消抖周期数 (2 * 50us = 100us，屏蔽换相死区) */

/* 低延迟多级平滑与全速段抗凹坑包络参数宏 */
#define ADC_MEDIAN_WINDOW_SIZE          3U          /*!< 3点中值滤波窗口长度（仅50us群延迟，滤除单拍毛刺） */
#define ADC_AVG_WINDOW_SIZE             8U          /*!< 8点滑动平均环形窗口长度 (8 * 50us = 400us，群延迟仅200us) */
#define ADC_ENV_PHASE_TOL_MA            6L          /*!< 三相硬件增益微小容差死区 (mA)，消除相间微台阶 */
#define ADC_ENV_FAST_SLEW_ERR_MA        60L         /*!< 触发包络与IIR快速瞬态跟踪的电流跃变阈值 (mA) */
#define ADC_ENV_MED_SLEW_ERR_MA         20L         /*!< 触发IIR中速过渡跟踪的电流误差阈值 (mA) */
#define ADC_STALL_SPEED_THRESH_RPM      50.0f       /*!< 旋转与真堵转判据阈值：<=50 RPM 视为堵转启用2ms子窗口刷新 */
#define ADC_STALL_PEAK_REFRESH_CYCLES   40U         /*!< 真堵转(<=50 RPM)子窗口峰值刷新周期 (40 * 50us = 2.0ms) */

/* 自适应Q8一阶IIR滤波右移位数配置 (alpha = 1 / 2^shift) */
#define ADC_IIR_SHIFT_TRANSIENT         1U          /*!< 大阶跃瞬态(>60mA)滤波右移位数：alpha = 1/2 (极速响应) */
#define ADC_IIR_SHIFT_MEDIUM            2U          /*!< 中幅变化(20~60mA)滤波右移位数：alpha = 1/4 (快速过渡) */
#define ADC_IIR_SHIFT_STEADY            4U          /*!< 稳态平顶(<=20mA)滤波右移位数：alpha = 1/16 (平直无纹波) */

/* 硬件电流采样链路参数：采样电阻 20mΩ，运放放大倍数 6倍 -> Q10定点数精确值 6875 / 1024 */
#define ADC_CURR_SCALE_NUM              6875L       /*!< 电流物理量定点换算分子系数 */
#define ADC_CURR_SCALE_SHIFT            10U         /*!< 电流物理量定点换算右移位数 */
#define ADC_VBUS_DIV_RATIO              25UL        /*!< 直流母线电压硬件电阻分压比 1:25 */

/* ============================ ADC运行上下文结构体 ======================== */
typedef struct {
    uint32_t          au32Adc2DmaBuf[2];                  /*!< ADC2规则组双通道DMA循环搬运内存缓存 */

    /* 定点Q8高精度零点偏置 (LSB * 256) */
    uint32_t          u32OffsetQ8_U;                      /*!< U相Q8定点静态零点基准 */
    uint32_t          u32OffsetQ8_V;                      /*!< V相Q8定点静态零点基准 */
    uint32_t          u32OffsetQ8_W;                      /*!< W相Q8定点静态零点基准 */
    volatile bool     bCalibDone;                         /*!< 上电静态零偏校准完成标志 */

    /* 动态单通道 / 三通道扫描模式状态 */
    bool              bSingleChMode;                      /*!< true:主动单通道注入模式(JL=0), false:被动三通道扫描模式(JL=2) */
    uint8_t           u8ConfiguredCh;                     /*!< 当前ADC1->JSQR已配置的单通道编号 (8/6/3) */
    uint8_t           u8InactiveCnt;                      /*!< 连续检测到非主动驱动状态的消抖计数器 */

    /* 60度全扇区前后双向换相消隐状态 */
    uint8_t           u8LastActiveStep;                   /*!< 上一拍生效的六步换相步序编号 (1 ~ 6) */
    uint32_t          u32LastLowPins;                     /*!< 上一拍下桥臂GPIO导通掩码 (PB13~15) */
    uint8_t           u8BlankingCnt;                      /*!< 换相后剩余消隐PWM周期计数 */
    int32_t           i32PendingSampleMa;                 /*!< 延迟1拍确认的候选电流样本 (单位：mA) */
    bool              bPendingValid;                      /*!< 候选样本有效标志位 */

    /* 3点中值、全速段抗凹坑包络跟踪、真堵转子窗口刷新与O(1) 8点滑动均值滤波器 */
    int32_t           ai32MedBuf[ADC_MEDIAN_WINDOW_SIZE]; /*!< 3点中值滤波历史样本缓存 */
    uint8_t           u8MedCnt;                           /*!< 3点中值窗口已填充有效样本数 (0 ~ 3) */
    int32_t           i32EnvHoldMa;                       /*!< 抗凹坑双向自适应上包络保持值 (单位：mA) */
    int32_t           i32StepMaxMa;                       /*!< 当前60度换相步序内的有效参考峰值 (单位：mA) */
    int32_t           i32SubWinMaxMa;                     /*!< 真堵转2ms子窗口内的实时最大峰值 (单位：mA) */
    uint16_t          u16SubWinSamples;                   /*!< 当前2ms子窗口已累计有效样本计数 */
    uint16_t          u16StepValidSamples;                /*!< 当前60度步序内已累计的消隐后有效样本数 */
    int32_t           ai32AvgWin[ADC_AVG_WINDOW_SIZE];    /*!< 8点滑动平均滤波环形缓冲区 */
    int32_t           i32AvgSumMa;                        /*!< 8点滑动窗口增量累加和（实现O(1)均值计算） */
    uint8_t           u8WinIdx;                           /*!< 滑动窗口当前写入位置索引 */
    bool              bWinFull;                           /*!< 滑动窗口是否已蓄满8个有效样本标志 */
    int32_t           i32LoopCurrQ8;                      /*!< Q8定点格式(mA * 256)自适应IIR平滑状态 */
    uint16_t          u16LastTempMv;                      /*!< 上一次触发温度对数计算时的分压值 (用于按需计算优化) */

    /* 滤波后对外输出的物理量 */
    volatile int32_t  i32CurrUmA;                         /*!< 规范化U相方波相电流 (单位：mA) */
    volatile int32_t  i32CurrVmA;                         /*!< 规范化V相方波相电流 (单位：mA) */
    volatile int32_t  i32CurrWmA;                         /*!< 规范化W相方波相电流 (单位：mA) */
    volatile int32_t  i32LoopCurrIcmA;                    /*!< 经低延迟自适应滤波后的平直母线回路电流Ic (单位：mA，>= 0) */
    volatile uint32_t u32BusVoltMv;                       /*!< 经一阶IIR滤波后的驱动母线直流电压 (单位：mV) */
    volatile uint16_t u16TempVoltMv;                      /*!< 经一阶IIR滤波后的NTC温度传感器分压值 (单位：mV) */
    volatile float    fBoardTempDegC;                     /*!< 解算得到的功率板实时摄氏温度 (单位：°C) */
} AdcDrvCtx_t;

extern ADC_HandleTypeDef hadc1;
extern ADC_HandleTypeDef hadc2;
extern TIM_HandleTypeDef htim1;

/* ============================ 对外初始化与中断调度接口 ==================== */
void     ADC_DrvInit(void);                    /* 初始化ADC1注入组中断与ADC2 DMA采样 */
void     ADC_DrvCalibrateZeroOffset(void);     /* 执行256点高精度Q8零偏标定 */
void     ADC_DrvInjectedConvIsr(void);         /* ADC1注入组中断回调（动态单通道波谷对称采样与全速段包络重构） */
void     ADC_DrvProcessRegularTask(void);      /* TIM6 1ms中断任务（更新母线电压与NTC温度） */

/* ============================ 快捷物理量读取接口 =========================== */
int32_t  GET_Iu(void);                         /* 获取规范化U相实时相电流 (单位：mA) */
int32_t  GET_Iv(void);                         /* 获取规范化V相实时相电流 (单位：mA) */
int32_t  GET_Iw(void);                         /* 获取规范化W相实时相电流 (单位：mA) */
int32_t  ADC_DrvGetLoopCurrentIcmA(void);      /* 读取电流环PID反馈低延迟平滑电流Ic (单位：mA，>=0) */
uint32_t ADC_DrvGetBusVoltagemV(void);        /* 读取滤波后的驱动母线直流电压 (单位：mV) */
float    ADC_DrvGetBusVoltageV(void);          /* 读取滤波后的驱动母线直流电压 (单位：V，float) */
float    ADC_DrvGetTempCelsius(void);          /* 读取功率板实时摄氏温度 (单位：°C，float) */

#ifdef __cplusplus
}
#endif

#endif /* GET_ADC_H */

