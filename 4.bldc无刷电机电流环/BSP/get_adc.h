/**
 ******************************************************************************
 * @file    get_adc.h
 * @author  猴子爱编程
 * @version V8.7.0 (Commutation Step-Peak Envelope & Pure Square-Wave Edition)
 * @date    2026-11-15
 * @brief   支持TIM1_CH4(OC4REF)波谷中心对称采样与60度步进峰值包络跟踪的ADC驱动头文件
 * @note    编码格式：UTF-8（依赖CubeMX完成ADC1 SCAN模式、3 Cycles采样时间、JOFR=0及TIM1_CC4上升沿触发配置）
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

/* ============================ ADC硬件参数与滤波宏定义 ===================== */
#define ADC_FULL_SCALE_MAX              4095L       /*!< 12位ADC满量程数字量 (2^12 - 1) */
#define ADC_VREF_MV                     3300L       /*!< ADC模拟基准参考电压 VREF+：3300mV */
#define ADC_DEFAULT_OFFSET_LSB          1551U       /*!< 1.25V硬件偏置电压对应的理论ADC码值 */
#define ADC_OFFSET_MIN_VALID            1350U       /*!< 零偏校准合法下限(LSB) */
#define ADC_OFFSET_MAX_VALID            1750U       /*!< 零偏校准合法上限(LSB) */

#define ADC_WARMUP_SAMPLES              32U         /*!< 上电零偏校准前内部采样保持电容预热丢弃次数 */
#define ADC_CALIB_SAMPLES               256U        /*!< 上电静态零偏校准有效采样累加次数 */
#define ADC_ZERO_DEADBAND_LSB           2L          /*!< 静态零点底噪死区抑制阈值 (±2 LSB ≈ ±13.4mA) */

#define ADC_BLANKING_MIN_CYCLES         4U          /*!< 低速小电流换相消隐PWM周期数 (4 * 50us = 200us) */
#define ADC_BLANKING_MAX_CYCLES         12U         /*!< 高速大电流换相消隐PWM周期数 (12 * 50us = 600us) */
#define ADC_AVG_WINDOW_SIZE             16U         /*!< 16点滑动平均滤波器环形窗口长度 */

/* 硬件电流采样链路参数：采样电阻 20mΩ，运放放大倍数 6倍 -> Q10定点数近似 6875 / 1024 */
#define ADC_CURR_SCALE_NUM              6875L       /*!< 电流物理量定点换算分子系数 */
#define ADC_CURR_SCALE_SHIFT            10U         /*!< 电流物理量定点换算右移位数 */
#define ADC_VBUS_DIV_RATIO              25UL        /*!< 直流母线电压硬件电阻分压比 1:25 */

/* ============================ ADC运行上下文结构体 ======================== */
typedef struct {
    uint32_t          au32Adc2DmaBuf[2];             /*!< ADC2规则组双通道DMA循环搬运内存缓存 */

    /* 定点Q8高精度零点偏置 (LSB * 256) */
    uint32_t          u32OffsetQ8_U;                 /*!< U相Q8定点静态零点基准 */
    uint32_t          u32OffsetQ8_V;                 /*!< V相Q8定点静态零点基准 */
    uint32_t          u32OffsetQ8_W;                 /*!< W相Q8定点静态零点基准 */
    volatile bool     bCalibDone;                    /*!< 上电静态零偏校准完成标志 */

    /* 60度全扇区前后双向换相消隐状态 */
    uint8_t           u8LastActiveStep;              /*!< 上一拍生效的六步换相步序编号 (1 ~ 6) */
    uint32_t          u32LastLowPins;                /*!< 上一拍下桥臂GPIO导通掩码 (PB13~15) */
    uint8_t           u8BlankingCnt;                 /*!< 换相后剩余消隐PWM周期计数 */
    int32_t           i32PendingSampleMa;            /*!< 延迟1拍确认的候选电流样本 (单位：mA) */
    bool              bPendingValid;                 /*!< 候选样本有效标志位 */

    /* 3点中值、60度步进峰值包络跟踪与16点滑动均值窗口 */
    int32_t           ai32MedBuf[3];                 /*!< 3点中值滤波历史样本缓存 */
    uint8_t           u8MedCnt;                      /*!< 3点中值窗口已填充有效样本数 (0 ~ 3) */
    int32_t           i32EnvHoldMa;                  /*!< 抗凹坑上包络保持值 (单位：mA) */
    int32_t           i32StepMaxMa;                  /*!< 当前60度换相步序内的最大采样峰值 (单位：mA) */
    uint16_t          u16StepValidSamples;           /*!< 当前60度步序内已累计的消隐后有效样本数 */
    uint16_t          u16DroopTickCnt;               /*!< 超低速兜底微下垂分频计数器 */
    uint32_t          u32LastActiveCcr;              /*!< 上一拍生效的上桥臂PWM比较值CCR */
    bool              bDecelResync;                  /*!< 占空比下降后重同步包络标志位 */
    int32_t           ai32AvgWin[ADC_AVG_WINDOW_SIZE]; /*!< 16点滑动平均滤波环形缓冲区 */
    uint8_t           u8WinIdx;                      /*!< 滑动窗口当前写入位置索引 */
    bool              bWinFull;                      /*!< 滑动窗口是否已蓄满16个有效样本标志 */

    /* 滤波后对外输出的物理量 */
    volatile int32_t  i32CurrUmA;                    /*!< 规范化U相方波相电流 (单位：mA) */
    volatile int32_t  i32CurrVmA;                    /*!< 规范化V相方波相电流 (单位：mA) */
    volatile int32_t  i32CurrWmA;                    /*!< 规范化W相方波相电流 (单位：mA) */
    volatile int32_t  i32LoopCurrIcmA;               /*!< 经步进峰值包络滤波后的平直母线回路电流Ic (单位：mA，>= 0) */
    volatile uint32_t u32BusVoltMv;                  /*!< 经一阶IIR滤波后的驱动母线直流电压 (单位：mV) */
    volatile uint16_t u16TempVoltMv;                 /*!< 经一阶IIR滤波后的NTC温度传感器分压值 (单位：mV) */
    volatile float    fBoardTempDegC;                /*!< 解算得到的功率板实时摄氏温度 (单位：°C) */
} AdcDrvCtx_t;

extern ADC_HandleTypeDef hadc1;
extern ADC_HandleTypeDef hadc2;
extern TIM_HandleTypeDef htim1;

/* ============================ 对外接口声明 =============================== */
void     ADC_DrvInit(void);                                                     /* 初始化ADC1注入组中断与ADC2 DMA采样 */
void     ADC_DrvCalibrateZeroOffset(void);                                      /* 执行256点高精度Q8零偏标定 */
void     ADC_DrvInjectedConvIsr(void);                                          /* ADC1注入组中断回调（波谷对称采样与抗凹坑滤波） */
void     ADC_DrvProcessRegularTask(void);                                       /* TIM6 1ms中断任务（更新母线电压与NTC温度） */
void     ADC_DrvGetPhaseCurrentmA(int32_t *pi32U, int32_t *pi32V, int32_t *pi32W); /* 读取三相方波相电流(mA) */
uint16_t ADC_DrvGetTempVoltagemV(void);                                         /* 读取滤波后的NTC温度传感器分压值(mV) */
/* ============================ 快捷相电流读取接口 =========================== */
int32_t GET_Iu(void); /* 获取规范化U相实时相电流 (单位：mA) */
int32_t GET_Iv(void); /* 获取规范化V相实时相电流 (单位：mA) */
int32_t GET_Iw(void); /* 获取规范化W相实时相电流 (单位：mA) */
int32_t  ADC_DrvGetLoopCurrentIcmA(void); /* 读取电流环PID反馈平滑电流Ic(mA，>=0) */
uint32_t ADC_DrvGetBusVoltagemV(void);/* 读取滤波后的驱动母线直流电压(mV) */
float    ADC_DrvGetTempCelsius(void);/* 读取功率板实时摄氏温度(°C) */


#ifdef __cplusplus
}
#endif

#endif /* GET_ADC_H */



