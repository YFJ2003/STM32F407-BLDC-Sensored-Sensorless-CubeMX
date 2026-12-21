/**
 ******************************************************************************
 * @file    my_get_hall.h
 * @author  猴子爱编程
 * @version V5.3.1 (CubeMX Aligned & Stop-Reset Fixed Edition)
 * @date    2026-11-15
 * @brief   两对磁极BLDC电机霍尔消抖检测与TIM5实时测速驱动头文件
 * @note    编码格式：UTF-8（需配合CubeMX中TIM5 PSC=83、双边沿捕获及PH10~12上拉配置）
 ******************************************************************************
 */

#ifndef MY_GET_HALL_H /* 头文件防重复包含条件编译宏开始 */
#define MY_GET_HALL_H /* 定义头文件唯一标识宏 */

#ifdef __cplusplus /* 判断当前是否为C++编译环境 */
extern "C" {       /* 强制按C语言符号规则链接，防止函数名修饰导致链接失败 */
#endif

#include "main.h"    /* 引入STM32 HAL库及CubeMX生成的全局外设句柄与引脚定义 */
#include <stdint.h>  /* 引入标准定宽整型定义 (uint8_t, uint16_t, uint32_t, int32_t 等) */
#include <stdbool.h> /* 引入标准布尔类型定义 (bool, true, false) */

/* ============================ 霍尔引脚与测速常量宏 ======================== */
#define HALL_PORT                   GPIOH           /*!< 三路霍尔传感器信号接入的GPIO端口：GPIOH */
#define HALL_PIN_U                  GPIO_PIN_10     /*!< PH10引脚：U相霍尔传感器输入 (组合成3位编码的 bit0) */
#define HALL_PIN_V                  GPIO_PIN_11     /*!< PH11引脚：V相霍尔传感器输入 (组合成3位编码的 bit1) */
#define HALL_PIN_W                  GPIO_PIN_12     /*!< PH12引脚：W相霍尔传感器输入 (组合成3位编码的 bit2) */

#define HALL_POLE_PAIRS             2UL             /*!< 无刷电机转子磁极对数：2对磁极 (4极电机) */
#define HALL_STEPS_PER_REV          (HALL_POLE_PAIRS * 6UL) /*!< 机械旋转一圈的总换相步数：2对极 * 6步/电周期 = 12步/转 */
#define HALL_RPM_NUMERATOR          (60000000UL / HALL_STEPS_PER_REV) /*!< 转速换算分子常量：60秒 * 1,000,000us / 12步 = 5,000,000 */

#define HALL_MIN_STEP_INTERVAL_US   100UL           /*!< 相邻两次有效换相的最小合法时间间隔(100us)，低于此值视为EMI毛刺 */
#define HALL_STOP_TIMEOUT_MS        500U            /*!< 电机停转判定超时阈值(500ms)，超过此时间无霍尔跳变则转速自动归零 */
#define HALL_FILTER_DEPTH           6U              /*!< 换相周期滑动平均滤波窗口深度(6步 = 1个完整电周期，消除安装误差) */

/* ============================ 霍尔驱动上下文结构体 ======================== */
typedef struct {
    volatile uint8_t  u8CurrSector;                 /*!< 当前经过消抖确认的稳定霍尔扇区编号 (合法范围 1 ~ 6) */
    volatile uint32_t u32LastEdgeUs;                /*!< 上一次发生有效霍尔边沿跳变时的TIM5微秒时间戳 (单位：us) */
    volatile uint32_t u32TotalSteps;                /*!< 自上电或上次停转重启以来累计的有效换相步数 */
    volatile uint16_t u16TimeoutMs;                 /*!< TIM6 1ms中断递增的无跳变超时计时器 (单位：ms) */
    volatile int32_t  i32SpeedRpm;                  /*!< 经过6步滑动平均+一阶IIR低通滤波后的机械转速 (单位：RPM) */
    uint32_t          au32PeriodBuf[HALL_FILTER_DEPTH]; /*!< 存储最近6次换相步进耗时的环形缓冲区 (单位：us) */
    volatile uint8_t  u8FilterIdx;                  /*!< 周期环形缓冲区当前待写入的数组下标索引 (0 ~ 5) */
    volatile bool     bFilterFull;                  /*!< 周期环形缓冲区是否已蓄满6个有效样本的标志位 */
} HallDrvCtx_t;

extern TIM_HandleTypeDef htim5; /* 声明外部由CubeMX在tim.c中定义的32位通用定时器TIM5句柄 */

/* ============================ 对外精简接口声明 ============================ */
void    HALL_DrvInit(void);                         /* 初始化霍尔初始位置并启动TIM5三通道输入捕获中断 */
void    HALL_DrvReset(void);                        /* 立即清零转速与周期滤波缓存（用于电机紧急停机时同步清零） */
void    HALL_DrvSyncSector(uint8_t u8Sector);       /* 同步更新当前已知稳定霍尔扇区编号 (1 ~ 6) */
uint8_t HALL_DrvReadStablePort(void);               /* 三重连续采样消抖读取当前稳定霍尔扇区号 (1 ~ 6) */
bool    HALL_DrvCheckEdge(uint8_t *pu8OutNewSector);/* 检测霍尔扇区是否发生有效跳变，并实时解算最新转速 */
void    HALL_DrvWatchdog1ms(void);                  /* 1ms周期停转看门狗，超时500ms无跳变自动清零转速 */
int32_t HALL_DrvGetSpeedRpm(void);                  /* 获取当前平滑滤波后的电机实时机械转速 (单位：RPM) */

#ifdef __cplusplus
}
#endif

#endif /* MY_GET_HALL_H */

