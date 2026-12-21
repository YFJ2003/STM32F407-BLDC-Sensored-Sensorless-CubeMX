/**
 ******************************************************************************
 * @file    My_Sensorless.h
 * @author  猴子爱编程 / Antigravity
 * @version V2.1.0 (TIM5 20us Decoupled & Full Annotated Edition)
 * @date    2026-12-01
 * @brief   两对磁极BLDC无感方波反电动势过零检测与三段式启动控制头文件
 * @note    编码格式：UTF-8
 *          硬件依赖与信号链：
 *          1. 驱动板(ATK-PD6010B)通过电阻分压网络提取三相端电压与虚拟中性点BEMF_M，
 *             经LMV393电压比较器输出三路数字过零信号 ZERO_U / ZERO_V / ZERO_W。
 *          2. 驱动板JP3跳线帽必须短接 H&Z 与 ZERO，将信号接入STM32F407的
 *             PH10(bit0)、PH11(bit1)、PH12(bit2)（配置为普通GPIO输入模式）。
 *          3. 时基解耦：TIM5(1MHz)双模运行——TIM5->CNT提供1us微秒时间戳，
 *             TIM5 CH1输出比较每20us(50kHz)触发最高抢占优先级(0)中断推进无感状态机。
 ******************************************************************************
 */

#ifndef MY_SENSORLESS_H /* 防止头文件被多次重复包含 */
#define MY_SENSORLESS_H

#ifdef __cplusplus        /* 兼容C++编译器按C语言符号规则链接 */
extern "C" {
#endif

#include "main.h"    /* 引入HAL库核心头文件及GPIOH/TIM5寄存器定义 */
#include <stdint.h>  /* 引入标准固定宽度整型 (uint8_t, uint16_t, uint32_t, int32_t) */
#include <stdbool.h> /* 引入标准布尔类型 (bool, true, false) */

/* ============================ 硬件引脚与电机极对数配置 ====================== */
#define SL_ZERO_PORT                GPIOH           /*!< 反电动势过零比较器信号接入的GPIO端口 */
#define SL_ZERO_PIN_U               GPIO_PIN_10     /*!< PH10：U相过零比较输出 (1: BEMF_U > BEMF_M, 0: < BEMF_M) */
#define SL_ZERO_PIN_V               GPIO_PIN_11     /*!< PH11：V相过零比较输出 (1: BEMF_V > BEMF_M, 0: < BEMF_M) */
#define SL_ZERO_PIN_W               GPIO_PIN_12     /*!< PH12：W相过零比较输出 (1: BEMF_W > BEMF_M, 0: < BEMF_M) */
#define SL_ZERO_PORT_SHIFT          10U             /*!< PH10~PH12在GPIOH->IDR输入数据寄存器中的起始位偏移 */

#define SL_POLE_PAIRS               2UL             /*!< 无刷电机转子磁极对数：2对磁极 (4极电机) */
#define SL_STEPS_PER_REV            (SL_POLE_PAIRS * 6UL)             /*!< 机械旋转1圈所需六步换相步数：2*6 = 12步/圈 */
#define SL_RPM_NUMERATOR            (60000000UL / SL_STEPS_PER_REV)   /*!< 机械RPM换算分子：60,000,000us / 12步 = 5,000,000 */

/* ============================ 控制节拍与PWM周期常量 ========================= */
#define SL_CTRL_TICK_US             20UL            /*!< TIM5 CH1输出比较控制周期：20us (50kHz高频采样，降低高速换相误差) */
#define SL_TIM1_FULL_PERIOD         4200UL          /*!< TIM1 ARR+1满周期刻度值 (CubeMX配置ARR=4199，20kHz中心对齐载波) */
#define SL_TICKS_PER_MS             (1000UL / SL_CTRL_TICK_US) /*!< 每1ms包含的控制周期数：1000/20 = 50 ticks */

/* ============================ 三段式无感启动参数宏 ========================== */
#define SL_ALIGN_STEP               5U              /*!< 第1阶段预定位固定导通步序：Step 5 (UH_VL: U上桥PWM, V下桥恒通) */
#define SL_ALIGN_TIME_MS            120U            /*!< 预定位总持续时长 [单位: ms]，确保转子稳定吸合到初始电角度 */
#define SL_ALIGN_RAMP_MS            80U             /*!< 预定位前80ms软斜坡升压时长（消除突加定位电流导致的机械顿挫） */
#define SL_ALIGN_START_DUTY_PCT     2U              /*!< 预定位起始软起占空比 [单位: %] */
#define SL_ALIGN_DUTY_PERCENT       7U              /*!< 预定位终值安全占空比 [单位: %] */

#define SL_OPEN_INIT_STEP_US        26000UL         /*!< 第2阶段开环强拖初始单步步距：26ms (约192 RPM起拖) */
#define SL_OPEN_MIN_STEP_US         9000UL          /*!< 开环强拖最小单步步距上限：9ms (约555 RPM，防止开环无限制加速) */
#define SL_OPEN_START_DUTY_PERCENT  7U              /*!< 开环强拖起始占空比：7%（与预定位终值无缝衔接，无转矩跳变） */
#define SL_OPEN_MIN_END_DUTY_PCT    10U             /*!< 开环强拖末段保底占空比：10%（保证低速目标也能产生清晰反电动势） */
#define SL_OPEN_END_DUTY_PERCENT    15U             /*!< 开环强拖末段上限占空比：15%（受外部目标CCR钳位，防止低速超调） */
#define SL_OPEN_CCR_RAMP_MS         240U            /*!< 开环占空比由起始值线性斜坡升至末段目标的时间 [单位: ms] */
#define SL_OPEN_LOCK_OBSERVE_STEPS  4U              /*!< 开环强拖至少完成4步后（建起稳定旋转磁场）再开始监测过零锁相 */
#define SL_OPEN_LOCK_REQUIRED_ZCS   4U              /*!< 开环期间连续捕获4个有效过零点后立即无扰切入闭环 */
#define SL_OPEN_MAX_STEPS           180U            /*!< 开环最大允许强拖步数，超时仍未锁相则判定启动失败保护停机 */

/* ============================ 过零消隐、消抖与保护参数宏 ==================== */
#define SL_HW_FILTER_LAG_US         80UL            /*!< 驱动板RC分压滤波(24k||1k + 100nF)引入的约80us过零硬件相位滞后补偿 */
#define SL_MIN_BLANKING_TICKS       8U              /*!< 闭环最小换相消隐周期数：8*20us = 160us（屏蔽续流二极管退磁尖峰） */
#define SL_MAX_BLANKING_TICKS       25U             /*!< 闭环最大换相消隐周期数：25*20us = 500us */
#define SL_OPEN_MIN_BLANK_TICKS     12U             /*!< 开环固定消隐周期数：12*20us = 240us（防止长步距下比例消隐遮蔽过零） */
#define SL_DEBOUNCE_TICKS_NORMAL    7U              /*!< 中低速过零数字消抖连续采样确认次数：7*20us = 140us */
#define SL_DEBOUNCE_TICKS_HIGH      4U              /*!< 高速(>4166 RPM)过零消抖连续采样次数：4*20us = 80us（缩短高速滞后） */
#define SL_HIGH_SPEED_STEP_US       1200UL          /*!< 切换高速消抖窗口的单步步距阈值：1200us (5000000/1200 ≈ 4166 RPM) */

#define SL_REVERSE_COAST_MS         400U            /*!< 运行中换向前的全关断自由滑行停稳等待时间 [单位: ms] */
#define SL_MAX_CONSECUTIVE_MISS_ZC  8U              /*!< 闭环运行允许连续丢失过零强制补步的最大次数，超出即判堵转 */
#define SL_STOP_TIMEOUT_MS          500U            /*!< 停转超时看门狗阈值：500ms无有效换相自动清零转速显示 [ms] */
#define SL_FILTER_DEPTH             6U              /*!< 滑动平均测速与30°延时计算窗口深度（6步 = 1个完整电周期） */

/* ============================ 无感状态机与指令结构体 ======================== */
/**
 * @brief 无感旋转方向枚举定义
 */
typedef enum
{
    SL_DIR_CCW = 1U, /*!< 逆时针旋转方向 */
    SL_DIR_CW  = 2U  /*!< 顺时针旋转方向 */
} SlDir_e;

/**
 * @brief 无感控制主状态机阶段枚举定义
 */
typedef enum
{
    SL_STATE_IDLE          = 0U, /*!< 停机空闲状态（电机未启动或已保护停机） */
    SL_STATE_COAST_REVERSE = 1U, /*!< 运行中安全换向前的全关断自由滑行减速状态 */
    SL_STATE_ALIGN         = 2U, /*!< 第1阶段：转子预定位锁相（固定Step 5软升压吸合转子） */
    SL_STATE_OPEN_RAMP     = 3U, /*!< 第2阶段：开环升频升压强拖加速（同步监测反电动势过零锁相） */
    SL_STATE_CLOSED_LOOP   = 4U  /*!< 第3阶段：反电动势过零闭环自同步运行 */
} SlState_e;

/**
 * @brief 闭环单步内过零检测三段式子状态枚举定义
 */
typedef enum
{
    SL_ZC_WAIT_BLANKING = 0U, /*!< 子状态0：换相消隐期（等待上一步关断相续流二极管退磁归零，屏蔽干扰尖峰） */
    SL_ZC_WAIT_CROSSING = 1U, /*!< 子状态1：过零监测期（持续采样当前悬空相比较器电平并执行数字消抖） */
    SL_ZC_WAIT_DELAY    = 2U  /*!< 子状态2：30°延时期（已确认过零，倒计时延迟30°电角度后触发换相） */
} SlZcSubState_e;

/**
 * @brief 无感控制保护故障码枚举定义
 */
typedef enum
{
    SL_FAULT_NONE         = 0U, /*!< 正常无故障 */
    SL_FAULT_STARTUP_FAIL = 1U, /*!< 启动失败：开环加速达到180步仍未能检测到连续有效过零锁相 */
    SL_FAULT_STALL        = 2U  /*!< 闭环堵转：闭环运行期间连续8步丢失过零信号（电机堵转或严重失步） */
} SlFault_e;

/**
 * @brief 单个20us控制周期由无感算法层输出给底层功率驱动层的动作指令结构体
 */
typedef struct
{
    uint8_t u8NextStep;     /*!< 目标换相步序：0=本周期保持当前导通相不换相，1~6=立即执行换相至对应步序 */
    bool    bForceAllOff;   /*!< true=要求驱动层强制全关断所有功率桥臂（换向滑行减速阶段使用） */
    bool    bFaultStop;     /*!< true=触发启动失败或堵转保护，要求驱动层立即紧急停机 */
    int32_t i32OverrideCcr; /*!< >=0: 启动阶段由无感斜坡强制指定的CCR值; -1: 闭环交由外部调速斜坡控制 */
} SlAction_t;

extern TIM_HandleTypeDef htim5; /*!< 声明外部由CubeMX配置为1MHz(1us)的TIM5句柄 */

/* ============================ 对外无感算法接口声明 ========================== */
void      SL_DrvInit(void);                                              /* 初始化无感状态机并启动TIM5 1us计数器 */
void      SL_DrvStart(SlDir_e eDir);                                     /* 启动三段式无感启动序列 */
void      SL_DrvStop(void);                                              /* 停止无感状态机并清零转速与计时 */
void      SL_DrvRequestReverse(SlDir_e eNewDir);                         /* 运行中请求安全换向（先滑行再重启动） */
void      SL_DrvTick50kHz(uint16_t u16TargetCcr, SlAction_t *ptOutAction); /* 50kHz(20us)无感核心状态机与过零检测调度 */
void      SL_DrvWatchdog1ms(void);                                       /* 1ms停转看门狗（超时清零转速） */
int32_t   SL_DrvGetSpeedRpm(void);                                       /* 获取滤波后的机械转速 [RPM] */
SlState_e SL_DrvGetState(void);                                          /* 获取当前无感主状态机阶段 */
SlFault_e SL_DrvGetFault(void);                                          /* 获取最近一次故障码 */
uint8_t   SL_DrvReadZeroRaw(void);                                       /* 单指令读取PH10~PH12原始3位过零电平 */

#ifdef __cplusplus
}
#endif

#endif /* MY_SENSORLESS_H */

