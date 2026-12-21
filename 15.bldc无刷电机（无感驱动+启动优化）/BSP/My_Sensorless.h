/**
 ******************************************************************************
 * @file    My_Sensorless.h
 * @author  Antigravity
 * @version V1.0.0
 * @date    2026-11-30
 * @brief   两对磁极BLDC无感方波反电动势过零检测与三段式启动控制头文件
 * @note    硬件依赖：ATK-DMF407 + ATK-PD6010B（需将驱动板JP3跳线帽短接H&Z与ZERO）
 *          引脚映射：PH10(PM1_ZEROU), PH11(PM1_ZEROV), PH12(PM1_ZEROW)
 *          时基配合：TIM1 20kHz(50us)中心对齐更新中断驱动控制 + TIM5 1MHz(1us)自由计数测速
 ******************************************************************************
 */

#ifndef MY_SENSORLESS_H
#define MY_SENSORLESS_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include <stdint.h>
#include <stdbool.h>

/* ============================ 硬件引脚与电机极对数配置宏 ==================== */
#define SL_ZERO_PORT                GPIOH           /*!< 反电动势过零比较器输入端口：GPIOH */
#define SL_ZERO_PIN_U               GPIO_PIN_10     /*!< PH10：U相过零比较输出 (bit0: 1表示BEMF_U > BEMF_M) */
#define SL_ZERO_PIN_V               GPIO_PIN_11     /*!< PH11：V相过零比较输出 (bit1: 1表示BEMF_V > BEMF_M) */
#define SL_ZERO_PIN_W               GPIO_PIN_12     /*!< PH12：W相过零比较输出 (bit2: 1表示BEMF_W > BEMF_M) */
#define SL_ZERO_PORT_SHIFT          10U             /*!< PH10~PH12在GPIOH->IDR中的起始位偏移 */

#define SL_POLE_PAIRS               2UL             /*!< 无刷电机转子磁极对数：2对磁极 (4极电机) */
#define SL_STEPS_PER_REV            (SL_POLE_PAIRS * 6UL)             /*!< 机械旋转1圈换相步数：2*6 = 12步/圈 */
#define SL_RPM_NUMERATOR            (60000000UL / SL_STEPS_PER_REV)   /*!< 机械RPM换算分子：5,000,000 us*RPM */

/* ============================ TIM1与TIM5时基参数宏 ========================== */
#define SL_PWM_ISR_FREQ_HZ          20000UL         /*!< TIM1中心对齐模式更新中断频率：20kHz */
#define SL_PWM_TICK_US              50UL            /*!< 单个TIM1控制周期时长：50us */
#define SL_TIM1_FULL_PERIOD         4200UL          /*!< TIM1 ARR+1满周期刻度值 (ARR=4199) */

/* ============================ 三段式无感启动与过零滤波参数 ================== */
#define SL_ALIGN_STEP               5U              /*!< 预定位固定步序：Step 5 (UH_VL: U上桥PWM, V下桥恒通) */
#define SL_ALIGN_TIME_MS            120U            /*!< 第1阶段预定位总时长：120ms */
#define SL_ALIGN_RAMP_MS            80U             /*!< 预定位前80ms由2%软升至7%，消除上电定位顿挫感 */
#define SL_ALIGN_START_DUTY_PCT     2U              /*!< 预定位起始软起占空比：2% */
#define SL_ALIGN_DUTY_PERCENT       7U              /*!< 预定位终值安全占空比：7% */

#define SL_OPEN_INIT_STEP_US        26000UL         /*!< 第2阶段开环强拖初始步距：26ms (兼顾拉入与丝滑旋转) */
#define SL_OPEN_MIN_STEP_US         9000UL          /*!< 第2阶段开环强拖最小步距：9ms (约555 RPM) */
#define SL_OPEN_START_DUTY_PERCENT  7U              /*!< 开环强拖起始占空比：7% (与预定位7%无缝衔接) */
#define SL_OPEN_MIN_END_DUTY_PCT    10U             /*!< 开环强拖末段保底占空比：10% */
#define SL_OPEN_END_DUTY_PERCENT    15U             /*!< 开环强拖末段上限占空比：15% (受用户目标CCR钳位，防止超速) */
#define SL_OPEN_CCR_RAMP_MS         240U            /*!< 开环占空比由起始值平滑斜坡升至目标值的时间：240ms */
#define SL_OPEN_LOCK_OBSERVE_STEPS  4U              /*!< 强拖至少完成4步后再开始监测过零锁相 */
#define SL_OPEN_LOCK_REQUIRED_ZCS   4U              /*!< 连续捕获4个交替有效过零点后立即无扰切入闭环 */
#define SL_OPEN_MAX_STEPS           180U            /*!< 开环最大允许强拖步数，超时未锁相则判定启动失败保护 */

#define SL_HW_FILTER_LAG_US         80UL            /*!< 驱动板RC分压滤波(24k||1k + 100nF)引入的约80us过零滞后补偿 */
#define SL_MIN_BLANKING_TICKS       3U              /*!< 闭环换相后最小消隐采样点数：3*50us=150us (屏蔽续流尖峰) */
#define SL_MAX_BLANKING_TICKS       10U             /*!< 闭环换相后最大消隐采样点数：10*50us=500us */
#define SL_OPEN_MIN_BLANK_TICKS     5U              /*!< 开环固定消隐采样点数：5*50us=250us (避免长步距遮蔽超前过零) */
#define SL_DEBOUNCE_TICKS_NORMAL    4U              /*!< 中低速过零数字消抖连续采样次数：4次 (200us) */
#define SL_DEBOUNCE_TICKS_HIGH      3U              /*!< 高速(>2500 RPM)过零数字消抖连续采样次数：3次 (150us) */
#define SL_HIGH_SPEED_STEP_US       1200UL          /*!< 切换高速消抖窗口的步距阈值：1200us (~2500 RPM) */

#define SL_REVERSE_COAST_MS         400U            /*!< 运行中切换方向前的无驱滑行停稳等待时间：400ms */
#define SL_MAX_CONSECUTIVE_MISS_ZC  8U              /*!< 闭环运行允许连续丢过零估算换相的最大次数，超出即判堵转 */
#define SL_STOP_TIMEOUT_MS          500U            /*!< 停转超时看门狗阈值：500ms无换相自动清零转速 */
#define SL_FILTER_DEPTH             6U              /*!< 转速解算与30°延时用的6步(1个电周期)滑动平均窗口深度 */

/* ============================ 无感控制枚举与数据结构 ====================== */
typedef enum
{
    SL_DIR_CCW = 1U, /*!< 逆时针旋转方向 */
    SL_DIR_CW  = 2U  /*!< 顺时针旋转方向 */
} SlDir_e;

typedef enum
{
    SL_STATE_IDLE          = 0U, /*!< 停机空闲状态 */
    SL_STATE_COAST_REVERSE = 1U, /*!< 运行中安全换向前的滑行减速等待状态 */
    SL_STATE_ALIGN         = 2U, /*!< 第1阶段：转子预定位锁相 */
    SL_STATE_OPEN_RAMP     = 3U, /*!< 第2阶段：开环升频升压强拖加速 */
    SL_STATE_CLOSED_LOOP   = 4U  /*!< 第3阶段：反电动势过零闭环控制 */
} SlState_e;

typedef enum
{
    SL_ZC_WAIT_BLANKING = 0U, /*!< 换相消隐期（等待续流电流归零） */
    SL_ZC_WAIT_CROSSING = 1U, /*!< 监测当前悬空相过零翻转 */
    SL_ZC_WAIT_DELAY    = 2U  /*!< 过零已确认，倒计时延迟30°电角度后换相 */
} SlZcSubState_e;

typedef enum
{
    SL_FAULT_NONE         = 0U, /*!< 无故障 */
    SL_FAULT_STARTUP_FAIL = 1U, /*!< 开环加速超时未能检测到稳定过零锁相 */
    SL_FAULT_STALL        = 2U  /*!< 闭环运行连续丢失过零信号（堵转/失步保护） */
} SlFault_e;

/**
 * @brief 单个TIM1 20kHz控制周期输出给功率驱动层的动作指令结构体
 */
typedef struct
{
    bool     bNeedCommutate; /*!< true: 本周期需执行换相，目标步序为 u8TargetStep */
    uint8_t  u8TargetStep;   /*!< 目标导通步序 (1 ~ 6) */
    bool     bForceAllOff;   /*!< true: 强制全关断所有功率桥臂（安全换向滑行阶段使用） */
    bool     bOverrideCcr;   /*!< true: 启动阶段由无感算法接管CCR; false: 闭环交由外部目标CCR控制 */
    uint16_t u16StartupCcr;  /*!< 启动阶段建议生效的TIM1 CCR比较值 */
    bool     bFaultStop;     /*!< true: 启动失败或堵转保护触发，要求控制层立即紧急停机 */
} SlAction_t;

extern TIM_HandleTypeDef htim5; /* 声明外部由CubeMX配置为1MHz(1us)自由运行计数器的TIM5句柄 */

/* ============================ 对外精简接口声明 ============================ */
void      SL_DrvInit(void);
void      SL_DrvStart(SlDir_e eDir);
void      SL_DrvStop(void);
void      SL_DrvRequestReverse(SlDir_e eNewDir);
void      SL_DrvTick20kHz(uint16_t u16TargetCcr, SlAction_t *ptOutAction);
void      SL_DrvWatchdog1ms(void);
int32_t   SL_DrvGetSpeedRpm(void);
SlState_e SL_DrvGetState(void);
SlFault_e SL_DrvGetFault(void);
uint8_t   SL_DrvReadZeroRaw(void);

#ifdef __cplusplus
}
#endif

#endif /* MY_SENSORLESS_H */
