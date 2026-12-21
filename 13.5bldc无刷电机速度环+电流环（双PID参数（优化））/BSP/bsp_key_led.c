/**
 ******************************************************************************
 * @file    bsp_key_led.c
 * @author  猴子爱编程
 * @version V1.1.0 (Industrial Non-Blocking Edition)
 * @date    2026-11-16
 * @brief   ATK-DMF407开发板板载按键(KEY0~KEY2)非阻塞状态机消抖与LED(LED0~LED1)驱动源文件
 ******************************************************************************
 */

#include "bsp_key_led.h"

/* ============================ 内部状态机数据结构定义 ====================== */

/**
 * @brief 非阻塞按键有限状态机(FSM)阶段枚举
 */
typedef enum
{
    KEY_FSM_IDLE     = 0U, /*!< 空闲未按下状态 */
    KEY_FSM_DEBOUNCE = 1U, /*!< 按下消抖确认状态 (计时20ms) */
    KEY_FSM_WAIT_REL = 2U  /*!< 已触发事件，等待按键释放状态 */
} KeyFsmStage_e;

/**
 * @brief 按键与LED驱动内部运行上下文结构体
 */
typedef struct
{
    volatile KeyFsmStage_e eFsmStage;       /*!< 当前按键状态机阶段 */
    volatile uint8_t       u8CandKey;       /*!< 消抖期间记录的候选按键值 */
    volatile uint16_t      u16DebounceCnt;  /*!< 1ms消抖计数器 */
    volatile BspKeyVal_e   eLatchedEvent;   /*!< 已确认并锁存的按键事件(等待主循环读取) */
    volatile uint16_t      u16HeartbeatCnt; /*!< LED1系统心跳1ms累加计数器 */
} BspKeyLedCtx_t;

/* 模块私有上下文实例 */
static BspKeyLedCtx_t s_tKeyLedCtx = {KEY_FSM_IDLE, 0U, 0U, BSP_KEY_NONE, 0U};

/* ============================ 内部静态辅助函数 ============================ */

/**
 * @brief  直接读取GPIOE->IDR寄存器获取当前瞬时按下的按键编号
 * @note   优先级顺序：KEY0 (PE2) > KEY1 (PE3) > KEY2 (PE4)，低电平有效
 * @param  无
 * @retval BspKeyVal_e 当前按下的原始键值
 */
static inline BspKeyVal_e BSP_PrvReadRawKey(void)
{
    uint32_t u32Idr = BSP_KEY_PORT->IDR;

    if ((u32Idr & BSP_KEY0_PIN) == 0UL)
    {
        return BSP_KEY0_PRES;
    }
    if ((u32Idr & BSP_KEY1_PIN) == 0UL)
    {
        return BSP_KEY1_PRES;
    }
    if ((u32Idr & BSP_KEY2_PIN) == 0UL)
    {
        return BSP_KEY2_PRES;
    }

    return BSP_KEY_NONE;
}

/* ============================ 工业规范化对外接口实现 ====================== */

/**
 * @brief  初始化板载LED(PE0~PE1)与按键(PE2~PE4)硬件GPIO
 * @note   内置时钟使能与GPIO自愈配置，即使CubeMX未配置PE0~PE4也可正常工作
 * @param  无
 * @retval 无
 */
void BSP_KeyLedInit(void)
{
    GPIO_InitTypeDef tGpioInit = {0};

    /* 1. 开启GPIOE硬件时钟 */
    __HAL_RCC_GPIOE_CLK_ENABLE();

    /* 2. 默认熄灭LED0与LED1 (输出高电平熄灭) */
    BSP_LED0_OFF();
    BSP_LED1_OFF();

    /* 3. 配置PE0(LED0)与PE1(LED1)为推挽输出模式 */
    tGpioInit.Pin   = BSP_LED_ALL_PINS;
    tGpioInit.Mode  = GPIO_MODE_OUTPUT_PP;
    tGpioInit.Pull  = GPIO_PULLUP;
    tGpioInit.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(BSP_LED_PORT, &tGpioInit);

    /* 4. 配置PE2(KEY0)、PE3(KEY1)、PE4(KEY2)为内部上拉输入模式 */
    tGpioInit.Pin   = BSP_KEY_ALL_PINS;
    tGpioInit.Mode  = GPIO_MODE_INPUT;
    tGpioInit.Pull  = GPIO_PULLUP;
    tGpioInit.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(BSP_KEY_PORT, &tGpioInit);

    /* 5. 复位按键消抖状态机与心跳计数器 */
    s_tKeyLedCtx.eFsmStage       = KEY_FSM_IDLE;
    s_tKeyLedCtx.u8CandKey       = (uint8_t)BSP_KEY_NONE;
    s_tKeyLedCtx.u16DebounceCnt  = 0U;
    s_tKeyLedCtx.eLatchedEvent   = BSP_KEY_NONE;
    s_tKeyLedCtx.u16HeartbeatCnt = 0U;
}

/**
 * @brief  设置指定板载LED的亮灭状态
 * @param  eLedId: BSP_LED_0 (红灯) 或 BSP_LED_1 (绿灯)
 * @param  bOn: true-点亮(输出低电平), false-熄灭(输出高电平)
 * @retval 无
 */
void BSP_LedSetState(BspLedId_e eLedId, bool bOn)
{
    if (eLedId == BSP_LED_0)
    {
        if (bOn)
        {
            BSP_LED0_ON();
        }
        else
        {
            BSP_LED0_OFF();
        }
    }
    else if (eLedId == BSP_LED_1)
    {
        if (bOn)
        {
            BSP_LED1_ON();
        }
        else
        {
            BSP_LED1_OFF();
        }
    }
}

/**
 * @brief  翻转指定板载LED的亮灭状态
 * @param  eLedId: BSP_LED_0 (红灯) 或 BSP_LED_1 (绿灯)
 * @retval 无
 */
void BSP_LedToggle(BspLedId_e eLedId)
{
    if (eLedId == BSP_LED_0)
    {
        BSP_LED0_TOGGLE();
    }
    else if (eLedId == BSP_LED_1)
    {
        BSP_LED1_TOGGLE();
    }
}

/**
 * @brief  同时设置LED0和LED1的亮灭状态
 * @param  led0: true-点亮(输出低电平), false-熄灭(输出高电平)
 * @param  led1: true-点亮(输出低电平), false-熄灭(输出高电平)
 * @retval 无
 */
void BSP_Led01_Set(bool led0, bool led1)
{
    BSP_LedSetState(BSP_LED_0, led0);
    BSP_LedSetState(BSP_LED_1, led1);
}

/**
 * @brief  1ms周期非阻塞按键消抖状态机（放入 TIM6 1ms 更新中断中调用）
 * @note   全程无任何延时等待，执行时间小于1微秒，绝不干扰电机换相与闭环实时性
 * @param  无
 * @retval 无
 */
void BSP_KeyScan1msIsr(void)
{
#if (BSP_LED1_HEARTBEAT_ENABLE != 0U)
    /* 1. 可选：维护LED1(绿灯) 500ms系统运行心跳闪烁（启用Set_Mode模式灯时需关闭此项） */
    s_tKeyLedCtx.u16HeartbeatCnt++;
    if (s_tKeyLedCtx.u16HeartbeatCnt >= BSP_LED_HEARTBEAT_MS)
    {
        s_tKeyLedCtx.u16HeartbeatCnt = 0U;
        BSP_LED1_TOGGLE();
    }
#endif

    /* 2. 读取当前原始按键状态并运行三段式非阻塞消抖状态机 */
    BspKeyVal_e eRawKey = BSP_PrvReadRawKey();

    switch (s_tKeyLedCtx.eFsmStage)
    {
    case KEY_FSM_IDLE:
        /* 检测到有按键按下，进入20ms消抖确认阶段 */
        if (eRawKey != BSP_KEY_NONE)
        {
            s_tKeyLedCtx.u8CandKey      = (uint8_t)eRawKey;
            s_tKeyLedCtx.u16DebounceCnt = 0U;
            s_tKeyLedCtx.eFsmStage      = KEY_FSM_DEBOUNCE;
        }
        break;

    case KEY_FSM_DEBOUNCE:
        /* 连续20ms保持同一按键按下，判定为有效按键事件并锁存 */
        if ((uint8_t)eRawKey == s_tKeyLedCtx.u8CandKey)
        {
            s_tKeyLedCtx.u16DebounceCnt++;
            if (s_tKeyLedCtx.u16DebounceCnt >= BSP_KEY_DEBOUNCE_MS)
            {
                s_tKeyLedCtx.eLatchedEvent = (BspKeyVal_e)s_tKeyLedCtx.u8CandKey;
                s_tKeyLedCtx.eFsmStage     = KEY_FSM_WAIT_REL;
            }
        }
        else
        {
            /* 消抖期间电平抖动或提前松手，退回空闲态 */
            s_tKeyLedCtx.eFsmStage = KEY_FSM_IDLE;
        }
        break;

    case KEY_FSM_WAIT_REL:
        /* 等待按键完全松开后回到空闲态，确保单次按压仅触发一次事件 */
        if (eRawKey == BSP_KEY_NONE)
        {
            s_tKeyLedCtx.eFsmStage = KEY_FSM_IDLE;
        }
        break;

    default:
        s_tKeyLedCtx.eFsmStage = KEY_FSM_IDLE;
        break;
    }
}

/**
 * @brief  原子读取并消费由1ms中断状态机锁存的按键事件（读取后自动清零）
 * @note   使用短临界区防止读取与清零之间被 TIM6 中断抢占，适合在主循环 while(1) 中无阻塞调用
 * @param  无
 * @retval BspKeyVal_e 返回按键事件 (BSP_KEY_NONE / BSP_KEY0_PRES / BSP_KEY1_PRES / BSP_KEY2_PRES)
 */
BspKeyVal_e BSP_KeyGetEvent(void)
{
    uint32_t    u32Primask = __get_PRIMASK();
    BspKeyVal_e eEvent;

    __disable_irq();
    eEvent = s_tKeyLedCtx.eLatchedEvent;
    if (eEvent != BSP_KEY_NONE)
    {
        s_tKeyLedCtx.eLatchedEvent = BSP_KEY_NONE;
    }
    __set_PRIMASK(u32Primask);

    return eEvent;
}

/**
 * @brief  上电自检双灯闪烁提示（仅建议在 main() 初始化阶段调用，运行时请勿调用）
 * @param  delay_time: 闪烁延时，单位ms
 * @retval 无
 */
void BSP_Led_Task_Display(uint8_t delay_time)
{
    BSP_LedSetState(BSP_LED_0, false); /* 熄灭LED0 */
    BSP_LedSetState(BSP_LED_1, false); /* 熄灭LED1 */
    HAL_Delay(delay_time);
    BSP_LedSetState(BSP_LED_0, true);  /* 点亮LED0 */
    BSP_LedSetState(BSP_LED_1, true);  /* 点亮LED1 */
    HAL_Delay(delay_time);
    BSP_LedSetState(BSP_LED_0, false); /* 熄灭LED0 */
    BSP_LedSetState(BSP_LED_1, false); /* 熄灭LED1 */
    HAL_Delay(delay_time);
    BSP_LedSetState(BSP_LED_0, true);  /* 点亮LED0 */
    BSP_LedSetState(BSP_LED_1, true);  /* 点亮LED1 */
    HAL_Delay(delay_time);
    BSP_LedSetState(BSP_LED_0, false); /* 熄灭LED0 */
    BSP_LedSetState(BSP_LED_1, false); /* 熄灭LED1 */
    HAL_Delay(delay_time);
    BSP_LedSetState(BSP_LED_0, true);  /* 点亮LED0 */
    BSP_LedSetState(BSP_LED_1, true);  /* 点亮LED1 */
    BSP_LedSetState(BSP_LED_0, false); /* 熄灭LED0 */
    BSP_LedSetState(BSP_LED_1, false); /* 熄灭LED1 */
    HAL_Delay(delay_time);
}

/**
 * @brief  传统主循环阻塞轮询式按键扫描函数（保留向后兼容，非阻塞架构下无需调用）
 * @param  eMode: BSP_KEY_MODE_SINGLE(不支持连按) / BSP_KEY_MODE_REPEAT(支持连按)
 * @retval BspKeyVal_e 按键键值
 */
BspKeyVal_e BSP_KeyScanPolling(BspKeyScanMode_e eMode)
{
    static bool s_bKeyReleaseFlag = true;

    if (eMode == BSP_KEY_MODE_REPEAT)
    {
        s_bKeyReleaseFlag = true;
    }

    BspKeyVal_e eRawKey = BSP_PrvReadRawKey();

    if (s_bKeyReleaseFlag && (eRawKey != BSP_KEY_NONE))
    {
        HAL_Delay(15); /* 15ms软件消抖 */
        s_bKeyReleaseFlag = false;

        eRawKey = BSP_PrvReadRawKey();
        if (eRawKey != BSP_KEY_NONE)
        {
            return eRawKey;
        }
    }
    else if (eRawKey == BSP_KEY_NONE)
    {
        s_bKeyReleaseFlag = true;
    }

    return BSP_KEY_NONE;
}


