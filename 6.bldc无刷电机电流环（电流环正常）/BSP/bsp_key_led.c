/**
 ******************************************************************************
 * @file    bsp_key_led.c
 * @author  猴子爱编程
 * @version V1.0.0 (Industrial Standard Edition)
 * @date    2026-11-12
 * @brief   ATK-DMF407开发板板载按键(KEY0~KEY2)状态机消抖与LED(LED0~LED1)驱动源文件
 * @details 本模块提供两套按键检测机制：
 *          1. 推荐方式：基于1ms定时器中断的非阻塞三段式有限状态机(FSM)，无延时阻塞，
 *             适用于对实时性要求极高的场景（如FOC/BLDC电机控制）。
 *          2. 兼容方式：基于HAL_Delay的传统主循环阻塞轮询扫描，支持单次与连按模式。
 *          同时内置LED控制接口及1ms中断驱动的500ms系统运行心跳指示灯功能。
 ******************************************************************************
 */

#include "bsp_key_led.h"

/* ============================ 内部状态机数据结构定义 ====================== */

/**
 * @brief 非阻塞按键有限状态机(FSM)阶段枚举
 */
typedef enum
{
    KEY_FSM_IDLE = 0U,     /*!< 空闲未按下状态：持续监测是否有按键触发低电平 */
    KEY_FSM_DEBOUNCE = 1U, /*!< 按下消抖确认状态：连续计时20ms过滤机械触点抖动 */
    KEY_FSM_WAIT_REL = 2U  /*!< 等待按键释放状态：事件已触发，锁定状态直至按键松开，防止单次按压重复触发 */
} KeyFsmStage_e;

/**
 * @brief 按键与LED驱动内部运行上下文结构体
 * @note  所有成员均被中断服务函数(ISR)与主循环共享访问，故使用 volatile 修饰以防编译器优化导致数据不同步
 */
typedef struct
{
    volatile KeyFsmStage_e eFsmStage;   /*!< 当前按键状态机所处阶段 */
    volatile uint8_t u8CandKey;         /*!< 消抖期间记录的候选按键键值（用于比对消抖前后是否为同一按键） */
    volatile uint16_t u16DebounceCnt;   /*!< 1ms消抖时间累加计数器 */
    volatile BspKeyVal_e eLatchedEvent; /*!< 已确认并锁存的有效按键事件（等待主循环调用 BSP_KeyGetEvent 读取消费） */
    volatile uint16_t u16HeartbeatCnt;  /*!< LED1系统心跳1ms累加计数器 */
} BspKeyLedCtx_t;

/* 模块私有全局上下文实例（静态存储区，仅限本文件内部访问） */
static BspKeyLedCtx_t s_tKeyLedCtx = {
    .eFsmStage       = KEY_FSM_IDLE,
    .u8CandKey       = (uint8_t)BSP_KEY_NONE,
    .u16DebounceCnt  = 0U,
    .eLatchedEvent   = BSP_KEY_NONE,
    .u16HeartbeatCnt = 0U
};

/* ============================ 内部静态辅助函数 ============================ */

/**
 * @brief  直接读取GPIO输入数据寄存器(IDR)获取当前瞬时按下的按键编号
 * @note   采用直接寄存器访问，单周期级响应，无HAL库函数调用开销。
 *         当多键同时按下时，内置硬件级仲裁优先级：KEY0 (PE2) > KEY1 (PE3) > KEY2 (PE4)。
 *         硬件电路设计为低电平有效（按下接地为0，松开内部上拉为1）。
 * @param  无
 * @retval BspKeyVal_e 当前按下的原始未消抖键值（无按键按下时返回 BSP_KEY_NONE）
 */
static inline BspKeyVal_e BSP_PrvReadRawKey(void)
{
    /* 一次性快照读取整个端口的输入电平状态，避免多次读取期间引脚电平跳变引起逻辑不一致 */
    uint32_t u32Idr = BSP_KEY_PORT->IDR;

    /* 按优先级依次检测对应引脚位是否为低电平 (0UL) */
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

    /* 所有按键引脚均为高电平，返回无按键状态 */
    return BSP_KEY_NONE;
}

/* ============================ 工业规范化对外接口实现 ====================== */

/**
 * @brief  初始化板载LED(PE0~PE1)与按键(PE2~PE4)硬件GPIO及驱动上下文
 * @note   内置时钟使能与GPIO自愈配置，即使STM32CubeMX未配置PE0~PE4引脚也可独立正常工作
 * @param  无
 * @retval 无
 */
void BSP_KeyLedInit(void)
{
    GPIO_InitTypeDef tGpioInit = {0};

    /* 1. 使能GPIOE外设总线时钟 */
    __HAL_RCC_GPIOE_CLK_ENABLE();

    /* 2. 在配置为输出模式前，预先锁存默认高电平输出状态，防止上电瞬间LED出现微弱闪烁 */
    BSP_LED0_OFF();
    BSP_LED1_OFF();

    /* 3. 配置PE0(LED0-红灯)与PE1(LED1-绿灯)为推挽输出模式 */
    tGpioInit.Pin   = BSP_LED_ALL_PINS;
    tGpioInit.Mode  = GPIO_MODE_OUTPUT_PP;   /* 推挽输出，具备强高低电平驱动能力 */
    tGpioInit.Pull  = GPIO_PULLUP;           /* 默认上拉，增强空闲态抗干扰能力 */
    tGpioInit.Speed = GPIO_SPEED_FREQ_HIGH;  /* 高速翻转响应 */
    HAL_GPIO_Init(BSP_LED_PORT, &tGpioInit);

    /* 4. 配置PE2(KEY0)、PE3(KEY1)、PE4(KEY2)为内部上拉输入模式 */
    tGpioInit.Pin   = BSP_KEY_ALL_PINS;
    tGpioInit.Mode  = GPIO_MODE_INPUT;       /* 纯数字输入模式 */
    tGpioInit.Pull  = GPIO_PULLUP;           /* 启用内部上拉电阻，确保按键悬空/松开时稳定为高电平 */
    tGpioInit.Speed = GPIO_SPEED_FREQ_LOW;   /* 输入模式下速度配置不影响采样，低速即可 */
    HAL_GPIO_Init(BSP_KEY_PORT, &tGpioInit);

    /* 5. 清零复位按键消抖状态机与心跳计数器，确保软复位后状态干净 */
    s_tKeyLedCtx.eFsmStage       = KEY_FSM_IDLE;
    s_tKeyLedCtx.u8CandKey       = (uint8_t)BSP_KEY_NONE;
    s_tKeyLedCtx.u16DebounceCnt  = 0U;
    s_tKeyLedCtx.eLatchedEvent   = BSP_KEY_NONE;
    s_tKeyLedCtx.u16HeartbeatCnt = 0U;
}

/**
 * @brief  设置指定板载LED的亮灭状态
 * @note   硬件为共阳极/灌电流接法，低电平点亮，高电平熄灭
 * @param  eLedId: 目标LED编号，可选 BSP_LED_0 (红灯) 或 BSP_LED_1 (绿灯)
 * @param  bOn:    目标状态，true-点亮(输出低电平), false-熄灭(输出高电平)
 * @retval 无
 */
void BSP_LedSetState(BspLedId_e eLedId, bool bOn)
{
    if (eLedId == BSP_LED_0)
    {
        if (bOn)
        {
            BSP_LED0_ON();  /* 拉低PE0引脚，点亮LED0 */
        }
        else
        {
            BSP_LED0_OFF(); /* 拉高PE0引脚，熄灭LED0 */
        }
    }
    else if (eLedId == BSP_LED_1)
    {
        if (bOn)
        {
            BSP_LED1_ON();  /* 拉低PE1引脚，点亮LED1 */
        }
        else
        {
            BSP_LED1_OFF(); /* 拉高PE1引脚，熄灭LED1 */
        }
    }
}

/**
 * @brief  翻转指定板载LED的当前亮灭状态
 * @param  eLedId: 目标LED编号，可选 BSP_LED_0 (红灯) 或 BSP_LED_1 (绿灯)
 * @retval 无
 */
void BSP_LedToggle(BspLedId_e eLedId)
{
    if (eLedId == BSP_LED_0)
    {
        BSP_LED0_TOGGLE(); /* 翻转PE0输出电平 */
    }
    else if (eLedId == BSP_LED_1)
    {
        BSP_LED1_TOGGLE(); /* 翻转PE1输出电平 */
    }
}

/**
 * @brief  同时设置LED0和LED1的亮灭组合状态
 * @param  led0: LED0目标状态（true-点亮, false-熄灭）
 * @param  led1: LED1目标状态（true-点亮, false-熄灭）
 * @retval 无
 */
void BSP_Led01_Set(bool led0, bool led1)
{
    BSP_LedSetState(BSP_LED_0, led0);
    BSP_LedSetState(BSP_LED_1, led1);
}

/**
 * @brief  1ms周期非阻塞按键消抖状态机与LED1心跳任务
 * @note   推荐放入1ms基准定时器中断（如TIM6更新中断或SysTick回调）中周期调用。
 *         全程无任何延时等待，单次执行耗时小于1微秒，绝不干扰高优先级任务（如电机PWM换相）实时性。
 * @param  无
 * @retval 无
 */
void BSP_KeyScan1msIsr(void)
{
    /* 1. 维护LED1(绿灯)系统运行心跳指示（默认每500ms翻转一次，即1Hz频率闪烁） */
    s_tKeyLedCtx.u16HeartbeatCnt++;
    if (s_tKeyLedCtx.u16HeartbeatCnt >= BSP_LED_HEARTBEAT_MS)
    {
        s_tKeyLedCtx.u16HeartbeatCnt = 0U;
        BSP_LED1_TOGGLE();
    }

    /* 2. 读取当前瞬时原始按键状态并驱动三段式消抖有限状态机 */
    BspKeyVal_e eRawKey = BSP_PrvReadRawKey();

    switch (s_tKeyLedCtx.eFsmStage)
    {
    case KEY_FSM_IDLE:
        /* 阶段一（空闲态）：检测到任意按键出现低电平，记录为候选按键并切入消抖阶段 */
        if (eRawKey != BSP_KEY_NONE)
        {
            s_tKeyLedCtx.u8CandKey      = (uint8_t)eRawKey;
            s_tKeyLedCtx.u16DebounceCnt = 0U;
            s_tKeyLedCtx.eFsmStage      = KEY_FSM_DEBOUNCE;
        }
        break;

    case KEY_FSM_DEBOUNCE:
        /* 阶段二（消抖确认态）：检查当前按键是否与候选按键一致 */
        if ((uint8_t)eRawKey == s_tKeyLedCtx.u8CandKey)
        {
            s_tKeyLedCtx.u16DebounceCnt++;
            /* 连续稳定保持达到设定消抖阈值（如20ms），确认有效按键并锁存事件 */
            if (s_tKeyLedCtx.u16DebounceCnt >= BSP_KEY_DEBOUNCE_MS)
            {
                s_tKeyLedCtx.eLatchedEvent = (BspKeyVal_e)s_tKeyLedCtx.u8CandKey;
                s_tKeyLedCtx.eFsmStage     = KEY_FSM_WAIT_REL;
            }
        }
        else
        {
            /* 消抖期间发生电平抖动、松手或换键，判定为毛刺干扰，退回空闲态重新检测 */
            s_tKeyLedCtx.eFsmStage = KEY_FSM_IDLE;
        }
        break;

    case KEY_FSM_WAIT_REL:
        /* 阶段三（等待释放态）：持续等待所有按键完全松开后再回到空闲态，防止单次长按重复上报 */
        if (eRawKey == BSP_KEY_NONE)
        {
            s_tKeyLedCtx.eFsmStage = KEY_FSM_IDLE;
        }
        break;

    default:
        /* 防御性容错分支：若状态变量因意外内存干扰出现非法值，强制恢复至空闲态 */
        s_tKeyLedCtx.eFsmStage = KEY_FSM_IDLE;
        break;
    }
}

/**
 * @brief  程序正常启动与工作模式切换时的LED双灯指示动画
 * @note   控制LED0和LED1同步熄灭与点亮交替闪烁，用于直观提示系统上电初始化完成或运行模式切换。
 *         注意：本函数内部调用 HAL_Delay，属于阻塞式执行，仅建议在初始化或低实时性模式切换时调用。
 * @param  delay_time: 每次亮灭切换的保持延时时间，单位：毫秒(ms)
 * @retval 无
 */
void BSP_Led_Task_Display(uint8_t delay_time)
{
    /* 第1周期：双灯熄灭 -> 延时 -> 双灯点亮 -> 延时 */
    BSP_LedSetState(BSP_LED_0, false); /* 熄灭LED0 */
    BSP_LedSetState(BSP_LED_1, false); /* 熄灭LED1 */
    HAL_Delay(delay_time);
    BSP_LedSetState(BSP_LED_0, true);  /* 点亮LED0 */
    BSP_LedSetState(BSP_LED_1, true);  /* 点亮LED1 */
    HAL_Delay(delay_time);

    /* 第2周期：双灯熄灭 -> 延时 -> 双灯点亮 -> 延时 */
    BSP_LedSetState(BSP_LED_0, false); /* 熄灭LED0 */
    BSP_LedSetState(BSP_LED_1, false); /* 熄灭LED1 */
    HAL_Delay(delay_time);
    BSP_LedSetState(BSP_LED_0, true);  /* 点亮LED0 */
    BSP_LedSetState(BSP_LED_1, true);  /* 点亮LED1 */
    HAL_Delay(delay_time);

    /* 第3周期：双灯熄灭 -> 延时 -> 瞬时点亮后立即熄灭复位 -> 延时 */
    BSP_LedSetState(BSP_LED_0, false); /* 熄灭LED0 */
    BSP_LedSetState(BSP_LED_1, false); /* 熄灭LED1 */
    HAL_Delay(delay_time);
    BSP_LedSetState(BSP_LED_0, true);  /* 点亮LED0 */
    BSP_LedSetState(BSP_LED_1, true);  /* 点亮LED1 */
    BSP_LedSetState(BSP_LED_0, false); /* 最终保持熄灭LED0 */
    BSP_LedSetState(BSP_LED_1, false); /* 最终保持熄灭LED1 */
    HAL_Delay(delay_time);
}

/**
 * @brief  读取并消费由1ms中断状态机锁存的按键事件（读取后自动清除事件标志）
 * @note   采用"读后即焚（Consume-on-Read）"机制，确保主循环对每次有效按键仅响应一次
 * @param  无
 * @retval BspKeyVal_e 返回按键事件 (BSP_KEY_NONE / BSP_KEY0_PRES / BSP_KEY1_PRES / BSP_KEY2_PRES)
 */
BspKeyVal_e BSP_KeyGetEvent(void)
{
    /* 暂存当前锁存的事件快照 */
    BspKeyVal_e eEvent = s_tKeyLedCtx.eLatchedEvent;

    /* 若存在有效事件，立即清零邮箱防止重复读取 */
    if (eEvent != BSP_KEY_NONE)
    {
        s_tKeyLedCtx.eLatchedEvent = BSP_KEY_NONE;
    }

    return eEvent;
}

/**
 * @brief  传统主循环轮询式按键扫描函数（阻塞消抖方式）
 * @note   若未开启1ms定时器中断状态机，可直接在主循环 while(1) 中调用本函数。
 *         由于内部使用 HAL_Delay(15)，按键按下时会阻塞主循环15ms。
 * @param  eMode: 扫描工作模式
 *                - BSP_KEY_MODE_SINGLE: 不支持连按（按下后必须松开才能触发下一次）
 *                - BSP_KEY_MODE_REPEAT: 支持连按（按住不放将随主循环周期持续返回键值）
 * @retval BspKeyVal_e 有效按键键值，无按键按下或未满足触发条件时返回 BSP_KEY_NONE
 */
BspKeyVal_e BSP_KeyScanPolling(BspKeyScanMode_e eMode)
{
    /* 静态按键松开标志位：true表示允许触发新一次按键，false表示按键仍处于按住未释放状态 */
    static bool s_bKeyReleaseFlag = true;

    /* 若配置为连按模式，每次扫描前强制重置松开标志，允许连续触发 */
    if (eMode == BSP_KEY_MODE_REPEAT)
    {
        s_bKeyReleaseFlag = true;
    }

    /* 首次采样读取原始按键状态 */
    BspKeyVal_e eRawKey = BSP_PrvReadRawKey();

    /* 当允许触发且检测到有按键按下时，执行阻塞消抖 */
    if (s_bKeyReleaseFlag && (eRawKey != BSP_KEY_NONE))
    {
        HAL_Delay(15);             /* 15ms软件延时避开机械触点弹跳期 */
        s_bKeyReleaseFlag = false; /* 锁定标志，防止单次模式下重复触发 */

        /* 延时结束后二次采样确认电平是否依然有效 */
        eRawKey = BSP_PrvReadRawKey();
        if (eRawKey != BSP_KEY_NONE)
        {
            return eRawKey;        /* 确认有效按下，返回对应键值 */
        }
    }
    else if (eRawKey == BSP_KEY_NONE)
    {
        /* 检测到所有按键均已松开，解除锁定，允许下一次按压触发 */
        s_bKeyReleaseFlag = true;
    }

    return BSP_KEY_NONE;
}

