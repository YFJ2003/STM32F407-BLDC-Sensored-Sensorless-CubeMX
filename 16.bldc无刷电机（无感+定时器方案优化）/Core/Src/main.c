/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "adc.h"
#include "dma.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

#include "bsp_key_led.h"     /* 引入板载独立按键(KEY0~KEY2)非阻塞消抖扫描与双色LED(LED0/LED1)状态指示驱动 */
#include "bsp_usart1.h"      /* 引入串口1 DMA非阻塞格式化打印函数 Usart1Printf()，用于向VOFA+发送波形数据 */

#include "get_adc.h"         /* 引入三相电流、母线电压与板载NTC温度ADC驱动模块接口 */

#include "My_Sensorless.h"   /* 引入两对磁极BLDC无感反电动势过零检测、三段式启动与状态/故障枚举定义 */
#include "my_bldc_control.h" /* 引入差量六步换相、15us硬件死区保护及解耦定时器中断调度的电机核心控制接口 */

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

#define BLDC_PWM_MAX_CCR      (4200U) /* TIM1中心对齐模式20kHz下的满周期ARR+1刻度值（对应100%占空比） */
#define BLDC_DUTY_START_PCT   (10U)   /* 停机状态下首次按下KEY1启动电机时，切入闭环后的初始目标占空比 [%] */
#define BLDC_DUTY_STEP_PCT    (10U)   /* 运行中每次按下KEY1加速或KEY2减速时，目标占空比的增减步进百分比 [%] */

/* 编译期自动换算为TIM1 CCR寄存器计数值（纯整数运算，无浮点开销；修改上方百分比宏即可自动联动） */
#define BLDC_CCR_START        ((BLDC_PWM_MAX_CCR * BLDC_DUTY_START_PCT) / 100U) /* 起步闭环目标CCR = 420 */
#define BLDC_CCR_STEP         ((BLDC_PWM_MAX_CCR * BLDC_DUTY_STEP_PCT) / 100U)  /* 单次加减步进CCR = 420 */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/**
 * @brief   应用程序主入口函数 main() 的整体架构与调度说明
 * @details 本系统采用“前台主循环低频交互 + 三硬件定时器职责解耦实时控制”的分层架构：
 *          1. 前台主循环 while(1)：
 *             - 同步底层保护停机状态（防止堵转/启动失败停机后本地CCR变量残留）；
 *             - 扫描板载KEY0/KEY1/KEY2独立按键，实现安全换向、三段式启动与±10%无级调速；
 *             - 每100ms通过USART1 DMA非阻塞发送5通道VOFA+ FireWater遥测数据，并驱动LED指示运行/故障状态。
 *          2. TIM1 20kHz 中心对齐（纯硬件运行，关闭更新中断）：
 *             - CH1~CH3 输出三相上桥臂PWM；CH4(CCR4=10) 在波谷产生TRGO脉冲硬件触发ADC对称采样。
 *          3. TIM5 1MHz(1us) 双模定时器（NVIC最高抢占优先级0，由 HAL_TIM_OC_DelayElapsedCallback 调度）：
 *             - TIM5->CNT 自由运行提供1us测速时间戳；CH1 每20us(50kHz)触发中断执行无感过零检测与六步换相。
 *          4. TIM6 1kHz(1ms) 基本定时器（NVIC抢占优先级1，由 HAL_TIM_PeriodElapsedCallback 调度）：
 *             - 执行闭环占空比斜坡平滑跟踪（每1ms步进12 CCR防电流突变失步）与500ms停转看门狗。
 * @caller  由启动文件 startup_stm32f407xx.s 完成堆栈与 .data/.bss 段初始化后跳转进入。
 * @role    作为整个嵌入式无感BLDC控制系统的总控中枢，负责外设初始化编排与用户交互调度。
 */

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */
  BldcDir_e eMotorDir = BLDC_DIR_CW;  /* 电机目标旋转方向：默认顺时针正转 (BLDC_DIR_CW) */
  uint8_t u8DutyCycle = 0U;           /* 上电初始占空比百分比：设为0%确保上电默认安全停机，不自动旋转 */
  uint16_t u16CcrCycle = 0U;          /* 本地记录的闭环目标PWM比较值(0~4200)：0表示停机，按KEY1按步长递增 */
  BspKeyVal_e eKeyVal = BSP_KEY_NONE; /* 独立按键单次扫描返回值缓存变量 */

  int32_t i32SpeedRpm = 0;            /* 缓存无感模块解算并滤波后的电机机械转速 [单位：RPM] */
  uint32_t u32LastLogTick = 0UL;      /* 记录上一次发送VOFA+遥测数据的SysTick毫秒时间戳 [单位：ms] */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_TIM1_Init();
  MX_TIM5_Init();
  MX_TIM6_Init();
  MX_ADC1_Init();
  MX_ADC2_Init();
  MX_USART1_UART_Init();
  /* USER CODE BEGIN 2 */

  BSP_USART1_Init(); /* 初始化串口1 DMA环形发送缓冲区与底层硬件支撑 */
  BSP_KeyLedInit();  /* 初始化KEY0~KEY2输入引脚与LED0/LED1状态指示灯输出引脚 */

  /* 初始化BLDC功率驱动与无感控制模块（启动TIM1 PWM/CH4波谷触发、TIM5 1us+20us中断、TIM6 1ms中断） */
  BLDC_CtrlInit();

  /* 上电初始安全检查：默认 u8DutyCycle == 0U，执行 BLDC_CtrlStop() 彻底关断桥臂并拉低PF10禁能IR2110 */
  if (u8DutyCycle > 0U)
  {
    BLDC_CtrlStart(eMotorDir, u8DutyCycle); /* 若修改过非零初始占空比，则上电直接启动电机 */
  }
  else
  {
    BLDC_CtrlStop();                        /* 默认安全停机，等待用户按下KEY1再启动 */
  }

  BSP_Led_Task_Display(100);                             /* 上电自检完成：LED0与LED1同步闪烁100ms提示系统就绪 */
  BSP_LedSetState(BSP_LED_0, eMotorDir == BLDC_DIR_CW);  /* 点亮LED0表示当前预设方向为顺时针正转 (CW) */
  BSP_LedSetState(BSP_LED_1, eMotorDir == BLDC_DIR_CCW); /* 熄灭LED1（逆时针反转时点亮LED1） */


  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {

    /* 0. 故障停机状态同步：若底层无感模块因开环锁相超时或闭环堵转主动紧急停机，同步清零本地CCR记录，
     *    确保下次按下KEY1时能从起步占空比重新执行完整的三段式启动流程 */
    if ((!BLDC_CtrlIsRunning()) && (u16CcrCycle != 0U))
    {
      u16CcrCycle = 0U;
    }

    /* 1. 独立按键扫描处理（BSP_KEY_MODE_SINGLE：单次触发模式，内置20ms消抖且长按不连发） */
    eKeyVal = BSP_KeyScanPolling(BSP_KEY_MODE_SINGLE);

    if (eKeyVal == BSP_KEY0_PRES)      /* KEY0按下：切换电机旋转方向 (CW <-> CCW) */
    {
      eMotorDir = (eMotorDir == BLDC_DIR_CW) ? BLDC_DIR_CCW : BLDC_DIR_CW; /* 翻转本地方向变量 */
      BSP_LedSetState(BSP_LED_0, eMotorDir == BLDC_DIR_CW);                /* 立即更新LED0指示正转状态 */
      BSP_LedSetState(BSP_LED_1, eMotorDir == BLDC_DIR_CCW);               /* 立即更新LED1指示反转状态 */
      BLDC_CtrlSetDirection(eMotorDir); /* 停机时直接保存方向；运行中先全关断滑行400ms停稳再按新方向重启动 */
    }
    else if (eKeyVal == BSP_KEY1_PRES) /* KEY1按下：停机状态下启动电机；运行状态下目标CCR递增10%(+420) */
    {
      if ((u16CcrCycle == 0U) || (!BLDC_CtrlIsRunning())) /* 情况A：当前处于停机或故障保护停机状态 */
      {
        if (u16CcrCycle == 0U)
        {
          u16CcrCycle = BLDC_CCR_START; /* 装载起步闭环目标比较值（默认10%占空比 -> 420 CCR） */
        }
        BLDC_CtrlStart(eMotorDir, 0U);       /* 执行IR2110复位 + 2ms自举预充电 + 启动三段式预定位与开环强拖 */
        BLDC_CtrlSetCcrPercent(u16CcrCycle); /* 写入闭环目标CCR（用于钳位开环末段上限，切闭环后平滑收敛至此值） */
      }
      else                                                /* 情况B：电机已在运行中，执行加速步进 */
      {
        /* 每次递增 BLDC_CCR_STEP(420)，并做饱和上限钳位防止超过满周期 BLDC_PWM_MAX_CCR(4200) */
        u16CcrCycle = (u16CcrCycle <= (BLDC_PWM_MAX_CCR - BLDC_CCR_STEP))
                    ? (u16CcrCycle + BLDC_CCR_STEP)
                    : BLDC_PWM_MAX_CCR;
        BLDC_CtrlSetCcrPercent(u16CcrCycle); /* 更新闭环目标CCR，由TIM6 1ms中断以每毫秒12 CCR平滑追赶 */
      }
    }
    else if (eKeyVal == BSP_KEY2_PRES) /* KEY2按下：目标CCR递减10%(-420)，降至小于等于单步长时安全停机 */
    {
      if ((u16CcrCycle > BLDC_CCR_STEP) && BLDC_CtrlIsRunning()) /* 当前目标高于单步长(10%)且运行中：执行减速 */
      {
        u16CcrCycle -= BLDC_CCR_STEP;        /* 目标CCR减少一个步长（420） */
        BLDC_CtrlSetCcrPercent(u16CcrCycle); /* 更新目标CCR，由TIM6 1ms斜坡平滑减速 */
      }
      else                                                       /* 已降至最低档位或已停机：执行安全停机 */
      {
        u16CcrCycle = 0U;                    /* 清零本地CCR记录 */
        BLDC_CtrlStop();                     /* 关断全部功率管、禁能IR2110并复位无感状态机 */
      }
    }

    /* 2. 每100ms执行一次非阻塞遥测与LED状态机刷新（利用无符号减法自动处理HAL_GetTick() 49.7天溢出回卷） */
    if ((HAL_GetTick() - u32LastLogTick) >= 100UL)
    {
      u32LastLogTick = HAL_GetTick();                         /* 更新下一次100ms遥测基准时间戳 */
      i32SpeedRpm = BLDC_CtrlGetSpeedRpm();                   /* 读取经6步滑动平均+IIR滤波后的机械转速 [RPM] */
      SlState_e eSlState = BLDC_CtrlGetSensorlessState();     /* 读取当前无感状态机阶段 (0~4) */
      SlFault_e eSlFault = BLDC_CtrlGetFault();               /* 读取最近一次无感故障保护码 (0~2) */

      if (BLDC_CtrlIsRunning())                               /* 电机处于运行状态时的LED指示逻辑 */
      {
        if (eSlState == SL_STATE_CLOSED_LOOP)                 /* 已成功锁相切入闭环自同步运行 */
        {
          BSP_LedSetState(BSP_LED_0, eMotorDir == BLDC_DIR_CW);  /* 正常闭环：CW常亮LED0，CCW常亮LED1 */
          BSP_LedSetState(BSP_LED_1, eMotorDir == BLDC_DIR_CCW);
        }
        else                                                  /* 处于换向滑行(1)、预定位(2)或开环强拖(3)过渡期 */
        {
          BSP_LedToggle(BSP_LED_0);                           /* LED0以100ms周期翻转闪烁，提示正在执行启动序列 */
        }
      }
      else if (eSlFault == SL_FAULT_STARTUP_FAIL)             /* 故障停机1：开环强拖180步未能检测到有效过零锁相 */
      {
        BSP_LedToggle(BSP_LED_0);                             /* LED0快速闪烁报警（提示检查电机线或JP3跳线帽是否接ZERO） */
        BSP_LedSetState(BSP_LED_1, false);
      }
      else if (eSlFault == SL_FAULT_STALL)                    /* 故障停机2：闭环运行中连续8步丢失过零信号 */
      {
        BSP_LedSetState(BSP_LED_0, false);
        BSP_LedToggle(BSP_LED_1);                             /* LED1快速闪烁报警（提示电机物理堵转或负载过重失步） */
      }

      /* 按VOFA+ FireWater纯文本逗号分隔协议，通过DMA异步发送5通道实时波形数据：
       * 通道1: 机械转速(RPM) | 通道2: 目标CCR(0~4200) | 通道3: 状态机阶段(0~4) | 通道4: 故障码(0~2) | 通道5: PH10~12原始电平(0~7) */
      Usart1Printf("%ld,%d,%d,%d,%d\r\n",
                   (long)i32SpeedRpm,
                   (unsigned int)u16CcrCycle,
                   (unsigned int)eSlState,
                   (unsigned int)eSlFault,
                   (unsigned int)SL_DrvReadZeroRaw());
    }

    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitStruct structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 8;
  RCC_OscInitStruct.PLL.PLLN = 336;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 7;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

/**
 * @brief   TIM5 通道1 输出比较中断回调函数（最高抢占优先级0：20us无感过零检测与换相调度）
 * @details 保持 TIM5->CNT 1MHz(1us) 自由运行计数不被清零，每次触发后将 CCR1 向后推移 20us；
 *          内含防滞后回卷保护，避免长临界区或调试断点后 CCR1 落后于 CNT 导致等待溢出。
 * @caller  由 stm32f4xx_it.c 中的 TIM5_IRQHandler() 调用 HAL_TIM_IRQHandler() 自动清标志后回调至此。
 * @role    以全系统最高抢占优先级(0)提供精确的50kHz(20us)控制时基，驱动无感过零检测与六步换相。
 * @param   htim: 触发输出比较中断的HAL定时器句柄指针
 * @retval  无
 */
void HAL_TIM_OC_DelayElapsedCallback(TIM_HandleTypeDef *htim)
{
  if ((htim->Instance == TIM5) && (htim->Channel == HAL_TIM_ACTIVE_CHANNEL_1)) /* 确认是TIM5通道1触发 */
  {
    uint32_t u32Now  = TIM5->CNT;                                                       /* 读取当前1us硬件计数值 */
    uint32_t u32Next = __HAL_TIM_GET_COMPARE(&htim5, TIM_CHANNEL_1) + SL_CTRL_TICK_US;  /* 计算下一个20us比较点 */
    if ((int32_t)(u32Now - u32Next) >= 0)                                               /* 防滞后保护：若已超过目标点 */
    {
      u32Next = u32Now + SL_CTRL_TICK_US;                                               /* 立即重新对齐至当前时刻+20us */
    }
    __HAL_TIM_SET_COMPARE(&htim5, TIM_CHANNEL_1, u32Next);                              /* 写入CCR1锁定下一次中断时刻 */

    BLDC_CtrlOnTim5OcIsr();                                                             /* 执行20us无感过零检测与六步换相 */
  }
}

/**
 * @brief   HAL库定时器周期更新中断统一回调函数（专职调度TIM6 1ms任务）
 * @details 当为 TIM6 时，以 1kHz (1ms周期) 调用 BLDC_CtrlOnTim6UpdateIsr()，执行闭环目标占空比斜坡
 *          平滑跟踪（防电流阶跃失步）以及500ms无换相停转转速清零看门狗。
 * @caller  由 stm32f4xx_it.c 中的 TIM6_DAC_IRQHandler() 调用 HAL_TIM_IRQHandler() 自动清标志后回调至此。
 * @role    调度慢速辅助控制任务（占空比斜坡与看门狗），与高频TIM5换相中断解耦。
 * @param   htim: 触发周期更新中断的HAL定时器句柄指针
 * @retval  无
 */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  if (htim->Instance == TIM6)      /* 判断是否为TIM6(1kHz/1ms)基本定时器更新中断 */
  {
    BLDC_CtrlOnTim6UpdateIsr();    /* 执行闭环CCR斜坡平滑调速与停转超时看门狗 */
  }
}

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */


