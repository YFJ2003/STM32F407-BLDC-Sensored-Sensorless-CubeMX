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

#include "bsp_key_led.h" /* 引入板载独立按键扫描与LED状态指示灯驱动接口 */
#include "bsp_usart1.h"  /* 引入串口1格式化打印函数 Usart1Printf()，用于VOFA+波形遥测发送 */

#include "get_adc.h" /* 引入高精度三相电流、母线电压与板载温度ADC驱动模块接口 */

#include "my_get_hall.h"     /* 引入霍尔消抖检测与TIM5测速驱动模块接口 */
#include "my_bldc_control.h" /* 引入精简差量换相BLDC六步换相驱动模块接口 */

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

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

/* USER CODE END 0 */

/**
 * @brief  The application entry point.
 * @retval int
 */
int main(void)
{

  /* USER CODE BEGIN 1 */
  BldcDir_e eMotorDir = BLDC_DIR_CW;  /* 定义并初始化电机旋转方向变量：默认顺时针正转 (CW) */
  uint8_t u8DutyCycle = 0U;           /* 定义并初始化目标PWM占空比（DUTY）变量：默认0%安全停机，按KEY1每次+10%启动 */
  uint16_t u16CcrCycle = 0U;          /* 定义并初始化目标PWM比较值（CCR）变量：默认0安全停机，按KEY1每次+10%启动 */
  BspKeyVal_e eKeyVal = BSP_KEY_NONE; /* 定义按键扫描返回值缓存变量 */

  int32_t i32SpeedRpm = 0; /* 缓存电机实时滤波机械转速 (单位：RPM) */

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

  BSP_USART1_Init(); /* 初始化串口1底层发送支撑 */
  BSP_KeyLedInit();  /* 初始化板载独立按键与状态指示LED引脚 */

  BLDC_CtrlInit(); /* 初始化BLDC换相控制模块（内部自动执行ADC静态零偏标定与定时器启动） */

  /*电机软起动（当初占空比或者CCR不为0时，提前打开通道，准备开始旋转）*/
  if (u8DutyCycle > 0U) /* 判断上电初始占空比设定值是否大于0 */
  {
    BLDC_CtrlStart(eMotorDir, u8DutyCycle); /* 若大于0则执行预充电并软启动电机 */
  }
  else
  {
    BLDC_CtrlStop(); /* 若为0则保持全关断安全停机状态 */
  }

  BSP_Led_Task_Display(100); /* 上电成功后LED0/LED1闪烁提示（表示程序正常运行） */

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {

    // /* 1. 独立按键扫描处理（单次触发模式，内置消抖防连发） */
    // eKeyVal = BSP_KeyScanPolling(BSP_KEY_MODE_SINGLE); /* 轮询检测KEY0/KEY1/KEY2按键按下事件 */

    // if (eKeyVal == BSP_KEY0_PRES) /* 若检测到KEY0按下：执行正反转方向切换 */
    // {
    //   eMotorDir = (eMotorDir == BLDC_DIR_CW) ? BLDC_DIR_CCW : BLDC_DIR_CW; /* 翻转目标旋转方向枚举 */
    //   BSP_LedSetState(BSP_LED_0, eMotorDir == BLDC_DIR_CW);                /* 正转时LED0亮，反转时LED0灭 */
    //   BSP_LedSetState(BSP_LED_1, eMotorDir == BLDC_DIR_CCW);               /* 反转时LED1亮，正转时LED1灭 */
    //   BLDC_CtrlSetDirection(eMotorDir);                                    /* 调用驱动层执行安全死区换向 */
    // }
    // else if (eKeyVal == BSP_KEY1_PRES) /* 若检测到KEY1按下：目标占空比递增10%（上限90%） */
    // {
    //   if (u8DutyCycle == 0U) /* 若当前处于0%停机状态 */
    //   {
    //     u8DutyCycle = 10U;                      /* 设定起步目标占空比为10% */
    //     BLDC_CtrlStart(eMotorDir, u8DutyCycle); /* 调用启动接口执行芯片复位、2ms自举预充电与软启动 */
    //   }
    //   else /* 若电机已在运行中 */
    //   {
    //     u8DutyCycle = (u8DutyCycle <= 80U) ? (u8DutyCycle + 10U) : 90U; /* 每次加10%，最高限幅90% */
    //     BLDC_CtrlSetDutyPercent(u8DutyCycle);                           /* 更新目标占空比，由TIM6斜坡平滑加速 */
    //   }
    // }
    // else if (eKeyVal == BSP_KEY2_PRES) /* 若检测到KEY2按下：目标占空比递减10%，降至0%安全停机 */
    // {
    //   if (u8DutyCycle > 10U) /* 若当前占空比高于10% */
    //   {
    //     u8DutyCycle -= 10U;                   /* 目标占空比减10% */
    //     BLDC_CtrlSetDutyPercent(u8DutyCycle); /* 更新目标占空比，由TIM6斜坡平滑减速 */
    //   }
    //   else /* 若当前占空比<=10%，再减即归零 */
    //   {
    //     u8DutyCycle = 0U; /* 占空比清零 */
    //     BLDC_CtrlStop();  /* 立即紧急停机并拉低PF10禁用驱动芯片 */
    //   }
    // }

    /* 1. 独立按键扫描处理（单次触发模式，内置消抖防连发） */
    eKeyVal = BSP_KeyScanPolling(BSP_KEY_MODE_SINGLE); /* 轮询检测KEY0/KEY1/KEY2按键按下事件 */

    if (eKeyVal == BSP_KEY0_PRES) /* 若检测到KEY0按下：执行正反转方向切换 */
    {
      eMotorDir = (eMotorDir == BLDC_DIR_CW) ? BLDC_DIR_CCW : BLDC_DIR_CW; /* 翻转目标旋转方向枚举 */
      BSP_LedSetState(BSP_LED_0, eMotorDir == BLDC_DIR_CW);                /* 正转时LED0亮，反转时LED0灭 */
      BSP_LedSetState(BSP_LED_1, eMotorDir == BLDC_DIR_CCW);               /* 反转时LED1亮，正转时LED1灭 */
      BLDC_CtrlSetDirection(eMotorDir);                                    /* 调用驱动层执行安全死区换向 */
    }
    else if (eKeyVal == BSP_KEY1_PRES) /* 若检测到KEY1按下：目标比较值CCR递增420（+10%，上限4200） */
    {
      if (u16CcrCycle == 0U) /* 若当前处于CCR=0停机状态 */
      {
        u16CcrCycle = 420U;                  /* 设定起步比较值为420（对应4200周期下的10%占空比） */
        BLDC_CtrlStart(eMotorDir, 0U);       /* 先执行PF10使能复位、2ms自举预充电、置位RUN状态及首步换相 */
        BLDC_CtrlSetCcrPercent(u16CcrCycle); /* 立即将当前导通相TIM1比较值CCR刷新为420 */
      }
      else /* 若电机已在运行中 */
      {
        u16CcrCycle = (u16CcrCycle <= 3780U) ? (u16CcrCycle + 420U) : 4200U; /* 每次加420，最高限幅4200（对应100%） */
        BLDC_CtrlSetCcrPercent(u16CcrCycle);                                 /* 立即刷新当前导通相CCR硬件寄存器 */
      }
    }
    else if (eKeyVal == BSP_KEY2_PRES) /* 若检测到KEY2按下：目标比较值CCR递减420（-10%），降至0安全停机 */
    {
      if (u16CcrCycle > 420U) /* 若当前比较值高于单步步进值420 */
      {
        u16CcrCycle -= 420U;                 /* 目标比较值减420 */
        BLDC_CtrlSetCcrPercent(u16CcrCycle); /* 立即刷新当前导通相CCR硬件寄存器 */
      }
      else /* 若当前比较值<=420，再减即归零 */
      {
        u16CcrCycle = 0U; /* 比较值清零 */
        BLDC_CtrlStop();  /* 立即紧急停机、关断全部功率桥臂并拉低PF10禁用驱动芯片 */
      }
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
   * in the RCC_OscInitTypeDef structure.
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
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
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

/* ==================== 底层硬件中断回调统一路由 ==================== */

/**
 * @brief  定时器输入捕获中断回调函数：响应TIM5霍尔边沿跳变并触发实时换相
 * @note   【代码用处】筛选来自TIM5的输入捕获中断，调用 BLDC_CtrlOnHallEdgeIsr() 执行实时霍尔消抖、
 *         转速解算及15us死区差量换相，是电机正常运转的最高实时性换相入口。
 *         【应该在哪使用】由HAL库底层中断服务程序 TIM5_IRQHandler() -> HAL_TIM_IRQHandler() 自动回调。
 * @param  htim: 触发捕获中断的定时器句柄指针
 * @retval 无
 */
void HAL_TIM_IC_CaptureCallback(TIM_HandleTypeDef *htim)
{
  if (htim->Instance == TIM5) /* 确认中断源为挂载霍尔传感器的TIM5定时器 */
  {
    BLDC_CtrlOnHallEdgeIsr(); /* 执行实时霍尔边沿检测与差量安全换相 */
  }
}

/**
 * @brief  定时器周期更新中断回调函数：调度TIM6 1ms系统周期任务
 * @note   【代码用处】筛选来自TIM6的1ms周期溢出中断，调用 BLDC_CtrlOnTim6UpdateIsr() 执行占空比
 *         软启动斜坡、低速兜底换相、500ms停转看门狗及ADC2母线电压/NTC温度解算。
 *         【应该在哪使用】由HAL库底层中断服务程序 TIM6_DAC_IRQHandler() -> HAL_TIM_IRQHandler() 自动回调。
 * @param  htim: 触发周期更新中断的定时器句柄指针
 * @retval 无
 */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  if (htim->Instance == TIM6) /* 确认中断源为1ms周期控制定时器TIM6 */
  {
    BLDC_CtrlOnTim6UpdateIsr(); /* 执行1ms周期控制与采样后台任务 */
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
