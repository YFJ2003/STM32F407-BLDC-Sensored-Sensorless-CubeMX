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

#include "My_Sensorless.h"   /* 引入两对磁极无感反电动势过零检测与三段式启动模块接口 */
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
  uint8_t u8DutyCycle = 0U;           /* 定义并初始化目标PWM占空比（DUTY）变量：默认0%安全停机 */
  uint16_t u16CcrCycle = 0U;          /* 定义并初始化目标PWM比较值（CCR）变量：默认0安全停机，按KEY1每次+10%启动 */
  BspKeyVal_e eKeyVal = BSP_KEY_NONE; /* 定义按键扫描返回值缓存变量 */

  int32_t i32SpeedRpm = 0;            /* 缓存电机实时滤波机械转速 (单位：RPM) */
  uint32_t u32LastLogTick = 0UL;      /* 串口周期遥测时间戳 */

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

  BLDC_CtrlInit(); /* 初始化BLDC无感换相控制模块（内部启动TIM1 20kHz、TIM5 1us基准与TIM6 1ms中断） */

  /* 上电初始占空比检查 */
  if (u8DutyCycle > 0U)
  {
    BLDC_CtrlStart(eMotorDir, u8DutyCycle);
  }
  else
  {
    BLDC_CtrlStop();
  }

  BSP_Led_Task_Display(100); /* 上电成功后LED0/LED1闪烁提示（表示程序正常运行） */
  BSP_LedSetState(BSP_LED_0, eMotorDir == BLDC_DIR_CW);
  BSP_LedSetState(BSP_LED_1, eMotorDir == BLDC_DIR_CCW);

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* 若无感模块因堵转/启动超时主动保护停机，则同步复位本地CCR记录 */
    if ((!BLDC_CtrlIsRunning()) && (u16CcrCycle != 0U))
    {
      u16CcrCycle = 0U;
    }

    /* 1. 独立按键扫描处理（单次触发模式，内置消抖防连发） */
    eKeyVal = BSP_KeyScanPolling(BSP_KEY_MODE_SINGLE);

    if (eKeyVal == BSP_KEY0_PRES) /* KEY0按下：安全正反转切换 */
    {
      eMotorDir = (eMotorDir == BLDC_DIR_CW) ? BLDC_DIR_CCW : BLDC_DIR_CW;
      BSP_LedSetState(BSP_LED_0, eMotorDir == BLDC_DIR_CW);
      BSP_LedSetState(BSP_LED_1, eMotorDir == BLDC_DIR_CCW);
      BLDC_CtrlSetDirection(eMotorDir);
    }
    else if (eKeyVal == BSP_KEY1_PRES) /* KEY1按下：启动电机或目标CCR递增420（+10%，上限4200） */
    {
      if ((u16CcrCycle == 0U) || (!BLDC_CtrlIsRunning()))
      {
        if (u16CcrCycle == 0U)
        {
          u16CcrCycle = 420U; /* 设定起步闭环目标比较值为420（10%占空比） */
        }
        BLDC_CtrlStart(eMotorDir, 0U);       /* 预充电并启动无感三段式预定位+开环强拖 */
        BLDC_CtrlSetCcrPercent(u16CcrCycle); /* 存入闭环目标CCR，锁相切入闭环后自动平滑收敛 */
      }
      else
      {
        u16CcrCycle = (u16CcrCycle <= 3780U) ? (u16CcrCycle + 420U) : 4200U;
        BLDC_CtrlSetCcrPercent(u16CcrCycle);
      }
    }
    else if (eKeyVal == BSP_KEY2_PRES) /* KEY2按下：目标CCR递减420（-10%），降至0安全停机 */
    {
      if ((u16CcrCycle > 420U) && BLDC_CtrlIsRunning())
      {
        u16CcrCycle -= 420U;
        BLDC_CtrlSetCcrPercent(u16CcrCycle);
      }
      else
      {
        u16CcrCycle = 0U;
        BLDC_CtrlStop();
      }
    }

    /* 2. 每100ms非阻塞DMA发送VOFA+波形遥测，并用LED直观指示运行/故障状态 */
    if ((HAL_GetTick() - u32LastLogTick) >= 100UL)
    {
      u32LastLogTick = HAL_GetTick();
      i32SpeedRpm = BLDC_CtrlGetSpeedRpm();
      SlState_e eSlState = BLDC_CtrlGetSensorlessState();
      SlFault_e eSlFault = BLDC_CtrlGetFault();

      if (BLDC_CtrlIsRunning())
      {
        if (eSlState == SL_STATE_CLOSED_LOOP)
        {
          BSP_LedSetState(BSP_LED_0, eMotorDir == BLDC_DIR_CW);
          BSP_LedSetState(BSP_LED_1, eMotorDir == BLDC_DIR_CCW);
        }
        else
        {
          /* 启动/滑行阶段交替闪烁提示 */
          BSP_LedToggle(BSP_LED_0);
        }
      }
      else if (eSlFault == SL_FAULT_STARTUP_FAIL)
      {
        /* 故障码1(开环锁相失败/检查JP3是否接ZERO)：LED0快速闪烁 */
        BSP_LedToggle(BSP_LED_0);
        BSP_LedSetState(BSP_LED_1, false);
      }
      else if (eSlFault == SL_FAULT_STALL)
      {
        /* 故障码2(闭环丢步/堵转)：LED1快速闪烁 */
        BSP_LedSetState(BSP_LED_0, false);
        BSP_LedToggle(BSP_LED_1);
      }

      Usart1Printf("%ld,%u,%u,%u,0x%X\r\n",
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

/* ==================== 底层硬件中断回调统一路由 ==================== */

/**
 * @brief  定时器周期更新中断回调函数：统一调度TIM1(20kHz无感换相)与TIM6(1ms系统任务)
 * @note   由HAL库底层中断服务程序 TIM1_UP_TIM10_IRQHandler() 与 TIM6_DAC_IRQHandler() 自动回调。
 * @param  htim: 触发周期更新中断的定时器句柄指针
 * @retval 无
 */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  if (htim->Instance == TIM1) /* TIM1 20kHz(50us)中心对齐更新中断：无感三段式启动与过零换相 */
  {
    BLDC_CtrlOnTim1UpdateIsr();
  }
  else if (htim->Instance == TIM6) /* TIM6 1ms中断：闭环CCR平滑斜坡与无感停转看门狗 */
  {
    BLDC_CtrlOnTim6UpdateIsr();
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
