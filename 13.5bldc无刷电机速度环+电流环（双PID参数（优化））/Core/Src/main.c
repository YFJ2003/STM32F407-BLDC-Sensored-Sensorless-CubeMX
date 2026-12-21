/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @author         : 猴子爱编程
  * @brief          : BLDC三模式(开环CCR/电流闭环/速度-电流串级双闭环)双向调速与VOFA+遥测主程序
  * @note           : 编码格式：UTF-8（USART1波特率921600bps；TIM7 50us电流内环/200us速度外环）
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
#include "bsp_key_led.h"     /* 引入板载独立按键扫描与LED状态指示灯驱动接口 */
#include "bsp_usart1.h"      /* 引入串口1非阻塞DMA发送驱动及 USART1_SendVofaBldcData() JustFloat遥测接口 */
#include "get_adc.h"         /* 引入低延迟自适应三相电流、母线电压与板载温度ADC驱动模块接口 */
#include "my_get_hall.h"     /* 引入霍尔消抖检测与TIM5全工况无延迟测速驱动模块接口 */
#include "my_bldc_control.h" /* 引入差量换相与CCR立即生效BLDC六步换相驱动模块接口 */
#include "My_Current_Loop.h" /* 引入低耦合单向母线回路电流闭环控制模块接口 */
#include "My_Speed_Loop.h"   /* 引入低耦合电机转速闭环控制模块接口（串级双闭环外环） */
#include "Set_Mode.h"        /* 引入BLDC三模式切换与按键双向给定调节管理模块接口 */
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define VOFA_TELEMETRY_PERIOD_MS      (1UL)     /*!< VOFA+ JustFloat 遥测发送周期：1ms (1kHz) */
#define CURR_LOOP_HIGH_SPD_ENTER_RPM  (2000.0f) /*!< 电流内环切入第2套高速PI参数的转速阈值 [RPM] */
#define CURR_LOOP_HIGH_SPD_EXIT_RPM   (1800.0f) /*!< 电流内环回退第1套标准PI参数的转速阈值（200RPM滞回） [RPM] */
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
static CurrentLoop_Ctx_t s_tCurrLoop;  /*!< 定义电流内环控制器运行上下文静态实例 */
static SpeedLoop_Ctx_t   s_tSpeedLoop; /*!< 定义速度外环控制器运行上下文静态实例 */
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
  uint32_t u32LastVofaTick = 0UL; /* 上次发送VOFA+遥测的系统时间戳(ms) */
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
  MX_TIM7_Init();
  /* USER CODE BEGIN 2 */
  BSP_USART1_Init();         /* 初始化串口1 DMA环形发送队列与空闲接收支撑（921600bps） */
  BSP_KeyLedInit();          /* 初始化板载独立按键与状态指示LED引脚 */

  /* 1. 初始化三模式管理与双闭环控制器（绑定电流内环与速度外环上下文，早于TIM7中断就绪） */
  SetMode_Init(&s_tCurrLoop, &s_tSpeedLoop);

  /* 2. 初始化BLDC控制模块（内部已完成安全停机、TIM5/ADC校准及TIM1/TIM6/TIM7启动） */
  BLDC_CtrlInit();

  BSP_Led_Task_Display(100); /* 上电自检LED闪烁提示 */

  /* 3. 上电默认进入模式1（开环模式）：LED0灭，LED1亮 */
  SetMode_SwitchTo(CTRL_MODE_OPEN_LOOP, false);
  u32LastVofaTick = HAL_GetTick();
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* 1. 执行三模式管理后台任务（故障安全联锁 + KEY0循环切模 + KEY1/KEY2双向给定调节） */
    SetMode_TaskProcess();

    /* 2. 按 1ms 节拍发送 VOFA+ JustFloat 9通道遥测数据，避免主循环全速灌满DMA发送缓冲 */
    if ((HAL_GetTick() - u32LastVofaTick) >= VOFA_TELEMETRY_PERIOD_MS)
    {
      u32LastVofaTick = HAL_GetTick();

      int32_t i32VofaTargetRpm  = 0L;
      float   fVofaTargetCurrMa = 0.0f;
      SetMode_GetVofaTargets(&i32VofaTargetRpm, &fVofaTargetCurrMa);

      USART1_SendVofaBldcData(i32VofaTargetRpm,             /* ch0: 目标速度 (RPM，>0正转，<0反转) */
                              HALL_DrvGetSpeedRpm(),       /* ch1: 实际速度 (RPM) */
                              fVofaTargetCurrMa,           /* ch2: 目标电流 (mA) */
                              ADC_DrvGetLoopCurrentIcmA(), /* ch3: 实际电流 Ic (mA) */
                              GET_Iu(),                    /* ch4: Iu 相电流 (mA) */
                              GET_Iv(),                    /* ch5: Iv 相电流 (mA) */
                              GET_Iw(),                    /* ch6: Iw 相电流 (mA) */
                              ADC_DrvGetBusVoltagemV(),    /* ch7: 母线电压 (mV) */
                              ADC_DrvGetTempCelsius());    /* ch8: 实际温度 (°C) */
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

/* ==================== 底层硬件中断回调统一路由 ==================== */

/**
 * @brief  定时器输入捕获中断回调函数：响应TIM5霍尔边沿跳变并触发实时换相
 * @param  htim: 触发捕获中断的定时器句柄指针
 * @retval 无
 */
void HAL_TIM_IC_CaptureCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM5)
    {
        BLDC_CtrlOnHallEdgeIsr();
    }
}

/**
 * @brief  定时器周期更新中断回调函数
 * @note   - TIM7 (50μs)：200μs分频执行速度外环输出目标电流；50μs执行电流内环输出CCR
 *         - TIM6 (1ms) ：停转看门狗 + ADC2母线电压/温度更新
 * @param  htim: 触发周期更新中断的定时器句柄指针
 * @retval 无
 */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM7)          /* 50μs：电流内环 + 200μs速度外环 */
    {
        float fMeasRpm = HALL_DrvGetSpeedRpmF();

        /* ===== 1. 速度外环：每 4 次 = 200μs 执行一次（计算并更新电流内环给定） ===== */
        static uint8_t u8SpeedDiv = 0U;
        if (++u8SpeedDiv >= 4U)
        {
            u8SpeedDiv = 0U;
            if (SpeedLoop_IsEnabled(&s_tSpeedLoop))
            {
                /* 1.1 执行比例先行I-P速度外环解算，输出期望母线电流 [mA] */
                float fOutCurrentMa = SpeedLoop_Update(&s_tSpeedLoop, fMeasRpm);

                /* 1.2 若触发软件超速保护，立即紧急停机 */
                if (SpeedLoop_IsFault(&s_tSpeedLoop))
                {
                    BLDC_CtrlStop();
                    return;
                }

                /* 1.3 将速度外环计算出的目标电流传递给电流内环 */
                CurrentLoop_SetTargetMa(&s_tCurrLoop, fOutCurrentMa);
            }
        }

        /* ===== 2. 电流内环：每 50μs 执行一次（闭环PI计算并输出PWM比较值CCR） ===== */
        if (CurrentLoop_IsEnabled(&s_tCurrLoop))
        {
            /* 2.1 根据实时转速无扰切换低速/高速电流内环PI参数组 (2000RPM带200RPM滞回) */
            if (fMeasRpm >= CURR_LOOP_HIGH_SPD_ENTER_RPM)
            {
                CurrentLoop_SelectParamSet(&s_tCurrLoop, 2U);
            }
            else if (fMeasRpm < CURR_LOOP_HIGH_SPD_EXIT_RPM)
            {
                CurrentLoop_SelectParamSet(&s_tCurrLoop, 1U);
            }

            /* 2.2 读取低延迟平直母线回路电流并执行位置式PI解算，输出CCR */
            float    fMeasIcMa = (float)ADC_DrvGetLoopCurrentIcmA();
            uint16_t u16NewCcr = CurrentLoop_Update(&s_tCurrLoop, fMeasIcMa);

            /* 2.3 若触发软件过流保护，立即紧急停机 */
            if (CurrentLoop_IsFault(&s_tCurrLoop))
            {
                BLDC_CtrlStop();
                return;
            }

            /* 2.4 将计算得到的PWM比较值CCR写入定时器生效 */
            BLDC_CtrlSetCcr(u16NewCcr);
        }
    }
    else if (htim->Instance == TIM6)     /* 1ms：后台监控 */
    {
        BLDC_CtrlOnTim6UpdateIsr();
    }
}

/**
 * @brief  ADC注入组转换完成中断回调函数：触发波谷对称采样三相相电流解算
 * @param  hadc: 触发注入转换完成中断的ADC硬件句柄指针
 * @retval 无
 */
void HAL_ADCEx_InjectedConvCpltCallback(ADC_HandleTypeDef *hadc)
{
    if (hadc->Instance == ADC1)
    {
        ADC_DrvInjectedConvIsr();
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

