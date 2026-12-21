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

#include "My_Sensorless.h"   /* 引入无感反电动势过零检测、三段式状态机、故障码及浮点数速度解算接口 */
#include "my_bldc_control.h" /* 引入差量六步换相、15us硬件死区保护及TIM7双闭环(速度外环+电流内环)控制接口 */

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

#define BLDC_SPEED_START_RPM  (1000.0f) /* 停机状态下首次按下KEY1启动电机时的初始目标转速 [RPM] */
#define BLDC_SPEED_STEP_RPM   (500.0f)  /* 运行中每次按下KEY1增速或KEY2减速的目标转速步进量 [RPM] */
#define BLDC_SPEED_MAX_RPM    (4500.0f) /* 按键调节允许的最大目标机械转速上限 [RPM] */

/* 921600bps下单帧12通道FireWater字符串(约82字节)物理传输耗时约890us，设1000us(1kHz)均匀节拍实现满带宽零丢帧 */
#define VOFA_FIREWATER_TX_US  (1000UL)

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
 * @details 本系统采用“前台主循环交互遥测 + 四硬件定时器 + 双ADC协同”的分层架构：
 *          1. 前台主循环 while(1)：
 *             - 同步底层保护停机状态（无感锁相失败/堵转、软件超速或软件过流停机后清零本地目标转速）；
 *             - 扫描KEY0(正反转安全切换)、KEY1(启动/目标转速+500 RPM)、KEY2(目标转速-500 RPM/减至0停机)；
 *             - 以921600bps满带宽(1000us/帧)按 VOFA+ FireWater 协议发送12通道保留两位小数的浮点遥测帧：
 *               实际占空比、目标转速、斜坡期望转速、实测机械转速、速度环给定电流、实测母线电流、
 *               U相电流、V相电流、W相电流、母线电压、温度、状态/故障码。
 *          2. TIM1 20kHz 中心对齐（纯硬件运行，关闭更新中断）：
 *             - CH1~CH3 输出三相上桥臂PWM；CH4(Pulse=60) 在波谷产生TRGO脉冲触发 ADC1 注入组对称采样。
 *          3. TIM5 1MHz(1us) 双模定时器（NVIC抢占优先级0，由 HAL_TIM_OC_DelayElapsedCallback 调度）：
 *             - TIM5->CNT 提供1us测速基准；CH1 每20us(50kHz)触发中断执行无感过零检测与六步换相。
 *          4. TIM7 20kHz(50us) 基本定时器（NVIC抢占优先级3，由 HAL_TIM_PeriodElapsedCallback 调度）：
 *             - 每4分频(200us)执行速度外环计算目标电流；每50us执行电流内环计算PWM比较值CCR。
 *          5. TIM6 1kHz(1ms) 基本定时器（NVIC抢占优先级1，由 HAL_TIM_PeriodElapsedCallback 调度）：
 *             - 执行500ms停转看门狗与 ADC2 规则组母线电压/NTC温度解算。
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
  float fTargetSpdRpm = 0.0f;         /* 本地记录的目标机械转速 [单位：RPM]，0.0f表示安全停机 */
  BspKeyVal_e eKeyVal = BSP_KEY_NONE; /* 独立按键单次扫描返回值缓存变量 */
  uint32_t u32LastTxUs = 0UL;         /* 记录上一次发送VOFA+遥测数据的TIM5微秒时间戳 [单位：us] */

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
  MX_TIM7_Init();
  MX_ADC1_Init();
  MX_ADC2_Init();
  MX_USART1_UART_Init();
  /* USER CODE BEGIN 2 */

  BSP_USART1_Init(); /* 初始化串口1 DMA环形发送缓冲区与底层硬件支撑 */
  BSP_KeyLedInit();  /* 初始化KEY0~KEY2输入引脚与LED0/LED1状态指示灯输出引脚 */

  /* 1. 启动TIM1/TIM5/TIM6/TIM7外设、初始化速度/电流双闭环控制器并确保功率桥臂全关断 */
  BLDC_CtrlInit();

  /* 2. 在功率桥全关断静态条件下完成256点Q8零偏标定，并启动ADC1注入中断与ADC2规则组DMA */
  ADC_DrvInit();

  BSP_Led_Task_Display(100);                             /* 上电自检完成：LED0与LED1同步闪烁100ms提示系统就绪 */
  BSP_LedSetState(BSP_LED_0, eMotorDir == BLDC_DIR_CW);  /* 点亮LED0表示当前预设方向为顺时针正转 (CW) */
  BSP_LedSetState(BSP_LED_1, eMotorDir == BLDC_DIR_CCW); /* 熄灭LED1（逆时针反转时点亮LED1） */

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {

    /* 0. 故障停机状态同步：若底层因无感锁相超时、堵转、超速或过流主动保护停机，同步清零本地目标转速 */
    if ((!BLDC_CtrlIsRunning()) && (fTargetSpdRpm > 0.0f))
    {
      fTargetSpdRpm = 0.0f;
    }

    /* 1. 独立按键扫描处理（BSP_KEY_MODE_SINGLE：单次触发模式，内置20ms消抖且长按不连发） */
    eKeyVal = BSP_KeyScanPolling(BSP_KEY_MODE_SINGLE);

    if (eKeyVal == BSP_KEY0_PRES)      /* KEY0按下：安全正反转切换 (CW <-> CCW) */
    {
      eMotorDir = (eMotorDir == BLDC_DIR_CW) ? BLDC_DIR_CCW : BLDC_DIR_CW;
      BSP_LedSetState(BSP_LED_0, eMotorDir == BLDC_DIR_CW);
      BSP_LedSetState(BSP_LED_1, eMotorDir == BLDC_DIR_CCW);
      BLDC_CtrlSetDirection(eMotorDir);
    }
    else if (eKeyVal == BSP_KEY1_PRES) /* KEY1按下：停机状态下启动电机；运行状态下目标转速 +500 RPM */
    {
      if ((fTargetSpdRpm <= 0.0f) || (!BLDC_CtrlIsRunning()))
      {
        fTargetSpdRpm = BLDC_SPEED_START_RPM;
        BLDC_CtrlStart(eMotorDir, fTargetSpdRpm);
      }
      else
      {
        fTargetSpdRpm += BLDC_SPEED_STEP_RPM;
        if (fTargetSpdRpm > BLDC_SPEED_MAX_RPM)
        {
          fTargetSpdRpm = BLDC_SPEED_MAX_RPM;
        }
        BLDC_CtrlSetTargetSpeedRpm(fTargetSpdRpm);
      }
    }
    else if (eKeyVal == BSP_KEY2_PRES) /* KEY2按下：目标转速 -500 RPM，降至小于等于单步长(500 RPM)时安全停机 */
    {
      if ((fTargetSpdRpm > BLDC_SPEED_STEP_RPM) && BLDC_CtrlIsRunning())
      {
        fTargetSpdRpm -= BLDC_SPEED_STEP_RPM;
        BLDC_CtrlSetTargetSpeedRpm(fTargetSpdRpm);
      }
      else
      {
        fTargetSpdRpm = 0.0f;
        BLDC_CtrlStop();
      }
    }

    /* 2. 以921600bps满带宽零丢帧节拍(1000us/帧 = 1000Hz)等间隔刷新LED与发送VOFA+浮点遥测 */
    if ((TIM5->CNT - u32LastTxUs) >= VOFA_FIREWATER_TX_US)
    {
      u32LastTxUs = TIM5->CNT;
      SlState_e eSlState = SL_DrvGetState();
      SlFault_e eSlFault = SL_DrvGetFault();
      bool      bOcFault = BLDC_CtrlIsOverCurrentFault();
      bool      bOsFault = BLDC_CtrlIsOverSpeedFault();

      if (BLDC_CtrlIsRunning())
      {
        if (eSlState == SL_STATE_CLOSED_LOOP)
        {
          BSP_LedSetState(BSP_LED_0, eMotorDir == BLDC_DIR_CW);
          BSP_LedSetState(BSP_LED_1, eMotorDir == BLDC_DIR_CCW);
        }
        else
        {
          BSP_LedToggle(BSP_LED_0);
        }
      }
      else if (bOcFault || bOsFault)
      {
        /* 软件过流或超速保护报警：LED0与LED1同步快速闪烁 */
        BSP_LedToggle(BSP_LED_0);
        BSP_LedToggle(BSP_LED_1);
      }
      else if (eSlFault == SL_FAULT_STARTUP_FAIL)
      {
        BSP_LedToggle(BSP_LED_0);
        BSP_LedSetState(BSP_LED_1, false);
      }
      else if (eSlFault == SL_FAULT_STALL)
      {
        BSP_LedSetState(BSP_LED_0, false);
        BSP_LedToggle(BSP_LED_1);
      }

      /* 按 VOFA+ FireWater 协议发送12通道浮点遥测数据（全部保留两位小数）：
       * I0: 实际占空比(%)    | I1: 目标转速(RPM)     | I2: 斜坡期望转速(RPM) | I3: 实测机械转速(RPM)
       * I4: 速度环给定电流(mA)| I5: 实测母线电流(mA)  | I6: U相电流(mA)       | I7: V相电流(mA)
       * I8: W相电流(mA)      | I9: 母线电压(V)       | I10: 板载温度(°C)     | I11: 状态/故障码(0~4正常, 88超速, 99过流) */
      double dStatusCode = bOcFault ? 99.0 : (bOsFault ? 88.0 : (double)eSlState);
      Usart1Printf("%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f\r\n",
                   (double)BLDC_CtrlGetActiveDutyPercent(),
                   (double)BLDC_CtrlGetTargetSpeedRpm(),
                   (double)BLDC_CtrlGetRampedSpeedRpm(),
                   (double)SL_DrvGetSpeedRpm(),
                   (double)BLDC_CtrlGetTargetCurrentMa(),
                   (double)ADC_DrvGetLoopCurrentIcmA(),
                   (double)GET_Iu(),
                   (double)GET_Iv(),
                   (double)GET_Iw(),
                   (double)ADC_DrvGetBusVoltageV(),
                   (double)ADC_DrvGetTempCelsius(),
                   dStatusCode);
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
 */
void HAL_TIM_OC_DelayElapsedCallback(TIM_HandleTypeDef *htim)
{
  if ((htim->Instance == TIM5) && (htim->Channel == HAL_TIM_ACTIVE_CHANNEL_1))
  {
    uint32_t u32Now  = TIM5->CNT;
    uint32_t u32Next = __HAL_TIM_GET_COMPARE(&htim5, TIM_CHANNEL_1) + SL_CTRL_TICK_US;
    if ((int32_t)(u32Now - u32Next) >= 0)
    {
      u32Next = u32Now + SL_CTRL_TICK_US;
    }
    __HAL_TIM_SET_COMPARE(&htim5, TIM_CHANNEL_1, u32Next);

    BLDC_CtrlOnTim5OcIsr();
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
        /* ===== 0. 闭环准入检查与开环切闭环首拍双环无扰预装 ===== */
        if (!BLDC_CtrlPrepareClosedLoop())
        {
            return;
        }

        SpeedLoop_Ctx_t   *ptSpeedLoop = BLDC_CtrlGetSpeedLoopCtx();
        CurrentLoop_Ctx_t *ptCurrLoop  = BLDC_CtrlGetCurrentLoopCtx();

        /* ===== 1. 速度外环：每 4 次 = 200μs 执行一次（计算并更新电流内环给定） ===== */
        static uint8_t u8SpeedDiv = 0U;
        if (++u8SpeedDiv >= 4U)
        {
            u8SpeedDiv = 0U;
            if (SpeedLoop_IsEnabled(ptSpeedLoop))
            {
                /* 1.1 同步目标转速并从无感模块获取实时机械转速 [RPM] */
                SpeedLoop_SetTargetRpm(ptSpeedLoop, BLDC_CtrlGetTargetSpeedRpm());
                float fMeasRpm      = SL_DrvGetSpeedRpm();

                /* 1.2 执行速度外环解算，输出期望母线电流 [mA] */
                float fOutCurrentMa = SpeedLoop_Update(ptSpeedLoop, fMeasRpm);

                /* 1.3 若触发软件超速保护，立即紧急停机 */
                if (SpeedLoop_IsFault(ptSpeedLoop))
                {
                    BLDC_CtrlStop();
                    return;
                }

                /* 1.4 将速度外环计算出的目标电流传递给电流内环 */
                CurrentLoop_SetTargetMa(ptCurrLoop, fOutCurrentMa);
            }
        }

        /* ===== 2. 电流内环：每 50μs 执行一次（闭环PI计算并输出PWM比较值CCR） ===== */
        if (CurrentLoop_IsEnabled(ptCurrLoop))
        {
            /* 2.1 根据实时转速无扰切换低速/高速电流环PI参数组 */
            BLDC_CtrlScheduleCurrentLoopGain(SL_DrvGetSpeedRpm());

            /* 2.2 获取最新平直母线回路电流并执行位置式PI解算，输出CCR */
            float    fMeasIcMa = (float)ADC_DrvGetLoopCurrentIcmA();
            uint16_t u16NewCcr = CurrentLoop_Update(ptCurrLoop, fMeasIcMa);

            /* 2.3 若触发软件过流保护，立即紧急停机 */
            if (CurrentLoop_IsFault(ptCurrLoop))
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
 * @brief   ADC注入组转换完成中断回调函数：触发波谷对称采样三相相电流解算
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

