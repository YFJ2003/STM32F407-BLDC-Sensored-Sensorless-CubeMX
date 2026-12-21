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
#include "my_bldc_control.h" /* 引入差量六步换相、15us硬件死区保护及解耦定时器中断调度的电机转动控制接口 */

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

/* 921600bps下单帧10通道FireWater字符串(约66字节)物理传输耗时约716us，设750us均匀节拍实现满带宽零丢帧 */
#define VOFA_FIREWATER_TX_US  (750UL)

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
  BldcDir_e eMotorDir = BLDC_DIR_CW;  /* 电机目标旋转方向：默认顺时针正转 (BLDC_DIR_CW) */
  uint8_t u8DutyCycle = 0U;           /* 上电初始占空比百分比：设为0%确保上电默认安全停机，不自动旋转 */
  uint16_t u16CcrCycle = 0U;          /* 本地记录的闭环目标PWM比较值(0~4200)：0表示停机，按KEY1按步长递增 */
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
  MX_ADC1_Init();
  MX_ADC2_Init();
  MX_USART1_UART_Init();
  /* USER CODE BEGIN 2 */

  BSP_USART1_Init(); /* 初始化串口1 DMA环形发送缓冲区与底层硬件支撑 */
  BSP_KeyLedInit();  /* 初始化KEY0~KEY2输入引脚与LED0/LED1状态指示灯输出引脚 */

  /* 1. 启动TIM1/TIM5/TIM6外设并确保功率桥臂全关断 */
  BLDC_CtrlInit();

  /* 2. 在功率桥全关断静态条件下完成256点Q8零偏标定，并启动ADC1注入中断与ADC2规则组DMA */
  ADC_DrvInit();

  /* 上电初始安全检查：默认 u8DutyCycle == 0U，保持全桥关断等待按下KEY1启动 */
  if (u8DutyCycle > 0U)
  {
    BLDC_CtrlStart(eMotorDir, u8DutyCycle);
  }
  else
  {
    BLDC_CtrlStop();
  }

  BSP_Led_Task_Display(100);                             /* 上电自检完成：LED0与LED1同步闪烁100ms提示系统就绪 */
  BSP_LedSetState(BSP_LED_0, eMotorDir == BLDC_DIR_CW);  /* 点亮LED0表示当前预设方向为顺时针正转 (CW) */
  BSP_LedSetState(BSP_LED_1, eMotorDir == BLDC_DIR_CCW); /* 熄灭LED1（逆时针反转时点亮LED1） */

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {

    /* 0. 故障停机状态同步：若底层电机模块因开环锁相超时或闭环堵转主动紧急停机，同步清零本地CCR记录 */
    if ((!BLDC_CtrlIsRunning()) && (u16CcrCycle != 0U))
    {
      u16CcrCycle = 0U;
    }

    /* 1. 独立按键扫描处理（BSP_KEY_MODE_SINGLE：单次触发模式，内置20ms消抖且长按不连发） */
    eKeyVal = BSP_KeyScanPolling(BSP_KEY_MODE_SINGLE);

    if (eKeyVal == BSP_KEY0_PRES)      /* KEY0按下：切换电机旋转方向 (CW <-> CCW) */
    {
      eMotorDir = (eMotorDir == BLDC_DIR_CW) ? BLDC_DIR_CCW : BLDC_DIR_CW;
      BSP_LedSetState(BSP_LED_0, eMotorDir == BLDC_DIR_CW);
      BSP_LedSetState(BSP_LED_1, eMotorDir == BLDC_DIR_CCW);
      BLDC_CtrlSetDirection(eMotorDir);
    }
    else if (eKeyVal == BSP_KEY1_PRES) /* KEY1按下：停机状态下启动电机；运行状态下目标CCR递增10%(+420) */
    {
      if ((u16CcrCycle == 0U) || (!BLDC_CtrlIsRunning()))
      {
        if (u16CcrCycle == 0U)
        {
          u16CcrCycle = BLDC_CCR_START;
        }
        BLDC_CtrlStart(eMotorDir, 0U);
        BLDC_CtrlSetCcrPercent(u16CcrCycle);
      }
      else
      {
        u16CcrCycle = (u16CcrCycle <= (BLDC_PWM_MAX_CCR - BLDC_CCR_STEP))
                    ? (u16CcrCycle + BLDC_CCR_STEP)
                    : BLDC_PWM_MAX_CCR;
        BLDC_CtrlSetCcrPercent(u16CcrCycle);
      }
    }
    else if (eKeyVal == BSP_KEY2_PRES) /* KEY2按下：目标CCR递减10%(-420)，降至小于等于单步长时安全停机 */
    {
      if ((u16CcrCycle > BLDC_CCR_STEP) && BLDC_CtrlIsRunning())
      {
        u16CcrCycle -= BLDC_CCR_STEP;
        BLDC_CtrlSetCcrPercent(u16CcrCycle);
      }
      else
      {
        u16CcrCycle = 0U;
        BLDC_CtrlStop();
      }
    }

    /* 2. 以921600bps物理线速上限(750us/帧 ≈ 1333Hz)等间隔发送VOFA+遥测，避免DMA环满丢帧造成高速混叠 */
    if ((TIM5->CNT - u32LastTxUs) >= VOFA_FIREWATER_TX_US)
    {
      u32LastTxUs = TIM5->CNT;
      SlState_e eSlState = SL_DrvGetState();
      SlFault_e eSlFault = SL_DrvGetFault();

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

      /* 按 VOFA+ FireWater 协议发送10通道浮点遥测数据（全部保留两位小数）：
       * CH0: 机械转速(RPM) | CH1: 目标占空比(%) | CH2: 实际占空比(%) | CH3: Iu(mA) | CH4: Iv(mA)
       * CH5: Iw(mA)        | CH6: 母线电流Ic(mA) | CH7: 母线电压(V)   | CH8: 板载温度(°C) | CH9: 无感状态 */
      Usart1Printf("%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f\r\n",
                   (double)SL_DrvGetSpeedRpm(),
                   ((double)u16CcrCycle * 100.0) / (double)BLDC_PWM_MAX_CCR,
                   (double)BLDC_CtrlGetActiveDutyPercent(),
                   (double)GET_Iu(),
                   (double)GET_Iv(),
                   (double)GET_Iw(),
                   (double)ADC_DrvGetLoopCurrentIcmA(),
                   (double)ADC_DrvGetBusVoltageV(),
                   (double)ADC_DrvGetTempCelsius(),
                   (double)eSlState);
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
 * @brief   HAL库定时器周期更新中断统一回调函数（专职调度TIM6 1ms任务）
 */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  if (htim->Instance == TIM6)
  {
    BLDC_CtrlOnTim6UpdateIsr();
  }

  if (htim->Instance == TIM7)/*每50us一次*/
  {
/*电流闭环*/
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
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */

