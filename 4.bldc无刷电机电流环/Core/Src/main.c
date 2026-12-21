/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @author         : 猴子爱编程
  * @brief          : BLDC双模式(开环CCR/电流闭环PI)双向调速与VOFA+ 9通道遥测主程序
  * @note           : 编码格式：UTF-8（USART1波特率921600bps；TIM7 50us中断执行电流环；TIM6 1ms后台监控）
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
#include "get_adc.h"         /* 引入高精度三相电流、母线电压与板载温度ADC驱动模块接口 */
#include "my_get_hall.h"     /* 引入霍尔消抖检测与TIM5全工况无延迟测速驱动模块接口 */
#include "my_bldc_control.h" /* 引入差量换相与CCR立即生效BLDC六步换相驱动模块接口 */
#include "My_Current_Loop.h" /* 引入低耦合单向母线回路电流闭环控制模块接口 */
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
/* 系统运行控制模式枚举 */
typedef enum
{
  CTRL_MODE_OPEN_LOOP    = 0U, /*!< 开环模式：按键直接调节有符号PWM比较值 CCR（LED0灭，LED1亮） */
  CTRL_MODE_CURRENT_LOOP = 1U  /*!< 电流环模式：按键调节有符号目标电流 mA，TIM7闭环输出CCR（LED1灭，LED0亮） */
} CtrlMode_e;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* 开环模式参数宏 */
#define OPEN_LOOP_MAX_CCR           4200L    /*!< 开环模式最大PWM比较值幅值（对应100%占空比） */
#define OPEN_LOOP_CCR_STEP          420L     /*!< 开环模式 KEY1/KEY2 每次增减的CCR步进值（10%占空比） */

/* 电流闭环模式参数宏 */
#define CURR_LOOP_PERIOD_SEC        0.00005f /*!< 电流环控制周期：50us (0.00005s，与TIM7中断周期严格一致) */
#define CURR_LOOP_MAX_TARGET_MA     3000.0f  /*!< 电流环模式允许设定的最大目标电流幅值：3000mA (3.0A) */
#define CURR_LOOP_KEY_STEP_MA       200.0f   /*!< 电流环模式 KEY1/KEY2 每次增减的目标电流步进值：200mA */
#define CURR_LOOP_RAMP_50US_MA      0.5f     /*!< 50us周期下的目标电流斜坡步长：0.5mA/拍（等效 10A/s 平滑爬升） */
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
static CurrentLoop_Ctx_t s_tCurrLoop; /* 定义电流闭环控制器运行上下文静态实例 */
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
static void App_ApplyOpenLoopCcr(int32_t i32SignedCcr, BldcDir_e *peCurDir, bool *pbOpenLoopRunning);
static void App_ApplyCurrentLoopTarget(float fSignedTargetMa, BldcDir_e *peCurDir);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/**
  * @brief  开环模式下应用有符号目标 CCR（>0正转，<0反转，==0停机）
  * @param  i32SignedCcr:       有符号目标CCR (-4200 ~ +4200)
  * @param  peCurDir:           指向当前电机运行方向变量的指针
  * @param  pbOpenLoopRunning:  指向开环运行状态标志的指针
  * @retval 无
  */
static void App_ApplyOpenLoopCcr(int32_t i32SignedCcr, BldcDir_e *peCurDir, bool *pbOpenLoopRunning)
{
  if (i32SignedCcr == 0L)
  {
    /* CCR归零：立即关断功率桥臂并置位停机状态 */
    BLDC_CtrlStop();
    *pbOpenLoopRunning = false;
    return;
  }

  BldcDir_e eTargetDir = (i32SignedCcr > 0L) ? BLDC_DIR_CW : BLDC_DIR_CCW;
  uint16_t  u16AbsCcr  = (uint16_t)((i32SignedCcr > 0L) ? i32SignedCcr : -i32SignedCcr);

  if (!(*pbOpenLoopRunning))
  {
    /* 从停机状态首次启动：执行IR2110使能与2ms自举预充电，再写入目标CCR */
    *peCurDir = eTargetDir;
    BLDC_CtrlStart(eTargetDir, 0U);
    BLDC_CtrlSetCcr(u16AbsCcr);
    *pbOpenLoopRunning = true;
  }
  else
  {
    /* 已在运行中：若方向发生跨零翻转则先执行安全死区换向，再更新CCR */
    if (*peCurDir != eTargetDir)
    {
      *peCurDir = eTargetDir;
      BLDC_CtrlSetDirection(eTargetDir);
    }
    BLDC_CtrlSetCcr(u16AbsCcr);
  }
}

/**
  * @brief  电流闭环模式下应用有符号目标电流（>0正转，<0反转，==0停机）
  * @param  fSignedTargetMa: 有符号目标母线回路电流 (-3000.0f ~ +3000.0f mA)
  * @param  peCurDir:        指向当前电机运行方向变量的指针
  * @retval 无
  */
static void App_ApplyCurrentLoopTarget(float fSignedTargetMa, BldcDir_e *peCurDir)
{
  /* 目标电流接近0（绝对值小于1mA视为0）：先关闭电流环防止TIM7写入CCR，再停机 */
  if ((fSignedTargetMa > -1.0f) && (fSignedTargetMa < 1.0f))
  {
    CurrentLoop_SetEnable(&s_tCurrLoop, false);
    CurrentLoop_ClearFault(&s_tCurrLoop);
    BLDC_CtrlStop();
    return;
  }

  BldcDir_e eTargetDir   = (fSignedTargetMa > 0.0f) ? BLDC_DIR_CW : BLDC_DIR_CCW;
  float     fAbsTargetMa = (fSignedTargetMa > 0.0f) ? fSignedTargetMa : -fSignedTargetMa;

  if (!CurrentLoop_IsEnabled(&s_tCurrLoop))
  {
    /* 从停机状态首次启动：先完成硬件自举预充电，再设定目标电流并使能50us电流环 */
    *peCurDir = eTargetDir;
    CurrentLoop_ClearFault(&s_tCurrLoop);
    BLDC_CtrlStart(eTargetDir, 0U);
    CurrentLoop_SetTargetMa(&s_tCurrLoop, fAbsTargetMa);
    CurrentLoop_SetEnable(&s_tCurrLoop, true);
  }
  else
  {
    /* 已在电流闭环运行中：若跨零换向则先临时失能复位积分，完成死区换向后再重新使能 */
    if (*peCurDir != eTargetDir)
    {
      CurrentLoop_SetEnable(&s_tCurrLoop, false);
      *peCurDir = eTargetDir;
      BLDC_CtrlSetDirection(eTargetDir);
      CurrentLoop_SetTargetMa(&s_tCurrLoop, fAbsTargetMa);
      CurrentLoop_SetEnable(&s_tCurrLoop, true);
    }
    else
    {
      CurrentLoop_SetTargetMa(&s_tCurrLoop, fAbsTargetMa);
    }
  }
}

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */
  CtrlMode_e  eCtrlMode         = CTRL_MODE_OPEN_LOOP; /* 上电默认进入开环模式 */
  BldcDir_e   eMotorDir         = BLDC_DIR_CW;         /* 缓存电机当前旋转方向：默认顺时针正转 (CW) */
  int32_t     i32OpenLoopCcr    = 0L;                  /* 开环模式有符号目标CCR (>0正转, <0反转, 0停机) */
  bool        bOpenLoopRunning  = false;               /* 开环模式功率桥臂运行状态标志 */
  float       fTargetCurrMa     = 0.0f;                /* 电流环模式有符号目标电流 (>0正转, <0反转, 0停机) */
  BspKeyVal_e eKeyVal           = BSP_KEY_NONE;        /* 缓存独立按键扫描返回值 */
  int32_t     i32TargetSpeedRpm = 0;                   /* 缓存目标转速 (RPM，当前无速度环固定为0) */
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

  /* 1. 先初始化电流闭环控制器（50us控制周期, 最大CCR=4200, 最大目标电流=3000mA），早于TIM7中断就绪 */
  CurrentLoop_Init(&s_tCurrLoop,
                   CURR_LOOP_PERIOD_SEC,
                   (uint16_t)BLDC_PWM_PERIOD_TICKS,
                   CURR_LOOP_MAX_TARGET_MA);
  CurrentLoop_ConfigFilterAndRamp(&s_tCurrLoop, CURR_LOOP_RAMP_50US_MA, 1.0f);

  /* 2. 再初始化BLDC控制模块（内部已完成安全停机、TIM5/ADC校准及TIM1/TIM6/TIM7启动） */
  BLDC_CtrlInit();

  BSP_Led_Task_Display(100); /* 上电自检LED闪烁提示 */

  /* 3. 上电默认进入开环模式：LED0灭，LED1亮 */
  eCtrlMode = CTRL_MODE_OPEN_LOOP;
  BSP_LedSetState(BSP_LED_0, false); /* LED0灭 */
  BSP_LedSetState(BSP_LED_1, true);  /* LED1亮 */
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* 0. 软件过流故障安全联动：若电流环触发软件过流锁存，立即同步关断功率级并清零设定值 */
    if (CurrentLoop_IsFault(&s_tCurrLoop) && (fTargetCurrMa != 0.0f))
    {
      fTargetCurrMa = 0.0f;
      BLDC_CtrlStop();
    }

    /* 1. 独立按键单次扫描处理 */
    eKeyVal = BSP_KeyScanPolling(BSP_KEY_MODE_SINGLE);

    if (eKeyVal == BSP_KEY0_PRES)
    {
      /* ========== KEY0按下：停止电机 -> 延迟300ms -> 切换开环/电流环模式 ========== */
      CurrentLoop_SetEnable(&s_tCurrLoop, false); /* 先关闭电流环，防止TIM7继续写入CCR */
      CurrentLoop_ClearFault(&s_tCurrLoop);       /* 清除历史过流标志 */
      BLDC_CtrlStop();                            /* 立即关断全桥MOS管并拉低驱动使能脚 */

      bOpenLoopRunning = false;                   /* 复位开环运行状态 */
      i32OpenLoopCcr   = 0L;                      /* 清零开环CCR设定值 */
      fTargetCurrMa    = 0.0f;                    /* 清零电流环目标电流设定值 */

      HAL_Delay(300U);                            /* 电机停转后延迟300ms等待完全静止 */

      if (eCtrlMode == CTRL_MODE_OPEN_LOOP)
      {
        /* 切入电流环模式：LED1灭，LED0亮 */
        eCtrlMode = CTRL_MODE_CURRENT_LOOP;
        BSP_LedSetState(BSP_LED_1, false);
        BSP_LedSetState(BSP_LED_0, true);
      }
      else
      {
        /* 切回开环模式：LED0灭，LED1亮 */
        eCtrlMode = CTRL_MODE_OPEN_LOOP;
        BSP_LedSetState(BSP_LED_0, false);
        BSP_LedSetState(BSP_LED_1, true);
      }
    }
    else if (eKeyVal == BSP_KEY1_PRES)
    {
      /* ========== KEY1按下：当前模式给定值正向递增（>0正转） ========== */
      if (eCtrlMode == CTRL_MODE_OPEN_LOOP)
      {
        i32OpenLoopCcr += OPEN_LOOP_CCR_STEP;
        if (i32OpenLoopCcr > OPEN_LOOP_MAX_CCR)
        {
          i32OpenLoopCcr = OPEN_LOOP_MAX_CCR;
        }
        App_ApplyOpenLoopCcr(i32OpenLoopCcr, &eMotorDir, &bOpenLoopRunning);
      }
      else
      {
        fTargetCurrMa += CURR_LOOP_KEY_STEP_MA;
        if (fTargetCurrMa > CURR_LOOP_MAX_TARGET_MA)
        {
          fTargetCurrMa = CURR_LOOP_MAX_TARGET_MA;
        }
        App_ApplyCurrentLoopTarget(fTargetCurrMa, &eMotorDir);
      }
    }
    else if (eKeyVal == BSP_KEY2_PRES)
    {
      /* ========== KEY2按下：当前模式给定值负向递减（<0反转） ========== */
      if (eCtrlMode == CTRL_MODE_OPEN_LOOP)
      {
        i32OpenLoopCcr -= OPEN_LOOP_CCR_STEP;
        if (i32OpenLoopCcr < -OPEN_LOOP_MAX_CCR)
        {
          i32OpenLoopCcr = -OPEN_LOOP_MAX_CCR;
        }
        App_ApplyOpenLoopCcr(i32OpenLoopCcr, &eMotorDir, &bOpenLoopRunning);
      }
      else
      {
        fTargetCurrMa -= CURR_LOOP_KEY_STEP_MA;
        if (fTargetCurrMa < -CURR_LOOP_MAX_TARGET_MA)
        {
          fTargetCurrMa = -CURR_LOOP_MAX_TARGET_MA;
        }
        App_ApplyCurrentLoopTarget(fTargetCurrMa, &eMotorDir);
      }
    }

    /* 2. 发送 VOFA+ JustFloat 9通道遥测数据 */
    USART1_SendVofaBldcData(i32TargetSpeedRpm,           /* ch0: 目标速度 (RPM) */
                            HALL_DrvGetSpeedRpm(),       /* ch1: 实际速度 (RPM) */
                            fTargetCurrMa,               /* ch2: 目标电流 (mA，>0正转，<0反转) */
                            ADC_DrvGetLoopCurrentIcmA(), /* ch3: 实际电流 Ic (mA) */
                            GET_Iu(),                    /* ch4: Iu 相电流 (mA) */
                            GET_Iv(),                    /* ch5: Iv 相电流 (mA) */
                            GET_Iw(),                    /* ch6: Iw 相电流 (mA) */
                            ADC_DrvGetBusVoltagemV(),    /* ch7: 母线电压 (mV) */
                            ADC_DrvGetTempCelsius());    /* ch8: 实际温度 (°C) */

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
  * @note   - TIM7 (50μs)：电流环使能时执行闭环PI输出CCR；速度环预留200μs分频
  *         - TIM6 (1ms) ：停转看门狗 + ADC2母线电压/温度更新
  * @param  htim: 触发周期更新中断的定时器句柄指针
  * @retval 无
  */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM7)          /* 50μs：电流环 + 速度环 */
    {
        /* ===== 电流环：每 50μs 执行一次（仅在电流闭环模式下使能运行） ===== */
        if (CurrentLoop_IsEnabled(&s_tCurrLoop))
        {
            float    fMeasIcMa = (float)ADC_DrvGetLoopCurrentIcmA();
            uint16_t u16NewCcr = CurrentLoop_Update(&s_tCurrLoop, fMeasIcMa);
            BLDC_CtrlSetCcr(u16NewCcr);
        }

        /* ===== 速度环：每 4 次 = 200μs 执行一次（预留占位） ===== */
        static uint8_t u8SpeedDiv = 0U;
        if (++u8SpeedDiv >= 4U)
        {
            u8SpeedDiv = 0U;
            // SpeedLoop_Task();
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
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */

