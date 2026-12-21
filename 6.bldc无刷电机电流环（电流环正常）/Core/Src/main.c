/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @author         : 猴子爱编程
  * @brief          : BLDC电机单向母线电流单闭环双向调速与VOFA+遥测主程序
  * @details        : 本程序仅保留电流单闭环控制架构，主要完成以下工作：
  *                   1. 外设与闭环初始化：初始化 TIM1/TIM5/TIM6/TIM7 及 ADC1/ADC2，
  *                      上电一次性使能电流闭环与功率驱动桥臂（初始目标电流为 0mA）；
  *                   2. 按键双向调流：KEY0一键设目标电流为 0mA 停机，KEY1步进 +100mA，
  *                      KEY2步进 -100mA，根据目标电流正负号自动切换正转(CW)/反转(CCW)；
  *                   3. 上位机遥测：通过 USART1(921600bps) DMA循环发送9通道JustFloat数据。
  * @note           : 编码格式：UTF-8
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
#include <math.h>            /* 引入 fabsf() 单精度浮点绝对值函数 */
#include "bsp_key_led.h"     /* 板载独立按键扫描与状态LED指示灯驱动 */
#include "bsp_usart1.h"      /* 串口1 DMA环形发送缓冲区及VOFA+ JustFloat协议封装 */
#include "get_adc.h"         /* ADC1注入组三相电流波谷采样与ADC2母线电压/温度采样 */
#include "my_get_hall.h"     /* 霍尔信号消抖与TIM5捕获周期实时转速解算 */
#include "my_bldc_control.h" /* BLDC六步差量换相、自举预充电与全桥MOS管开关控制 */
#include "My_Current_Loop.h" /* 单向母线回路位置式PI电流闭环控制器模块 */
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define TARGET_CURR_LIMIT_MA   1500.0f  /*!< 有符号目标电流幅值上限：±1500mA (1.5A)，与电流环初始化量程一致 */
#define TARGET_CURR_STEP_MA    100.0f   /*!< 按键单次触发增减的目标电流步长：100mA */
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
static CurrentLoop_Ctx_t s_tCurrLoop;               /*!< 电流闭环PI控制器运行上下文实例 */
static float             s_fTargetMa = 0.0f;        /*!< 有符号目标母线电流(mA)：>0正转CW，<0反转CCW，0停机 */
static BldcDir_e         s_eDir      = BLDC_DIR_CW; /*!< 当前电机旋转方向，用于检测正反转跨零切换 */
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
static float xainfu(float fVal, float fMin, float fMax);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
/**
  * @brief  浮点数双向区间限幅函数
  * @param  fVal: 待限幅的输入值
  * @param  fMin: 允许的最小下限值
  * @param  fMax: 允许的最大上限值
  * @retval 限制在 [fMin, fMax] 范围内的结果
  */
static float xainfu(float fVal, float fMin, float fMax)
{
    if (fVal > fMax)
    {
        return fMax;
    }
    if (fVal < fMin)
    {
        return fMin;
    }
    return fVal;
}
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{
  /* USER CODE BEGIN 1 */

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
  /* 1. 初始化串口1（921600bps DMA通道）与板载按键/LED引脚 */
  BSP_USART1_Init();
  BSP_KeyLedInit();

  /* 2. 初始化电流闭环控制器（采样周期50us、PWM满量程周期值、最大目标电流限幅1500mA）
   *    并配置斜坡速率（0.5mA/50us）与直通滤波（1.0f），最后一次性使能电流闭环 */
  CurrentLoop_Init(&s_tCurrLoop, 0.00005f, (uint16_t)BLDC_PWM_PERIOD_TICKS, TARGET_CURR_LIMIT_MA);
  CurrentLoop_ConfigFilterAndRamp(&s_tCurrLoop, 0.5f, 1.0f);
  CurrentLoop_SetEnable(&s_tCurrLoop, true);

  /* 3. 初始化BLDC底层驱动，并以0占空比预充电启动桥臂（默认正转CW，目标电流0mA保持静止） */
  BLDC_CtrlInit();
  BLDC_CtrlStart(s_eDir, 0U);

  /* 4. 上电LED自检闪烁100ms，随后点亮LED0(红)、熄灭LED1(绿)指示进入电流闭环模式 */
  BSP_Led_Task_Display(100);
  BSP_Led01_Set(true, false);
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* 1. 独立按键单次触发扫描（不支持连按，每按一次仅触发一步）：
     *    - KEY0：目标电流归 0 mA（CurrentLoop_Update 内部自动清零PID并输出 CCR = 0）
     *    - KEY1：目标电流 +100 mA（限幅 ±1500mA，正负号自动切换正反转）
     *    - KEY2：目标电流 -100 mA（限幅 ±1500mA，正负号自动切换正反转） */
    BspKeyVal_e eKey = BSP_KeyScanPolling(BSP_KEY_MODE_SINGLE);

    if (eKey == BSP_KEY0_PRES)
    {
        s_fTargetMa = 0.0f;
        CurrentLoop_SetTargetMa(&s_tCurrLoop, 0.0f);
    }
    else if (eKey == BSP_KEY1_PRES)
    {
        s_fTargetMa = xainfu(s_fTargetMa + TARGET_CURR_STEP_MA, -TARGET_CURR_LIMIT_MA, TARGET_CURR_LIMIT_MA);
        BldcDir_e eNewDir = (s_fTargetMa >= 0.0f) ? BLDC_DIR_CW : BLDC_DIR_CCW;
        if (eNewDir != s_eDir)
        {
            s_eDir = eNewDir;
            BLDC_CtrlSetDirection(s_eDir);
        }
        CurrentLoop_SetTargetMa(&s_tCurrLoop, fabsf(s_fTargetMa));
    }
    else if (eKey == BSP_KEY2_PRES)
    {
        s_fTargetMa = xainfu(s_fTargetMa - TARGET_CURR_STEP_MA, -TARGET_CURR_LIMIT_MA, TARGET_CURR_LIMIT_MA);
        BldcDir_e eNewDir = (s_fTargetMa >= 0.0f) ? BLDC_DIR_CW : BLDC_DIR_CCW;
        if (eNewDir != s_eDir)
        {
            s_eDir = eNewDir;
            BLDC_CtrlSetDirection(s_eDir);
        }
        CurrentLoop_SetTargetMa(&s_tCurrLoop, fabsf(s_fTargetMa));
    }

    /* 2. 打包发送 VOFA+ JustFloat 协议 9通道实时遥测数据（DMA非阻塞发送） */
    USART1_SendVofaBldcData(0L,                           /* ch0: 目标转速 (无速度外环，固定输出 0) */
                            HALL_DrvGetSpeedRpm(),        /* ch1: 霍尔测得的实际机械转速 (RPM) */
                            s_fTargetMa,                  /* ch2: 有符号目标母线电流 (mA，>0正转，<0反转) */
                            ADC_DrvGetLoopCurrentIcmA(),  /* ch3: 实测母线回路电流 Ic (mA) */
                            GET_Iu(),                     /* ch4: U相实测相电流 Iu (mA) */
                            GET_Iv(),                     /* ch5: V相实测相电流 Iv (mA) */
                            GET_Iw(),                     /* ch6: W相实测相电流 Iw (mA) */
                            ADC_DrvGetBusVoltagemV(),     /* ch7: 电源母线实时电压 (mV) */
                            ADC_DrvGetTempCelsius());     /* ch8: 功率板NTC实时温度 (°C) */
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
/**
  * @brief  定时器输入捕获中断回调函数
  * @note   响应 TIM5 三路霍尔传感器任意边沿跳变，立即执行六步换相并更新转速周期计数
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
  * @note   - TIM7 (50us / 20kHz)：电流内环核心中断，读取母线电流Ic并执行位置式PI解算，输出新CCR
  *         - TIM6 (1ms / 1kHz)  ：后台安全看门狗（堵转/停转超时归零）及ADC2母线电压/温度采样
  * @param  htim: 触发周期更新中断的定时器句柄指针
  * @retval 无
  */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM7)
    {
        if (CurrentLoop_IsEnabled(&s_tCurrLoop))
        {
            uint16_t u16Ccr = CurrentLoop_Update(&s_tCurrLoop, (float)ADC_DrvGetLoopCurrentIcmA());
            BLDC_CtrlSetCcr(u16Ccr);
        }
    }
    else if (htim->Instance == TIM6)
    {
        BLDC_CtrlOnTim6UpdateIsr();
    }
}

/**
  * @brief  ADC注入组转换完成中断回调函数
  * @note   由 TIM1 中心对齐PWM波谷触发 ADC1 注入采样，完成三相相电流与母线回路电流解算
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

