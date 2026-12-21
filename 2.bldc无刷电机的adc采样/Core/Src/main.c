/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @author         : 猴子爱编程
  * @brief          : BLDC六步换相即时CCR调速与VOFA+ 2kHz高频多通道波形遥测主程序
  * @note           : 编码格式：UTF-8（USART1已配置为921600bps，适配高速方波无混叠显示）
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
#include "bsp_usart1.h"      /* 引入串口1格式化打印函数 Usart1Printf()，用于VOFA+波形遥测发送 */
#include "get_adc.h"         /* 引入高精度三相电流、母线电压与板载温度ADC驱动模块接口 */
#include "my_get_hall.h"     /* 引入霍尔消抖检测与TIM5测速驱动模块接口 */
#include "my_bldc_control.h" /* 引入差量换相与即时占空比/CCR更新BLDC六步换相驱动模块接口 */
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define VOFA_UART_BAUDRATE          921600UL /*!< VOFA+高速遥测串口波特率：921600bps（单帧35字节耗时仅0.38ms） */
#define VOFA_SAMPLE_INTERVAL_US     500UL    /*!< VOFA+数据上报周期：500us（2000Hz采样率，确保4000RPM下每脉冲5~6点） */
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
  BldcDir_e   eMotorDir        = BLDC_DIR_CW;  /* 定义并初始化电机旋转方向变量：默认顺时针正转 (CW) */
  uint16_t    u16CcrCycle      = 0U;           /* 定义并初始化目标PWM比较值(CCR)变量：默认0安全停机，范围 0 ~ 4200 */
  BspKeyVal_e eKeyVal          = BSP_KEY_NONE; /* 定义按键扫描返回值缓存变量 */
  uint32_t    u32LastPrintUs   = 0UL;          /* 定义VOFA+串口遥测上次发送的TIM5微秒时间戳 (1us基准) */

  int32_t     i32SpeedRpm      = 0;            /* 缓存电机实时滤波机械转速 (单位：RPM) */
  int32_t     i32Iu_mA         = 0;            /* 缓存U相滤波后单极性方波相电流 (单位：mA) */
  int32_t     i32Iv_mA         = 0;            /* 缓存V相滤波后单极性方波相电流 (单位：mA) */
  int32_t     i32Iw_mA         = 0;            /* 缓存W相滤波后单极性方波相电流 (单位：mA) */
  int32_t     i32Ic_mA         = 0;            /* 缓存用于电流环PID的等效反馈电流Ic (单位：mA) */
  uint32_t    u32Vbus_mV       = 0U;           /* 缓存驱动板直流母线电压 (单位：mV) */
  float       fTemp_DegC       = 25.0f;        /* 缓存功率板NTC实时摄氏温度 (单位：°C) */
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
  /* 将USART1波特率直接升级为921600bps，消除115200bps串口传输耗时(3ms)对高频波形的限制 */
  huart1.Init.BaudRate = VOFA_UART_BAUDRATE;
  (void)HAL_UART_Init(&huart1);

  BSP_USART1_Init(); /* 初始化串口1底层发送支撑 */
  BSP_KeyLedInit();  /* 初始化板载独立按键与状态指示LED引脚 */
  BLDC_CtrlInit();   /* 初始化BLDC换相控制模块（内部自动启动TIM5 1us微秒时钟、ADC校准及TIM1/TIM6） */

  /* 根据上电初始CCR设定值决定启动电机或保持全关断安全停机状态 */
  if (u16CcrCycle > 0U)
  {
    BLDC_CtrlStart(eMotorDir, 0U);       /* 执行PF10使能复位、2ms自举预充电、置位RUN状态及首步换相 */
    BLDC_CtrlSetCcrPercent(u16CcrCycle); /* 立即刷新初始比较值CCR */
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
    /* 1. 独立按键扫描处理（单次触发模式，每次循环仅调用一次防止状态被二次扫描覆盖） */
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
        BLDC_CtrlStop();  /* 立即紧急停机、关断全部功率桥臂、拉低PF10并清零测速状态 */
      }
    }

    /* 2. 每500us(2000Hz高频采样率)同步读取转速、三相单极性方波电流与平直Ic并上报VOFA+ */
    uint32_t u32NowUs = TIM5->CNT; /* 读取TIM5 32位自由运行微秒计数器 (1us/tick) */
    if ((u32NowUs - u32LastPrintUs) >= VOFA_SAMPLE_INTERVAL_US) /* 无符号减法自动处理溢出，精确每500us触发一次 */
    {
      u32LastPrintUs = u32NowUs; /* 更新上次发送微秒时间戳 */

      i32SpeedRpm = HALL_DrvGetSpeedRpm();                       /* 获取最新滤波机械转速(RPM) */
      ADC_DrvGetPhaseCurrentmA(&i32Iu_mA, &i32Iv_mA, &i32Iw_mA); /* 同步读取单极性正方波三相电流(mA，>=0) */
      i32Ic_mA    = ADC_DrvGetLoopCurrentIcmA();                 /* 同步读取与三相方波同源的平直回路电流Ic(mA，>=0) */
      u32Vbus_mV  = ADC_DrvGetBusVoltagemV();                    /* 读取滤波后的直流母线电压(mV) */
      fTemp_DegC  = ADC_DrvGetTempCelsius();                     /* 读取功率板NTC实时摄氏温度(°C) */

      /* 按VOFA+ FireWater纯文本逗号分隔协议发送8通道数据帧：
       * ch0:CCR(0~4200), ch1:RPM, ch2:Iu(mA,>=0方波), ch3:Iv(mA,>=0方波), ch4:Iw(mA,>=0方波), ch5:Ic(mA,平直线), ch6:Vbus(V), ch7:Temp(°C) */
      Usart1Printf("%u,%ld,%ld,%ld,%ld,%ld,%lu.%02lu,%.1f\r\n",
                   (unsigned int)u16CcrCycle,
                   (long)i32SpeedRpm,
                   (long)i32Iu_mA,
                   (long)i32Iv_mA,
                   (long)i32Iw_mA,
                   (long)i32Ic_mA,
                   (unsigned long)(u32Vbus_mV / 1000UL),
                   (unsigned long)((u32Vbus_mV % 1000UL) / 10UL),
                   fTemp_DegC);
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
  * @brief  定时器输入捕获中断回调函数：响应TIM5霍尔边沿跳变并触发实时换相
  * @note   【代码用处】筛选来自TIM5的输入捕获中断，调用 BLDC_CtrlOnHallEdgeIsr() 执行实时霍尔消抖、
  *         转速解算及3us死区差量换相，负责正常运转下99.99%的实时主换相。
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
  * @brief  定时器周期更新中断回调函数：调度TIM6 1ms安全守护与后台监控任务
  * @note   【代码用处】筛选来自TIM6的1ms周期溢出中断，调用 BLDC_CtrlOnTim6UpdateIsr() 执行1ms兜底
  *         防堵转换相、500ms停转看门狗以及ADC2常规采样解算任务。
  *         【应该在哪使用】由HAL库底层中断服务程序 TIM6_DAC_IRQHandler() -> HAL_TIM_IRQHandler() 自动回调。
  * @param  htim: 触发周期更新中断的定时器句柄指针
  * @retval 无
  */
// void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
// {
//     if (htim->Instance == TIM6) /* 确认中断源为1ms周期守护定时器TIM6 */
//     {
//         BLDC_CtrlOnTim6UpdateIsr(); /* 执行1ms兜底换相保护、霍尔停转看门狗与ADC2常规更新 */
//     }
// }

/**
  * @brief  ADC注入组转换完成中断回调函数：触发波谷对称采样三相相电流重构与抗凹坑滤波
  * @note   【代码用处】筛选来自ADC1的注入组转换结束中断，调用 ADC_DrvInjectedConvIsr()
  *         执行波谷锁相校验、转速自适应换相消隐、抗凹坑包络滤波及单极性三相方波重构。
  *         【应该在哪使用】由HAL库底层中断服务程序 ADC_IRQHandler() -> HAL_ADC_IRQHandler() 自动回调。
  * @param  hadc: 触发注入转换完成中断的ADC硬件句柄指针
  * @retval 无
  */
void HAL_ADCEx_InjectedConvCpltCallback(ADC_HandleTypeDef *hadc)
{
    if (hadc->Instance == ADC1) /* 确认中断源为采集三相相电流的ADC1外设 */
    {
        ADC_DrvInjectedConvIsr(); /* 执行三相电流零偏校准补偿、抗凹坑包络滤波与单极性方波重构 */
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
  __disable_irq(); /* 禁用全局中断，防止故障状态下定时器继续驱动功率管 */
  while (1)        /* 死循环驻留等待复位或调试器接入 */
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
  /* 可在此处添加串口打印错误文件名与行号的调试代码 */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */

