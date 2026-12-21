/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : 主程序入口（按键交互、LED状态指示与 VOFA+ 全速高精度波形遥测）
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
#include "bsp_key_led.h"
#include "bsp_usart1.h"
#include "my_bldc_control.h"
#include "get_adc.h"
#include <stdio.h>
#include <string.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
/**
 * @brief 单拍原子采样快照结构体（保证同一帧内 9 个通道严格对齐同一控制节拍）
 */
typedef struct
{
    uint32_t adcTickUs; /*!< 本帧对应的 ADC 有效采样时间戳 [us] */
    float dutyPct;      /*!< 当前 PWM 占空比 [%] */
    uint32_t targetRpm; /*!< 目标转速 [RPM] */
    float rampedRpm;    /*!< 斜坡规划转速 [RPM] */
    float speedRpm;     /*!< 实测机械转速 [RPM] */
    float targetMa;     /*!< 目标母线电流 [mA] */
    int32_t loopIcMa;   /*!< 滤波后导通相电流幅值 [mA] */
    int32_t iuMa;       /*!< U 相实际重构电流 [mA]（带正负号） */
    int32_t ivMa;       /*!< V 相实际重构电流 [mA]（带正负号） */
    int32_t iwMa;       /*!< W 相实际重构电流 [mA]（带正负号） */
} VofaSample_t;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/**
 * @brief VOFA+ 协议模式选择：
 *        0: FireWater 文本协议（兼容当前配置，921600bps 下全速约 2.3~2.8 kHz）
 *        1: JustFloat 二进制协议（需在 VOFA+ 切换引擎，配合高波特率可跑满 20 kHz 每拍打印）
 */
#define VOFA_USE_JUSTFLOAT_BIN  0U

#define VOFA_IDLE_TX_US         5000U   /*!< 电机停机空闲时的遥测刷新间隔 [us] (200Hz) */
#define VOFA_FAULT_TX_US        20000U  /*!< 故障锁存后 33 通道完整诊断帧间隔 [us] (50Hz) */
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN PV */
#if VOFA_USE_JUSTFLOAT_BIN
/* JustFloat 9通道二进制发送缓冲区（9 * 4字节 float + 4字节帧尾 = 40字节） */
static uint8_t s_jfTxBuf[40];
#endif
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/**
 * @brief  按键扫描与电机启停/调速/换向控制
 * @note   KEY0: 切换旋转方向（支持运行中无感自动卸荷换向）
 *         KEY1: 停机时按首档启动；运行中按步长递增目标转速
 *         KEY2: 故障时清除故障锁存；运行中逐档减速直至停机
 */
static void HandleKey(SlDir_e *dir)
{
    BspKeyVal_e key = BSP_KeyScanPolling();
    uint32_t rpm    = BLDC_CtrlGetTargetSpeedRpm();

    if (BLDC_CtrlFault() != BLDC_FAULT_NONE)
    {
        if (key == BSP_KEY2_PRES)
        {
            BLDC_CtrlClearFaults();
        }
        return;
    }

    switch (key)
    {
        case BSP_KEY0_PRES:
            *dir = (*dir == SL_DIR_CW) ? SL_DIR_CCW : SL_DIR_CW;
            BLDC_CtrlSetDirection(*dir);
            break;

        case BSP_KEY1_PRES:
            if (!BLDC_CtrlIsRunning())
            {
                BLDC_CtrlStart(*dir, BLDC_SPEED_STEP_RPM);
            }
            else
            {
                BLDC_CtrlSetTargetSpeedRpm(rpm + BLDC_SPEED_STEP_RPM);
            }
            break;

        case BSP_KEY2_PRES:
            if ((rpm <= BLDC_SPEED_STEP_RPM) || (SL_DrvStatus()->state != SL_STATE_CLOSED_LOOP))
            {
                BLDC_CtrlStop();
            }
            else
            {
                BLDC_CtrlSetTargetSpeedRpm(rpm - BLDC_SPEED_STEP_RPM);
            }
            break;

        default:
            break;
    }
}

/**
 * @brief  刷新板载 LED 方向与运行/故障闪烁状态
 */
static void UpdateLedStatus(SlDir_e dir)
{
    const volatile SlStatus_t *st = SL_DrvStatus();
    bool blink = ((HAL_GetTick() / LED_HALF_PERIOD_MS) & 1U) != 0U;

    if (BLDC_CtrlFault() != BLDC_FAULT_NONE)
    {
        BSP_Led01_Set(blink, blink);
    }
    else
    {
        bool show = (st->state == SL_STATE_IDLE) || (st->state == SL_STATE_CLOSED_LOOP) || blink;
        BSP_Led01_Set(show && (dir == SL_DIR_CW), show && (dir == SL_DIR_CCW));
    }
}

/**
 * @brief  关中断采集单拍原子快照，杜绝跨换相扇区导致各通道时间不对齐
 */
static void CaptureVofaSample(VofaSample_t *out)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    out->adcTickUs = ADC_DrvLastValidUs();
    out->dutyPct   = BLDC_CtrlGetActiveDutyPercent();
    out->targetRpm = BLDC_CtrlGetTargetSpeedRpm();
    out->rampedRpm = BLDC_CtrlGetRampedSpeedRpm();
    out->speedRpm  = SL_DrvStatus()->speedRpm;
    out->targetMa  = BLDC_CtrlGetTargetCurrentMa();
    out->loopIcMa  = ADC_DrvGetLoopCurrentIcmA();
    out->iuMa      = GET_Iu();
    out->ivMa      = GET_Iv();
    out->iwMa      = GET_Iw();
    __set_PRIMASK(mask);
}

/**
 * @brief  全速发送单帧高速波形数据（I0..I8）
 * @note   I0: 占空比[%]  I1: 目标转速  I2: 斜坡转速  I3: 实测转速
 *         I4: 目标电流     I5: 导通相电流幅值  I6..I8: 真实带符号三相电流 (Iu, Iv, Iw)
 */
static void ReportFastWaveform(const VofaSample_t *smp)
{
#if VOFA_USE_JUSTFLOAT_BIN
    float ch[9];
    ch[0] = smp->dutyPct;
    ch[1] = (float)smp->targetRpm;
    ch[2] = smp->rampedRpm;
    ch[3] = smp->speedRpm;
    ch[4] = smp->targetMa;
    ch[5] = (float)smp->loopIcMa;
    ch[6] = (float)smp->iuMa;
    ch[7] = (float)smp->ivMa;
    ch[8] = (float)smp->iwMa;

    memcpy(s_jfTxBuf, ch, sizeof(ch));
    s_jfTxBuf[36] = 0x00U;
    s_jfTxBuf[37] = 0x00U;
    s_jfTxBuf[38] = 0x80U;
    s_jfTxBuf[39] = 0x7FU;

    if (huart1.hdmatx != NULL)
    {
        HAL_UART_Transmit_DMA(&huart1, s_jfTxBuf, sizeof(s_jfTxBuf));
    }
    else
    {
        HAL_UART_Transmit(&huart1, s_jfTxBuf, sizeof(s_jfTxBuf), 5U);
    }
#else
    /* 纯整数定点格式化 FireWater 帧，避开软件浮点 printf 开销，缩短帧长提升物理帧率 */
    uint32_t dutyX10  = (smp->dutyPct > 0.0f) ? (uint32_t)(smp->dutyPct * 10.0f + 0.5f) : 0U;
    uint32_t rampU32  = (smp->rampedRpm > 0.0f) ? (uint32_t)(smp->rampedRpm + 0.5f) : 0U;
    uint32_t spdU32   = (smp->speedRpm > 0.0f) ? (uint32_t)(smp->speedRpm + 0.5f) : 0U;
    int32_t tgtMaI32  = (smp->targetMa >= 0.0f) ? (int32_t)(smp->targetMa + 0.5f) : (int32_t)(smp->targetMa - 0.5f);

    Usart1Printf("%lu.%lu,%lu,%lu,%lu,%ld,%ld,%ld,%ld,%ld\n",
                 (unsigned long)(dutyX10 / 10U),
                 (unsigned long)(dutyX10 % 10U),
                 (unsigned long)smp->targetRpm,
                 (unsigned long)rampU32,
                 (unsigned long)spdU32,
                 (long)tgtMaI32,
                 (long)smp->loopIcMa,
                labs((long)smp->iuMa),
                labs ((long)smp->ivMa),
                 labs((long)smp->iwMa));
#endif
}

/**
 * @brief  故障锁定后发送 33 通道完整冻结诊断快照（I0..I32）
 */
static void ReportFaultSnapshot(void)
{
    BldcSnapshot_t s;
    BLDC_CtrlReadSnapshot(&s);

    Usart1Printf("%.2f,%lu,%.1f,%.1f,%.1f,%ld,%ld,%ld,%ld,%.2f,%.1f,"
                 "%u,%u,%u,%u,%u,%u,%u,%u,",
                 (double)BLDC_CtrlGetActiveDutyPercent(),
                 (unsigned long)BLDC_CtrlGetTargetSpeedRpm(),
                 (double)BLDC_CtrlGetRampedSpeedRpm(),
                 (double)SL_DrvStatus()->speedRpm,
                 (double)BLDC_CtrlGetTargetCurrentMa(),
                 (long)ADC_DrvGetLoopCurrentIcmA(),
                 (long)GET_Iu(),
                 (long)GET_Iv(),
                 (long)GET_Iw(),
                 (double)ADC_DrvGetBusVoltageV(),
                 (double)ADC_DrvGetTempCelsius(),
                 (s.fault != BLDC_FAULT_NONE) ? (unsigned)s.fault : (unsigned)s.motion.state,
                 (unsigned)s.motion.state,
                 (unsigned)s.motion.step,
                 (unsigned)s.motion.direction,
                 (unsigned)s.requested,
                 (unsigned)s.raw,
                 (unsigned)s.motion.lockEdges,
                 (unsigned)s.motion.misses);

    Usart1Printf("%lu,%ld,%.1f,%.2f,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu\n",
                 (unsigned long)s.motion.stepUs,
                 (long)s.currentMa,
                 (double)s.motion.speedRpm,
                 (double)s.dutyCcr * 100.0 / (double)(TIM1->ARR + 1U),
                 (unsigned long)s.stateMs,
                 (unsigned long)s.timeMs,
                 (unsigned long)s.motion.phasePct,
                 (unsigned long)s.motion.boostMa,
                 (unsigned long)s.targetRpm,
                 (unsigned long)s.activeStep,
                 (unsigned long)s.motion.toggleMask,
                 (unsigned long)s.motion.validEdges,
                 (unsigned long)s.motion.lastResult,
                 (unsigned long)s.motion.pullCount);
}
/* USER CODE END 0 */

/**
  * @brief  应用程序主入口
  * @retval int
  */
int main(void)
{
  /* USER CODE BEGIN 1 */
  SlDir_e dir            = SL_DIR_CW;
  uint32_t lastSentAdcUs = 0U;
  uint32_t lastMiscTxUs  = 0U;
  /* USER CODE END 1 */

  HAL_Init();
  SystemClock_Config();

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
  BLDC_CtrlInit();
  lastSentAdcUs = ADC_DrvLastValidUs();
  lastMiscTxUs  = TIM5->CNT;
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    uint32_t nowUs = TIM5->CNT;

    /* 1. 按键交互与 LED 状态刷新 */
    HandleKey(&dir);
    UpdateLedStatus(dir);

    /* 2. 串口硬件就绪检查：确保上一帧彻底发完再推下一帧，杜绝丢字节错位 */
    if (huart1.gState == HAL_UART_STATE_READY)
    {
      if (BLDC_CtrlFault() != BLDC_FAULT_NONE)
      {
        /* 故障锁存状态：低频输出 33 通道完整诊断现场 */
        if ((uint32_t)(nowUs - lastMiscTxUs) >= VOFA_FAULT_TX_US)
        {
          ReportFaultSnapshot();
          lastMiscTxUs = TIM5->CNT;
        }
      }
      else if (BLDC_CtrlIsRunning())
      {
        /* 运行状态：只要 ADC 采集到新采样点且串口空闲，立即全速发射最新一点 */
        uint32_t latestAdcUs = ADC_DrvLastValidUs();
        if (latestAdcUs != lastSentAdcUs)
        {
          VofaSample_t smp;
          CaptureVofaSample(&smp);
          lastSentAdcUs = smp.adcTickUs;
          ReportFastWaveform(&smp);
        }
      }
      else
      {
        /* 空闲停机状态：维持 200Hz 基础刷新 */
        if ((uint32_t)(nowUs - lastMiscTxUs) >= VOFA_IDLE_TX_US)
        {
          VofaSample_t smp;
          CaptureVofaSample(&smp);
          ReportFastWaveform(&smp);
          lastMiscTxUs = TIM5->CNT;
        }
      }
    }
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

/**
  * @brief 系统时钟配置（168MHz SYSCLK, 84MHz APB1 Timer, 168MHz APB2 Timer）
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState       = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState   = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource  = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM       = 8;
  RCC_OscInitStruct.PLL.PLLN       = 336;
  RCC_OscInitStruct.PLL.PLLP       = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ       = 7;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  RCC_ClkInitStruct.ClockType      = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK
                                     | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource   = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider  = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */
/** @brief TIM5 输出比较中断：20us 固定节拍推进无感换相状态机 */
void HAL_TIM_OC_DelayElapsedCallback(TIM_HandleTypeDef *htim)
{
    if ((htim->Instance == TIM5) && (htim->Channel == HAL_TIM_ACTIVE_CHANNEL_1))
    {
        uint32_t next = TIM5->CCR1 + SL_CTRL_TICK_US;
        uint32_t now  = TIM5->CNT;
        if ((int32_t)(next - now) <= 2)
        {
            next = now + SL_CTRL_TICK_US;
        }
        TIM5->CCR1 = next;
        BLDC_CtrlOnTim5OcIsr();
    }
}

/** @brief TIM7 (50us) 双环解算与 TIM6 (1ms) 看门狗中断 */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM7)
    {
        BLDC_CtrlOnTim7UpdateIsr();
    }
    else if (htim->Instance == TIM6)
    {
        BLDC_CtrlOnTim6UpdateIsr();
    }
}

/** @brief ADC1 注入采样完成中断 */
void HAL_ADCEx_InjectedConvCpltCallback(ADC_HandleTypeDef *hadc)
{
    if (hadc->Instance == ADC1)
    {
        ADC_DrvInjectedConvIsr();
    }
}
/* USER CODE END 4 */

/**
  * @brief  系统错误异常处理（立即硬件关断功率级）
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  __disable_irq();
  BLDC_CtrlEmergencyOff();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}

#ifdef USE_FULL_ASSERT
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  (void)file;
  (void)line;
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */

