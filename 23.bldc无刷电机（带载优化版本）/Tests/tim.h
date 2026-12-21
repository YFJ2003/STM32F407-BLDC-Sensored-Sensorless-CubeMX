/* PC-only STM32 register stubs. This directory is outside both MCU include paths. */
#ifndef TEST_TIM_H
#define TEST_TIM_H
#include <stdint.h>
#include <stdbool.h>
typedef struct
{
    uint32_t CNT, CCR1, CCR2, CCR3, CCR4, ARR;
} Timer;
typedef struct
{
    uint32_t BSRR, ODR, IDR;
} Port;
typedef struct
{
    uint32_t SR, CR2, JSQR, JDR1, JDR2, JDR3;
} Adc;
extern Port portB, sd, zc;
extern Timer pwm, clockUs;
extern Adc ain;
#define TIM1                            (&pwm)
#define TIM5                            (&clockUs)
#define ADC1                            (&ain)
#define GPIOB                           (&portB)
#define PM1_PWM_UL_Pin                  0x2000U
#define PM1_PWM_VL_Pin                  0x4000U
#define PM1_PWM_WL_Pin                  0x8000U
#define PM1_CTRL_SD_Pin                 0x400U
#define PM1_CTRL_SD_GPIO_Port           (&sd)
#define PM1_ZEROU_GPIO_Port             (&zc)
#define PM1_ZEROU_Pin                   0x400U
#define PM1_ZEROV_Pin                   0x800U
#define PM1_ZEROW_Pin                   0x1000U
#define __get_PRIMASK()                 0U
#define __disable_irq()                 ((void)0)
#define __set_PRIMASK(mask)             ((void)(mask))
#define HAL_OK                          0
#define HAL_GetTick()                   (clockUs.CNT / 1000U)
#define HAL_Delay(ms)                   ((void)(ms))
#define HAL_TIM_Base_Start(...)         HAL_OK
#define HAL_TIM_PWM_Start(...)          HAL_OK
#define HAL_TIM_OC_Start_IT(...)        HAL_OK
#define HAL_TIM_Base_Start_IT(...)      HAL_OK
#define __HAL_TIM_CLEAR_FLAG(...)       ((void)0)
#define HAL_ADCEx_InjectedStart_IT(...) HAL_OK
#define HAL_ADC_Start_DMA(...)          HAL_OK
#define __HAL_DMA_DISABLE_IT(...)       ((void)0)
#define __HAL_ADC_ENABLE(...)           ((void)0)
#define __HAL_ADC_CLEAR_FLAG(...)       ((void)0)
#define ADC_CR2_JEXTEN                  1U
#define ADC_CR2_JEXTSEL                 2U
#define ADC_CR2_JSWSTART                4U
#define ADC_SR_JEOC                     1U
#define MODIFY_REG(reg, mask, val)      ((reg) = ((reg) & ~(mask)) | (val))
#endif
