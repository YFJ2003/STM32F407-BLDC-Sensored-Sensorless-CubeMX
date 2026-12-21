/**
 * @file    get_adc.h
 * @brief   低侧下桥分流电阻电流、母线电压与板载温度采样接口
 */
#ifndef GET_ADC_H
#define GET_ADC_H

#include "My_Sensorless.h"
#include "config.h"
#include <stdbool.h>
#include <stdint.h>

BldcFault_e ADC_DrvInit(void);
void ADC_DrvInjectedConvIsr(void);
void ADC_DrvProcessRegularTask(void);
uint32_t ADC_DrvLastValidUs(void);
int32_t ADC_DrvGetLoopCurrentIcmA(void);
float ADC_DrvGetBusVoltageV(void);
float ADC_DrvGetTempCelsius(void);
int32_t GET_Iu(void);
int32_t GET_Iv(void);
int32_t GET_Iw(void);

#endif /* GET_ADC_H */

