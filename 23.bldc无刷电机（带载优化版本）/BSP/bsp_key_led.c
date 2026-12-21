#include "bsp_key_led.h"
#include "config.h"
#include "main.h"

void BSP_Led01_Set(bool led0, bool led1)
{
    HAL_GPIO_WritePin(LED0_GPIO_Port, LED0_Pin, led0 ? GPIO_PIN_RESET : GPIO_PIN_SET);
    HAL_GPIO_WritePin(LED1_GPIO_Port, LED1_Pin, led1 ? GPIO_PIN_RESET : GPIO_PIN_SET);
}

/* 只有完整按下并稳定释放才接受下一次操作，不在主循环里阻塞延时。 */
BspKeyVal_e BSP_KeyScanPolling(void)
{
    static BspKeyVal_e candidate;
    static uint32_t changed;
    static bool armed;
    BspKeyVal_e key = BSP_KEY_NONE;
    uint32_t now    = HAL_GetTick();
    if (HAL_GPIO_ReadPin(KEY2_GPIO_Port, KEY2_Pin) == GPIO_PIN_RESET)
    {
        key = BSP_KEY2_PRES;
    }
    else if (HAL_GPIO_ReadPin(KEY0_GPIO_Port, KEY0_Pin) == GPIO_PIN_RESET)
    {
        key = BSP_KEY0_PRES;
    }
    else if (HAL_GPIO_ReadPin(KEY1_GPIO_Port, KEY1_Pin) == GPIO_PIN_RESET)
    {
        key = BSP_KEY1_PRES;
    }
    if (candidate != key)
    {
        candidate = key;
        changed   = now;
    }
    else if (now - changed >= BSP_KEY_DEBOUNCE_MS)
    {
        if (key == BSP_KEY_NONE)
        {
            armed = true;
        }
        else if (armed)
        {
            armed = false;
            return key;
        }
    }
    return BSP_KEY_NONE;
}
