/* 板载低有效按键及指示灯，GPIO 初始化由 CubeMX 完成。 */
#ifndef BSP_KEY_LED_H
#define BSP_KEY_LED_H

#include <stdbool.h>

typedef enum
{
    BSP_KEY_NONE,
    BSP_KEY0_PRES, /* 换向 */
    BSP_KEY1_PRES, /* 启动或加速 */
    BSP_KEY2_PRES  /* 减速、停止或确认故障 */
} BspKeyVal_e;

void BSP_Led01_Set(bool led0, bool led1);
BspKeyVal_e BSP_KeyScanPolling(void);

#endif
