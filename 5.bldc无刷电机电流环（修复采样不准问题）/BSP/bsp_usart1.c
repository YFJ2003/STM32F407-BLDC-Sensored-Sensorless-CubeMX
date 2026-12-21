#include "bsp_usart1.h"
#include <stdio.h>
#include <stdarg.h>
#include <string.h>
#include <stdlib.h>

/* 外部引用的 CubeMX 自动生成的 USART1 句柄 */
extern UART_HandleTypeDef huart1;

/* ---------------- 接收相关缓冲区与环形队列 ---------------- */
static uint8_t s_rx_dma_buf[USART1_RX_DMA_SIZE];

static uint8_t  s_rx_queue[USART1_RX_QUEUE_SIZE];
static volatile uint16_t s_rx_queue_head = 0;
static volatile uint16_t s_rx_queue_tail = 0;

/* ---------------- 发送相关缓冲区与环形队列 ---------------- */
static uint8_t  s_tx_queue[USART1_TX_DMA_SIZE];
static volatile uint16_t s_tx_queue_head = 0;
static volatile uint16_t s_tx_queue_tail = 0;
static volatile uint8_t  s_tx_dma_busy   = 0;
static volatile uint16_t s_tx_dma_len    = 0;

/* 目标值变量 */
static float s_target_val = 0.0f;

/* ---------------- 内部私有辅助函数 ---------------- */

/**
 * @brief 计算发送环形队列当前空闲字节数（需在临界区内调用）
 */
static inline uint16_t USART1_Tx_GetFreeSpace_Internal(void)
{
    uint16_t used = (s_tx_queue_head >= s_tx_queue_tail)
                    ? (uint16_t)(s_tx_queue_head - s_tx_queue_tail)
                    : (uint16_t)(USART1_TX_DMA_SIZE - s_tx_queue_tail + s_tx_queue_head);
    return (uint16_t)((USART1_TX_DMA_SIZE - 1U) - used);
}

/**
 * @brief 内部非阻塞启动 DMA 发送
 * @note  调用前应确保处于原子操作或无需竞态防护的上下文
 */
static void USART1_DMA_Tx_Start_Internal(void)
{
    if (s_tx_dma_busy)
    {
        return;
    }

    if (s_tx_queue_head == s_tx_queue_tail)
    {
        return; // 队列为空
    }

    uint16_t send_len = 0;
    if (s_tx_queue_head > s_tx_queue_tail)
    {
        send_len = s_tx_queue_head - s_tx_queue_tail;
    }
    else
    {
        // 环形折返：先发 tail 到末尾这一段连续内存
        send_len = USART1_TX_DMA_SIZE - s_tx_queue_tail;
    }

    s_tx_dma_len  = send_len;
    s_tx_dma_busy = 1;
    if (HAL_UART_Transmit_DMA(&huart1, &s_tx_queue[s_tx_queue_tail], send_len) != HAL_OK)
    {
        s_tx_dma_busy = 0;
        s_tx_dma_len  = 0;
    }
}

/* ---------------- 公共接口函数 ---------------- */

/**
 * @brief 硬件与 DMA 接收初始化（非阻塞启动）
 */
void BSP_USART1_Init(void)
{
    s_rx_queue_head = 0;
    s_rx_queue_tail = 0;
    s_tx_queue_head = 0;
    s_tx_queue_tail = 0;
    s_tx_dma_busy   = 0;
    s_tx_dma_len    = 0;

    // 采用 HAL 扩展的变长接收接口（触发 IDLE 时会产生回调）
    HAL_UARTEx_ReceiveToIdle_DMA(&huart1, s_rx_dma_buf, USART1_RX_DMA_SIZE);

    // 禁用半传输中断（HT），只保留完全接收或 IDLE 空闲帧中断，避免重复拆包
    __HAL_DMA_DISABLE_IT(huart1.hdmarx, DMA_IT_HT);
}

/**
 * @brief 非阻塞原始字节流整包入队发送（保证整帧原子写入，不产生半包错位）
 * @param pData: 待发送字节缓冲区指针
 * @param u16Len: 待发送字节长度
 * @retval bool: true-整包成功入队; false-队列剩余空间不足，整包丢弃
 */
bool USART1_SendRawBytes(const uint8_t *pData, uint16_t u16Len)
{
    if ((pData == NULL) || (u16Len == 0U))
    {
        return false;
    }

    uint32_t primask = __get_PRIMASK();
    __disable_irq();

    if (USART1_Tx_GetFreeSpace_Internal() < u16Len)
    {
        __set_PRIMASK(primask);
        return false;
    }

    for (uint16_t i = 0U; i < u16Len; i++)
    {
        s_tx_queue[s_tx_queue_head] = pData[i];
        s_tx_queue_head = (uint16_t)((s_tx_queue_head + 1U) % USART1_TX_DMA_SIZE);
    }

    if (!s_tx_dma_busy)
    {
        USART1_DMA_Tx_Start_Internal();
    }

    __set_PRIMASK(primask);
    return true;
}

/**
 * @brief 发送通用多通道 VOFA+ JustFloat 原始浮点数据帧
 * @note  协议格式：[ch0_float(4B) ... chN_float(4B)] + 帧尾 {0x00, 0x00, 0x80, 0x7F}
 * @param pfChannels: 浮点通道数组指针
 * @param u8ChCount: 通道数量 (1 ~ VOFA_JUSTFLOAT_MAX_CH)
 * @retval bool: true-发送入队成功; false-参数非法或队列满
 */
bool USART1_SendJustFloat(const float *pfChannels, uint8_t u8ChCount)
{
    if ((pfChannels == NULL) || (u8ChCount == 0U) || (u8ChCount > VOFA_JUSTFLOAT_MAX_CH))
    {
        return false;
    }

    uint8_t  au8FrameBuf[(VOFA_JUSTFLOAT_MAX_CH * sizeof(float)) + 4U];
    uint16_t u16PayloadBytes = (uint16_t)u8ChCount * (uint16_t)sizeof(float);

    /* STM32F407 为小端架构，直接按字节拷贝 IEEE-754 单精度原始二进制数据 */
    memcpy(au8FrameBuf, pfChannels, u16PayloadBytes);

    /* 追加 VOFA+ JustFloat 协议标准 4 字节帧尾标识 */
    au8FrameBuf[u16PayloadBytes + 0U] = 0x00U;
    au8FrameBuf[u16PayloadBytes + 1U] = 0x00U;
    au8FrameBuf[u16PayloadBytes + 2U] = 0x80U;
    au8FrameBuf[u16PayloadBytes + 3U] = 0x7FU;

    return USART1_SendRawBytes(au8FrameBuf, (uint16_t)(u16PayloadBytes + 4U));
}

/**
 * @brief 发送 BLDC 9通道闭环遥测原始浮点数据至 VOFA+ (JustFloat 引擎)
 * @note  通道映射顺序：
 *        ch0: 目标速度 (RPM，当前无速度环固定为 0)
 *        ch1: 实际速度 (RPM)
 *        ch2: 目标电流 (mA)
 *        ch3: 实际电流 Ic (mA)
 *        ch4: Iu 相电流 (mA)
 *        ch5: Iv 相电流 (mA)
 *        ch6: Iw 相电流 (mA)
 *        ch7: 母线电压 Vbus (V，由 mV 换算为原始浮点伏特值)
 *        ch8: 实际温度 Temp (°C，原始单精度浮点摄氏度)
 */
void USART1_SendVofaBldcData(int32_t  i32TargetSpeedRpm,
                             int32_t  i32ActualSpeedRpm,
                             float    fTargetIc_mA,
                             int32_t  i32ActualIc_mA,
                             int32_t  i32Iu_mA,
                             int32_t  i32Iv_mA,
                             int32_t  i32Iw_mA,
                             uint32_t u32Vbus_mV,
                             float    fTemp_DegC)
{
    float afChannels[9];

    afChannels[0] = (float)i32TargetSpeedRpm;
    afChannels[1] = (float)i32ActualSpeedRpm;
    afChannels[2] = fTargetIc_mA;
    afChannels[3] = (float)i32ActualIc_mA;
    afChannels[4] = (float)i32Iu_mA;
    afChannels[5] = (float)i32Iv_mA;
    afChannels[6] = (float)i32Iw_mA;
    afChannels[7] = (float)u32Vbus_mV * 0.001f;
    afChannels[8] = fTemp_DegC;

    (void)USART1_SendJustFloat(afChannels, 9U);
}

/**
 * @brief 非阻塞格式化发送（纯内存操作，写入队列后立即返回）
 */
void Usart1Printf(const char *format, ...)
{
    char tmp_buf[256];
    va_list args;
    va_start(args, format);
    int len = vsnprintf(tmp_buf, sizeof(tmp_buf), format, args);
    va_end(args);

    if (len <= 0)
    {
        return;
    }

    (void)USART1_SendRawBytes((const uint8_t *)tmp_buf, (uint16_t)len);
}

/**
 * @brief 非阻塞接收数据处理任务（可在 while(1) 或 OS 任务中轮询调用）
 */
void USART1_Receive_Data_Proc(void)
{
    static uint8_t line_buf[64];
    static uint16_t line_idx = 0;

    // 从非阻塞软件队列中逐字节取出数据
    while (s_rx_queue_tail != s_rx_queue_head)
    {
        uint8_t byte = s_rx_queue[s_rx_queue_tail];
        s_rx_queue_tail = (s_rx_queue_tail + 1) % USART1_RX_QUEUE_SIZE;

        if (byte == '\r' || byte == '\n')
        {
            if (line_idx > 0)
            {
                line_buf[line_idx] = '\0';

                // 指令解析协议
                if (line_buf[0] == '+')
                {
                    s_target_val += USART1_TARGET_STEP;
                }
                else if (line_buf[0] == '-')
                {
                    s_target_val -= USART1_TARGET_STEP;
                }
                else if (strncmp((char *)line_buf, "SET=", 4) == 0)
                {
                    s_target_val = (float)strtod((char *)&line_buf[4], NULL);
                }

                // 限幅约束
                if (s_target_val > USART1_TARGET_MAX)
                {
                    s_target_val = USART1_TARGET_MAX;
                }
                if (s_target_val < USART1_TARGET_MIN)
                {
                    s_target_val = USART1_TARGET_MIN;
                }

                Usart1Printf("ACK: Target=%.2f\r\n", s_target_val);
                line_idx = 0;
            }
        }
        else
        {
            if (line_idx < (sizeof(line_buf) - 1))
            {
                line_buf[line_idx++] = byte;
            }
            else
            {
                line_idx = 0; // 溢出重置
            }
        }
    }
}

/* ---------------- HAL 库非阻塞中断回调实现 ---------------- */

/**
 * @brief DMA 变长接收/空闲中断完成回调（HAL 自动调用）
 */
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
    if (huart->Instance == USART1)
    {
        // 将 DMA 接收缓冲区的新数据快速推入软件环形队列
        for (uint16_t i = 0; i < Size; i++)
        {
            uint16_t next_head = (s_rx_queue_head + 1) % USART1_RX_QUEUE_SIZE;
            if (next_head != s_rx_queue_tail)
            {
                s_rx_queue[s_rx_queue_head] = s_rx_dma_buf[i];
                s_rx_queue_head = next_head;
            }
        }

        // 重新开启下一轮非阻塞 DMA 接收
        HAL_UARTEx_ReceiveToIdle_DMA(&huart1, s_rx_dma_buf, USART1_RX_DMA_SIZE);
        __HAL_DMA_DISABLE_IT(huart1.hdmarx, DMA_IT_HT);
    }
}

/**
 * @brief DMA 发送完成中断回调（HAL 自动调用）
 */
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1)
    {
        // 按本次实际启动 DMA 时的长度推进 tail，避免发送期间新入队数据被误跳过
        s_tx_queue_tail = (uint16_t)((s_tx_queue_tail + s_tx_dma_len) % USART1_TX_DMA_SIZE);
        s_tx_dma_len    = 0;
        s_tx_dma_busy   = 0;

        // 如果发送队列还有剩余数据（如折返段或新追加的数据），接力启动发送
        if (s_tx_queue_head != s_tx_queue_tail)
        {
            USART1_DMA_Tx_Start_Internal();
        }
    }
}

/**
 * @brief 串口硬件错误恢复回调（溢出/帧错误时自动复位接收）
 */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1)
    {
        // 清除错误标志位
        __HAL_UART_CLEAR_PEFLAG(huart);
        __HAL_UART_CLEAR_FEFLAG(huart);
        __HAL_UART_CLEAR_NEFLAG(huart);
        __HAL_UART_CLEAR_OREFLAG(huart);

        // 重启 DMA 接收
        HAL_UARTEx_ReceiveToIdle_DMA(&huart1, s_rx_dma_buf, USART1_RX_DMA_SIZE);
        __HAL_DMA_DISABLE_IT(huart1.hdmarx, DMA_IT_HT);
    }
}



