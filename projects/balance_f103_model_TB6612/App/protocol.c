// VOFA+ CSV 帧实现：拼接一帧完整通道数据后一次性经 USART2 发送。
// @author hajihong
// @date 2026-11
#include "protocol.h"
#include "main.h"
#include <stdio.h>

#define PROTOCOL_MAX_CHANNELS 8U  // 与当前遥测 8 通道帧匹配

// USART2 的 PA2/PA3 已改作 TB6612 的 AIN2/BIN2；调试口已被电机占用。
extern UART_HandleTypeDef huart2;

static uint8_t protocol_initialized;   // 模块初始化标志
static uint32_t protocol_tx_error_count;  // 模块生命周期内的发送失败诊断计数

void Protocol_Init(void)
{
    protocol_initialized = 1U;
    protocol_tx_error_count = 0U;
}

// 把 count 个 int16 通道值拼成 CSV 帧（如 "123,-45\n"）经 USART2 发出
HAL_StatusTypeDef Protocol_SendChannels(const int16_t *values, uint8_t count)
{
    char frame[(PROTOCOL_MAX_CHANNELS * 7U) + 2U];   // 每通道最多 "-32768," 7 字符 + '\n' + '\0'
    size_t used = 0U;
    uint32_t timeout_ms;
    HAL_StatusTypeDef status;

    // 参数合法性检查：未初始化、空指针、零通道、超上限都拒绝
    if ((protocol_initialized == 0U) || (values == NULL) ||
        (count == 0U) || (count > PROTOCOL_MAX_CHANNELS))
    {
        return HAL_ERROR;
    }

    for (uint8_t i = 0U; i < count; i++)
    {
        // 首个通道不加前导逗号，后续用 "," 分隔
        int written = snprintf(&frame[used], sizeof(frame) - used,
                               (i == 0U) ? "%d" : ",%d", (int)values[i]);
        if ((written < 0) || ((size_t)written >= (sizeof(frame) - used)))
        {
            return HAL_ERROR;   // 格式化失败或缓冲区不足
        }
        used += (size_t)written;
    }

    frame[used++] = '\n';   // VOFA+ 以换行作为帧结束符
    // 8N1 每字节约 10 bit；115 是 115200 bit/s 换算到毫秒后的近似分母。
    timeout_ms = (uint32_t)(used * 10U / 115U) + 2U;
    if (timeout_ms < 6U) {
        // 6ms 覆盖最大 56 字节帧约 4.86ms 的线速传输时间。
        timeout_ms = 6U;
    }

    status = HAL_UART_Transmit(&huart2, (uint8_t *)frame, (uint16_t)used,
                               timeout_ms);
    if (status != HAL_OK) {
        protocol_tx_error_count++;
    }
    return status;
}

uint32_t Protocol_GetTxErrorCount(void)
{
    return protocol_tx_error_count;
}
