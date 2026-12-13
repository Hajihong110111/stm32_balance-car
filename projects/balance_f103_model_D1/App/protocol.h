// USART2/VOFA+ 整帧 CSV 发送接口；与 HC-05 使用的 USART1 相互独立。
// @author hajihong
// @date 2026-11
#ifndef PROTOCOL_H
#define PROTOCOL_H

#include "stm32f1xx_hal.h"
#include <stdint.h>

// 清零发送错误计数并启用发送接口；发送前必须调用。
void Protocol_Init(void);

// 将 count 个 int16 值编码为逗号分隔、换行结尾的 CSV 帧；values 不能为 NULL。
// count 必须在 1..8；返回 HAL_UART_Transmit 的状态，参数非法时返回 HAL_ERROR。
HAL_StatusTypeDef Protocol_SendChannels(const int16_t *values, uint8_t count);

// 返回模块初始化以来累计的帧发送失败次数。
uint32_t Protocol_GetTxErrorCount(void);

#endif
