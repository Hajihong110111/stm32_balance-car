// 编码器参数与读取接口；读取函数返回自上次读取以来的增量或对应转速。
// @author hajihong
// @date 2026-11
#ifndef ENCODER_H
#define ENCODER_H

#include "stm32f1xx_hal.h"
#include <stdint.h>

// MG513P30_12V 减速电机编码器参数：13 线霍尔 × 减速比 30 × 四倍频 = 1560 脉冲/圈
// 2026-11-29 实测校准，与电机铭牌转速吻合（误差 0.2%）
#define ENCODER_PPR (13U * 30U * 4U)
// 右轮安装方向与左轮相反，读取时取反使同向转动的符号一致（2026-11-29 实测）
#define ENCODER_RIGHT_INVERT 1U
#define VOFA_RPM_CHANNEL_LIMIT 32760.0f  // rpm×10 遥测值的饱和值，留出 int16 转换余量

// 启动 TIM3/TIM4 编码器模式并清零基准；必须在读取接口前成功调用。
// 返回 HAL_OK 表示两路均启动成功，否则返回 HAL 错误状态。
HAL_StatusTypeDef Encoder_Init(void);

// 返回自上次调用以来的有符号计数增量；右轮结果已应用安装方向修正。
int16_t Encoder_ReadLeft(void);
int16_t Encoder_ReadRight(void);

// 读取并消费对应轮子的计数增量，再按 ENCODER_PPR 与 ENCODER_TASK_DT_S 换算 RPM。
float Encoder_GetRpmLeft(void);
float Encoder_GetRpmRight(void);

#endif
