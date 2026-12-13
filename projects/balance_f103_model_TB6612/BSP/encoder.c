// 编码器测速实现：读取 TIM3/TIM4 计数差并换算为 RPM；差值法可自然处理 16 位计数器回绕。
// @author hajihong
// @date 2026-11
#include "encoder.h"
#include "config.h"
#include "main.h"

#include <limits.h>

extern TIM_HandleTypeDef htim3;   // 左轮编码器定时器（TIM3）
extern TIM_HandleTypeDef htim4;   // 右轮编码器定时器（TIM4）

static uint16_t left_last_count;   // 左轮上次读取时的计数器值
static uint16_t right_last_count;  // 右轮上次读取时的计数器值

// 把 uint16 的计数差还原为有符号增量：大于 INT16_MAX 说明是负向倒计数
static int16_t Encoder_ConvertDelta(uint16_t delta)
{
    int32_t signed_delta = (int32_t)delta;

    if (delta > (uint16_t)INT16_MAX)
    {
        signed_delta -= 65536;   // 16 位补码还原，如 65500 → -36
    }

    return (int16_t)signed_delta;
}

// 计数增量 → 转速（RPM）：增量 / 每圈脉冲数 / 采样周期 × 60
static float Encoder_CountsToRpm(int16_t delta)
{
    return (((float)delta / (float)ENCODER_PPR) / ENCODER_TASK_DT_S) * 60.0f;
}

HAL_StatusTypeDef Encoder_Init(void)
{
    __HAL_TIM_SET_COUNTER(&htim3, 0U);   // 左右轮计数器清零
    __HAL_TIM_SET_COUNTER(&htim4, 0U);
    left_last_count = 0U;
    right_last_count = 0U;

    if (HAL_TIM_Encoder_Start(&htim3, TIM_CHANNEL_ALL) != HAL_OK)   // 启动左轮编码器
    {
        return HAL_ERROR;
    }

    return HAL_TIM_Encoder_Start(&htim4, TIM_CHANNEL_ALL);          // 启动右轮编码器
}

int16_t Encoder_ReadLeft(void)
{
    uint16_t current = (uint16_t)__HAL_TIM_GET_COUNTER(&htim3);
    uint16_t delta = (uint16_t)(current - left_last_count);   // uint16 自然回绕即为差值

    left_last_count = current;
    return Encoder_ConvertDelta(delta);
}

int16_t Encoder_ReadRight(void)
{
    uint16_t current = (uint16_t)__HAL_TIM_GET_COUNTER(&htim4);
    uint16_t delta = (uint16_t)(current - right_last_count);
    int16_t signed_delta;

    right_last_count = current;
    signed_delta = Encoder_ConvertDelta(delta);

#if ENCODER_RIGHT_INVERT
    // 右轮安装方向相反；INT16_MIN 取反会溢出，单独跳过
    if (signed_delta != INT16_MIN)
    {
        signed_delta = (int16_t)-signed_delta;
    }
#endif

    return signed_delta;
}

float Encoder_GetRpmLeft(void)
{
    return Encoder_CountsToRpm(Encoder_ReadLeft());
}

float Encoder_GetRpmRight(void)
{
    return Encoder_CountsToRpm(Encoder_ReadRight());
}
