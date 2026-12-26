// 遥测与姿态更新实现：单一周期任务读取传感器、更新缓存并发送完整 VOFA 帧。
// @author hajihong
// @date 2026-11
#include "telemetry.h"
#include "encoder.h"
#include "mpu6050.h"
#include "protocol.h"
#include "config.h"
#include "attitude.h"
#include "balance.h"
#include <limits.h>
#include <stdio.h>

static Attitude_TypeDef attitude;          // 仅遥测任务更新的姿态滤波状态
static float fused_angle;                  // 最近一次有效融合角，供控制任务读取
static float left_rpm_cache;               // 最近一次转速采样，供 OLED 只读而不消费编码器计数
static float right_rpm_cache;
static float average_rpm;                  // 两轮平均转速，供速度环读取
static uint8_t attitude_valid;             // 最近一次 MPU 读取/校准状态，控制启动保护使用
static uint32_t telemetry_tx_error_count;  // 遥测发送失败计数，仅用于诊断
static uint32_t attitude_last_tick;        // 仅遥测任务使用，计算姿态积分实际采样间隔

// rpm → VOFA+ 定点通道值（×10，裁剪到 int16），与 encoder.c 的封装保持一致
static int16_t Telemetry_RpmToChannel(float rpm)
{
    float scaled = rpm * 10.0f;
    if (scaled > VOFA_RPM_CHANNEL_LIMIT) { scaled = VOFA_RPM_CHANNEL_LIMIT; }
    if (scaled < -VOFA_RPM_CHANNEL_LIMIT) { scaled = -VOFA_RPM_CHANNEL_LIMIT; }
    return (int16_t)(scaled >= 0.0f ? scaled + 0.5f : scaled - 0.5f);
}

#if !MPU_AXIS_DIAG_MODE
static int16_t Telemetry_AngleToChannel(float angle)
{
    float scaled = angle * 10.0f;

    if (scaled >= (float)INT16_MAX) {
        return INT16_MAX;
    }
    if (scaled <= (float)INT16_MIN) {
        return INT16_MIN;
    }
    return (int16_t)(scaled >= 0.0f ? scaled + 0.5f : scaled - 0.5f);
}
#endif

void Telemetry_Init(void)
{
    Attitude_Init(&attitude);
    fused_angle = 0.0f;
    left_rpm_cache = 0.0f;
    right_rpm_cache = 0.0f;
    average_rpm = 0.0f;
    attitude_valid = 0U;
    telemetry_tx_error_count = 0U;
    attitude_last_tick = HAL_GetTick();
}

// 统一遥测：一个任务发全部通道，避免多个任务抢 USART2 造成帧交错。
void Telemetry_Task(void)
{
    int16_t channels[8];
    int16_t ax = 0, ay = 0, az = 0;
    int16_t gx = 0, gy = 0, gz = 0;
    float left_rpm = Encoder_GetRpmLeft();
    float right_rpm = Encoder_GetRpmRight();
    uint32_t now = HAL_GetTick();

    left_rpm_cache = left_rpm;
    right_rpm_cache = right_rpm;
    channels[0] = Telemetry_RpmToChannel(left_rpm);   // 左 rpm×10
    channels[1] = Telemetry_RpmToChannel(right_rpm);  // 右 rpm×10
    average_rpm = (left_rpm + right_rpm) * 0.5f;

    if ((MPU6050_ReadRaw(&ax, &ay, &az, &gx, &gy, &gz) != 0U) &&
        (MPU6050_IsCalibrated() != 0U))
    {
        uint32_t elapsed_ms = now - attitude_last_tick;
        if (elapsed_ms == 0U) {
            elapsed_ms = 1U;
        } else if (elapsed_ms > 50U) {
            elapsed_ms = 50U;
        }
        attitude_last_tick = now;
        attitude_valid = 1U;
#if MPU_AXIS_LAYOUT == 0U
        Attitude_Update(&attitude, ax, az, gy, (float)elapsed_ms / 1000.0f);
#elif MPU_AXIS_LAYOUT == 1U
        Attitude_Update(&attitude, az, ax, gy, (float)elapsed_ms / 1000.0f);
#else
#error "MPU_AXIS_LAYOUT must be 0 or 1"
#endif
        fused_angle = attitude.fused_angle;
#if MPU_AXIS_DIAG_MODE
        channels[2] = ax;
        channels[3] = ay;
        channels[4] = az;
        channels[5] = gx;
        channels[6] = gy;
        channels[7] = gz;
#else
        channels[2] = Telemetry_AngleToChannel(attitude.acc_angle);
        channels[3] = Telemetry_AngleToChannel(attitude.gyro_angle);
        channels[4] = Telemetry_AngleToChannel(attitude.fused_angle);
#endif
    }
    else
    {
        attitude_valid = 0U;
        channels[2] = 0;
        channels[3] = 0;
        channels[4] = 0;
#if MPU_AXIS_DIAG_MODE
        channels[5] = 0;
        channels[6] = 0;
        channels[7] = 0;
#endif
    }

#if !MPU_AXIS_DIAG_MODE
    channels[5] = Balance_GetPwm();
    channels[6] = Telemetry_AngleToChannel(Balance_GetTargetAngle());
    channels[7] = (int16_t)Balance_GetState();
#endif

    if (Protocol_SendChannels(channels, 8U) != HAL_OK) {
        telemetry_tx_error_count++;
    }
}

float Telemetry_GetFusedAngle(void)
{
    return fused_angle;
}

void Telemetry_GetAttitudeAngles(float *acc_angle, float *gyro_angle,
                                 float *fused)
{
    if (acc_angle != NULL) {
        *acc_angle = attitude.acc_angle;
    }
    if (gyro_angle != NULL) {
        *gyro_angle = attitude.gyro_angle;
    }
    if (fused != NULL) {
        *fused = fused_angle;
    }
}

float Telemetry_GetRpmLeft(void)
{
    return left_rpm_cache;
}

float Telemetry_GetRpmRight(void)
{
    return right_rpm_cache;
}

float Telemetry_GetAverageRpm(void)
{
    return average_rpm;
}

uint8_t Telemetry_IsAttitudeValid(void)
{
    return attitude_valid;
}

uint32_t Telemetry_GetTxErrorCount(void)
{
    return telemetry_tx_error_count;
}
