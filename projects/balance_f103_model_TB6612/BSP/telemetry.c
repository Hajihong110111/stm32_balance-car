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
#include <math.h>
#include <string.h>

static Attitude_TypeDef attitude;          // 只有姿态任务更新
static float fused_angle;                  // 最近一次有效融合角，供控制任务读取
static float left_rpm_cache;               // 最近一次转速采样，供 OLED 只读而不消费编码器计数
static float right_rpm_cache;
static float average_rpm;                  // 两轮平均转速，供速度环读取
static uint8_t attitude_valid;             // 最近一次 MPU 读取/校准状态，控制启动保护使用
static uint32_t telemetry_tx_error_count;  // 遥测发送失败计数，仅用于诊断
static uint32_t attitude_last_tick;
static int16_t raw[6];
static uint32_t still_since;
static uint8_t still;
static const char *sample_status = "WAIT";
static volatile uint32_t imu_samples, imu_read_errors, imu_bad_projection;
static volatile uint32_t imu_last_dt_ms;

#if TELEMETRY_SEND_ENABLE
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
    still = 0;
    sample_status = "WAIT";
    imu_samples = imu_read_errors = imu_bad_projection = imu_last_dt_ms = 0;
}

void Telemetry_GetRaw(int16_t out[6]) { memcpy(out, raw, sizeof raw); }
float Telemetry_PitchRate(void) { return attitude.rate_dps; }

const char *Telemetry_MpuStatus(void)
{
    if (!MPU6050_IsCalibrated()) return MPU6050_Status();
    if (attitude_valid && !Telemetry_IsAttitudeValid()) return "OLD";
    return sample_status;
}

void Telemetry_ResetStartWindow(void) { still = 0; }

uint8_t Telemetry_CanStart(void)
{
    return Telemetry_IsAttitudeValid() && still &&
           attitude_last_tick - still_since >= START_STILL_MS;
}

static uint8_t invalidate(const char *status)
{
    sample_status = status;
    still = attitude_valid = 0;
    Attitude_Init(&attitude);
    return 0;
}

uint8_t Telemetry_SampleAttitude(void)
{
    uint32_t now = HAL_GetTick();
    uint32_t dt = now - attitude_last_tick;
    if (!MPU6050_IsCalibrated()) return invalidate("CAL");
    if (!dt) return 0;
    imu_last_dt_ms = dt;
    attitude_last_tick = now;
    if (!MPU6050_ReadRaw(raw,raw+1,raw+2,raw+3,raw+4,raw+5)) {
        imu_read_errors++;
        return invalidate("IO");
    }
    if (HAL_GetTick()-now > IMU_FRESH_MS) return invalidate("OLD");
    if (dt > IMU_FRESH_MS) {
        invalidate("OLD");
        if (g_balance_enable) return 0;
    }
#if MPU_AXIS_LAYOUT == 1U
    int16_t x = raw[2], z = raw[0];
#elif MPU_AXIS_LAYOUT == 0U
    int16_t x = raw[0], z = raw[2];
#else
#error "Invalid MPU_AXIS_LAYOUT"
#endif
    if ((uint32_t)(x*x) + (uint32_t)(z*z) < 4096U*4096U) {
        imu_bad_projection++;
        return invalidate("AX");
    }
    // 首次/失效后先由重力建立绝对角度，不能以假零角启动。
    Attitude_Update(&attitude,x,z,raw[4],attitude.initialized ? dt*.001f : TASK_CTRL_MS*.001f);
    fused_angle = attitude.fused_angle;
    if (!isfinite(fused_angle) || !isfinite(attitude.rate_dps)) return invalidate("AX");
    imu_samples++;
    attitude_valid = 1;
    sample_status = "OK";
    if (fabsf(fused_angle)>START_ANGLE_DEG ||
        fabsf(fused_angle - Balance_GetTrim())>START_ANGLE_DEG ||
        fabsf(attitude.rate_dps)>START_RATE_DPS ||
        fabsf(attitude.acc_angle - fused_angle)>3.0f) {
        still = 0;
    } else if (!still) {
        still_since = now;
        still = 1;
    }
    return 1;
}

static uint32_t rpm_sequence;

uint32_t Telemetry_GetRpmSequence(void)
{
    return rpm_sequence;
}

void Telemetry_Task(void)
{
    left_rpm_cache = Encoder_GetRpmLeft();
    right_rpm_cache = Encoder_GetRpmRight();
    average_rpm = (left_rpm_cache + right_rpm_cache)*.5f;
    ++rpm_sequence;
#if TELEMETRY_SEND_ENABLE
    int16_t channels[8] = {Telemetry_RpmToChannel(left_rpm_cache),
                           Telemetry_RpmToChannel(right_rpm_cache)};
#if MPU_AXIS_DIAG_MODE
    if (attitude_valid) memcpy(channels+2,raw,sizeof raw);
#else
    if (attitude_valid) {
        channels[2] = Telemetry_AngleToChannel(attitude.acc_angle - Balance_GetTrim());
        channels[3] = Telemetry_AngleToChannel(attitude.gyro_angle - Balance_GetTrim());
        channels[4] = Telemetry_AngleToChannel(fused_angle - Balance_GetTrim());
    }
    channels[5] = Balance_GetPwm();
    channels[6] = Telemetry_AngleToChannel(Balance_GetTargetAngle() - Balance_GetTrim());
    channels[7] = (int16_t)Balance_GetState();
#endif
    if (Protocol_SendChannels(channels,8U)!=HAL_OK) telemetry_tx_error_count++;
#endif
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
    return attitude_valid && MPU6050_IsCalibrated() &&
           HAL_GetTick()-attitude_last_tick <= IMU_FRESH_MS;
}

uint32_t Telemetry_GetTxErrorCount(void)
{
    return telemetry_tx_error_count;
}
