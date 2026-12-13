// 姿态估算实现：加速度倾角校正陀螺积分漂移，并将角度规范到 ±180°。
// @author hajihong
// @date 2026-11
#include "attitude.h"
#include <math.h>

#define RAD_TO_DEG 57.29577951308232f  // 180/π，将 atan2f 的弧度结果换算为角度

static float Attitude_NormalizeAngle(float angle)
{
    while (angle > 180.0f)
    {
        angle -= 360.0f;
    }
    while (angle < -180.0f)
    {
        angle += 360.0f;
    }
    return angle;
}

void Attitude_Init(Attitude_TypeDef *att)
{
    if (att == 0)
    {
        return;
    }

    att->acc_angle = 0.0f;
    att->gyro_angle = 0.0f;
    att->fused_angle = 0.0f;
    att->gyro_bias = 0.0f;
}

void Attitude_Update(Attitude_TypeDef *att,
                     int16_t ax, int16_t az, int16_t gy, float dt)
{
    float gyro_dps;
    float gyro_prediction;
    float correction;

    if ((att == 0) || !(dt > 0.0f))
    {
        return;
    }

    att->acc_angle = atan2f((float)ax, (float)az) * RAD_TO_DEG;
    gyro_dps = ((float)gy / GYRO_LSB_PER_DPS) - att->gyro_bias;
    att->gyro_angle = Attitude_NormalizeAngle(att->gyro_angle + gyro_dps * dt);

    gyro_prediction = Attitude_NormalizeAngle(att->fused_angle + gyro_dps * dt);
    correction = Attitude_NormalizeAngle(att->acc_angle - gyro_prediction);
    att->fused_angle = Attitude_NormalizeAngle(
        gyro_prediction + (1.0f - COMPLEMENTARY_ALPHA) * correction);
}
