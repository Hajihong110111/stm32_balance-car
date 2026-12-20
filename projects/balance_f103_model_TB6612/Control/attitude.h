// 互补滤波姿态状态及初始化、更新接口；时间步长以秒传入。
// @author hajihong
// @date 2026-11
#ifndef ATTITUDE_H
#define ATTITUDE_H

#include <stdint.h>

#define COMPLEMENTARY_ALPHA 0.98f  // 融合权重：保留陀螺短期响应，少量引入加速度长期校正
#define GYRO_LSB_PER_DPS 65.536f   // ±500°/s 量程下的陀螺灵敏度，单位：LSB/(°/s)
#define ACC_LSB_PER_G 16384.0f     // ±2g 量程下的加速度灵敏度，单位：LSB/g

typedef struct
{
    float acc_angle;    // 最近一次加速度倾角，单位：度
    float gyro_angle;   // 陀螺积分角，单位：度
    float fused_angle;  // 互补滤波角，单位：度
    float rate_dps;
    uint8_t initialized;
    float gyro_bias;    // 额外陀螺零偏，单位：°/s；驱动层已先扣除静态零偏
} Attitude_TypeDef;

// 将姿态状态清零；att 为 NULL 时不执行操作。
void Attitude_Init(Attitude_TypeDef *att);

// 用 ax/az 更新倾角与融合角，gy 使用 LSB，dt 使用秒；空指针或非正 dt 时不更新。
void Attitude_Update(Attitude_TypeDef *att,
                     int16_t ax, int16_t az, int16_t gy, float dt);

#endif
