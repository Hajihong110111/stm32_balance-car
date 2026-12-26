// 姿态、转速与 VOFA+ 遥测接口；缓存由 Telemetry_Task 更新并供主循环其他任务读取。
// @author hajihong
// @date 2026-11
#ifndef TELEMETRY_H
#define TELEMETRY_H

#include <stdint.h>

// 统一 VOFA+ 遥测任务：每 20ms 发 8 通道
// MPU_AXIS_DIAG_MODE=0：通道1/2为左右轮 rpm×10，通道3~8为加速度角×10、
// 陀螺积分角×10、融合角×10、直立环 PWM、速度环目标角×10、状态机状态。
// MPU_AXIS_DIAG_MODE=1：通道1/2仍为左右轮 rpm×10，通道3~8为 AX、AY、AZ、GX、GY、GZ 原始 LSB。
// 初始化姿态估算与遥测缓存；应在 MPU 初始化后、周期任务启动前调用。
void Telemetry_Init(void);

// 更新传感器数据、缓存并发送一帧；由主循环周期调度。
void Telemetry_Task(void);

// 返回最近一次姿态更新的融合角，单位：度。
float Telemetry_GetFusedAngle(void);

// 将姿态角写入非空输出指针；任一指针可为 NULL，角度单位为度。
void Telemetry_GetAttitudeAngles(float *acc_angle, float *gyro_angle,
                                 float *fused_angle);

// 返回最近一次遥测任务缓存的轮速，单位：RPM；读取不消费编码器增量。
float Telemetry_GetRpmLeft(void);
float Telemetry_GetRpmRight(void);

// 返回两轮缓存 RPM 的算术平均值。
float Telemetry_GetAverageRpm(void);

// 返回最近一次 MPU 样本是否有效且校准完成。
uint8_t Telemetry_IsAttitudeValid(void);

// 返回累计遥测帧发送失败次数。
uint32_t Telemetry_GetTxErrorCount(void);

#endif
