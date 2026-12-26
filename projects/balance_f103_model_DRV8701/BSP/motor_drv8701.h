// DRV8701 PH/EN 驱动的底层接口；仅由 motor.c 在对应编译宏下调用。
// nSLEEP 由电机板拨动开关独立控制，MCU 不参与（PB15 悬空）。
// @author hajihong
// @date 2026-12
#ifndef MOTOR_DRV8701_H
#define MOTOR_DRV8701_H

#include <stdint.h>

// 每个电机使用一路 PWM 和 PH 方向脚；使能由电机板 nSLEEP 开关硬件控制。
void MotorDRV8701_Init(void);

// 占空比范围 -1000..1000，正负表示方向。
void MotorDRV8701_SetLeft(int16_t duty);
void MotorDRV8701_SetRight(int16_t duty);
void MotorDRV8701_SetBoth(int16_t left, int16_t right);

// 本驱动没有 TB6612 式短接制动；该接口只归零 PWM。
void MotorDRV8701_Brake(void);

// 关闭输出：仅把两路 PWM 归零（nSLEEP 不受软件控制，彻底断电需拨电机板开关）。
void MotorDRV8701_Disable(void);

#endif
