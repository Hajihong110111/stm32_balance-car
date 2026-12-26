// TB6612 双 H 桥驱动的底层接口；仅由 motor.c 在对应编译宏下调用。
// @author hajihong
// @date 2026-11
#ifndef MOTOR_TB6612_H
#define MOTOR_TB6612_H

#include <stdint.h>

// 每个电机使用一路 PWM 和 IN1/IN2 方向组合；STBY 拉低时芯片待机。
void MotorTB6612_Init(void);

// 占空比范围 -1000..1000，正负表示方向。
void MotorTB6612_SetLeft(int16_t duty);
void MotorTB6612_SetRight(int16_t duty);
void MotorTB6612_SetBoth(int16_t left, int16_t right);

// 将两路 IN1/IN2 置为制动组合；与 PWM 归零不同于自由滑行。
void MotorTB6612_Brake(void);

// 拉低 STBY 并关闭两路 PWM。
void MotorTB6612_Disable(void);

#endif
