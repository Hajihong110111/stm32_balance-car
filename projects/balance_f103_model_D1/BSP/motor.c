// 电机统一接口分发：编译期选择具体驱动，控制层不依赖芯片型号。
// @author hajihong
// @date 2026-11
#include "motor.h"

// 按 MOTOR_DRIVER_SELECT 把统一接口转发到对应驱动的实现，
// 上层代码因此无需条件编译，切换驱动时只改一个宏
#if MOTOR_DRIVER_SELECT == MOTOR_DRIVER_TB6612
#include "motor_tb6612.h"

void Motor_Init(void) { MotorTB6612_Init(); }                    // 初始化 TB6612
void Motor_SetLeft(int16_t duty) { MotorTB6612_SetLeft(duty); }  // 左轮占空比透传
void Motor_SetRight(int16_t duty) { MotorTB6612_SetRight(duty); }// 右轮占空比透传
void Motor_SetBoth(int16_t left, int16_t right) { MotorTB6612_SetBoth(left, right); }  // 左右轮独立设置
void Motor_Brake(void) { MotorTB6612_Brake(); }                  // 短接制动
void Motor_Disable(void) { MotorTB6612_Disable(); }              // 关闭使能

#elif MOTOR_DRIVER_SELECT == MOTOR_DRIVER_DRV8701
#include "motor_drv8701.h"

void Motor_Init(void) { MotorDRV8701_Init(); }                    // 初始化 DRV8701
void Motor_SetLeft(int16_t duty) { MotorDRV8701_SetLeft(duty); }  // 左轮占空比透传
void Motor_SetRight(int16_t duty) { MotorDRV8701_SetRight(duty); }// 右轮占空比透传
void Motor_SetBoth(int16_t left, int16_t right) { MotorDRV8701_SetBoth(left, right); }  // 左右轮独立设置
void Motor_Brake(void) { MotorDRV8701_Brake(); }                  // 停转（无短接制动）
void Motor_Disable(void) { MotorDRV8701_Disable(); }              // 关闭使能

#else
#error "MOTOR_DRIVER_SELECT must be MOTOR_DRIVER_TB6612 or MOTOR_DRIVER_DRV8701"
#endif
