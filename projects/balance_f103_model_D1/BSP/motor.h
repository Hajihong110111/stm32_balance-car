// 电机驱动选择宏与统一控制 API；上层以 -1000..1000 的有符号占空比表达方向和幅值。
// @author hajihong
// @date 2026-11
#ifndef MOTOR_H
#define MOTOR_H

#include <stdint.h>

// 支持的电机驱动芯片：TB6612（双 H 桥，每电机 2 个方向脚）与 DRV8701（每电机 1 个方向脚）
#define MOTOR_DRIVER_TB6612 1
#define MOTOR_DRIVER_DRV8701 2

// 选择当前使用的驱动型号，默认 TB6612（开发期手上只有 TB6612FNG 开发板）。
// 切换时不必改源码，在编译选项里加 -DMOTOR_DRIVER_SELECT=MOTOR_DRIVER_DRV8701 即可。
//
// 【引脚说明 · 回应 qoder 审计 P0-3】
// CubeMX 的 .ioc 只配置了 PA0/PA1(PWM) 与 PA4/PA5(方向)，那是最终 DRV8701 的引脚。
// 开发期 TB6612 额外需要 PB5(IN2_L)、PB14(IN2_R)、PB15(STBY) 三个脚，
// 这三个脚在 .ioc 里没有定义，由 motor_tb6612.c 的 Init() 用 HAL GPIO 直接初始化。
// 这是刻意设计：开发期用 TB6612，交付期换 DRV8701 时 PB5/PB14/PB15 自动不再使用。
// 【DRV8701 定稿】nSLEEP 由电机板拨动开关独立控制，PB15 不接 MCU——
// 因此 DRV8701 版的 Motor_Disable() 只能把 PWM 归零，不能拉低 nSLEEP；
// 彻底断电需手动拨电机板开关到 GND 侧。
// 不要重新运行 CubeMX 生成代码（会覆盖 main.c 中 D1 的 printf/心跳灯代码）。
#ifndef MOTOR_DRIVER_SELECT
#define MOTOR_DRIVER_SELECT MOTOR_DRIVER_DRV8701
#endif

// 与硬件无关的统一电机接口：上层控制逻辑只调用这些函数，不关心底层是哪款驱动芯片
// 初始化所选驱动与 PWM；必须在设置占空比前调用。
void Motor_Init(void);
// 占空比范围为 -1000..1000，正负表示方向；超界值由具体驱动限幅。
void Motor_SetLeft(int16_t duty);
void Motor_SetRight(int16_t duty);
// 左右轮占空比独立设置，适用于差速控制。
void Motor_SetBoth(int16_t left, int16_t right);
// 请求驱动器制动；方式依芯片而异，DRV8701 实现仅归零 PWM。
void Motor_Brake(void);
// 关闭驱动输出；电机随后不再由驱动器主动供电。
void Motor_Disable(void);

#endif
