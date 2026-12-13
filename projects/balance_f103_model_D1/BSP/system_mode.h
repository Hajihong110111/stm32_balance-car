// 系统模式状态与初始化、模式任务接口；任务由主循环周期调度。
// @author hajihong
// @date 2026-11
#ifndef SYSTEM_MODE_H
#define SYSTEM_MODE_H

#include <stdint.h>

extern uint8_t g_system_mode;   // 当前系统模式编号：1=MPU6050 检测显示

// 初始化 OLED 与 MPU，并保存传感器探测结果；应在 HAL 外设初始化后调用。
void SystemMode_Init(void);

// 模式 1 生效时读取 MPU 并更新显示/蓝牙状态；由主循环周期调用。
void Mode1_Task(void);

#endif
