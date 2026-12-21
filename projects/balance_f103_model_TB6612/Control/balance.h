// 平衡状态机、控制任务与 PID 增益访问接口。
// @author hajihong
// @date 2026-11
#ifndef BALANCE_H
#define BALANCE_H

#include <stdint.h>

typedef enum
{
    // IDLE 上电默认且 PWM 为零；FALLEN 需通过显式复位回到 IDLE。
    BAL_STATE_IDLE = 0,
    BAL_STATE_BALANCING = 1,
    BAL_STATE_FALLEN = 2
} BalanceState;

// 非零表示收到显式平衡启动请求；传感器未校准或无效时不会进入平衡。
extern uint8_t g_balance_enable;

// 初始化双环控制器并保持电机停止；在遥测和电机初始化后调用。
void Balance_Init(void);
float Balance_GetTrim(void);
uint8_t Balance_SetTrim(float degrees);

// 执行一次状态检查和控制更新；由主循环按 TASK_CTRL_MS 周期调度。
void Balance_Task(void);

// 在传感器读取前检查长间隔，T 只启动临时限时 PD 试验。
void Balance_CheckTimeout(void);
uint8_t Balance_StartTrial(void);

// 设置显式启动请求，en 按零/非零解释。
void Balance_SetEnable(uint8_t en);
// 主循环调用。输入范围 ±90，开关断开时停机。
void Balance_Remote(int forward, int turn, uint8_t on, uint8_t centered, uint32_t received);
uint8_t Balance_TakeRemote(void);
void Balance_ScopeFrame(uint8_t frame[20], uint32_t now);

// 仅在未使能时将状态机复位到 IDLE；使能期间调用不改变状态。
void Balance_Reset(void);

// 恢复直立环与速度环的默认 PID 增益。
void Balance_ResetPidGains(void);

// 蓝牙 M 满速测试模式：en 非零时 Balance_Task 固定输出 MOTOR_TEST_DUTY，不进入平衡控制；
// 用于测驱动板/电机并观察编码器转速。Balance_Reset() 或 en=0 退出。
void Balance_SetMotorTest(uint8_t en);

// 返回当前是否处于满速测试模式（1=是）。
uint8_t Balance_IsMotorTest(void);

// 设置 loop=1 直立环或 loop=2 速度环的增益；超出合法范围时忽略。
void Balance_SetPidGains(uint8_t loop, float kp, float ki, float kd);

// 读取 loop=1/2 的增益；输出指针可分别为 NULL。
void Balance_GetPidGains(uint8_t loop, float *kp, float *ki, float *kd);

// 返回当前 IDLE、BALANCING 或 FALLEN 状态。
BalanceState Balance_GetState(void);

// 返回最近一次控制输出，范围 -1000..1000。
int16_t Balance_GetPwm(void);

// 返回含机械平衡角和速度环修正的目标倾角，单位：度。
float Balance_GetTargetAngle(void);

#endif
