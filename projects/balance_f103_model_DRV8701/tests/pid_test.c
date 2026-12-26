#include "pid.h"
#include <math.h>
#include <stdio.h>

#define TEST_DT 0.01f        // 仿真步长 10ms（100Hz）
#define TEST_STEPS 10000U    // 仿真 10000 步 = 100 秒
#define PLANT_TAU 1.0f       // 一阶被控对象时间常数（秒）
#define SETPOINT 10.0f       // 目标值
#define TOLERANCE 0.05f      // 稳态误差容差

// 阶跃响应测试：用一阶惯性对象模拟被控过程，返回仿真结束时的测量值
static float run_step_test(float kp, float ki, float kd)
{
    PID_TypeDef pid;
    float measure = 0.0f;

    PID_Init(&pid, kp, ki, kd,
             100.0f,    // 积分限幅
             100.0f,    // 积分分离阈值
             0.1f,      // 微分低通系数
             -1000.0f, 1000.0f);   // 输出限幅

    for (unsigned int i = 0U; i < TEST_STEPS; i++)
    {
        float output = PID_Calc(&pid, SETPOINT, measure, TEST_DT);
        // 一阶对象离散化：measure += dt * (输出 - 当前值) / 时间常数
        measure += TEST_DT * (output - measure) / PLANT_TAU;
    }

    return measure;
}

int main(void)
{
    float pd_final = run_step_test(8.0f, 0.0f, 2.0f);   // PD 控制（无积分）
    float pi_final = run_step_test(8.0f, 3.0f, 2.0f);   // PID 控制（含积分）
    float pd_error = SETPOINT - pd_final;
    float pi_error = SETPOINT - pi_final;

    printf("PD final=%.3f, error=%.3f\n", pd_final, pd_error);
    printf("PI final=%.3f, error=%.3f\n", pi_final, pi_error);

    // 期望：PD 稳态误差约 1.111（无积分必有静差），PID 误差趋近 0
    if ((fabsf(pd_final - 8.8889f) > TOLERANCE) ||
        (fabsf(pi_final - SETPOINT) > TOLERANCE))
    {
        return 1;   // 测试失败
    }

    return 0;   // 测试通过
}
