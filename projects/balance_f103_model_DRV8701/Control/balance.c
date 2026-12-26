// 平衡控制实现：速度 PI 生成目标倾角，直立 PD 生成双轮 PWM，并提供失效/倾倒停机保护。
// @author hajihong
// @date 2026-11
#include "balance.h"
#include "config.h"
#include "main.h"
#include "motor.h"
#include "mpu6050.h"
#include "pid.h"
#include "telemetry.h"

#define FALLEN_ANGLE_DEG 45.0f             // 倾角绝对值超过此值即锁存 FALLEN，单位：度
#define SPEED_TARGET_ANGLE_LIMIT 10.0f     // 速度环输出目标倾角限幅，单位：度
#define PID_GAIN_MAX 1000.0f               // 蓝牙可设置的单个 PID 增益上限

uint8_t g_balance_enable;  // 显式启动请求；上电为 0，不能因参数保存而自动使能

static PID_TypeDef upright_pid;
static PID_TypeDef speed_pid;
static BalanceState balance_state = BAL_STATE_IDLE;
static int16_t balance_pwm;
static float target_angle;
static uint32_t ctrl_last_tick;   // 直立环 dt 基准；切换状态时重置以避免陈旧时差
static uint32_t speed_last_tick;  // 速度环独立 20ms 采样基准

static float Balance_GetElapsedSeconds(uint32_t now, uint32_t *last_tick)
{
    uint32_t elapsed_ms = now - *last_tick;
    *last_tick = now;
    // Tick 相同取 1ms 防止 PID 收到零 dt；大间隔限到 50ms，避免异常长时差放大积分/微分。
    if (elapsed_ms == 0U) {
        elapsed_ms = 1U;
    } else if (elapsed_ms > 50U) {
        elapsed_ms = 50U;
    }
    return (float)elapsed_ms / 1000.0f;
}

static int16_t Balance_ClampPwm(float output)
{
    if (output > 1000.0f)
    {
        output = 1000.0f;
    }
    else if (output < -1000.0f)
    {
        output = -1000.0f;
    }

    return (int16_t)(output >= 0.0f ? output + 0.5f : output - 0.5f);
}

static void Balance_Stop(void)
{
    balance_pwm = 0;
    target_angle = 0.0f;
    Motor_SetBoth(0, 0);
}

static void Balance_ResetControllers(void)
{
    PID_Reset(&upright_pid);
    PID_Reset(&speed_pid);
    ctrl_last_tick = HAL_GetTick();
    speed_last_tick = ctrl_last_tick;
}

void Balance_Init(void)
{
    Balance_ResetPidGains();

    g_balance_enable = 0U;
    balance_state = BAL_STATE_IDLE;
    Balance_ResetControllers();
    Balance_Stop();
}

void Balance_ResetPidGains(void)
{
    PID_Init(&upright_pid, 20.0f, 0.0f, 5.0f,
             100.0f, 30.0f, 0.2f, -1000.0f, 1000.0f);
    PID_Init(&speed_pid, 0.05f, 0.01f, 0.0f,
             100.0f, 30.0f, 0.2f,
             -SPEED_TARGET_ANGLE_LIMIT, SPEED_TARGET_ANGLE_LIMIT);
}

void Balance_SetPidGains(uint8_t loop, float kp, float ki, float kd)
{
    if (!(kp >= 0.0f && kp <= PID_GAIN_MAX) ||
        !(ki >= 0.0f && ki <= PID_GAIN_MAX) ||
        !(kd >= 0.0f && kd <= PID_GAIN_MAX))
    {
        return;
    }

    if (loop == 1U)
    {
        upright_pid.kp = kp;
        upright_pid.ki = ki;
        upright_pid.kd = kd;
        PID_Reset(&upright_pid);
    }
    else if (loop == 2U)
    {
        speed_pid.kp = kp;
        speed_pid.ki = ki;
        speed_pid.kd = kd;
        PID_Reset(&speed_pid);
    }
}

void Balance_GetPidGains(uint8_t loop, float *kp, float *ki, float *kd)
{
    PID_TypeDef *pid;

    if (loop == 1U)
    {
        pid = &upright_pid;
    }
    else if (loop == 2U)
    {
        pid = &speed_pid;
    }
    else
    {
        return;
    }

    if (kp != 0)
    {
        *kp = pid->kp;
    }
    if (ki != 0)
    {
        *ki = pid->ki;
    }
    if (kd != 0)
    {
        *kd = pid->kd;
    }
}

void Balance_Task(void)
{
    float angle = Telemetry_GetFusedAngle();
    uint32_t now = HAL_GetTick();
    float ctrl_dt = Balance_GetElapsedSeconds(now, &ctrl_last_tick);

    if ((balance_state == BAL_STATE_IDLE) && (g_balance_enable != 0U) &&
        (MPU6050_IsCalibrated() == 0U))
    {
        g_balance_enable = 0U;
        Balance_Stop();
        return;
    }

    if (((balance_state == BAL_STATE_BALANCING) || (g_balance_enable != 0U)) &&
        (Telemetry_IsAttitudeValid() == 0U))
    {
        balance_state = BAL_STATE_FALLEN;
        Balance_Stop();
        return;
    }

    if ((angle > FALLEN_ANGLE_DEG) || (angle < -FALLEN_ANGLE_DEG))
    {
        balance_state = BAL_STATE_FALLEN;
        Balance_Stop();
        return;
    }

    if (balance_state == BAL_STATE_FALLEN)
    {
        Balance_Stop();
        return;
    }

    if (balance_state == BAL_STATE_IDLE)
    {
        Balance_Stop();
        if (g_balance_enable == 0U)
        {
            return;
        }

        balance_state = BAL_STATE_BALANCING;
        Balance_ResetControllers();
        return;
    }
    else if (g_balance_enable == 0U)
    {
        balance_state = BAL_STATE_IDLE;
        Balance_ResetControllers();
        Balance_Stop();
        return;
    }

    if ((uint32_t)(now - speed_last_tick) >= TASK_SPEED_MS)
    {
        float average_rpm = Telemetry_GetAverageRpm();
        float speed_dt = Balance_GetElapsedSeconds(now, &speed_last_tick);
        target_angle = PID_Calc(&speed_pid, 0.0f,
                                average_rpm, speed_dt);
    }

    balance_pwm = Balance_ClampPwm(
        PID_Calc(&upright_pid, target_angle, angle, ctrl_dt));
    Motor_SetBoth(balance_pwm, balance_pwm);
}

void Balance_SetEnable(uint8_t en)
{
    g_balance_enable = (en != 0U) ? 1U : 0U;
}

void Balance_Reset(void)
{
    if (g_balance_enable != 0U)
    {
        return;
    }

    balance_state = BAL_STATE_IDLE;
    Balance_ResetControllers();
    Balance_Stop();
}

BalanceState Balance_GetState(void)
{
    return balance_state;
}

int16_t Balance_GetPwm(void)
{
    return balance_pwm;
}

float Balance_GetTargetAngle(void)
{
    return target_angle;
}
