// PID 算法实现：支持积分分离/限幅、微分先行与低通、输出饱和。
// @author hajihong
// @date 2026-11
#include "pid.h"

// 初始化控制器参数并清空历史状态
void PID_Init(PID_TypeDef *pid,
              float kp, float ki, float kd,
              float integ_max, float integ_sep_thresh,
              float d_alpha, float out_min, float out_max)
{
    if (pid == 0)
    {
        return;   // 空指针保护
    }

    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;
    pid->integ_max = integ_max;
    pid->integ_sep_thresh = integ_sep_thresh;
    pid->d_alpha = d_alpha;
    pid->out_min = out_min;
    pid->out_max = out_max;
    PID_Reset(pid);   // 参数设完后清空积分/微分历史
}

// 复位历史状态：控制器重新投入调节时调用，避免旧积分量造成冲击
void PID_Reset(PID_TypeDef *pid)
{
    if (pid == 0)
    {
        return;
    }

    pid->integral = 0.0f;
    pid->prev_err = 0.0f;
    pid->prev_meas = 0.0f;
    pid->requested = 0.0f;
    pid->has_prev = 0;
    pid->d_filtered = 0.0f;
}

// 计算一次 PID 输出：setpoint 目标值、measure 测量值、dt 采样周期（秒）
float PID_Calc(PID_TypeDef *pid, float setpoint, float measure, float dt)
{
    float rate = pid && pid->has_prev && dt > 0 ? (measure - pid->prev_meas) / dt : 0;
    return PID_CalcRate(pid, setpoint, measure, rate, dt);
}

float PID_CalcRate(PID_TypeDef *pid, float setpoint, float measure, float rate, float dt)
{
    float err;
    float abs_err;
    float integ_limit;
    float d_alpha;
    float raw_d;
    float output;

    if ((pid == 0) || !(dt > 0.0f))
    {
        return 0.0f;   // 空指针或非法采样周期，返回安全值
    }

    err = setpoint - measure;   // 当前误差
    abs_err = (err < 0.0f) ? -err : err;

    // 积分分离：误差在阈值内才累积，避免大误差时积分饱和（windup）
    if (abs_err <= pid->integ_sep_thresh)
    {
        pid->integral += err * dt;
    }

    // 积分限幅：integ_max 取绝对值，正负对称裁剪
    integ_limit = (pid->integ_max < 0.0f) ? -pid->integ_max : pid->integ_max;
    if (pid->integral > integ_limit)
    {
        pid->integral = integ_limit;
    }
    else if (pid->integral < -integ_limit)
    {
        pid->integral = -integ_limit;
    }

    // 微分先行：用测量值变化率代替误差变化率，避免设定值突变时微分冲击
    raw_d = -rate;
    // 微分低通系数裁剪到 0~1，防止参数误设导致滤波发散
    d_alpha = pid->d_alpha;
    if (d_alpha < 0.0f)
    {
        d_alpha = 0.0f;
    }
    else if (d_alpha > 1.0f)
    {
        d_alpha = 1.0f;
    }
    pid->d_filtered += d_alpha * (raw_d - pid->d_filtered);   // 一阶低通滤波

    // 三项合成：比例 + 积分 + 微分
    output = (pid->kp * err) +
             (pid->ki * pid->integral) +
             (pid->kd * pid->d_filtered);
    // 输出限幅到 [out_min, out_max]
    pid->requested = output;
    if (output > pid->out_max)
    {
        output = pid->out_max;
    }
    else if (output < pid->out_min)
    {
        output = pid->out_min;
    }

    // 保存历史供下一次微分使用
    pid->prev_err = err;
    pid->prev_meas = measure;
    pid->has_prev = 1;
    return output;
}
