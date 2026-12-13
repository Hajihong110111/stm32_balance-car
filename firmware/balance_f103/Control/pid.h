#ifndef PID_H
#define PID_H

#include <stdint.h>

typedef struct
{
    float kp;               // 比例增益：对当前误差立即产生修正
    float ki;               // 积分增益：用于消除稳态误差
    float kd;               // 微分增益：用于抑制误差变化趋势

    float integral;         // 积分累积量：历史误差的和
    float integ_max;        // 积分限幅上限：integral 的绝对值不超过该值
    float integ_sep_thresh; // 积分分离阈值：误差过大时暂停积分

    float prev_err;         // 上一次误差：保留误差历史，便于调试和扩展
    float prev_meas;        // 上一次测量值：用于微分先行，避免设定值突变冲击
    float d_filtered;       // 微分低通结果：保存滤波后的微分项
    float d_alpha;          // 微分低通系数：0~1，越大跟随越快、噪声越明显

    float out_max;          // 输出上限：限制执行器最大正向输出
    float out_min;          // 输出下限：限制执行器最大反向输出
} PID_TypeDef;

void PID_Init(PID_TypeDef *pid,
              float kp, float ki, float kd,
              float integ_max, float integ_sep_thresh,
              float d_alpha,
              float out_min, float out_max);

float PID_Calc(PID_TypeDef *pid, float setpoint, float measure, float dt);

void PID_Reset(PID_TypeDef *pid);

#endif
