// PID 控制器参数、历史状态及初始化、计算、复位接口。
// @author hajihong
// @date 2026-11
#ifndef PID_H
#define PID_H

#include <stdint.h>

// 每个控制环独立保存增益、限幅配置和计算历史。
typedef struct
{
    float kp;               // 比例增益
    float ki;               // 积分增益
    float kd;               // 微分增益

    float integral;         // 积分累积状态
    float integ_max;        // 积分绝对值上限
    float integ_sep_thresh; // 误差绝对值超过此阈值时暂停积分

    float prev_err;         // 上次误差，供诊断/扩展使用
    float prev_meas;        // 上次测量值，供微分先行计算
    float d_filtered;       // 上次低通微分结果
    float d_alpha;          // 微分低通系数，计算时限制到 [0, 1]

    float out_max;          // 输出上限
    float out_min;          // 输出下限
    float requested;        // 本拍限幅前输出，用于诊断饱和
    uint8_t has_prev;
} PID_TypeDef;

// 使用已扣偏、与角度同号的实测速率。首拍不丢弃陀螺输入。
float PID_CalcRate(PID_TypeDef *pid, float target, float meas, float rate, float dt);

// 设置增益、积分/微分参数和输出范围，并清除历史状态；pid 为 NULL 时不执行。
void PID_Init(PID_TypeDef *pid,
              float kp, float ki, float kd,
              float integ_max, float integ_sep_thresh,
              float d_alpha, float out_min, float out_max);

// 按目标、测量值及采样间隔（秒）计算输出；pid 为 NULL 或 dt 非正时返回 0。
float PID_Calc(PID_TypeDef *pid, float setpoint, float measure, float dt);

// 清除积分、微分及测量历史；pid 为 NULL 时不执行操作。
void PID_Reset(PID_TypeDef *pid);

#endif
