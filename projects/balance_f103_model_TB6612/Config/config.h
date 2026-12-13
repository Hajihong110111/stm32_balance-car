// 周期任务时基与调试校准配置；周期单位为毫秒。
// @author hajihong
// @date 2026-11
#ifndef CONFIG_H
#define CONFIG_H

// 调度器任务周期（单位：毫秒），由 main.c 的 Scheduler_Register 使用
#define TASK_HEARTBEAT_MS 500U   // 心跳 LED 每 500ms 翻转一次（完整亮灭周期为 1s）
#define TASK_OLED_MS 500U        // OLED 任务间隔，降低软 I2C 刷新对控制任务的阻塞
#define TASK_CTRL_MS 5U          // 直立环调度间隔
#define TASK_SPEED_MS 20U        // 编码器测速、姿态更新及 VOFA+ 发送间隔
#define ENCODER_TASK_DT_S ((float)TASK_SPEED_MS / 1000.0f)   // 测速采样周期（秒），用于 rpm 换算

// 编码器校准模式：默认关闭（11/29 校准完成），仅在调试时临时开启
#define ENCODER_CALIBRATION_MODE 0U
#define MOTOR_DEBUG_MODE 1U          // 电机调试模式已开启：蓝牙 D/L/R/0 在线调占空比，实测完改回 0U
#define MPU_AXIS_LAYOUT 1U         // MPU6050 轴布局：0=旧布局（Z朝上），1=新布局（X朝上）
#define MPU_AXIS_DIAG_MODE 0U      // MPU6050 轴诊断模式：1=输出六轴原始值，0=正常遥测
#define CAL_DUTY 300                // 校准占空比，允许范围 0~500；开启校准模式时生效
#define CAL_SIDE 0U                 // 0=双轮，1=左轮，2=右轮

// 电机运行模式互斥，避免多个模式同时控制电机或遥测。
#if (MOTOR_DEBUG_MODE + ENCODER_CALIBRATION_MODE + MPU_AXIS_DIAG_MODE) > 1U
#error "MOTOR_DEBUG_MODE, ENCODER_CALIBRATION_MODE and MPU_AXIS_DIAG_MODE are mutually exclusive"
#endif

// 仅在开启校准模式时校验参数合法性
#if ENCODER_CALIBRATION_MODE
#if (CAL_DUTY < 0) || (CAL_DUTY > 500)
#error "CAL_DUTY must be between 0 and 500"
#endif
#if CAL_SIDE > 2U
#error "CAL_SIDE must be 0, 1, or 2"
#endif
#endif

#define SCHED_MAX_TASKS 8U   // 调度器任务表容量上限

#endif
