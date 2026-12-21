// 周期任务时基与调试校准配置；周期单位为毫秒。
// @author hajihong
// @date 2026-11
#ifndef CONFIG_H
#define CONFIG_H

// 调度器任务周期（单位：毫秒），由 main.c 的 Scheduler_Register 使用
#define TASK_HEARTBEAT_MS 500U   // 心跳 LED 每 500ms 翻转一次（完整亮灭周期为 1s）
#define TASK_OLED_MS 500U        // OLED 任务间隔，降低软 I2C 刷新对控制任务的阻塞
#define TASK_CTRL_MS 5U          // 姿态采集和直立环间隔
#define TASK_SPEED_MS 20U        // 编码器测速及可选 VOFA+ 发送间隔
// B 模式低速补偿，PWM 单位为千分之一，步长按 5 ms 控制周期。
#define ASSIST_MIN_PWM 25
#define ASSIST_CAP_PWM 70
#define ASSIST_MAX_ADD 15
#define ASSIST_PAUSE_MS 250U
#define ASSIST_RATE_DPS 30.0f
#define ASSIST_RISE 2
#define ASSIST_DECAY 4
#define ASSIST_WINDOW_MS 120U
#define ENCODER_TASK_DT_S ((float)TASK_SPEED_MS / 1000.0f)   // 测速采样周期（秒），用于 rpm 换算
#define TELEMETRY_SEND_ENABLE 0U // TB6612 工程 PA2/PA3 已用作方向脚，禁用 VOFA 串口发送，避免阻塞控制环

// 编码器校准模式：默认关闭（11/29 校准完成），仅在调试时临时开启
#define ENCODER_CALIBRATION_MODE 0U
#define MPU_AXIS_LAYOUT 1U         // MPU6050 轴布局：0=旧布局（Z朝上），1=新布局（X朝上）
#define MPU_AXIS_DIAG_MODE 0U      // MPU6050 轴诊断模式：1=输出六轴原始值，0=正常遥测
#define CAL_DUTY 300                // 校准占空比，允许范围 0~500；开启校准模式时生效
#define CAL_SIDE 0U                 // 0=双轮，1=左轮，2=右轮

// T 仅作架空方向检查。与满速 M 分开，不修改已加载的增益。
#define BALANCE_TRIM_DEG (-4.25f)  // 2026-12-19 实测调参工作点（用户确认），前倾为正
// 上电默认 PID（Flash 参数页有效时仍以参数页为准）
#define BALANCE_DEFAULT_UPRIGHT_KP 54.0f
#define BALANCE_DEFAULT_UPRIGHT_KI 2.0f
#define BALANCE_DEFAULT_UPRIGHT_KD 2.8f
#define BALANCE_DEFAULT_SPEED_KP 0.08f
#define BALANCE_DEFAULT_SPEED_KI 0.05f
#define BALANCE_DEFAULT_SPEED_KD 0.0f
#define REMOTE_TIMEOUT_MS 350U
#define REMOTE_ARM_MS 5000U
#define REMOTE_MAX_RPM 25
#define REMOTE_TURN_PWM 80
#define REMOTE_DEAD 8
#define REMOTE_RANGE 90
#define TRIAL_PWM_LIMIT 100
#define TRIAL_TIMEOUT_MS 400U
// 仅 T 架空试验。两轮采用相同的千分比限幅，分别判断起转。
#define TRIAL_START_MIN_PWM 50
#define TRIAL_START_ADD_PWM 32
#define TRIAL_START_CAP_PWM 100
#define TRIAL_START_MS 100U
#define TRIAL_START_RPM 3.0f
#define TRIAL_START_SAMPLES 3U
#if TRIAL_START_CAP_PWM > TRIAL_PWM_LIMIT || TRIAL_START_MIN_PWM <= 0 || \
    TRIAL_START_MIN_PWM >= TRIAL_START_CAP_PWM || TRIAL_START_ADD_PWM <= 0 || \
    TRIAL_START_MS > TRIAL_TIMEOUT_MS || TRIAL_START_SAMPLES < 2U || \
    TRIAL_START_SAMPLES * TASK_SPEED_MS > TRIAL_START_MS
#error "Invalid wheel trial limits"
#endif
#define IMU_FRESH_MS 15U
#define START_ANGLE_DEG 12.0f
#define START_RATE_DPS 8.0f
#define START_STILL_MS 100U
// 蓝牙 M 满速测试模式：两轮以固定占空比正转，用于测驱动板、电机转向并观察编码器转速；
// 正常上电仍为待机，该模式只在发蓝牙 M 后生效，发 S 或再次发 M 退出。
#define MOTOR_TEST_DUTY 1000        // 满速测试占空比，允许范围 0~1000（1000 为满占空比）
#if (MOTOR_TEST_DUTY < 0) || (MOTOR_TEST_DUTY > 1000)
#error "MOTOR_TEST_DUTY must be between 0 and 1000"
#endif

// MPU6050 上电静止校准窗口：500 点约 1.5~2 s，期间需保持静止。
// 任一条件不满足即判校准失败，防止把晃动/手持的运动角速度记成零偏。
#define MPU6050_CAL_SAMPLES 500U
#define MPU6050_CAL_INTERVAL_MS 2U
#define MPU6050_CAL_WARMUP_SAMPLES 30U   // 上电配置后先丢弃的样本数，等输出寄存器建立有效数据
#define MPU6050_CAL_ACC_MIN_LSB 14746U   // 加速度模长下限 0.90 g
#define MPU6050_CAL_ACC_MAX_LSB 18022U   // 加速度模长上限 1.10 g
#define MPU6050_CAL_ACC_SPAN_LSB 1638U   // 单轴加速度峰峰值上限 0.10 g
#define MPU6050_CAL_GYRO_SPAN_LSB 656U   // 单轴陀螺峰峰值上限 10 °/s
#define MPU6050_CAL_BIAS_MAX_LSB 1310U   // 零偏均值上限 20 °/s（MPU6050 手册零偏范围）

// 校准与诊断模式互斥，避免多个模式同时控制电机或遥测。
#if (ENCODER_CALIBRATION_MODE + MPU_AXIS_DIAG_MODE) > 1U
#error "ENCODER_CALIBRATION_MODE and MPU_AXIS_DIAG_MODE are mutually exclusive"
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
