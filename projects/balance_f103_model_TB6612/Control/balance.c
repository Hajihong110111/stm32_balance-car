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
#include <math.h>

#define FALLEN_ANGLE_DEG 45.0f             // 倾角绝对值超过此值即锁存 FALLEN，单位：度
#define SPEED_TARGET_ANGLE_LIMIT 10.0f     // 速度环输出目标倾角限幅，单位：度
#define PID_GAIN_MAX 1000.0f               // 蓝牙可设置的单个 PID 增益上限

uint8_t g_balance_enable;  // 显式启动请求；上电为 0，不能因参数保存而自动使能

static PID_TypeDef upright_pid;
static PID_TypeDef speed_pid;
static BalanceState balance_state = BAL_STATE_IDLE;
static uint8_t trial;
static uint32_t trial_start;
typedef struct {
    uint8_t pending;
    int8_t sign;
    unsigned consecutive;
} WheelStart;
static WheelStart left_start, right_start;
static uint32_t last_rpm_sequence;
static PID_TypeDef trial_pid;
// 仅供停机后 SWD 读出，按 trace_head 环形覆盖。
typedef struct {
    uint32_t tick, seq;
    float angle, rate, rpm, target, request;
    int16_t pwm;
    uint8_t state, trial;
} ControlSample;
static volatile ControlSample trace[96];
// 与 trace 同索引，保留原 32 字节记录格式。轮速统一为车体前进为正。
typedef struct {
    float left_rpm, right_rpm;
    int16_t left_pwm, right_pwm;
} WheelSample;
static volatile WheelSample wheel_trace[96];
static volatile uint32_t trace_head;

static uint8_t motor_test_mode;   // 蓝牙 M 满速测试模式：1=固定占空比驱动，不走平衡控制
static int16_t balance_pwm;
static float target_angle;
static float balance_trim;
typedef struct {
    uint32_t since, pause_start;
    int8_t sign;
    uint8_t add, stopped, paused, active;
} PairAssist;
static PairAssist assist;
static struct {
    uint32_t stamp;
    int speed, turn, speed_cmd, turn_cmd;
    uint8_t armed, driving, neutral_required;
} remote;

// Only add torque to a persistent low command after two stationary samples.
// A stalled wheel gets one bounded ramp, never a repeating kick.
static int16_t AssistPwm(int pwm, float left, float right, float rate, uint8_t fresh, uint32_t now)
{
    PairAssist *w = &assist;
    int sign = pwm < 0 ? -1 : 1;
    int mag = sign * pwm;
    // Keep direction across zero crossings. Repeated reversals or rapid pitch
    // extend the quiet interval without delaying the underlying PD command.
    if ((pwm && w->sign && w->sign != sign) || !isfinite(rate) ||
        fabsf(rate) >= ASSIST_RATE_DPS) {
        w->paused = 1;
        w->pause_start = now;
    }
    if (pwm) w->sign = sign;
    if (w->paused && now - w->pause_start >= ASSIST_PAUSE_MS) w->paused = 0;
    if (w->paused || mag <= ASSIST_MIN_PWM || mag >= ASSIST_CAP_PWM ||
        !isfinite(left) || !isfinite(right) || sign * left < 0 || sign * right < 0) {
        w->active = w->stopped = w->add = 0;
        return pwm;
    }
    if (!w->active) {
        w->active = 1;
        w->since = now;
    }
    if (fresh) {
        if (left != 0.0f || right != 0.0f) w->stopped = 0;
        else if (w->stopped < 2) ++w->stopped;
    }
    int add = w->add;
    if (w->stopped == 2 && now - w->since < ASSIST_WINDOW_MS)
        add += ASSIST_RISE;
    else
        add = add > ASSIST_DECAY ? add - ASSIST_DECAY : 0;
    if (add > ASSIST_MAX_ADD) add = ASSIST_MAX_ADD;
    if (add > mag - ASSIST_MIN_PWM) add = mag - ASSIST_MIN_PWM;
    if (add > ASSIST_CAP_PWM - mag) add = ASSIST_CAP_PWM - mag;
    w->add = add;
    return pwm + sign * add;
}

float Balance_GetTrim(void) { return balance_trim; }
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
    remote.armed = remote.driving = remote.neutral_required = 0;
    remote.speed = remote.turn = remote.speed_cmd = remote.turn_cmd = 0;
    trial = 0;
    balance_pwm = 0;
    target_angle = balance_trim;
    Motor_SetBoth(0, 0);
}

static void Balance_ResetControllers(void)
{
    PID_Reset(&upright_pid);
    PID_Reset(&speed_pid);
    ctrl_last_tick = HAL_GetTick();
    speed_last_tick = ctrl_last_tick;
    assist = (PairAssist){0};
    last_rpm_sequence = Telemetry_GetRpmSequence();
}

uint8_t Balance_SetTrim(float degrees)
{
    if (!(degrees >= -START_ANGLE_DEG && degrees <= START_ANGLE_DEG) ||
        g_balance_enable || motor_test_mode || balance_state != BAL_STATE_IDLE ||
        balance_pwm != 0) return 0;
    balance_trim = target_angle = degrees;
    Balance_ResetControllers();
    Telemetry_ResetStartWindow();
    return 1;
}

void Balance_Init(void)
{
    balance_trim = BALANCE_TRIM_DEG;
    Balance_ResetPidGains();

    g_balance_enable = 0U;
    motor_test_mode = 0U;
    balance_state = BAL_STATE_IDLE;
    Balance_ResetControllers();
    Balance_Stop();
}

void Balance_ResetPidGains(void)
{
    PID_Init(&upright_pid, BALANCE_DEFAULT_UPRIGHT_KP, BALANCE_DEFAULT_UPRIGHT_KI,
             BALANCE_DEFAULT_UPRIGHT_KD, 100.0f, 30.0f, 0.2f, -1000.0f, 1000.0f);
    PID_Init(&speed_pid, BALANCE_DEFAULT_SPEED_KP, BALANCE_DEFAULT_SPEED_KI,
             BALANCE_DEFAULT_SPEED_KD, 100.0f, 30.0f, 0.2f,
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

static void lock_stop(void)
{
    g_balance_enable = 0;
    balance_state = BAL_STATE_FALLEN;
    Balance_Stop();
    Balance_ResetControllers();
}

void Balance_CheckTimeout(void)
{
    if (!g_balance_enable) return;
    uint32_t now = HAL_GetTick();
    if (!Telemetry_IsAttitudeValid() || now - ctrl_last_tick > IMU_FRESH_MS) {
        lock_stop();
    } else if (trial && now - trial_start >= TRIAL_TIMEOUT_MS) {
        Balance_SetEnable(0);
        Balance_Reset();
    }
}

uint8_t Balance_StartTrial(void)
{
    if (motor_test_mode || balance_state != BAL_STATE_IDLE || g_balance_enable ||
        !Telemetry_CanStart()) return 0;
    Balance_SetEnable(1);
    if (!g_balance_enable) return 0;
    trial_pid = upright_pid;
    trial_pid.ki = 0;
    PID_Reset(&trial_pid);
    trial_start = HAL_GetTick();
    left_start = right_start = (WheelStart){ .pending = 1U };
    last_rpm_sequence = Telemetry_GetRpmSequence();
    trial = 1;
    return 1;
}

// 仅在 T 的第一次起动时补偿。按新测速帧计数，撤销、反向或退出后不再触发。
static int16_t Trial_WheelPwm(WheelStart *wheel, int16_t pwm, float rpm,
                              uint8_t fresh, uint32_t now)
{
    if (!wheel->pending) return pwm;
    int sign = (pwm > 0) - (pwm < 0);
    int magnitude = sign * pwm;
    if (now - trial_start >= TRIAL_START_MS ||
        (wheel->sign && sign != wheel->sign) ||
        magnitude >= TRIAL_START_CAP_PWM || !isfinite(rpm) ||
        sign * rpm <= -TRIAL_START_RPM) {
        wheel->pending = 0U;
        return pwm;
    }
    if (magnitude < TRIAL_START_MIN_PWM) {
        if (wheel->sign) wheel->pending = 0U;
        return pwm;
    }
    if (!wheel->sign) {
        // 首次施加命令之前已在转动的轮子不额外加力。
        if (fabsf(rpm) >= TRIAL_START_RPM) {
            wheel->pending = 0U;
            return pwm;
        }
        wheel->sign = sign;
    } else if (fresh) {
        wheel->consecutive = sign * rpm >= TRIAL_START_RPM ? wheel->consecutive + 1U : 0U;
        if (wheel->consecutive >= TRIAL_START_SAMPLES) {
            wheel->pending = 0U;
            return pwm;
        }
    }
    magnitude += TRIAL_START_ADD_PWM;
    if (magnitude > TRIAL_START_CAP_PWM) magnitude = TRIAL_START_CAP_PWM;
    return (int16_t)(sign * magnitude);
}

static int StickScale(int v, int limit)
{
    if (v < -REMOTE_DEAD) return (v + REMOTE_DEAD) * limit / (REMOTE_RANGE - REMOTE_DEAD);
    if (v > REMOTE_DEAD) return (v - REMOTE_DEAD) * limit / (REMOTE_RANGE - REMOTE_DEAD);
    return 0;
}

static int Approach(int current, int target, int step)
{
    if (target > current + step) return current + step;
    if (target < current - step) return current - step;
    return target;
}

// B -> joystick. Never start the motor, change the setpoint or reset a PID here.
uint8_t Balance_TakeRemote(void)
{
    if (!g_balance_enable || balance_state!=BAL_STATE_BALANCING || trial ||
        motor_test_mode || !Telemetry_IsAttitudeValid() ||
        remote.speed || remote.turn || remote.speed_cmd || remote.turn_cmd) return 0;
    remote.driving=1;
    remote.neutral_required=1;
    remote.stamp=HAL_GetTick();
    return 1;
}

static void scope16(uint8_t *out, int16_t value)
{
    out[0]=(uint8_t)value;
    out[1]=(uint8_t)((uint16_t)value>>8);
}

// One main-loop snapshot. Units: centidegrees, 0.1 rpm, permille, 0.01 rpm*s.
void Balance_ScopeFrame(uint8_t f[20], uint32_t now)
{
    uint8_t valid=Telemetry_IsAttitudeValid();
    uint32_t age=now-remote.stamp;
    uint8_t running=balance_state==BAL_STATE_BALANCING && trace_head;
    unsigned i=(trace_head-1U)%96U;
    float rpm=Telemetry_GetAverageRpm();
    if(!isfinite(rpm))rpm=0;
    f[0]=0xfa;
    scope16(f+1,(int16_t)now);
    scope16(f+3,valid?(int16_t)(Telemetry_GetFusedAngle()*100):0);
    scope16(f+5,(int16_t)(target_angle*100));
    scope16(f+7,(int16_t)(fmaxf(-3276,fminf(3276,rpm))*10));
    scope16(f+9,running?wheel_trace[i].left_pwm:balance_pwm);
    scope16(f+11,running?wheel_trace[i].right_pwm:balance_pwm);
    scope16(f+13,(int16_t)(speed_pid.integral*100));
    f[15]=(uint8_t)remote.speed_cmd;
    f[16]=(uint8_t)remote.speed;
    f[17]=!remote.driving?255:age>=1270?254:(uint8_t)(age/5);
    f[18]=(uint8_t)balance_state | (remote.driving<<2) | (remote.neutral_required<<3)
         | ((remote.driving && age>=REMOTE_TIMEOUT_MS)<<4) | (valid<<5) | (trial<<6) | (motor_test_mode<<7);
    f[19]=0;
    for(unsigned j=0;j<19;j++) f[19]^=f[j];
}

void Balance_Remote(int forward, int turn, uint8_t on, uint8_t centered, uint32_t received)
{
    uint32_t age = HAL_GetTick() - received;
    if (!on) {
        Balance_SetEnable(0);
        Balance_Reset();
        remote.armed = centered && age < REMOTE_TIMEOUT_MS;
        remote.stamp = received;
        return;
    }
    if (age >= REMOTE_TIMEOUT_MS || trial || motor_test_mode) return;
    if (!remote.driving) {
        uint8_t ready = remote.armed && received - remote.stamp <= REMOTE_ARM_MS;
        remote.armed = 0; // An unsuccessful ON edge cannot start later.
        if (!ready || !centered || balance_state != BAL_STATE_IDLE || g_balance_enable ||
            !Telemetry_CanStart() || fabsf(Telemetry_GetFusedAngle()-balance_trim)>3.0f ||
            fabsf(Telemetry_GetRpmLeft())>3 || fabsf(Telemetry_GetRpmRight())>3) return;
        Balance_SetEnable(1);
        if (!g_balance_enable) return;
        remote.driving = 1;
    }
    // The app may send only when a widget changes. Idle silence with sticks
    // already centered is OK, but never resume a timed-out movement on reconnect.
    if (received - remote.stamp >= REMOTE_TIMEOUT_MS &&
        (remote.speed_cmd || remote.turn_cmd)) remote.neutral_required = 1;
    if (remote.neutral_required && !centered) return;
    remote.neutral_required = 0;
    remote.stamp = received;
    remote.speed_cmd = StickScale(forward, REMOTE_MAX_RPM);
    remote.turn_cmd = StickScale(turn, REMOTE_TURN_PWM);
}

void Balance_Task(void)
{
    float angle = Telemetry_GetFusedAngle();
    uint32_t now = HAL_GetTick();
    float ctrl_dt = Balance_GetElapsedSeconds(now, &ctrl_last_tick);

    if (motor_test_mode != 0U)
    {
        // 满速测试优先于平衡控制：不检查姿态，也不受 FALLEN 锁存影响，保证电机持续满转
        g_balance_enable = 0U;
        balance_state = BAL_STATE_IDLE;
        target_angle = balance_trim;
        balance_pwm = MOTOR_TEST_DUTY;
        Motor_SetBoth(MOTOR_TEST_DUTY, MOTOR_TEST_DUTY);
        return;
    }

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
        lock_stop();
        return;
    }

    if (fabsf(angle) > FALLEN_ANGLE_DEG || fabsf(angle - balance_trim) > FALLEN_ANGLE_DEG)
    {
        lock_stop();
        return;
    }

    if (balance_state == BAL_STATE_FALLEN)
    {
        Balance_Stop();
        return;
    }

    if (balance_state == BAL_STATE_IDLE) {
        if (!g_balance_enable) return;
        if (!Telemetry_CanStart()) { Balance_SetEnable(0); return; }
        balance_state = BAL_STATE_BALANCING;
        Balance_ResetControllers();
        return;
    }
    if (!g_balance_enable) { Balance_Reset(); return; }
    if (trial && now - trial_start >= TRIAL_TIMEOUT_MS) {
        Balance_SetEnable(0);
        Balance_Reset();
        return;
    }

    if (remote.driving && (remote.speed_cmd || remote.turn_cmd) &&
        now - remote.stamp >= REMOTE_TIMEOUT_MS) {
        remote.speed_cmd = remote.turn_cmd = 0;
        remote.neutral_required = 1;
    }
    if (!trial && (uint32_t)(now - speed_last_tick) >= TASK_SPEED_MS)
    {
        // Forward is positive after the right encoder mounting correction.
        float average_rpm = Telemetry_GetAverageRpm();
        float speed_dt = Balance_GetElapsedSeconds(now, &speed_last_tick);
        remote.speed = Approach(remote.speed, remote.speed_cmd, remote.speed_cmd ? 2 : 4);
        target_angle = balance_trim + PID_Calc(&speed_pid, remote.speed, average_rpm, speed_dt);
    }

    float rate = Telemetry_PitchRate();
    PID_TypeDef *active = trial ? &trial_pid : &upright_pid;
    float output = PID_CalcRate(active, target_angle, angle, rate, ctrl_dt);
    if (!isfinite(active->requested) || !Telemetry_IsAttitudeValid()) { lock_stop(); return; }
    // Positive pitch commands forward motion. Driver maps chassis sign to GPIO.
    balance_pwm = Balance_ClampPwm(-output);
    if (trial) {
        if (balance_pwm > TRIAL_PWM_LIMIT) balance_pwm = TRIAL_PWM_LIMIT;
        if (balance_pwm < -TRIAL_PWM_LIMIT) balance_pwm = -TRIAL_PWM_LIMIT;
    }
    int16_t left_pwm = balance_pwm, right_pwm = balance_pwm;
    float left_rpm = Telemetry_GetRpmLeft(), right_rpm = Telemetry_GetRpmRight();
    uint32_t seq = Telemetry_GetRpmSequence();
    uint8_t fresh = seq != last_rpm_sequence;
    last_rpm_sequence = seq;
    if (trial) {
        left_pwm = Trial_WheelPwm(&left_start, balance_pwm, left_rpm, fresh, now);
        right_pwm = Trial_WheelPwm(&right_start, balance_pwm, right_rpm, fresh, now);
    } else {
        left_pwm = right_pwm = AssistPwm(balance_pwm, left_rpm, right_rpm, rate, fresh, now);
        // Preserve common-mode balance torque even near the driver limits.
        remote.turn = Approach(remote.turn, remote.turn_cmd, 5);
        int room = 1000 - (left_pwm < 0 ? -left_pwm : left_pwm);
        int diff = remote.turn > room ? room : remote.turn < -room ? -room : remote.turn;
        left_pwm += diff;
        right_pwm -= diff;
    }
    Motor_SetBoth(left_pwm, right_pwm);
    wheel_trace[trace_head % 96U] = (WheelSample){
        left_rpm, right_rpm, left_pwm, right_pwm
    };
    trace[trace_head % 96U] = (ControlSample){
        now, trace_head, angle, rate, Telemetry_GetAverageRpm(), target_angle,
        -active->requested, balance_pwm, (uint8_t)balance_state, trial
    };
    trace_head++;
}

void Balance_SetEnable(uint8_t en)
{
    if (!en) {
        g_balance_enable = 0;
        Balance_Stop();
        if (balance_state == BAL_STATE_BALANCING) balance_state = BAL_STATE_IDLE;
    } else if (!g_balance_enable && !motor_test_mode &&
               balance_state == BAL_STATE_IDLE && Telemetry_CanStart()) {
        Balance_Stop();
        Balance_ResetControllers();
        trace_head = 0;
        g_balance_enable = 1;
    }
}

void Balance_Reset(void)
{
    if (g_balance_enable != 0U)
    {
        return;
    }

    motor_test_mode = 0U;   // 停止/复位同时退出满速测试模式
    balance_state = BAL_STATE_IDLE;
    Balance_ResetControllers();
    Balance_Stop();
}

void Balance_SetMotorTest(uint8_t en)
{
    if (en != 0U)
    {
        g_balance_enable = 0U;
        motor_test_mode = 1U;
    }
    else
    {
        motor_test_mode = 0U;
        Balance_Stop();
    }
    balance_state = BAL_STATE_IDLE;
    Balance_ResetControllers();
}

uint8_t Balance_IsMotorTest(void)
{
    return motor_test_mode;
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
