// 系统模式实现：初始化 OLED/MPU，并在模式 1 中周期更新检测状态与蓝牙报告。
// @author hajihong
// @date 2026-11
#include "system_mode.h"
#include "oled.h"
#include "mpu6050.h"
#include "hc05.h"
#include "balance.h"
#include "telemetry.h"
#include "main.h"
#include <stdio.h>

uint8_t g_system_mode = 1U;   // 当前模式编号；1 表示 MPU6050 检测与显示模式

static uint32_t send_last_tick; // 仅本模块使用：节流蓝牙报告，避免每轮主循环阻塞发送
static uint32_t test_report_last_tick; // 满速测试模式下蓝牙转速上报节流基准

void SystemMode_Init(void)
{
    static const uint16_t calibration_message[] = {  // OLED 字库码点序列，以 0 结束
        0x6821U, 0x51C6U, 0x4E2DU, 0U
    };

    g_system_mode = 1U;
    OLED_Init();   // 初始化屏幕，随后显示传感器校准提示
    OLED_ShowCNString(0U, 0U, calibration_message);
    HAL_Delay(200);   // 等待 MPU6500 上电稳定（数据手册要求，太早读会无应答）
    (void)MPU6050_Prepare();
#if MPU_DEBUG
    MPU6050_Diagnose();   // 上电时通过串口打印 MPU6050 在线状态与原始数据
#endif
    send_last_tick = HAL_GetTick();
    // 把检测结果写进 OLED 的结果页：区分“芯片不在线”和“在线但静止校准失败”
    if (!MPU6050_IsOnline()) {
        OLED_SetResultStatus("MPU6050 ERROR");
    } else if (MPU6050_IsCalibrated() == 0U) {
        OLED_SetResultStatus("MPU CAL ERR");
    } else {
        OLED_SetResultStatus("MPU6050 OK");
    }
}

void Mode1_Task(void)
{
    int16_t raw[6];
    char text[96];
    uint32_t now;

    if (g_system_mode != 1U || g_balance_enable || Balance_GetState() == BAL_STATE_BALANCING) {
        return;   // 非模式1不处理
    }

    // 在同步刷屏前获取本帧状态，避免刷屏耗时被误报为采样过期。
    const char *status = Telemetry_MpuStatus();
    uint8_t valid = Telemetry_IsAttitudeValid();
#if OLED_DASHBOARD_MODE
    OLED_Dashboard();
#endif

    // 每 1 秒才刷新一次显示数据：主循环跑得很快，若每次都读 MPU，
    // 噪声会让 OLED_SetMpuStatus 的内容不断变化，导致 OLED 反复重绘闪烁
    {
        static uint32_t display_last_tick = 0U;
        now = HAL_GetTick();
        if (now - display_last_tick < 1000U) {
#if !OLED_DASHBOARD_MODE
            OLED_Task();   // 仍要调用以处理定时换页
#endif
            return;
        }
        display_last_tick = now;
    }

    if (Balance_IsMotorTest() != 0U) {
        // 满速测试模式：OLED 仪表盘已在上方刷新左右轮转速，这里每 2 秒把转速发到蓝牙，
        // 不再混发 MPU 六轴数据，便于对着手机读编码器测速。
        now = HAL_GetTick();
        if (now - test_report_last_tick >= 2000U) {
            test_report_last_tick = now;
            snprintf(text, sizeof(text), "MOTOR RPM L:%d R:%d\r\n",
                     (int)Telemetry_GetRpmLeft(), (int)Telemetry_GetRpmRight());
            HC05_SendString(text);
        }
        return;
    }

    // 不再二次读取 MPU。复用直立任务的硬件快照，区分通信、校准、姿态失效。
    OLED_SetResultStatus(status);
    if (valid) {
        Telemetry_GetRaw(raw);
        snprintf(text, sizeof(text), "AX:%d AY:%d AZ:%d", raw[0],raw[1],raw[2]);
        OLED_SetMpuStatus(text);
        snprintf(text, sizeof(text), "MPU OK AX:%d AY:%d AZ:%d GX:%d GY:%d GZ:%d\r\n",
                 raw[0],raw[1],raw[2],raw[3],raw[4],raw[5]);
    } else {
        OLED_SetMpuStatus(status);
        snprintf(text, sizeof(text), "MPU %s; stop and retry C\r\n", status);
    }
    if (now - send_last_tick >= 2000U) {
        send_last_tick = now;
        HC05_SendString(text);
    }
    OLED_SetSystemStatus("MODE1 SYSTEM");
#if !OLED_DASHBOARD_MODE
    OLED_Task();   // 执行换页与重绘（内部有节流，不会频繁刷新）
#endif
}
