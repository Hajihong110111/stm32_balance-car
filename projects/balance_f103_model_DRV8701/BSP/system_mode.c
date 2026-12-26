// 系统模式实现：初始化 OLED/MPU，并在模式 1 中周期更新检测状态与蓝牙报告。
// @author hajihong
// @date 2026-11
#include "system_mode.h"
#include "oled.h"
#include "mpu6050.h"
#include "hc05.h"
#include "main.h"
#include <stdio.h>

uint8_t g_system_mode = 1U;   // 当前模式编号；1 表示 MPU6050 检测与显示模式

static uint8_t mpu_present;     // MPU6050 是否初始化成功（1=在线）
static uint32_t send_last_tick; // 仅本模块使用：节流蓝牙报告，避免每轮主循环阻塞发送

void SystemMode_Init(void)
{
    static const uint16_t calibration_message[] = {  // OLED 字库码点序列，以 0 结束
        0x6821U, 0x51C6U, 0x4E2DU, 0U
    };

    g_system_mode = 1U;
    OLED_Init();   // 初始化屏幕，随后显示传感器校准提示
    OLED_ShowCNString(0U, 0U, calibration_message);
    HAL_Delay(200);   // 等待 MPU6500 上电稳定（数据手册要求，太早读会无应答）
    mpu_present = MPU6050_Init();
#if MPU_DEBUG
    MPU6050_Diagnose();   // 上电时通过串口打印 MPU6050 在线状态与原始数据
#endif
    send_last_tick = HAL_GetTick();
    // 把检测结果写进 OLED 的结果页
    if (mpu_present != 0U) {
        OLED_SetResultStatus("MPU6050 OK");
    } else {
        OLED_SetResultStatus("MPU6050 ERROR");
    }
}

void Mode1_Task(void)
{
    int16_t ax = 0, ay = 0, az = 0;   // 三轴加速度原始值
    int16_t gx = 0, gy = 0, gz = 0;   // 三轴角速度原始值
    char text[96];
    uint32_t now;

    if (g_system_mode != 1U) {
        return;   // 非模式1不处理
    }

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

    if (mpu_present != 0U) {
        if (MPU6050_ReadRaw(&ax, &ay, &az, &gx, &gy, &gz) != 0U) {
            // OLED 只显示加速度（屏幕宽度有限）；AT 表示 "加速度"
            snprintf(text, sizeof(text),
                     "WHO:OK AX:%d AY:%d AZ:%d", (int)ax, (int)ay, (int)az);
            OLED_SetMpuStatus(text);
            OLED_SetResultStatus("MPU6050 OK");

            // 蓝牙每 2 秒上报一次完整六轴数据给手机 APP
            now = HAL_GetTick();
            if (now - send_last_tick >= 2000U) {
                send_last_tick = now;
                snprintf(text, sizeof(text),
                         "MPU6050检测正常 加速度X:%d Y:%d Z:%d 陀螺X:%d Y:%d Z:%d\r\n",
                         (int)ax, (int)ay, (int)az, (int)gx, (int)gy, (int)gz);
                HC05_SendString(text);
            }
        } else {
            // 读取失败：OLED 与蓝牙都提示检查接线
            OLED_SetMpuStatus("MPU6050 READ ERROR");
            OLED_SetResultStatus("MPU6050 ERROR");
            now = HAL_GetTick();
            if (now - send_last_tick >= 2000U) {
                send_last_tick = now;
                HC05_SendString("MPU6050检测失败 请检查接线\r\n");
            }
        }
    } else {
        // 初始化就失败：MPU 不在线
        OLED_SetMpuStatus("MPU6050 ERROR");
        OLED_SetResultStatus("MPU6050 ERROR");
        now = HAL_GetTick();
        if (now - send_last_tick >= 2000U) {
            send_last_tick = now;
            HC05_SendString("MPU6050检测失败 请检查接线\r\n");
        }
    }

    OLED_SetSystemStatus("MODE1 SYSTEM");
#if !OLED_DASHBOARD_MODE
    OLED_Task();   // 执行换页与重绘（内部有节流，不会频繁刷新）
#endif
}
