// MPU6050/兼容 MPU6500 的初始化、六轴读取与零偏校准接口。
// @author hajihong
// @date 2026-11
#ifndef MPU6050_H
#define MPU6050_H

#include <stdint.h>

#ifndef MPU_DEBUG
#define MPU_DEBUG 0U
#endif

// 仅在上电或明确停机重试时调用。初始化/校准最多尝试两次。
uint8_t MPU6050_Prepare(void);
// OLED、串口共用。BUS 总线未释放，OFF 探测失败，ID 型号不符，IO 读写失败，ACC/MOV/GYR 校准失败。
const char *MPU6050_Status(void);

// 使用硬件 I2C2（PB10/PB11）探测并配置器件，不执行校准；1=芯片在线且配置成功，0=失败。
uint8_t MPU6050_Init(void);

// 返回最近一次 MPU6050_Init() 的在线探测结果（1=在线）；在线不代表已校准。
uint8_t MPU6050_IsOnline(void);

// 读取加速度与扣除零偏后的角速度，单位均为 LSB；六个输出指针都必须有效，1=成功。
uint8_t MPU6050_ReadRaw(int16_t *ax, int16_t *ay, int16_t *az,
                        int16_t *gx, int16_t *gy, int16_t *gz);

// 静止窗口内采样并校验后求陀螺零偏；1=成功，0=采样失败或未满足静止条件。
uint8_t MPU6050_Calibrate(void);

// 返回最近一次 MPU6050_Calibrate() 是否成功。
uint8_t MPU6050_IsCalibrated(void);

// 将三轴陀螺零偏（LSB）写入非空输出指针；各指针可单独为 NULL。
void MPU6050_GetBias(int16_t *gx, int16_t *gy, int16_t *gz);

// MPU_DEBUG 启用时通过调试串口打印器件标识与原始采样。
void MPU6050_Diagnose(void);

#endif
