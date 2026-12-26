// MPU6050/MPU6500 驱动实现：配置采样、校准陀螺零偏，并提供带零偏修正的六轴数据。
// @author hajihong
// @date 2026-11
#include "mpu6050.h"
#include "main.h"
#if MPU_DEBUG
#include <stdio.h>
#endif

#define MPU6050_ADDRESS (0x68U << 1)   // I2C 写地址：7 位 0x68 左移 1 位（AD0 接地）
#define MPU6050_REG_PWR_MGMT_1 0x6BU   // 电源管理 1：睡眠位、时钟源
#define MPU6050_REG_SMPLRT_DIV 0x19U   // 采样率分频
#define MPU6050_REG_CONFIG 0x1AU       // 配置（数字低通滤波）
#define MPU6050_REG_GYRO_CONFIG 0x1BU  // 陀螺仪量程配置（±250/±500/±1000/±2000 °/s）
#define MPU6050_REG_ACCEL_CONFIG 0x1CU // 加速度量程配置（±2/±4/±8/±16 g）
#define MPU6050_REG_ACCEL_XOUT_H 0x3BU // 加速度 X 高字节（连续 14 字节数据起始地址）
#define MPU6050_REG_WHO_AM_I 0x75U     // 器件身份寄存器：MPU6050=0x68，MPU6500=0x70

#define MPU6050_CALIBRATION_SAMPLES 500U       // 静止采样数量，用平均值估计陀螺零偏
#define MPU6050_CALIBRATION_DELAY_MS 2U        // 采样间隔，单位：毫秒

extern I2C_HandleTypeDef hi2c2;   // main.c 中初始化的硬件 I2C2

static int16_t bias_gx;         // 最近一次成功校准得到的三轴陀螺零偏，单位：LSB
static int16_t bias_gy;
static int16_t bias_gz;
static uint8_t mpu_calibrated;  // 校准成功后置 1；失败时禁止平衡控制启动

static uint8_t MPU6050_ReadRawUncalibrated(int16_t *ax, int16_t *ay, int16_t *az,
                                           int16_t *gx, int16_t *gy, int16_t *gz)
{
    uint8_t data[14];

    if (ax == NULL || ay == NULL || az == NULL ||
        gx == NULL || gy == NULL || gz == NULL) {
        return 0U;
    }

    if (HAL_I2C_Mem_Read(&hi2c2, MPU6050_ADDRESS, MPU6050_REG_ACCEL_XOUT_H,
                         I2C_MEMADD_SIZE_8BIT, data, sizeof(data), 3U) != HAL_OK) {
        return 0U;
    }

    *ax = (int16_t)(((uint16_t)data[0] << 8) | data[1]);
    *ay = (int16_t)(((uint16_t)data[2] << 8) | data[3]);
    *az = (int16_t)(((uint16_t)data[4] << 8) | data[5]);
    *gx = (int16_t)(((uint16_t)data[8] << 8) | data[9]);
    *gy = (int16_t)(((uint16_t)data[10] << 8) | data[11]);
    *gz = (int16_t)(((uint16_t)data[12] << 8) | data[13]);
    return 1U;
}

static int16_t MPU6050_SubtractBias(int16_t value, int16_t bias)
{
    int32_t corrected = (int32_t)value - (int32_t)bias;

    if (corrected > INT16_MAX) {
        corrected = INT16_MAX;
    } else if (corrected < INT16_MIN) {
        corrected = INT16_MIN;
    }

    return (int16_t)corrected;
}

uint8_t MPU6050_Init(void)
{
    uint8_t who = 0U;
    uint8_t value;
    uint8_t retry;

    mpu_calibrated = 0U;

    // 第一步：带重试的设备探测。上电初期 MPU 可能尚未就绪，首次访问失败后
    // HAL 会留下 AF（应答失败）标志，若不清除，后续所有访问都会连续失败
    for (retry = 0U; retry < 5U; retry++) {
        if (HAL_I2C_IsDeviceReady(&hi2c2, MPU6050_ADDRESS, 3U, 100U) == HAL_OK) {
            break;
        }
        __HAL_I2C_CLEAR_FLAG(&hi2c2, I2C_FLAG_AF);   // 清除应答失败标志，允许下一次重试
        HAL_Delay(50);
    }

    // 读 WHO_AM_I 确认芯片在线
    if (HAL_I2C_Mem_Read(&hi2c2, MPU6050_ADDRESS, MPU6050_REG_WHO_AM_I,
                         I2C_MEMADD_SIZE_8BIT, &who, 1U, 100U) != HAL_OK) {
        return 0U;
    }
    // 接受 0x68(MPU6050) 与 0x70(MPU6500，寄存器兼容)
    if (who != 0x68U && who != 0x70U) {
        return 0U;
    }

    value = 0x80U;   // 复位芯片，恢复寄存器默认值
    if (HAL_I2C_Mem_Write(&hi2c2, MPU6050_ADDRESS, MPU6050_REG_PWR_MGMT_1,
                           I2C_MEMADD_SIZE_8BIT, &value, 1U, 100U) != HAL_OK) {
        return 0U;
    }
    HAL_Delay(100U);

    value = 0x01U;   // 使用 X 轴陀螺仪 PLL 时钟源
    if (HAL_I2C_Mem_Write(&hi2c2, MPU6050_ADDRESS, MPU6050_REG_PWR_MGMT_1,
                           I2C_MEMADD_SIZE_8BIT, &value, 1U, 100U) != HAL_OK) {
        return 0U;
    }
    HAL_Delay(35U);

    value = 0x04U;   // DLPF 开启时 1 kHz/(1+4)=200 Hz
    if (HAL_I2C_Mem_Write(&hi2c2, MPU6050_ADDRESS, MPU6050_REG_SMPLRT_DIV,
                           I2C_MEMADD_SIZE_8BIT, &value, 1U, 100U) != HAL_OK) {
        return 0U;
    }
    value = 0x03U;   // 陀螺仪 DLPF 带宽约 44 Hz
    if (HAL_I2C_Mem_Write(&hi2c2, MPU6050_ADDRESS, MPU6050_REG_CONFIG,
                           I2C_MEMADD_SIZE_8BIT, &value, 1U, 100U) != HAL_OK) {
        return 0U;
    }
    value = 0x08U;   // 陀螺仪量程 ±500 °/s
    if (HAL_I2C_Mem_Write(&hi2c2, MPU6050_ADDRESS, MPU6050_REG_GYRO_CONFIG,
                           I2C_MEMADD_SIZE_8BIT, &value, 1U, 100U) != HAL_OK) {
        return 0U;
    }
    value = 0x00U;   // 加速度量程 ±2 g（灵敏度 16384 LSB/g）
    if (HAL_I2C_Mem_Write(&hi2c2, MPU6050_ADDRESS, MPU6050_REG_ACCEL_CONFIG,
                           I2C_MEMADD_SIZE_8BIT, &value, 1U, 100U) != HAL_OK) {
        return 0U;
    }

    return MPU6050_Calibrate();
}

uint8_t MPU6050_ReadRaw(int16_t *ax, int16_t *ay, int16_t *az,
                        int16_t *gx, int16_t *gy, int16_t *gz)
{
    if (MPU6050_ReadRawUncalibrated(ax, ay, az, gx, gy, gz) == 0U) {
        return 0U;
    }

    *gx = MPU6050_SubtractBias(*gx, bias_gx);
    *gy = MPU6050_SubtractBias(*gy, bias_gy);
    *gz = MPU6050_SubtractBias(*gz, bias_gz);
    return 1U;
}

uint8_t MPU6050_Calibrate(void)
{
    int32_t sum_gx = 0;
    int32_t sum_gy = 0;
    int32_t sum_gz = 0;
    int16_t ax, ay, az, gx, gy, gz;

    mpu_calibrated = 0U;
    for (uint16_t i = 0U; i < MPU6050_CALIBRATION_SAMPLES; i++) {
        if (MPU6050_ReadRawUncalibrated(&ax, &ay, &az, &gx, &gy, &gz) == 0U) {
            return 0U;
        }

        sum_gx += gx;
        sum_gy += gy;
        sum_gz += gz;
        HAL_Delay(MPU6050_CALIBRATION_DELAY_MS);
    }

    bias_gx = (int16_t)(sum_gx / (int32_t)MPU6050_CALIBRATION_SAMPLES);
    bias_gy = (int16_t)(sum_gy / (int32_t)MPU6050_CALIBRATION_SAMPLES);
    bias_gz = (int16_t)(sum_gz / (int32_t)MPU6050_CALIBRATION_SAMPLES);
    mpu_calibrated = 1U;
    return 1U;
}

uint8_t MPU6050_IsCalibrated(void)
{
    return mpu_calibrated;
}

void MPU6050_GetBias(int16_t *gx, int16_t *gy, int16_t *gz)
{
    if (gx != NULL) {
        *gx = bias_gx;
    }
    if (gy != NULL) {
        *gy = bias_gy;
    }
    if (gz != NULL) {
        *gz = bias_gz;
    }
}

#if MPU_DEBUG
void MPU6050_Diagnose(void)
{
    uint8_t who = 0U;
    int16_t ax, ay, az, gx, gy, gz;
    HAL_StatusTypeDef status;
    uint8_t retry;

    printf("\r\n===== MPU6050 诊断 =====\r\n");

    // 0) 先探测设备是否应答（比直接读寄存器更可靠，失败能看出具体错误码）
    printf("I2C2 状态=0x%02X, 错误码=0x%02X\r\n",
           (unsigned int)hi2c2.State, (unsigned int)HAL_I2C_GetError(&hi2c2));
    status = HAL_ERROR;
    for (retry = 0U; retry < 5U; retry++) {
        if (HAL_I2C_IsDeviceReady(&hi2c2, MPU6050_ADDRESS, 3U, 100U) == HAL_OK) {
            status = HAL_OK;
            printf("设备探测成功（第 %d 次重试）\r\n", retry + 1U);
            break;
        }
        __HAL_I2C_CLEAR_FLAG(&hi2c2, I2C_FLAG_AF);   // 清 AF 标志，否则后续探测会连锁失败
        HAL_Delay(50);   // 探测失败稍等再试，给芯片上电稳定时间
    }
    if (status != HAL_OK) {
        printf("[失败] 探测 0x%02X 无应答，错误码=0x%02X\r\n",
               MPU6050_ADDRESS, (unsigned int)HAL_I2C_GetError(&hi2c2));
        printf("提示：AD0 接地时地址应为 0x%02X（7位 0x68），确认 VCC/GND 与 PB10/PB11\r\n",
               MPU6050_ADDRESS);
        return;
    }

    // 1) 读 WHO_AM_I 寄存器确认芯片型号
    status = HAL_I2C_Mem_Read(&hi2c2, MPU6050_ADDRESS, MPU6050_REG_WHO_AM_I,
                              I2C_MEMADD_SIZE_8BIT, &who, 1U, 100U);
    if (status != HAL_OK) {
        printf("[失败] 读 WHO_AM_I 错误码=0x%02X\r\n", (unsigned int)HAL_I2C_GetError(&hi2c2));
        return;
    }
    printf("WHO_AM_I = 0x%02X %s\r\n", who,
           (who == 0x68U) ? "(MPU6050，在线)" :
           (who == 0x70U) ? "(MPU6500，兼容)" : "(未知芯片)");

    // 2) 连续读 3 次原始数据，观察数值是否在变化（静止时 Z 轴加速度应接近 ±16384）
    for (uint8_t i = 0U; i < 3U; i++) {
        if (MPU6050_ReadRaw(&ax, &ay, &az, &gx, &gy, &gz) != 0U) {
            printf("[%d] AX=%6d AY=%6d AZ=%6d  GX=%6d GY=%6d GZ=%6d\r\n",
                   i + 1U, (int)ax, (int)ay, (int)az, (int)gx, (int)gy, (int)gz);
        } else {
            printf("[%d] 读取数据失败\r\n", i + 1U);
        }
        HAL_Delay(200);
    }
    printf("========================\r\n");
}
#else
void MPU6050_Diagnose(void)
{
}
#endif
