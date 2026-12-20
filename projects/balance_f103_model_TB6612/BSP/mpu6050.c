// MPU6050/MPU6500 驱动实现：配置采样、校准陀螺零偏，并提供带零偏修正的六轴数据。
// @author hajihong
// @date 2026-11
#include "mpu6050.h"
#include "config.h"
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

extern I2C_HandleTypeDef hi2c2;   // main.c 中初始化的硬件 I2C2

static int16_t bias_gx;         // 最近一次成功校准得到的三轴陀螺零偏，单位：LSB
static int16_t bias_gy;
static int16_t bias_gz;
static const char *mpu_status = "OFF";
static volatile uint8_t mpu_id;  // SWD 观测本次实际 WHO_AM_I
static uint8_t mpu_online;      // WHO_AM_I 与配置成功置 1；在线不代表已校准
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

// 主控单独复位时，仍供电的从机可能停在发送一字节的中途。
// 仅停机初始化时使用，PB10/11 始终开漏。UM10204 §3.1.16。
static volatile uint32_t mpu_bus_recoveries;
static uint8_t MPU6050_EnsureBusIdle(void)
{
    const uint16_t scl = GPIO_PIN_10, sda = GPIO_PIN_11;
    if (HAL_GPIO_ReadPin(GPIOB, scl) && HAL_GPIO_ReadPin(GPIOB, sda) &&
        !__HAL_I2C_GET_FLAG(&hi2c2, I2C_FLAG_BUSY)) return 1U;

    mpu_bus_recoveries++;
    if (HAL_I2C_DeInit(&hi2c2) != HAL_OK) return 0U;
    GPIO_InitTypeDef pins = {0};
    pins.Pin = scl | sda;
    pins.Mode = GPIO_MODE_OUTPUT_OD;
    pins.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_WritePin(GPIOB, pins.Pin, GPIO_PIN_SET);
    HAL_GPIO_Init(GPIOB, &pins);
    HAL_Delay(1U);
    for (unsigned i = 0; i < 9 && !HAL_GPIO_ReadPin(GPIOB, sda); ++i) {
        if (!HAL_GPIO_ReadPin(GPIOB, scl)) break;
        HAL_GPIO_WritePin(GPIOB, scl, GPIO_PIN_RESET);
        HAL_Delay(1U);
        HAL_GPIO_WritePin(GPIOB, scl, GPIO_PIN_SET);
        HAL_Delay(1U);
    }
    if (HAL_GPIO_ReadPin(GPIOB, scl) && HAL_GPIO_ReadPin(GPIOB, sda)) {
        // 先拉低 SCL，再拉低 SDA，释放 SCL 后释放 SDA 产生 STOP。
        HAL_GPIO_WritePin(GPIOB, scl, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(GPIOB, sda, GPIO_PIN_RESET);
        HAL_Delay(1U);
        HAL_GPIO_WritePin(GPIOB, scl, GPIO_PIN_SET);
        HAL_Delay(1U);
        HAL_GPIO_WritePin(GPIOB, sda, GPIO_PIN_SET);
        HAL_Delay(1U);
    }
    // MspInit 恢复 PB10/11 的复用开漏，并由 HAL 复位 I2C 外设。
    if (HAL_I2C_Init(&hi2c2) != HAL_OK) return 0U;
    HAL_Delay(1U);
    return HAL_GPIO_ReadPin(GPIOB, scl) && HAL_GPIO_ReadPin(GPIOB, sda) &&
           !__HAL_I2C_GET_FLAG(&hi2c2, I2C_FLAG_BUSY);
}

uint8_t MPU6050_Init(void)
{
    uint8_t who = 0U;
    uint8_t value;
    uint8_t retry;

    mpu_status = "OFF";
    mpu_id = 0;
    mpu_online = 0U;
    mpu_calibrated = 0U;

    // 第一步：带重试的设备探测。上电初期 MPU 可能尚未就绪，首次访问失败后
    // HAL 会留下 AF（应答失败）标志，若不清除，后续所有访问都会连续失败
    if (!MPU6050_EnsureBusIdle()) {
        mpu_status = "BUS";
        return 0U;
    }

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
    mpu_id = who;
    // 接受 0x68(MPU6050) 与 0x70(MPU6500，寄存器兼容)
    if (who != 0x68U && who != 0x70U) {
        mpu_status = "ID";
        return 0U;
    }

    mpu_status = "IO";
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
    value = 0x03U;   // MPU6050 陀螺 42 Hz、加速度 44 Hz；MPU6500 另查对应手册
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

    mpu_status = "CAL";
    mpu_online = 1U;
    return 1U;
}

const char *MPU6050_Status(void)
{
    return mpu_status;
}

uint8_t MPU6050_Prepare(void)
{
    // 仅在停机阶段重配硬件。短暂断电或 I2C 失败不能沿用旧配置。
    for (unsigned attempt = 0; attempt < 2; ++attempt) {
        if (attempt) HAL_Delay(100U);
        if (MPU6050_Init() && MPU6050_Calibrate()) return 1U;
    }
    return 0U;
}

uint8_t MPU6050_IsOnline(void)
{
    return mpu_online;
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
    int16_t gx_min = INT16_MAX, gx_max = INT16_MIN;
    int16_t gy_min = INT16_MAX, gy_max = INT16_MIN;
    int16_t gz_min = INT16_MAX, gz_max = INT16_MIN;
    int16_t ax_min = INT16_MAX, ax_max = INT16_MIN;
    int16_t ay_min = INT16_MAX, ay_max = INT16_MIN;
    int16_t az_min = INT16_MAX, az_max = INT16_MIN;
    int16_t ax, ay, az, gx, gy, gz;
    const uint32_t acc_min_sq =
        (uint32_t)MPU6050_CAL_ACC_MIN_LSB * (uint32_t)MPU6050_CAL_ACC_MIN_LSB;
    const uint32_t acc_max_sq =
        (uint32_t)MPU6050_CAL_ACC_MAX_LSB * (uint32_t)MPU6050_CAL_ACC_MAX_LSB;
    uint32_t mag_sq;
    int32_t mean_gx, mean_gy, mean_gz;

    mpu_calibrated = 0U;
    if (mpu_online == 0U) {
        return 0U;
    }

    mpu_status = "IO";  // 下方原始读取失败会直接退出
    // 上电刚配置完时输出寄存器尚未更新（首帧可能为 0 或旧值），若直接判定
    // 加速度模长会误判为不在 1g 附近而立刻校准失败；先延时并丢弃预热样本。
    HAL_Delay(30U);
    for (uint16_t i = 0U; i < MPU6050_CAL_WARMUP_SAMPLES; i++) {
        if (MPU6050_ReadRawUncalibrated(&ax, &ay, &az, &gx, &gy, &gz) == 0U) {
            return 0U;
        }
        HAL_Delay(MPU6050_CAL_INTERVAL_MS);
    }

    for (uint16_t i = 0U; i < MPU6050_CAL_SAMPLES; i++) {
        if (MPU6050_ReadRawUncalibrated(&ax, &ay, &az, &gx, &gy, &gz) == 0U) {
            return 0U;
        }

        // 静止时加速度模长应接近 1 g（±10%），据此排除明显运动/自由落体
        mag_sq = (uint32_t)((int32_t)ax * ax) + (uint32_t)((int32_t)ay * ay) +
                 (uint32_t)((int32_t)az * az);
        if ((mag_sq < acc_min_sq) || (mag_sq > acc_max_sq)) {
            mpu_status = "ACC";
            return 0U;
        }

        sum_gx += gx;
        sum_gy += gy;
        sum_gz += gz;

        if (ax < ax_min) { ax_min = ax; }
        if (ax > ax_max) { ax_max = ax; }
        if (ay < ay_min) { ay_min = ay; }
        if (ay > ay_max) { ay_max = ay; }
        if (az < az_min) { az_min = az; }
        if (az > az_max) { az_max = az; }
        if (gx < gx_min) { gx_min = gx; }
        if (gx > gx_max) { gx_max = gx; }
        if (gy < gy_min) { gy_min = gy; }
        if (gy > gy_max) { gy_max = gy; }
        if (gz < gz_min) { gz_min = gz; }
        if (gz > gz_max) { gz_max = gz; }

        HAL_Delay(MPU6050_CAL_INTERVAL_MS);
    }

    // 静止窗口校验：任一轴峰峰值超限说明采样期间车在动/被手持
    if (((int32_t)gx_max - (int32_t)gx_min) > (int32_t)MPU6050_CAL_GYRO_SPAN_LSB ||
        ((int32_t)gy_max - (int32_t)gy_min) > (int32_t)MPU6050_CAL_GYRO_SPAN_LSB ||
        ((int32_t)gz_max - (int32_t)gz_min) > (int32_t)MPU6050_CAL_GYRO_SPAN_LSB ||
        ((int32_t)ax_max - (int32_t)ax_min) > (int32_t)MPU6050_CAL_ACC_SPAN_LSB ||
        ((int32_t)ay_max - (int32_t)ay_min) > (int32_t)MPU6050_CAL_ACC_SPAN_LSB ||
        ((int32_t)az_max - (int32_t)az_min) > (int32_t)MPU6050_CAL_ACC_SPAN_LSB) {
        mpu_status = "MOV";
        return 0U;
    }

    mean_gx = sum_gx / (int32_t)MPU6050_CAL_SAMPLES;
    mean_gy = sum_gy / (int32_t)MPU6050_CAL_SAMPLES;
    mean_gz = sum_gz / (int32_t)MPU6050_CAL_SAMPLES;

    // 零偏均值必须在 MPU6050 手册零偏范围内，超出说明传感器或姿态异常
    if ((mean_gx > (int32_t)MPU6050_CAL_BIAS_MAX_LSB) ||
        (mean_gx < -(int32_t)MPU6050_CAL_BIAS_MAX_LSB) ||
        (mean_gy > (int32_t)MPU6050_CAL_BIAS_MAX_LSB) ||
        (mean_gy < -(int32_t)MPU6050_CAL_BIAS_MAX_LSB) ||
        (mean_gz > (int32_t)MPU6050_CAL_BIAS_MAX_LSB) ||
        (mean_gz < -(int32_t)MPU6050_CAL_BIAS_MAX_LSB)) {
        mpu_status = "GYR";
        return 0U;
    }

    bias_gx = (int16_t)mean_gx;
    bias_gy = (int16_t)mean_gy;
    bias_gz = (int16_t)mean_gz;
    mpu_status = "OK";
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
