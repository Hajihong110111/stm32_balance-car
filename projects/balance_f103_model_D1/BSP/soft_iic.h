// PB0/PB1 软件 I2C 总线时序接口；SDA 在读写方向间切换并依赖总线上拉。
// @author hajihong
// @date 2026-11
#ifndef SOFT_IIC_H
#define SOFT_IIC_H

#include "main.h"

// 软件 IIC 的 SDA 线方向切换：读应答时切输入，发送时切开漏输出（配合外部/内部上拉）
#define SDA_IN()  do { GPIO_InitTypeDef iic_gpio = {0}; iic_gpio.Pin = Si2c_SDA_Pin; iic_gpio.Mode = GPIO_MODE_INPUT; iic_gpio.Pull = GPIO_NOPULL; iic_gpio.Speed = GPIO_SPEED_FREQ_HIGH; HAL_GPIO_Init(Si2c_SDA_GPIO_Port, &iic_gpio); } while (0)
#define SDA_OUT() do { GPIO_InitTypeDef iic_gpio = {0}; iic_gpio.Pin = Si2c_SDA_Pin; iic_gpio.Mode = GPIO_MODE_OUTPUT_OD; iic_gpio.Pull = GPIO_NOPULL; iic_gpio.Speed = GPIO_SPEED_FREQ_HIGH; HAL_GPIO_Init(Si2c_SDA_GPIO_Port, &iic_gpio); } while (0)

// 初始化总线 GPIO，并在内部启用 GPIOB 时钟。
void IIC_Init(void);
void IIC_Start(void);
void IIC_Stop(void);
void IIC_Ack(void);
void IIC_NAck(void);

// 等待从机应答，返回 1 表示 ACK、0 表示未应答。
uint8_t IIC_WaitAck(void);

// 发送一个高位先行的字节；调用者负责后续 ACK/NACK 时序。
void IIC_SendByte(uint8_t byte);

// 读取一个字节；ack 非零时发送 ACK，ack 为零时发送 NACK。
uint8_t IIC_ReadByte(uint8_t ack);

#endif
