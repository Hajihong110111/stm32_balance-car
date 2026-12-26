// 软件 I2C 实现：通过 GPIO 开漏电平和延时模拟起始、数据、应答及停止时序。
// @author hajihong
// @date 2026-11
#include "soft_iic.h"

// 用 GPIO 模拟 I2C 的电平：SCL/SDA 拉高拉低与读取
#define IIC_SCL_HIGH() HAL_GPIO_WritePin(Si2c_SCL_GPIO_Port, Si2c_SCL_Pin, GPIO_PIN_SET)
#define IIC_SCL_LOW()  HAL_GPIO_WritePin(Si2c_SCL_GPIO_Port, Si2c_SCL_Pin, GPIO_PIN_RESET)
#define IIC_SDA_HIGH() HAL_GPIO_WritePin(Si2c_SDA_GPIO_Port, Si2c_SDA_Pin, GPIO_PIN_SET)
#define IIC_SDA_LOW()  HAL_GPIO_WritePin(Si2c_SDA_GPIO_Port, Si2c_SDA_Pin, GPIO_PIN_RESET)
#define IIC_SDA_READ() HAL_GPIO_ReadPin(Si2c_SDA_GPIO_Port, Si2c_SDA_Pin)

static void IIC_Delay(void)
{
    // 用空循环做粗略延时，决定软件 IIC 的速率；数值越大总线越慢但越稳定
    for (volatile uint32_t i = 0; i < 18U; i++) {
        __NOP();
    }
}

void IIC_Init(void)
{
    GPIO_InitTypeDef gpio_init = {0};
    __HAL_RCC_GPIOB_CLK_ENABLE();   // SCL/SDA 在 GPIOB（当前为 PB0/PB1）

    // 开漏输出 + 无内部上拉：靠外部上拉电阻把总线拉高，实现 I2C 的线与特性
    gpio_init.Pin = Si2c_SCL_Pin | Si2c_SDA_Pin;
    gpio_init.Mode = GPIO_MODE_OUTPUT_OD;
    gpio_init.Pull = GPIO_NOPULL;
    gpio_init.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOB, &gpio_init);

    IIC_SCL_HIGH();   // 总线空闲时 SCL/SDA 都为高
    IIC_SDA_HIGH();
}

void IIC_Start(void)
{
    SDA_OUT();        // 主机控制 SDA
    IIC_SDA_HIGH();
    IIC_SCL_HIGH();
    IIC_Delay();
    IIC_SDA_LOW();    // SCL 为高时 SDA 出现下降沿 = 起始信号
    IIC_Delay();
    IIC_SCL_LOW();    // 拉低 SCL，准备发送/接收数据
}

void IIC_Stop(void)
{
    SDA_OUT();
    IIC_SCL_LOW();
    IIC_SDA_LOW();
    IIC_Delay();
    IIC_SCL_HIGH();
    IIC_Delay();
    IIC_SDA_HIGH();   // SCL 为高时 SDA 出现上升沿 = 停止信号
    IIC_Delay();
}

uint8_t IIC_WaitAck(void)
{
    uint8_t ack;
    SDA_IN();         // 释放 SDA，交给从机拉低作答
    IIC_SDA_HIGH();
    IIC_Delay();
    IIC_SCL_HIGH();
    IIC_Delay();
    ack = (IIC_SDA_READ() == GPIO_PIN_RESET) ? 1U : 0U;   // 读到低电平表示收到 ACK
    IIC_SCL_LOW();
    return ack;
}

void IIC_Ack(void)
{
    IIC_SCL_LOW();
    SDA_OUT();
    IIC_SDA_LOW();    // 主机拉低 SDA = 应答
    IIC_Delay();
    IIC_SCL_HIGH();
    IIC_Delay();
    IIC_SCL_LOW();
}

void IIC_NAck(void)
{
    IIC_SCL_LOW();
    SDA_OUT();
    IIC_SDA_HIGH();   // 主机释放 SDA（被上拉拉高）= 非应答
    IIC_Delay();
    IIC_SCL_HIGH();
    IIC_Delay();
    IIC_SCL_LOW();
}

void IIC_SendByte(uint8_t byte)
{
    SDA_OUT();
    IIC_SCL_LOW();
    for (uint8_t bit = 0U; bit < 8U; bit++) {
        // I2C 高位先发：依次取 bit7…bit0
        if ((byte & (uint8_t)(0x80U >> bit)) != 0U) {
            IIC_SDA_HIGH();
        } else {
            IIC_SDA_LOW();
        }
        IIC_Delay();
        IIC_SCL_HIGH();   // SCL 上升沿时从机采样 SDA
        IIC_Delay();
        IIC_SCL_LOW();
    }
}

uint8_t IIC_ReadByte(uint8_t ack)
{
    uint8_t byte = 0U;
    SDA_IN();         // 释放 SDA，由从机输出数据
    for (uint8_t bit = 0U; bit < 8U; bit++) {
        IIC_SCL_LOW();
        IIC_Delay();
        IIC_SCL_HIGH();
        byte <<= 1;
        if (IIC_SDA_READ() != GPIO_PIN_RESET) {
            byte |= 1U;   // SCL 高电平期间读 SDA 电平
        }
        IIC_Delay();
    }
    IIC_SCL_LOW();
    if (ack != 0U) {
        IIC_Ack();        // 读完后继续接收
    } else {
        IIC_NAck();       // 读完后结束接收
    }
    return byte;
}
