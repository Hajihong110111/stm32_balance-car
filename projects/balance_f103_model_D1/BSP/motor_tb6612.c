// TB6612 实现：PWM 调速并用两根方向 GPIO 驱动每个 H 桥的 IN1/IN2。
// @author hajihong
// @date 2026-11
#include "motor_tb6612.h"
#include "main.h"

extern TIM_HandleTypeDef htim2;   // TIM2 在 main.c 中初始化，CH1/CH2 输出两路电机 PWM

static int16_t MotorTB6612_Clamp(int16_t duty)
{
    // 占空比限幅到 -1000~1000，防止上层传入超出范围的值
    if (duty > 1000) {
        return 1000;
    }
    if (duty < -1000) {
        return -1000;
    }
    return duty;
}

static uint32_t MotorTB6612_Pwm(int16_t duty)
{
    // 3599 与 TIM2 自动重装载值一致；用绝对值将方向与 PWM 幅值分离。
    // 把 -1000~1000 的占空比取绝对值后映射到 TIM2 的计数周期 0~3599
    // （main.c 中 htim2.Init.Period = 3599），方向由 GPIO 单独控制
    int32_t magnitude = duty;
    if (magnitude < 0) {
        magnitude = -magnitude;
    }
    return (uint32_t)magnitude * 3599U / 1000U;
}

void MotorTB6612_Init(void)
{
    GPIO_InitTypeDef gpio_init = {0};

    __HAL_RCC_GPIOA_CLK_ENABLE();   // PA4/PA5 用作左右电机的方向脚
    __HAL_RCC_GPIOB_CLK_ENABLE();   // PB5/PB14 为另一组方向脚，PB15 为 STBY 使能

    // PA4、PA5：左右电机的 IN1
    gpio_init.Pin = GPIO_PIN_4 | GPIO_PIN_5;
    gpio_init.Mode = GPIO_MODE_OUTPUT_PP;
    gpio_init.Pull = GPIO_NOPULL;
    gpio_init.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOA, &gpio_init);

    // PB5、PB14：左右电机的 IN2；PB15：STBY
    gpio_init.Pin = GPIO_PIN_5 | GPIO_PIN_14 | GPIO_PIN_15;
    gpio_init.Mode = GPIO_MODE_OUTPUT_PP;
    gpio_init.Pull = GPIO_NOPULL;
    gpio_init.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOB, &gpio_init);

    // 初始让所有方向脚为低（电机停止），STBY 拉高使芯片退出待机
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4 | GPIO_PIN_5, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_5 | GPIO_PIN_14, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_15, GPIO_PIN_SET);

    HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1);   // 开启左轮 PWM
    HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_2);   // 开启右轮 PWM
    MotorTB6612_SetBoth(0, 0);                  // 上电默认两轮静止
}

void MotorTB6612_SetLeft(int16_t duty)
{
    duty = MotorTB6612_Clamp(duty);
    TIM2->CCR1 = MotorTB6612_Pwm(duty);   // CH1 比较寄存器决定左轮 PWM 占空比

    // IN1/IN2 电平组合：10 正转、01 反转、00 滑行停止
    if (duty > 0) {
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, GPIO_PIN_SET);
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_5, GPIO_PIN_RESET);
    } else if (duty < 0) {
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_5, GPIO_PIN_SET);
    } else {
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_5, GPIO_PIN_RESET);
    }
}

void MotorTB6612_SetRight(int16_t duty)
{
    duty = MotorTB6612_Clamp(duty);
    TIM2->CCR2 = MotorTB6612_Pwm(duty);   // CH2 比较寄存器决定右轮 PWM 占空比

    // 方向逻辑同左轮，只是换成 PA5 / PB14
    if (duty > 0) {
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, GPIO_PIN_SET);
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_14, GPIO_PIN_RESET);
    } else if (duty < 0) {
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_14, GPIO_PIN_SET);
    } else {
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_14, GPIO_PIN_RESET);
    }
}

void MotorTB6612_SetBoth(int16_t left, int16_t right)
{
    MotorTB6612_SetLeft(left);
    MotorTB6612_SetRight(right);
}

void MotorTB6612_Brake(void)
{
    // 刹车：PWM 归零，IN1/IN2 同时拉高把电机两端短接，产生能耗制动
    TIM2->CCR1 = 0;
    TIM2->CCR2 = 0;
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4 | GPIO_PIN_5, GPIO_PIN_SET);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_5 | GPIO_PIN_14, GPIO_PIN_SET);
}

void MotorTB6612_Disable(void)
{
    // 关闭使能：PWM 归零并拉低 STBY，芯片进入待机，电机自由滑行
    TIM2->CCR1 = 0;
    TIM2->CCR2 = 0;
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_15, GPIO_PIN_RESET);
}
