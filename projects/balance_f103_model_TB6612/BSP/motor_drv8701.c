// DRV8701 实现：每路以 PWM 调速、PH 方向脚选向；nSLEEP 由电机板拨动开关独立控制。
// 注意：nSLEEP 不接 MCU（PB15 悬空），因此软件无法通过拉低 nSLEEP 关断驱动，
// Motor_Disable() 只能把 PWM 归零让电机滑行——停机时请确认电机板开关状态。
// @author hajihong
// @date 2026-12
#include "motor_drv8701.h"
#include "main.h"

extern TIM_HandleTypeDef htim2;   // TIM2 在 main.c 中初始化，CH1/CH2 输出两路电机 PWM

static int16_t MotorDRV8701_Clamp(int16_t duty)
{
    // 占空比限幅到 -1000~1000
    if (duty > 1000) {
        return 1000;
    }
    if (duty < -1000) {
        return -1000;
    }
    return duty;
}

static uint32_t MotorDRV8701_Pwm(int16_t duty)
{
    // 3599 与 TIM2 自动重装载值一致；用绝对值将方向与 PWM 幅值分离。
    // 取占空比绝对值映射到 TIM2 周期 0~3599，方向由单个 GPIO 电平决定
    int32_t magnitude = duty;
    if (magnitude < 0) {
        magnitude = -magnitude;
    }
    return (uint32_t)magnitude * 3599U / 1000U;
}

void MotorDRV8701_Init(void)
{
    GPIO_InitTypeDef gpio_init = {0};

    __HAL_RCC_GPIOA_CLK_ENABLE();   // PA4/PA5 用作左右电机的方向脚
    // GPIOB 无需使能：nSLEEP 由电机板拨动开关控制，PB15 悬空不用

    // PA4、PA5：左右电机的方向脚
    gpio_init.Pin = GPIO_PIN_4 | GPIO_PIN_5;
    gpio_init.Mode = GPIO_MODE_OUTPUT_PP;
    gpio_init.Pull = GPIO_NOPULL;
    gpio_init.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOA, &gpio_init);

    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4 | GPIO_PIN_5, GPIO_PIN_RESET);   // 方向脚初始为低
    // nSLEEP 由电机板开关硬件使能；上电前须确认开关拨到 3.3V（使能）侧

    HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1);   // 开启左轮 PWM
    HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_2);   // 开启右轮 PWM
    MotorDRV8701_SetBoth(0, 0);                 // 上电默认两轮静止
}

void MotorDRV8701_SetLeft(int16_t duty)
{
    duty = MotorDRV8701_Clamp(duty);
    TIM2->CCR1 = MotorDRV8701_Pwm(duty);   // CH1 决定左轮 PWM 占空比
    // 单个方向脚：高电平正转，低电平反转
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4,
                      duty >= 0 ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

void MotorDRV8701_SetRight(int16_t duty)
{
    duty = MotorDRV8701_Clamp(duty);
    TIM2->CCR2 = MotorDRV8701_Pwm(duty);   // CH2 决定右轮 PWM 占空比
    // 方向逻辑同左轮，只是换成 PA5
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5,
                      duty >= 0 ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

void MotorDRV8701_SetBoth(int16_t left, int16_t right)
{
    MotorDRV8701_SetLeft(left);
    MotorDRV8701_SetRight(right);
}

void MotorDRV8701_Brake(void)
{
    // DRV8701 无 TB6612 那样的短接制动，直接把两路 PWM 归零即可停转
    TIM2->CCR1 = 0;
    TIM2->CCR2 = 0;
}

void MotorDRV8701_Disable(void)
{
    // nSLEEP 由硬件开关控制，软件无法拉低；此处仅把 PWM 归零让电机滑行。
    // 若需彻底关断驱动（进入低功耗），须手动把电机板开关拨到 GND 侧。
    TIM2->CCR1 = 0;
    TIM2->CCR2 = 0;
}
