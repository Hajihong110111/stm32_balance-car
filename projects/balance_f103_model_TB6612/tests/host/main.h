#pragma once
#include <stddef.h>
#include <stdint.h>
typedef enum { HAL_OK, HAL_ERROR } HAL_StatusTypeDef;
typedef int I2C_HandleTypeDef;
#define I2C_MEMADD_SIZE_8BIT 1
#define HAL_I2C_IsDeviceReady(...) HAL_OK
#define __HAL_I2C_CLEAR_FLAG(...) ((void)0)
#define HAL_I2C_Mem_Write(h,d,r,s,p,n,t) ((void)*(p),HAL_OK)
uint32_t HAL_GetTick(void);
void HAL_Delay(uint32_t ms);
HAL_StatusTypeDef HAL_I2C_Mem_Read(I2C_HandleTypeDef *, int, int, int, uint8_t *, int, int);
typedef struct { unsigned Pin, Mode, Speed; } GPIO_InitTypeDef;
#define GPIO_PIN_10 1024U
#define GPIO_PIN_11 2048U
#define GPIOB 1
#define GPIO_MODE_OUTPUT_OD 1
#define GPIO_SPEED_FREQ_HIGH 1
#define GPIO_PIN_SET 1
#define GPIO_PIN_RESET 0
#define __HAL_I2C_GET_FLAG(...) 0
#define HAL_I2C_DeInit(...) HAL_OK
#define HAL_I2C_Init(...) HAL_OK
#define HAL_GPIO_Init(...) ((void)0)
int HAL_GPIO_ReadPin(int port, unsigned pin);
void HAL_GPIO_WritePin(int port, unsigned pin, int value);
