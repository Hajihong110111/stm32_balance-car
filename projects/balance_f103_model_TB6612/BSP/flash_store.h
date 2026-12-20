// PID 参数 Flash 存储记录与初始化、保存、有效性检查接口。
// @author hajihong
// @date 2026-11
#ifndef FLASH_STORE_H
#define FLASH_STORE_H

#include "stm32f1xx_hal.h"
#include <stdint.h>

// 保存两级 PID 的六个增益；magic 与 checksum 用于拒绝空白或损坏记录。
typedef struct
{
    uint32_t magic;       // 固定签名，用于识别已写入的参数记录
    float upright_kp;     // 直立环比例增益
    float upright_ki;     // 直立环积分增益
    float upright_kd;     // 直立环微分增益
    float speed_kp;       // 速度环比例增益
    float speed_ki;       // 速度环积分增益
    float speed_kd;       // 速度环微分增益
    uint32_t checksum;    // 覆盖前序字段的校验和
    float trim_deg;       // v2 only
} FlashStorePidParams;

// 主循环轮询的保存请求；中断上下文只置位，不直接擦写 Flash。
extern volatile uint8_t g_flash_save_req;

// 校验保留页中的参数并在有效时应用到控制器；无效数据时保留默认增益。
void FlashStore_Init(void);

// 将当前 PID 增益写入保留页；BALANCING 状态返回 HAL_BUSY，其他错误返回 HAL 状态码。
HAL_StatusTypeDef FlashStore_Save(void);

// 返回保留页记录的 magic、校验和及增益范围是否均有效。
uint8_t FlashStore_IsValid(void);

#endif
