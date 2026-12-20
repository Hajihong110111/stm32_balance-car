// PID 参数 Flash 持久化实现：以校验和验证数据，并在擦写期间保存、恢复原中断状态。
// @author hajihong
// @date 2026-11
#include "flash_store.h"
#include "balance.h"
#include "config.h"
#include <stddef.h>
#include <string.h>

#define FLASH_STORE_ADDRESS 0x0800FC00UL  // STM32F103C8 最后一个 1 KiB 页，链接脚本为应用预留
#define FLASH_STORE_V1 0xA5A5A5A5UL
#define FLASH_STORE_MAGIC 0xA5A5A5A8UL    // 标识已写入且布局匹配的参数记录（v4：默认增益变更，旧页自动失效回退代码默认值）
#define FLASH_STORE_GAIN_MAX 1000.0f      // 与蓝牙 PID 参数接口采用相同增益上限
#define FLASH_STORE_PAGE_SIZE 1024U       // STM32F103C8 Flash 页大小，单位：字节

_Static_assert(sizeof(FlashStorePidParams) == 36U, "Unexpected PID storage layout");
_Static_assert((FLASH_STORE_ADDRESS % FLASH_STORE_PAGE_SIZE) == 0U,
               "Flash storage address must be page aligned");
_Static_assert(sizeof(FlashStorePidParams) <= FLASH_STORE_PAGE_SIZE,
               "PID parameters exceed one Flash page");

volatile uint8_t g_flash_save_req;  // ISR/命令处理置位，主循环执行阻塞 Flash 擦写

static uint32_t FlashStore_Checksum(const FlashStorePidParams *params)
{
    const uint8_t *bytes = (const uint8_t *)params;
    uint32_t checksum = 2166136261UL;

    for (size_t i = 0U; i < sizeof(*params); i++)
    {
        if (i >= offsetof(FlashStorePidParams, checksum)) {
            if (params->magic == FLASH_STORE_V1) break;
            if (i < offsetof(FlashStorePidParams, trim_deg)) continue;
        }
        checksum = (checksum ^ bytes[i]) * 16777619UL;
    }

    return checksum;
}

static uint8_t FlashStore_GainIsValid(float gain)
{
    return (gain >= 0.0f) && (gain <= FLASH_STORE_GAIN_MAX);
}

static uint8_t FlashStore_ParamsAreValid(const FlashStorePidParams *params)
{
    return (params->magic == FLASH_STORE_V1 ||
            (params->magic == FLASH_STORE_MAGIC &&
             params->trim_deg >= -START_ANGLE_DEG && params->trim_deg <= START_ANGLE_DEG)) &&
           (params->checksum == FlashStore_Checksum(params)) &&
           FlashStore_GainIsValid(params->upright_kp) &&
           FlashStore_GainIsValid(params->upright_ki) &&
           FlashStore_GainIsValid(params->upright_kd) &&
           FlashStore_GainIsValid(params->speed_kp) &&
           FlashStore_GainIsValid(params->speed_ki) &&
           FlashStore_GainIsValid(params->speed_kd);
}

uint8_t FlashStore_IsValid(void)
{
    FlashStorePidParams params;

    memcpy(&params, (const void *)FLASH_STORE_ADDRESS, sizeof(params));
    return FlashStore_ParamsAreValid(&params);
}

void FlashStore_Init(void)
{
    FlashStorePidParams params;

    if (FlashStore_IsValid() == 0U)
    {
        return;
    }

    memcpy(&params, (const void *)FLASH_STORE_ADDRESS, sizeof(params));
    if (params.magic == FLASH_STORE_MAGIC) Balance_SetTrim(params.trim_deg);
    Balance_SetPidGains(1U, params.upright_kp, params.upright_ki, params.upright_kd);
    Balance_SetPidGains(2U, params.speed_kp, params.speed_ki, params.speed_kd);
}

HAL_StatusTypeDef FlashStore_Save(void)
{
    FlashStorePidParams params = {0};
    uint32_t words[sizeof(FlashStorePidParams) / sizeof(uint32_t)];
    FLASH_EraseInitTypeDef erase = {0};
    uint32_t page_error = 0xFFFFFFFFUL;
    uint32_t primask;
    HAL_StatusTypeDef status;
    HAL_StatusTypeDef lock_status;

    if (Balance_GetState() == BAL_STATE_BALANCING)
    {
        return HAL_BUSY;
    }

    params.magic = FLASH_STORE_MAGIC;
    params.trim_deg = Balance_GetTrim();
    Balance_GetPidGains(1U, &params.upright_kp, &params.upright_ki, &params.upright_kd);
    Balance_GetPidGains(2U, &params.speed_kp, &params.speed_ki, &params.speed_kd);
    params.checksum = FlashStore_Checksum(&params);
    if (FlashStore_ParamsAreValid(&params) == 0U)
    {
        return HAL_ERROR;
    }

    memcpy(words, &params, sizeof(params));
    status = HAL_FLASH_Unlock();
    if (status != HAL_OK)
    {
        return status;
    }

    primask = __get_PRIMASK();
    __disable_irq();
    erase.TypeErase = FLASH_TYPEERASE_PAGES;
    erase.Banks = FLASH_BANK_1;
    erase.PageAddress = FLASH_STORE_ADDRESS;
    erase.NbPages = 1U;
    status = HAL_FLASHEx_Erase(&erase, &page_error);
    if ((status == HAL_OK) && (page_error != 0xFFFFFFFFUL))
    {
        status = HAL_ERROR;
    }

    if (status == HAL_OK)
    {
        for (uint32_t i = 1U; i < (sizeof(words) / sizeof(words[0])); i++)
        {
            status = HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD,
                                       FLASH_STORE_ADDRESS + (i * sizeof(uint32_t)),
                                       words[i]);
            if (status != HAL_OK)
            {
                break;
            }
        }
    }

    if (status == HAL_OK)
    {
        status = HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD,
                                   FLASH_STORE_ADDRESS, words[0]);
    }

    lock_status = HAL_FLASH_Lock();
    if ((status == HAL_OK) && (lock_status != HAL_OK))
    {
        status = lock_status;
    }

    __set_PRIMASK(primask);

    if ((status == HAL_OK) && (FlashStore_IsValid() == 0U))
    {
        status = HAL_ERROR;
    }

    return status;
}
