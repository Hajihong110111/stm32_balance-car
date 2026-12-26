// HC-05 USART1 字符串发送与命令接收接口；命令解析应在主循环调用。
// @author hajihong
// @date 2026-11
#ifndef HC05_H
#define HC05_H

#include "main.h"

typedef enum
{
    // 命令处理结果供主循环区分普通保存与恢复默认值后保存。
    HC05_COMMAND_NONE = 0,
    HC05_COMMAND_SAVE,
    HC05_COMMAND_RESET_SAVE
} HC05_CommandResult;

// 手机蓝牙串口 APP 使用 UTF-8 解码；中文常量按字节原样经 USART1 发送。
// text 必须指向以 NUL 结尾的字符串；发送采用有限超时。
void HC05_SendString(const char *text);

// 启动逐字节中断接收；首次调用初始化队列，错误恢复时保留已排队的完整命令。
HAL_StatusTypeDef HC05_StartReceive(void);

// 在主循环处理至多一条完整命令；返回值指示是否请求保存或恢复默认值并保存。
HC05_CommandResult HC05_ProcessCommands(void);

#endif
