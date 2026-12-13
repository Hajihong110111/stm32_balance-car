// HC-05 命令实现：USART1 中断逐字节接收、行队列缓冲，主循环解析并执行命令。
// @author hajihong
// @date 2026-11
#include "hc05.h"
#include "balance.h"
#include "config.h"
#include "flash_store.h"
#include "mpu6050.h"
#include "motor.h"
#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define HC05_LINE_SIZE 64U             // 每行最多保存 63 个字符和结尾 NUL
#define HC05_RX_QUEUE_DEPTH 4U         // 环形队列容量；保留一个空槽区分满与空
#define HC05_RX_QUEUE_MASK (HC05_RX_QUEUE_DEPTH - 1U)
#define HC05_PID_GAIN_MAX 1000.0f      // 蓝牙输入增益上限，与 Balance_SetPidGains 一致

extern UART_HandleTypeDef huart1;   // USART1 句柄，在 main.c 中初始化；HC05 蓝牙模块接在 USART1

static uint8_t rx_byte;
static char rx_line[HC05_LINE_SIZE];  // ISR 正在组装的行；仅遇到行结束符才提交到队列
static uint8_t rx_line_length;
static uint8_t rx_discard_line;
static char rx_queue[HC05_RX_QUEUE_DEPTH][HC05_LINE_SIZE];  // ISR 写入、主循环消费完整命令行
static volatile uint8_t rx_queue_head;
static volatile uint8_t rx_queue_tail;
static volatile uint8_t rx_queue_overflow;
static volatile uint8_t rx_rearm_error;
static uint8_t rx_initialized;  // 防止接收重挂时清空已排队命令

void HC05_SendString(const char *text)
{
    if (text == NULL) {   // 空指针直接返回，避免 strlen 异常
        return;
    }
    // 通过 USART1 把整条字符串发出去，长度由 strlen 计算，超时 100 ms
    HAL_UART_Transmit(&huart1, (uint8_t *)text, (uint16_t)strlen(text), 100U);
}

HAL_StatusTypeDef HC05_StartReceive(void)
{
    if (rx_initialized == 0U)
    {
        rx_line_length = 0U;
        rx_discard_line = 0U;
        rx_queue_head = 0U;
        rx_queue_tail = 0U;
        rx_queue_overflow = 0U;
        rx_initialized = 1U;
    }
    rx_rearm_error = 0U;
    return HAL_UART_Receive_IT(&huart1, &rx_byte, 1U);
}

static void HC05_QueueReceivedLine(void)
{
    uint8_t next_head = (uint8_t)((rx_queue_head + 1U) & HC05_RX_QUEUE_MASK);

    if (next_head == rx_queue_tail)
    {
        rx_queue_overflow = 1U;
        return;
    }

    memcpy(rx_queue[rx_queue_head], rx_line, rx_line_length);
    rx_queue[rx_queue_head][rx_line_length] = '\0';
    __DMB();
    rx_queue_head = next_head;
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if ((huart == NULL) || (huart->Instance != USART1))
    {
        return;
    }

    if ((rx_byte == '\r') || (rx_byte == '\n'))
    {
        if (rx_discard_line != 0U)
        {
            rx_queue_overflow = 1U;
        }
        else if (rx_line_length != 0U)
        {
            HC05_QueueReceivedLine();
        }
        rx_line_length = 0U;
        rx_discard_line = 0U;
    }
    else if (rx_discard_line == 0U)
    {
        if (rx_line_length < (HC05_LINE_SIZE - 1U))
        {
            rx_line[rx_line_length++] = (char)rx_byte;
        }
        else
        {
            rx_line_length = 0U;
            rx_discard_line = 1U;
        }
    }

    if (HAL_UART_Receive_IT(&huart1, &rx_byte, 1U) != HAL_OK)
    {
        rx_rearm_error = 1U;
    }
}

static uint8_t HC05_DequeueLine(char *line)
{
    uint8_t tail = rx_queue_tail;

    if (tail == rx_queue_head)
    {
        return 0U;
    }

    __DMB();
    memcpy(line, rx_queue[tail], HC05_LINE_SIZE);
    rx_queue_tail = (uint8_t)((tail + 1U) & HC05_RX_QUEUE_MASK);
    return 1U;
}

static char *HC05_SkipSpaces(char *text)
{
    while ((*text == ' ') || (*text == '\t'))
    {
        text++;
    }
    return text;
}

#if !MOTOR_DEBUG_MODE
static uint8_t HC05_ParseGainValue(char **cursor, float *value)
{
    char *end;

    *cursor = HC05_SkipSpaces(*cursor);
    errno = 0;
    *value = strtof(*cursor, &end);
    if ((end == *cursor) || (errno == ERANGE) ||
        !(*value >= 0.0f && *value <= HC05_PID_GAIN_MAX))
    {
        return 0U;
    }
    if ((*end != '\0') && (*end != ' ') && (*end != '\t'))
    {
        return 0U;
    }

    *cursor = end;
    return 1U;
}

static uint8_t HC05_ParseGainCommand(char *line, uint8_t *loop,
                                    float *kp, float *ki, float *kd)
{
    unsigned int parsed_loop;
    int value_start = 0;
    char *cursor;

    if ((sscanf(line, "%u %n", &parsed_loop, &value_start) != 1) ||
        (value_start == 0) || ((parsed_loop != 1U) && (parsed_loop != 2U)))
    {
        return 0U;
    }

    cursor = line + value_start;
    if ((HC05_ParseGainValue(&cursor, kp) == 0U) ||
        (HC05_ParseGainValue(&cursor, ki) == 0U) ||
        (HC05_ParseGainValue(&cursor, kd) == 0U))
    {
        return 0U;
    }

    cursor = HC05_SkipSpaces(cursor);
    if (*cursor != '\0')
    {
        return 0U;
    }

    *loop = (uint8_t)parsed_loop;
    return 1U;
}

static long HC05_GainToHundredths(float gain)
{
    return (long)(gain * 100.0f + 0.5f);
}

static void HC05_SendPidGains(char command, uint8_t loop)
{
    float kp = 0.0f;
    float ki = 0.0f;
    float kd = 0.0f;
    long kp100;
    long ki100;
    long kd100;
    char response[96];

    Balance_GetPidGains(loop, &kp, &ki, &kd);
    kp100 = HC05_GainToHundredths(kp);
    ki100 = HC05_GainToHundredths(ki);
    kd100 = HC05_GainToHundredths(kd);
    (void)snprintf(response, sizeof(response),
                   "%c kp=%ld.%02ld ki=%ld.%02ld kd=%ld.%02ld\r\n",
                   command,
                   kp100 / 100L, kp100 % 100L,
                   ki100 / 100L, ki100 % 100L,
                   kd100 / 100L, kd100 % 100L);
    HC05_SendString(response);
}
#endif

#if MOTOR_DEBUG_MODE
static uint8_t HC05_ProcessMotorCommand(char *line)
{
    char command = line[0];
    char *cursor = line + 1;
    char *end;
    float parsed_duty;
    int16_t duty;

    if ((command >= 'a') && (command <= 'z'))
    {
        command = (char)(command - 'a' + 'A');
    }
    switch (command)
    {
        case '0':
            if (*cursor != '\0')
            {
                HC05_SendString("ERR command\r\n");
                return 1U;
            }
            Motor_SetBoth(0, 0);
            HC05_SendString("OK stop\r\n");
            return 1U;
        case 'D':
        case 'L':
        case 'R':
            break;
        default:
            return 0U;
    }

    if ((*cursor != ' ') && (*cursor != '\t'))
    {
        HC05_SendString("ERR duty\r\n");
        return 1U;
    }
    cursor = HC05_SkipSpaces(cursor);
    errno = 0;
    parsed_duty = strtof(cursor, &end);
    if ((end == cursor) || (errno == ERANGE) ||
        !(parsed_duty >= -500.0f && parsed_duty <= 500.0f) ||
        (parsed_duty != (float)(int16_t)parsed_duty))
    {
        HC05_SendString("ERR duty\r\n");
        return 1U;
    }
    cursor = HC05_SkipSpaces(end);
    if (*cursor != '\0')
    {
        HC05_SendString("ERR duty\r\n");
        return 1U;
    }

    duty = (int16_t)parsed_duty;
    if (command == 'D')
    {
        Motor_SetBoth(duty, duty);
    }
    else if (command == 'L')
    {
        Motor_SetBoth(duty, 0);
    }
    else
    {
        Motor_SetBoth(0, duty);
    }
    HC05_SendString("OK\r\n");
    return 1U;
}
#endif

static void HC05_ProcessLine(char *line, HC05_CommandResult *result)
{
#if !MOTOR_DEBUG_MODE
    uint8_t loop;
    float kp;
    float ki;
    float kd;
#endif
    char *start = HC05_SkipSpaces(line);
    size_t length = strlen(start);

    while ((length > 0U) && ((start[length - 1U] == ' ') || (start[length - 1U] == '\t')))
    {
        start[--length] = '\0';
    }

    if (length == 0U)
    {
        return;
    }

#if MOTOR_DEBUG_MODE
    if (HC05_ProcessMotorCommand(start) == 0U)
    {
        HC05_SendString("ERR command\r\n");
    }
    (void)result;
    return;
#else
    if (length == 1U)
    {
        switch (start[0])
        {
            case 'B':
            case 'b':
                if (MPU6050_IsCalibrated() == 0U)
                {
                    HC05_SendString("CAL ERROR\r\n");
                }
                else if (Balance_GetState() == BAL_STATE_FALLEN)
                {
                    HC05_SendString("BAL locked\r\n");
                }
                else
                {
                    Balance_SetEnable(1U);
                    HC05_SendString("BAL start\r\n");
                }
                return;
            case 'S':
            case 's':
                Balance_SetEnable(0U);
                Balance_Reset();
                HC05_SendString("BAL stop\r\n");
                return;
            case 'P':
                HC05_SendPidGains('P', 1U);
                return;
            case 'I':
                HC05_SendPidGains('I', 2U);
                return;
            case 'W':
                if (Balance_GetState() == BAL_STATE_BALANCING)
                {
                    Balance_SetEnable(0U);
                    Balance_Reset();
                    HC05_SendString("BAL stop for save\r\n");
                }
                g_flash_save_req = 1U;
                *result = HC05_COMMAND_SAVE;
                return;
            case 'R':
                Balance_SetEnable(0U);
                Balance_Reset();
                Balance_ResetPidGains();
                g_flash_save_req = 1U;
                *result = HC05_COMMAND_RESET_SAVE;
                return;
            default:
                break;
        }
    }

    if (HC05_ParseGainCommand(start, &loop, &kp, &ki, &kd) != 0U)
    {
        Balance_SetPidGains(loop, kp, ki, kd);
        HC05_SendString((loop == 1U) ? "P updated\r\n" : "I updated\r\n");
    }
    else
    {
        HC05_SendString("ERR command\r\n");
    }
#endif
}

HC05_CommandResult HC05_ProcessCommands(void)
{
    char line[HC05_LINE_SIZE];
    HC05_CommandResult result = HC05_COMMAND_NONE;

    if (rx_rearm_error != 0U)
    {
        rx_rearm_error = 0U;
        HC05_SendString("ERR RX restart\r\n");
    }
    if (rx_queue_overflow != 0U)
    {
        rx_queue_overflow = 0U;
        HC05_SendString("ERR RX overflow\r\n");
    }
    if (HC05_DequeueLine(line) != 0U)
    {
        HC05_ProcessLine(line, &result);
    }

    return result;
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart != &huart1)
    {
        return;
    }

    __HAL_UART_CLEAR_OREFLAG(huart);
    rx_line_length = 0U;
    rx_discard_line = 0U;
    if (HC05_StartReceive() != HAL_OK)
    {
        rx_rearm_error = 1U;
    }
}
