// HC-05 命令实现：USART1 中断逐字节接收、行队列缓冲，主循环解析并执行命令。
// @author hajihong
// @date 2026-11
#include "hc05.h"
#include "balance.h"
#include "config.h"
#include "flash_store.h"
#include "mpu6050.h"
#include "telemetry.h"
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

// 只有主循环修改队列指针，完成中断仅通知在途槽可以回收。
static char tx[4][96];
static uint8_t tx_len[4],scope_enabled;
static uint32_t scope_lease,scope_last;
static uint8_t first, count, sending;
static volatile uint8_t completed, stop_pending;
static uint32_t tx_start;

// 37 App 默认控件顺序。按长度读取，轴值 90 (5A)、10、13 都是合法数据。
typedef struct {
    uint32_t received;
    int8_t forward, turn;
    uint8_t on, centered;
} Stick;
static volatile Stick latest;
static volatile uint8_t stick_pending;
static uint8_t packet[6], used;
static uint32_t last_byte;
static uint8_t binary_stream;

static uint8_t StickByte(uint8_t byte)
{
    uint32_t now = HAL_GetTick();
    if (now - last_byte > 40U) used = 0;
    if (now - last_byte >= REMOTE_TIMEOUT_MS) binary_stream = 0;
    if (byte == 0xA5) { // -91 在摇杆范围之外，丢字节时可直接重同步
        used = 1;
        binary_stream = 1;
        last_byte = now;
        rx_line_length = rx_discard_line = 0;
        return 1;
    }
    // Do not interpret a damaged joystick packet as a text start/test command.
    if (!used) return binary_stream && byte!='S' && byte!='s' && byte!='\r' && byte!='\n';
    last_byte = now;
    if (used <= sizeof packet) {
        packet[used++ - 1] = byte;
        return 1;
    }
    used = 0;
    if (byte != 0x5A || packet[4] > 100 || packet[5] > 1) return 1;
    uint8_t centered = 1;
    for (unsigned i=0; i<4; i++) {
        int axis = (int8_t)packet[i];
        if (axis < -REMOTE_RANGE || axis > REMOTE_RANGE) return 1;
        if (axis < -REMOTE_DEAD || axis > REMOTE_DEAD) centered = 0;
    }
    // A pending OFF cannot be overwritten by a later ON.
    if (!stick_pending || latest.on || !packet[5]) {
        latest = (Stick){now, -(int8_t)packet[1], (int8_t)packet[2], packet[5], centered};
        stick_pending = 1;
    }
    return 1;
}

void HC05_SendString(const char *text)
{
    if (!text || !*text || count==4 || strlen(text)>=sizeof tx[0]) return;
    memcpy(tx[(first+count)%4],text,strlen(text)+1);
    tx_len[(first+count)%4]=(uint8_t)strlen(text);
    ++count;
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *uart)
{
    if (uart==&huart1) completed = 1;
}

static void service_tx(void)
{
    if (!count) return;
    if (sending) {
        if (!completed) {
            if (HAL_GetTick()-tx_start < 150U) return;
            if (HAL_UART_AbortTransmit(&huart1)!=HAL_OK) return;
        }
        first = (first+1)%4;
        count--;
        sending = 0;
    }
    if (count) {
        completed = 0;
        tx_start = HAL_GetTick();
        if (HAL_UART_Transmit_IT(&huart1,(uint8_t *)tx[first],tx_len[first])==HAL_OK)
            sending = 1;
    }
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

    if (rx_line_length==1 && (rx_line[0]=='S' || rx_line[0]=='s')) {
        stop_pending = 1;
        return;
    }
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

    if (StickByte(rx_byte)) {
        // Binary bytes never enter the text command queue.
    }
    else if ((rx_byte == '\r') || (rx_byte == '\n'))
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
        if (rx_byte && rx_line_length < (HC05_LINE_SIZE - 1U))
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
    if ((line[0]!='1' && line[0]!='2') || (line[1]!=' ' && line[1]!='\t')) return 0;
    char *cursor = line+1;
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

    *loop = (uint8_t)(line[0]-'0');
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

static void FormatDegrees(char text[16], float angle)
{
    long value = HC05_GainToHundredths(angle < 0 ? -angle : angle);
    snprintf(text, 16, "%s%ld.%02ld", angle < 0 ? "-" : "", value/100, value%100);
}

static void HC05_ProcessLine(char *line, HC05_CommandResult *result)
{
    uint8_t loop;
    float kp;
    float ki;
    float kd;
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

    if (!strcmp(start,"V2") || !strcmp(start,"V0")) {
        scope_enabled=start[1]=='2';
        scope_lease=HAL_GetTick();
        return;
    }
    if (!strcmp(start,"J")) {
        HC05_SendString(Balance_TakeRemote()?"RC READY\r\n":"ERR RC state\r\n");
        return;
    }
    if (start[0] == 'A')
    {
        if (length > 1U) {
            char *end;
            errno = 0;
            float value = strtof(start + 1, &end);
            if ((start[1] != ' ' && start[1] != '\t') || *end || errno == ERANGE ||
                !(value >= -START_ANGLE_DEG && value <= START_ANGLE_DEG)) {
                HC05_SendString("ERR A -12..12\r\n");
                return;
            }
            if (!Balance_SetTrim(value)) {
                HC05_SendString("ERR stop first\r\n");
                return;
            }
        }
        char reply[80];
        float trim = Balance_GetTrim();
        float raw = Telemetry_GetFusedAngle();
        char ref[16], measured[16], relative[16];
        FormatDegrees(ref, trim);
        if (Telemetry_IsAttitudeValid()) {
            FormatDegrees(measured, raw);
            FormatDegrees(relative, raw - trim);
            snprintf(reply, sizeof reply, "A trim=%s raw=%s rel=%s deg\r\n",
                     ref, measured, relative);
        } else {
            snprintf(reply, sizeof reply, "A trim=%s IMU invalid\r\n", ref);
        }
        HC05_SendString(reply);
        return;
    }

    if (length == 1U)
    {
        // 回执队列已满时不执行新的电机启动请求，停机仍优先处理。
        if (count == 4 && (strchr("BbT", start[0]) ||
            (strchr("Mm", start[0]) && !Balance_IsMotorTest()))) return;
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
                else if (Balance_IsMotorTest() != 0U)
                {
                    HC05_SendString("ERR stop first\r\n");
                }
                else
                {
                    Balance_SetEnable(1U);
                    HC05_SendString(g_balance_enable ? "BAL start\r\n" : "ERR not ready\r\n");
                }
                return;
            case 'S':
            case 's':
                Balance_SetEnable(0U);
                Balance_Reset();
                HC05_SendString("BAL stop\r\n");
                return;
            case 'T':
                HC05_SendString(Balance_StartTrial() ? "PD trial\r\n" : "ERR not ready\r\n");
                return;
            case 'C':
            case 'c':
                if (Balance_GetState()!=BAL_STATE_IDLE || g_balance_enable || Balance_IsMotorTest()) {
                    HC05_SendString("ERR stop first\r\n");
                } else {
                    // 也可从探测失败恢复，丢弃阻塞校准期间排队的启动请求。
                    uint8_t ok = MPU6050_Prepare();
                    Telemetry_Init();
                    rx_queue_tail = rx_queue_head;
                    HC05_SendString(ok ? "CAL ok\r\n" : "ERR cal fail\r\n");
                }
                return;
            case 'M':
            case 'm':
                // 满速测试模式：两轮以 MOTOR_TEST_DUTY 固定正转，用于测驱动板/电机并看编码器转速
                if (Balance_IsMotorTest() != 0U)
                {
                    Balance_SetMotorTest(0U);
                    HC05_SendString("MOTOR test off\r\n");
                }
                else if ((Balance_GetState() != BAL_STATE_IDLE) ||
                         (g_balance_enable != 0U))
                {
                    HC05_SendString("ERR stop first\r\n");
                }
                else
                {
                    char response[32];
                    Balance_SetMotorTest(1U);
                    (void)snprintf(response, sizeof(response),
                                   "MOTOR test %d\r\n", (int)MOTOR_TEST_DUTY);
                    HC05_SendString(response);
                }
                return;
            case 'P':
                HC05_SendPidGains('P', 1U);
                return;
            case 'I':
                HC05_SendPidGains('I', 2U);
                return;
            case 'W':
                if (g_balance_enable || Balance_IsMotorTest() || Balance_GetState() == BAL_STATE_BALANCING)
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
                Balance_SetTrim(BALANCE_TRIM_DEG);
                g_flash_save_req = 1U;
                *result = HC05_COMMAND_RESET_SAVE;
                return;
            default:
                break;
        }
    }

    if (g_balance_enable || Balance_IsMotorTest()) {
        HC05_SendString("ERR stop first\r\n");
        return;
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
}

HC05_CommandResult HC05_ProcessCommands(void)
{
    char line[HC05_LINE_SIZE];
    HC05_CommandResult result = HC05_COMMAND_NONE;

    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    uint8_t pending = stick_pending;
    Stick stick = latest;
    stick_pending = 0;
    __set_PRIMASK(mask);
    if (stop_pending) {
        Balance_SetEnable(0);
        Balance_Reset();
        rx_queue_tail = rx_queue_head;
        stop_pending = 0;
        count = sending;
        HC05_SendString("BAL stop\r\n");
    } else if (pending) {
        if(scope_enabled)scope_lease=stick.received;
        uint8_t was_on = g_balance_enable;
        if (!stick.on) rx_queue_tail = rx_queue_head;
        Balance_Remote(stick.forward, stick.turn, stick.on, stick.centered, stick.received);
        if (was_on != g_balance_enable)
            HC05_SendString(g_balance_enable ? "RC ON\r\n" : "RC OFF\r\n");
    }
    service_tx();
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

    // Send only when the text queue is empty. Never accumulate old telemetry.
    if(scope_enabled){
        uint32_t now=HAL_GetTick();
        if(now-scope_lease>=12000U)scope_enabled=0;
        else if(!count && !stop_pending && now-scope_last>=50U){
            scope_last=now;
            Balance_ScopeFrame((uint8_t*)tx[first],now);
            tx_len[first]=20;
            count=1;
        }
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
    used = 0;
    if (stick_pending && latest.on) stick_pending = 0;
    rx_line_length = 0U;
    rx_discard_line = 0U;
    if (HC05_StartReceive() != HAL_OK)
    {
        rx_rearm_error = 1U;
    }
}
