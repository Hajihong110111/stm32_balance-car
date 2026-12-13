// SSD1306 显示实现：维护帧缓冲与脏页，只刷新变化区域以减少软件 I2C 占用。
// @author hajihong
// @date 2026-11
#include "oled.h"
#include "soft_iic.h"
#include "main.h"
#include "balance.h"
#include "hwfs9.h"
#include "telemetry.h"
#include <stdio.h>
#include <string.h>

#define OLED_ADDRESS 0x78U   // SSD1306 的 IIC 写地址（7 位地址 0x3C 左移 1 位）
#define OLED_WIDTH 128U                    // SSD1306 水平像素数
#define OLED_HEIGHT 64U                    // SSD1306 垂直像素数
#define OLED_PAGE_COUNT 8U                 // 每页 8 像素高，共覆盖 64 行
#define OLED_DASHBOARD_ROWS 5U             // 仪表盘默认行数；超高字形时初始化为 4 行
#define OLED_DASHBOARD_INTERVAL_MS 500U    // 仪表盘最短刷新间隔，单位：毫秒

#define CN_JIA 0x52A0U
#define CN_JIAO 0x89D2U
#define CN_LUO 0x87BAU
#define CN_MU 0x76EEU
#define CN_PING 0x5E73U
#define CN_PING_HENG 0x8861U
#define CN_QING 0x503EU
#define CN_SU 0x901FU
#define CN_TAI 0x6001U
#define CN_TING 0x6B62U
#define CN_DAO 0x5012U
#define CN_TUO 0x9640U
#define CN_ZHENG 0x6B63U
#define CN_ZHUANG 0x72B6U
#define CN_ZUO 0x5DE6U
#define CN_BIAO 0x6807U
#define CN_CHANG 0x5E38U
#define CN_GU 0x6545U
#define CN_YOU 0x53F3U
#define CN_ZHANG 0x969CU

static char mpu_status[32];       // MPU6050 数据页显示内容
static char result_status[32];    // 检测结果页显示内容
static char system_status[32];    // 系统状态页显示内容
static uint8_t current_page;      // 当前显示页序号（0~2）
static uint32_t page_last_tick;   // 上次换页的系统时刻
static uint32_t refresh_last_tick;// 上次重绘的系统时刻
static uint8_t display_dirty = 1U;   // 内容变化标志：为 1 时才重绘，避免无变化也频繁清屏闪烁
static uint8_t oled_framebuffer[OLED_PAGE_COUNT][OLED_WIDTH];  // 软件影像；按 SSD1306 页/列布局
static uint8_t dirty_page[OLED_PAGE_COUNT];
static uint8_t dirty_min_x[OLED_PAGE_COUNT];
static uint8_t dirty_max_x[OLED_PAGE_COUNT];
static uint8_t flush_deferred;
static uint8_t dashboard_line_height = 12U;
static uint8_t dashboard_row_count = OLED_DASHBOARD_ROWS;
static uint32_t dashboard_last_tick;
static char dashboard_values[OLED_DASHBOARD_ROWS][32];  // 上次显示的各行内容，用于跳过未变化行

// 通过 IIC 向 OLED 写 1 个字节：地址 + 控制字节（0=命令/0x40=数据）+ 数据
static uint8_t OLED_WriteByte(uint8_t byte, uint8_t control)
{
    IIC_Start();
    IIC_SendByte(OLED_ADDRESS);
    if (IIC_WaitAck() == 0U) {   // 从机无应答则中止
        IIC_Stop();
        return 0U;
    }
    IIC_SendByte(control);
    if (IIC_WaitAck() == 0U) {
        IIC_Stop();
        return 0U;
    }
    IIC_SendByte(byte);
    if (IIC_WaitAck() == 0U) {
        IIC_Stop();
        return 0U;
    }
    IIC_Stop();
    return 1U;
}

static void OLED_Command(uint8_t command)
{
    OLED_WriteByte(command, 0x00U);   // 控制字节 0x00 表示后面是命令
}

// 设置写入位置：y 为页号（0~7，每页 8 行），x 为列号（0~127）
static void OLED_SetPosition(uint8_t x, uint8_t y)
{
    OLED_Command((uint8_t)(0xB0U + y));                       // 设置页起始地址
    OLED_Command((uint8_t)(0x10U + ((x & 0xF0U) >> 4)));      // 设置列高 4 位
    OLED_Command((uint8_t)(x & 0x0FU));                        // 设置列低 4 位
}

static void OLED_MarkDirty(uint8_t x, uint8_t page)
{
    if ((x >= OLED_WIDTH) || (page >= OLED_PAGE_COUNT)) {
        return;
    }
    if (dirty_page[page] == 0U) {
        dirty_page[page] = 1U;
        dirty_min_x[page] = x;
        dirty_max_x[page] = x;
    } else {
        if (x < dirty_min_x[page]) {
            dirty_min_x[page] = x;
        }
        if (x > dirty_max_x[page]) {
            dirty_max_x[page] = x;
        }
    }
}

static void OLED_SetPixel(int16_t x, int16_t y, uint8_t on)
{
    uint8_t page;
    uint8_t mask;
    uint8_t *cell;
    uint8_t old_value;

    if ((x < 0) || (x >= (int16_t)OLED_WIDTH) ||
        (y < 0) || (y >= (int16_t)OLED_HEIGHT)) {
        return;
    }

    page = (uint8_t)y / 8U;
    mask = (uint8_t)(1U << ((uint8_t)y & 7U));
    cell = &oled_framebuffer[page][(uint8_t)x];
    old_value = *cell;
    if (on != 0U) {
        *cell |= mask;
    } else {
        *cell &= (uint8_t)~mask;
    }
    if (*cell != old_value) {
        OLED_MarkDirty((uint8_t)x, page);
    }
}

static void OLED_FlushDirty(void)
{
    for (uint8_t page = 0U; page < OLED_PAGE_COUNT; page++) {
        uint8_t first;
        uint8_t last;
        uint8_t failed = 0U;

        if (dirty_page[page] == 0U) {
            continue;
        }

        first = dirty_min_x[page];
        last = dirty_max_x[page];
        OLED_SetPosition(first, page);
        IIC_Start();
        IIC_SendByte(OLED_ADDRESS);
        if (IIC_WaitAck() == 0U) {
            IIC_Stop();
            continue;
        }
        IIC_SendByte(0x40U);
        if (IIC_WaitAck() == 0U) {
            IIC_Stop();
            continue;
        }
        for (uint16_t x = first; x <= last; x++) {
            IIC_SendByte(oled_framebuffer[page][x]);
            if (IIC_WaitAck() == 0U) {
                failed = 1U;
                break;
            }
        }
        IIC_Stop();
        if (failed == 0U) {
            dirty_page[page] = 0U;
        }
    }
}

static void OLED_BeginBatch(void)
{
    flush_deferred++;
}

static void OLED_EndBatch(void)
{
    if (flush_deferred > 0U) {
        flush_deferred--;
    }
    if (flush_deferred == 0U) {
        OLED_FlushDirty();
    }
}

static void OLED_ClearRect(uint16_t x, uint16_t y, uint16_t width,
                           uint16_t height)
{
    for (uint16_t row = y; row < (uint16_t)(y + height); row++) {
        for (uint16_t col = x; col < (uint16_t)(x + width); col++) {
            OLED_SetPixel((int16_t)col, (int16_t)row, 0U);
        }
    }
}

static const Glyph_TypeDef *OLED_FindGlyph(uint16_t unicode)
{
    uint16_t low = 0U;
    uint16_t high = hwfs9.nChars;

    while (low < high) {
        uint16_t middle = (uint16_t)(low + ((high - low) / 2U));
        if (hwfs9.Map[middle] == unicode) {
            return &hwfs9.Glyphs[middle];
        }
        if (hwfs9.Map[middle] < unicode) {
            low = (uint16_t)(middle + 1U);
        } else {
            high = middle;
        }
    }
    return NULL;
}

static void OLED_DrawGlyphAtLine(uint16_t x, uint16_t line_top,
                                 const Glyph_TypeDef *glyph)
{
    uint16_t stride;
    int16_t left;
    int16_t top;

    if ((glyph == NULL) || (glyph->Bitmap == NULL) ||
        (glyph->BBw == 0U) || (glyph->BBh == 0U)) {
        return;
    }

    stride = (uint16_t)((glyph->BBw + 7U) / 8U);
    if ((uint32_t)stride * glyph->BBh > glyph->nBytes) {
        return;
    }

    left = (int16_t)x + glyph->BBxoff0x;
    {
        int16_t baseline = (int16_t)line_top + dashboard_line_height +
                           glyph->BByoff0y;
        top = (int16_t)(baseline - ((int16_t)glyph->BBh +
                                    glyph->BByoff0y));
    }

    for (uint16_t row = 0U; row < glyph->BBh; row++) {
        for (uint16_t col = 0U; col < glyph->BBw; col++) {
            OLED_SetPixel((int16_t)(left + (int16_t)col),
                          (int16_t)(top + (int16_t)row), 0U);
        }
    }
    for (uint16_t row = 0U; row < glyph->BBh; row++) {
        for (uint16_t col = 0U; col < glyph->BBw; col++) {
            uint16_t bitmap_index = (uint16_t)(row * stride + (col / 8U));
            uint8_t mask = (uint8_t)(0x80U >> (col & 7U));
            if ((glyph->Bitmap[bitmap_index] & mask) != 0U) {
                OLED_SetPixel((int16_t)(left + (int16_t)col),
                              (int16_t)(top + (int16_t)row), 1U);
            }
        }
    }
}

static void OLED_DrawAsciiCharAt(uint16_t x, uint16_t top, char ch);

static void OLED_DrawCNTextAtLine(uint16_t *x, uint16_t line_top,
                                  const uint16_t *unicode_str)
{
    if ((x == NULL) || (unicode_str == NULL)) {
        return;
    }
    while (*unicode_str != 0U) {
        const Glyph_TypeDef *glyph = OLED_FindGlyph(*unicode_str);
        if (*x >= OLED_WIDTH) {
            break;
        }
        if (glyph != NULL) {
            OLED_DrawGlyphAtLine(*x, line_top, glyph);
            *x = (uint16_t)(*x + glyph->Dwx0);
        } else {
            *x = (uint16_t)(*x + 12U);
        }
        unicode_str++;
    }
}

static void OLED_DrawAsciiTextAtLine(uint16_t *x, uint16_t line_top,
                                     const char *text)
{
    uint16_t top = (uint16_t)(line_top +
                   ((dashboard_line_height > 8U) ?
                    ((dashboard_line_height - 8U) / 2U) : 0U));
    if ((x == NULL) || (text == NULL)) {
        return;
    }
    while ((*text != '\0') && (*x <= (OLED_WIDTH - 6U))) {
        OLED_DrawAsciiCharAt(*x, top, *text);
        *x = (uint16_t)(*x + 6U);
        text++;
    }
}

// 标准 5x7 ASCII 字库，覆盖 0x20(空格) ~ 0x7E，共 95 个可打印字符。
// 索引 = 字符 - 0x20，顺序连续，数字/负号/冒号/小数点全部有定义。
// 修复 qoder 审计 P0-1：旧表只有 35 项却把数字 8/9 映射到 35/36、':''-''.' 映射到 37~39，全部越界显示空格。
static const uint8_t OLED_Font5x7[95][5] = {
    {0x00,0x00,0x00,0x00,0x00}, // 0x20 空格
    {0x00,0x00,0x5F,0x00,0x00}, {0x00,0x07,0x00,0x07,0x00}, {0x14,0x7F,0x14,0x7F,0x14},
    {0x24,0x2A,0x7F,0x2A,0x12}, {0x23,0x13,0x08,0x64,0x62}, {0x36,0x49,0x55,0x22,0x50},
    {0x00,0x05,0x03,0x00,0x00}, {0x00,0x1C,0x22,0x41,0x00}, {0x00,0x41,0x22,0x1C,0x00},
    {0x14,0x08,0x3E,0x08,0x14}, {0x08,0x08,0x3E,0x08,0x08}, {0x00,0x50,0x30,0x00,0x00},
    {0x08,0x08,0x08,0x08,0x08}, {0x00,0x60,0x60,0x00,0x00}, {0x20,0x10,0x08,0x04,0x02},
    {0x3E,0x51,0x49,0x45,0x3E}, {0x00,0x42,0x7F,0x40,0x00}, {0x42,0x61,0x51,0x49,0x46},
    {0x21,0x41,0x45,0x4B,0x31}, {0x18,0x14,0x12,0x7F,0x10}, {0x27,0x45,0x45,0x45,0x39},
    {0x3C,0x4A,0x49,0x49,0x30}, {0x01,0x71,0x09,0x05,0x03}, {0x36,0x49,0x49,0x49,0x36},
    {0x06,0x49,0x49,0x29,0x1E}, {0x00,0x36,0x36,0x00,0x00}, {0x00,0x56,0x36,0x00,0x00},
    {0x08,0x14,0x22,0x41,0x00}, {0x14,0x14,0x14,0x14,0x14}, {0x00,0x41,0x22,0x14,0x08},
    {0x02,0x01,0x51,0x09,0x06}, {0x32,0x49,0x79,0x41,0x3E}, {0x7E,0x11,0x11,0x11,0x7E},
    {0x7F,0x49,0x49,0x49,0x36}, {0x3E,0x41,0x41,0x41,0x22}, {0x7F,0x41,0x41,0x22,0x1C},
    {0x7F,0x49,0x49,0x49,0x41}, {0x7F,0x09,0x09,0x01,0x01}, {0x3E,0x41,0x49,0x49,0x7A},
    {0x7F,0x08,0x08,0x08,0x7F}, {0x00,0x41,0x7F,0x41,0x00}, {0x20,0x40,0x41,0x3F,0x01},
    {0x7F,0x08,0x14,0x22,0x41}, {0x7F,0x40,0x40,0x40,0x40}, {0x7F,0x02,0x0C,0x02,0x7F},
    {0x7F,0x04,0x08,0x10,0x7F}, {0x3E,0x41,0x41,0x41,0x3E}, {0x7F,0x09,0x09,0x09,0x06},
    {0x3E,0x41,0x51,0x21,0x5E}, {0x7F,0x09,0x19,0x29,0x46}, {0x46,0x49,0x49,0x49,0x31},
    {0x01,0x01,0x7F,0x01,0x01}, {0x3F,0x40,0x40,0x40,0x3F}, {0x1F,0x20,0x40,0x20,0x1F},
    {0x3F,0x40,0x38,0x40,0x3F}, {0x63,0x14,0x08,0x14,0x63}, {0x07,0x08,0x70,0x08,0x07},
    {0x61,0x51,0x49,0x45,0x43}, {0x00,0x7F,0x41,0x41,0x00}, {0x02,0x04,0x08,0x10,0x20},
    {0x00,0x41,0x41,0x7F,0x00}, {0x04,0x02,0x01,0x02,0x04}, {0x40,0x40,0x40,0x40,0x40},
    {0x00,0x01,0x02,0x04,0x00}, {0x20,0x54,0x54,0x54,0x78}, {0x7F,0x48,0x44,0x44,0x38},
    {0x38,0x44,0x44,0x44,0x20}, {0x38,0x44,0x44,0x48,0x7F}, {0x38,0x54,0x54,0x54,0x18},
    {0x08,0x7E,0x09,0x01,0x02}, {0x0C,0x52,0x52,0x52,0x3E}, {0x7F,0x08,0x04,0x04,0x78},
    {0x00,0x44,0x7D,0x40,0x00}, {0x20,0x40,0x44,0x3D,0x00}, {0x7F,0x10,0x28,0x44,0x00},
    {0x00,0x41,0x7F,0x40,0x00}, {0x7C,0x04,0x18,0x04,0x78}, {0x7C,0x08,0x04,0x08,0x70},
    {0x38,0x44,0x44,0x44,0x38}, {0x7C,0x14,0x14,0x14,0x08}, {0x08,0x14,0x14,0x18,0x7C},
    {0x7C,0x08,0x04,0x04,0x08}, {0x48,0x54,0x54,0x54,0x20}, {0x04,0x3F,0x44,0x40,0x20},
    {0x3C,0x40,0x40,0x20,0x7C}, {0x1C,0x20,0x40,0x20,0x1C}, {0x3C,0x40,0x30,0x40,0x3C},
    {0x44,0x28,0x10,0x28,0x44}, {0x0C,0x50,0x50,0x50,0x3C}, {0x44,0x64,0x54,0x4C,0x44},
    {0x00,0x08,0x36,0x41,0x00}, {0x00,0x00,0x7F,0x00,0x00}, {0x00,0x41,0x36,0x08,0x00},
    {0x08,0x04,0x08,0x10,0x08}
};

static const uint16_t cn_angle_label[] = {CN_QING, CN_JIAO, 0U};
static const uint16_t cn_add_label[] = {CN_JIA, 0U};
static const uint16_t cn_gyro_label[] = {CN_TUO, CN_LUO, 0U};
static const uint16_t cn_target_label[] = {CN_MU, CN_BIAO, 0U};
static const uint16_t cn_left_speed_label[] = {CN_ZUO, CN_SU, 0U};
static const uint16_t cn_right_speed_label[] = {CN_YOU, CN_SU, 0U};
static const uint16_t cn_state_label[] = {CN_ZHUANG, CN_TAI, 0U};
static const uint16_t cn_balancing[] = {CN_PING, CN_PING_HENG, 0U};
static const uint16_t cn_stopped[] = {CN_TING, 0U};
static const uint16_t cn_fallen[] = {CN_QING, CN_DAO, 0U};
static const uint16_t cn_mpu_ok[] = {CN_ZHENG, CN_CHANG, 0U};
static const uint16_t cn_mpu_error[] = {CN_GU, CN_ZHANG, 0U};

static void OLED_DrawAsciiCharAt(uint16_t x, uint16_t top, char ch)
{
    uint8_t c = (uint8_t)ch;
    uint8_t index = (c >= 0x20U && c < 0x7FU) ?
                    (uint8_t)(c - 0x20U) : 0U;

    OLED_ClearRect(x, top, 6U, 8U);
    for (uint8_t col = 0U; col < 5U; col++) {
        for (uint8_t row = 0U; row < 7U; row++) {
            if ((OLED_Font5x7[index][col] & (uint8_t)(1U << row)) != 0U) {
                OLED_SetPixel((int16_t)(x + col), (int16_t)(top + row), 1U);
            }
        }
    }
}

// 在指定位置显示单个字符（ASCII 0x20~0x7F）
static void OLED_ShowChar(uint8_t x, uint8_t y, char ch)
{
    OLED_DrawAsciiCharAt(x, (uint16_t)y * 8U, ch);
    if (flush_deferred == 0U) {
        OLED_FlushDirty();
    }
}

void OLED_Clear(void)
{
    memset(oled_framebuffer, 0, sizeof(oled_framebuffer));
    for (uint8_t page = 0U; page < OLED_PAGE_COUNT; page++) {
        dirty_page[page] = 1U;
        dirty_min_x[page] = 0U;
        dirty_max_x[page] = (uint8_t)(OLED_WIDTH - 1U);
    }
    OLED_FlushDirty();
}

void OLED_ShowString(uint8_t x, uint8_t y, const char *text)
{
    if (text == NULL) {
        return;
    }
    OLED_BeginBatch();
    while (*text != '\0' && x <= 122U) {
        OLED_ShowChar(x, y, *text);
        x += 6U;
        text++;
    }
    OLED_EndBatch();
}

void OLED_ShowCN(uint8_t x, uint8_t page, uint16_t unicode)
{
    const Glyph_TypeDef *glyph = OLED_FindGlyph(unicode);
    if (glyph == NULL) {
        return;
    }
    OLED_DrawGlyphAtLine(x, (uint16_t)page * 8U, glyph);
    if (flush_deferred == 0U) {
        OLED_FlushDirty();
    }
}

void OLED_ShowCNString(uint8_t x, uint8_t page,
                       const uint16_t *unicode_str)
{
    uint16_t cursor = x;
    if (unicode_str == NULL) {
        return;
    }
    OLED_BeginBatch();
    OLED_DrawCNTextAtLine(&cursor, (uint16_t)page * 8U, unicode_str);
    OLED_EndBatch();
}

static void OLED_FormatAngle1(char *out, size_t capacity, float angle)
{
    int32_t tenths;
    uint32_t magnitude;
    char sign;

    if (!(angle >= -999.9f && angle <= 999.9f)) {
        angle = (angle < 0.0f) ? -999.9f : 999.9f;
    }
    tenths = (int32_t)((angle >= 0.0f) ?
                       (angle * 10.0f + 0.5f) :
                       (angle * 10.0f - 0.5f));
    sign = (tenths < 0) ? '-' : '+';
    magnitude = (uint32_t)((tenths < 0) ? -tenths : tenths);
    (void)snprintf(out, capacity, "%c%lu.%lu", sign,
                   (unsigned long)(magnitude / 10U),
                   (unsigned long)(magnitude % 10U));
}

static void OLED_FormatRpm(char *out, size_t capacity, float rpm)
{
    int32_t whole_rpm;

    if (!(rpm >= -9999.0f && rpm <= 9999.0f)) {
        rpm = (rpm < 0.0f) ? -9999.0f : 9999.0f;
    }
    whole_rpm = (int32_t)rpm;
    (void)snprintf(out, capacity, "%ld", (long)whole_rpm);
}

static const uint16_t *OLED_GetStateText(BalanceState state)
{
    if (state == BAL_STATE_IDLE) {
        return cn_stopped;
    }
    if (state == BAL_STATE_BALANCING) {
        return cn_balancing;
    }
    if (state == BAL_STATE_FALLEN) {
        return cn_fallen;
    }
    return cn_mpu_error;
}

static void OLED_DashboardDrawLine(uint8_t row, const char *fused_text,
                                   const char *acc_text, const char *gyro_text,
                                   const char *target_text,
                                   const char *left_rpm_text,
                                   const char *right_rpm_text,
                                   const char *pwm_text,
                                   BalanceState state, uint8_t mpu_valid)
{
    uint16_t x = 0U;
    uint16_t line_top = (uint16_t)row * dashboard_line_height;
    const uint16_t *mpu_text = (mpu_valid != 0U) ? cn_mpu_ok : cn_mpu_error;

    OLED_ClearRect(0U, line_top, OLED_WIDTH, dashboard_line_height);
    switch (row) {
    case 0U:
        OLED_DrawCNTextAtLine(&x, line_top, cn_angle_label);
        OLED_DrawAsciiTextAtLine(&x, line_top, ":");
        OLED_DrawAsciiTextAtLine(&x, line_top, fused_text);
        OLED_DrawAsciiTextAtLine(&x, line_top, " ");
        OLED_DrawCNTextAtLine(&x, line_top, cn_add_label);
        OLED_DrawAsciiTextAtLine(&x, line_top, acc_text);
        break;
    case 1U:
        OLED_DrawCNTextAtLine(&x, line_top, cn_gyro_label);
        OLED_DrawAsciiTextAtLine(&x, line_top, gyro_text);
        OLED_DrawAsciiTextAtLine(&x, line_top, " ");
        OLED_DrawCNTextAtLine(&x, line_top, cn_target_label);
        OLED_DrawAsciiTextAtLine(&x, line_top, target_text);
        break;
    case 2U:
        OLED_DrawCNTextAtLine(&x, line_top, cn_left_speed_label);
        OLED_DrawAsciiTextAtLine(&x, line_top, left_rpm_text);
        OLED_DrawAsciiTextAtLine(&x, line_top, " ");
        OLED_DrawCNTextAtLine(&x, line_top, cn_right_speed_label);
        OLED_DrawAsciiTextAtLine(&x, line_top, right_rpm_text);
        break;
    case 3U:
        if (dashboard_row_count == 4U) {
            OLED_DrawCNTextAtLine(&x, line_top, OLED_GetStateText(state));
            OLED_DrawAsciiTextAtLine(&x, line_top, " PWM");
            OLED_DrawAsciiTextAtLine(&x, line_top, pwm_text);
            OLED_DrawAsciiTextAtLine(&x, line_top, " MPU");
            OLED_DrawCNTextAtLine(&x, line_top, mpu_text);
        } else {
            OLED_DrawCNTextAtLine(&x, line_top, cn_state_label);
            OLED_DrawCNTextAtLine(&x, line_top, OLED_GetStateText(state));
            OLED_DrawAsciiTextAtLine(&x, line_top, " PWM");
            OLED_DrawAsciiTextAtLine(&x, line_top, pwm_text);
        }
        break;
    case 4U:
        OLED_DrawAsciiTextAtLine(&x, line_top, "MPU");
        OLED_DrawCNTextAtLine(&x, line_top, mpu_text);
        break;
    default:
        break;
    }
}

void OLED_Dashboard(void)
{
    uint32_t now = HAL_GetTick();
    float acc_angle = 0.0f;
    float gyro_angle = 0.0f;
    float fused_angle = 0.0f;
    uint8_t mpu_valid = Telemetry_IsAttitudeValid();
    char angle_text[8];
    char acc_text[8];
    char gyro_text[8];
    char target_text[8];
    char left_rpm_text[8];
    char right_rpm_text[8];
    char pwm_text[8];
    char values[OLED_DASHBOARD_ROWS][32];
    float left_rpm = Telemetry_GetRpmLeft();
    float right_rpm = Telemetry_GetRpmRight();
    BalanceState state = Balance_GetState();
    int16_t pwm = Balance_GetPwm();

    if ((uint32_t)(now - dashboard_last_tick) < OLED_DASHBOARD_INTERVAL_MS) {
        OLED_FlushDirty();
        return;
    }
    dashboard_last_tick = now;
    Telemetry_GetAttitudeAngles(&acc_angle, &gyro_angle, &fused_angle);

    if (mpu_valid != 0U) {
        OLED_FormatAngle1(angle_text, sizeof(angle_text), fused_angle);
        OLED_FormatAngle1(acc_text, sizeof(acc_text), acc_angle);
        OLED_FormatAngle1(gyro_text, sizeof(gyro_text), gyro_angle);
        OLED_FormatAngle1(target_text, sizeof(target_text),
                          Balance_GetTargetAngle());
    } else {
        (void)strncpy(angle_text, "--.-", sizeof(angle_text));
        (void)strncpy(acc_text, "--.-", sizeof(acc_text));
        (void)strncpy(gyro_text, "--.-", sizeof(gyro_text));
        (void)strncpy(target_text, "--.-", sizeof(target_text));
    }
    OLED_FormatRpm(left_rpm_text, sizeof(left_rpm_text), left_rpm);
    OLED_FormatRpm(right_rpm_text, sizeof(right_rpm_text), right_rpm);
    (void)snprintf(pwm_text, sizeof(pwm_text), "%d", (int)pwm);

    (void)snprintf(values[0], sizeof(values[0]), "%s/%s",
                   angle_text, acc_text);
    (void)snprintf(values[1], sizeof(values[1]), "%s/%s",
                   gyro_text, target_text);
    (void)snprintf(values[2], sizeof(values[2]), "%s/%s",
                   left_rpm_text, right_rpm_text);
    (void)snprintf(values[3], sizeof(values[3]), "%u/%d/%u",
                   (unsigned int)state, (int)pwm, (unsigned int)mpu_valid);
    (void)snprintf(values[4], sizeof(values[4]), "%u",
                   (unsigned int)mpu_valid);

    OLED_BeginBatch();
    for (uint8_t row = 0U; row < dashboard_row_count; row++) {
        if (strcmp(dashboard_values[row], values[row]) != 0) {
            OLED_DashboardDrawLine(row, angle_text, acc_text, gyro_text,
                                   target_text, left_rpm_text, right_rpm_text,
                                   pwm_text, state, mpu_valid);
            (void)strncpy(dashboard_values[row], values[row],
                          sizeof(dashboard_values[row]) - 1U);
            dashboard_values[row][sizeof(dashboard_values[row]) - 1U] = '\0';
        }
    }
    OLED_EndBatch();
}

void OLED_SetSystemStatus(const char *text)
{
    const char *src = (text != NULL) ? text : "";
    if (strcmp(system_status, src) == 0) {
        return;   // 内容没变，不触发重绘（避免噪声数据导致频繁闪烁）
    }
    strncpy(system_status, src, sizeof(system_status) - 1U);
    system_status[sizeof(system_status) - 1U] = '\0';
    display_dirty = 1U;
}

void OLED_SetMpuStatus(const char *text)
{
    const char *src = (text != NULL) ? text : "";
    if (strcmp(mpu_status, src) == 0) {
        return;
    }
    strncpy(mpu_status, src, sizeof(mpu_status) - 1U);
    mpu_status[sizeof(mpu_status) - 1U] = '\0';
    display_dirty = 1U;
}

void OLED_SetResultStatus(const char *text)
{
    const char *src = (text != NULL) ? text : "";
    if (strcmp(result_status, src) == 0) {
        return;
    }
    strncpy(result_status, src, sizeof(result_status) - 1U);
    result_status[sizeof(result_status) - 1U] = '\0';
    display_dirty = 1U;
}

void OLED_Init(void)
{
    dashboard_line_height = 12U;
    dashboard_row_count = OLED_DASHBOARD_ROWS;
    for (uint16_t i = 0U; i < hwfs9.nChars; i++) {
        if (hwfs9.Glyphs[i].BBh > 12U) {
            dashboard_line_height = 16U;
            dashboard_row_count = 4U;
            break;
        }
    }
    memset(dirty_page, 0, sizeof(dirty_page));
    memset(dashboard_values, 0, sizeof(dashboard_values));
    flush_deferred = 0U;
    IIC_Init();
    // SSD1306 初始化命令序列：关显示 → 时钟/复用/偏移 → 电荷泵 → 寻址模式
    // → 段重映射/扫描方向 → 对比度 → 预充电 → 开显示
    OLED_Command(0xAEU);   // 关闭显示
    OLED_Command(0xD5U);   // 设置显示时钟分频
    OLED_Command(0x80U);
    OLED_Command(0xA8U);   // 设置复用率（64 行）
    OLED_Command(0x3FU);
    OLED_Command(0xD3U);   // 设置显示偏移
    OLED_Command(0x00U);
    OLED_Command(0x40U);   // 设置显示起始行
    OLED_Command(0x8DU);   // 电荷泵使能
    OLED_Command(0x14U);
    OLED_Command(0x20U);   // 内存寻址模式：页寻址
    OLED_Command(0x02U);
    OLED_Command(0xA1U);   // 段重映射（左右镜像）
    OLED_Command(0xC8U);   // 扫描方向（上下镜像）
    OLED_Command(0xDAU);   // 设置 COM 引脚硬件配置
    OLED_Command(0x12U);
    OLED_Command(0x81U);   // 设置对比度
    OLED_Command(0xCFU);
    OLED_Command(0xD9U);   // 设置预充电周期
    OLED_Command(0xF1U);
    OLED_Command(0xDBU);   // 设置 VCOMH 电压
    OLED_Command(0x40U);
    OLED_Command(0xA4U);   // 正常显示（非全亮）
    OLED_Command(0xA6U);   // 非反色
    OLED_Command(0xAFU);   // 开启显示

    strncpy(system_status, "MODE1 SYSTEM", sizeof(system_status) - 1U);
    strncpy(mpu_status, "MPU6050", sizeof(mpu_status) - 1U);
    strncpy(result_status, "RESULT", sizeof(result_status) - 1U);
    system_status[sizeof(system_status) - 1U] = '\0';
    mpu_status[sizeof(mpu_status) - 1U] = '\0';
    result_status[sizeof(result_status) - 1U] = '\0';
    current_page = 0U;
    page_last_tick = HAL_GetTick();
    refresh_last_tick = page_last_tick;
    dashboard_last_tick = page_last_tick - OLED_DASHBOARD_INTERVAL_MS;
    OLED_Clear();
}

void OLED_Task(void)
{
    uint32_t now = HAL_GetTick();
    if (now - page_last_tick >= 2000U) {   // 每页停留 2 秒（原来 1 秒太快）
        page_last_tick = now;
        current_page = (uint8_t)((current_page + 1U) % 3U);   // 3 页轮播
        display_dirty = 1U;   // 换页也算内容变化，需要重绘
    }
    if (display_dirty == 0U) {
        return;   // 内容没变，直接返回，不再无脑清屏重绘
    }
    if (now - refresh_last_tick < 500U) {
        return;   // 距离上次重绘不足 500 ms，延后到下一轮，防止频繁刷新
    }
    refresh_last_tick = now;
    display_dirty = 0U;

    // 不再全屏清屏：先用空格覆盖旧文字，再写新内容，避免整屏黑→亮的闪烁
    OLED_ShowString(0U, 0U, "      ");   // 清掉 "PAGE n" 行（6 字符宽）
    OLED_ShowString(0U, 2U, "                                ");   // 清掉状态行（32 字符宽）
    OLED_ShowString(0U, 0U, "PAGE");
    OLED_ShowChar(30U, 0U, (char)('0' + current_page));
    if (current_page == 0U) {
        OLED_ShowString(0U, 2U, system_status);
    } else if (current_page == 1U) {
        OLED_ShowString(0U, 2U, mpu_status);
    } else {
        OLED_ShowString(0U, 2U, result_status);
    }
}
