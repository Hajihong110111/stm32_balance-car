// SSD1306 OLED 初始化、文本输出、仪表盘与状态更新接口。
// @author hajihong
// @date 2026-11
#ifndef OLED_H
#define OLED_H

#include <stdint.h>

#ifndef OLED_DASHBOARD_MODE
#define OLED_DASHBOARD_MODE 1U
#endif

// 初始化软件 I2C 与 128×64 SSD1306，清空显存；在其他显示接口前调用。
void OLED_Init(void);
void OLED_Clear(void);

// 从列 x、页 y 绘制 NUL 结尾的 ASCII 字符串；text 可为 NULL（此时不绘制）。
void OLED_ShowString(uint8_t x, uint8_t y, const char *text);

// 按 Unicode 码点绘制中文字；字库未收录该码点时不绘制。
void OLED_ShowCN(uint8_t x, uint8_t page, uint16_t unicode);

// 从列 x、页 page 绘制以 0 结尾的 Unicode 码点序列；unicode_str 可为 NULL。
void OLED_ShowCNString(uint8_t x, uint8_t page, const uint16_t *unicode_str);

// 按 500ms 节流刷新中文仪表盘；由模式任务周期调用。
void OLED_Dashboard(void);

// 更新相应状态文本；NULL 表示清空，内容变化后由任务刷新。
void OLED_SetSystemStatus(const char *text);
void OLED_SetMpuStatus(const char *text);
void OLED_SetResultStatus(const char *text);

// 周期调用以处理状态页轮播和脏区刷新。
void OLED_Task(void);

#endif
