# 04 软件 I²C 与 OLED

## 读前须知

本文介绍 PB0/PB1 如何用 GPIO 模拟 I²C，再把字符和点阵写进 SSD1306。先知道“高低电平、字节、数组”即可。

## 1. 一句话定位与生活比喻

软件 I²C 像两个人用两条线打手势：SCL 是节拍器，SDA 是内容；OLED 则像一块 128×64 的小黑板，程序要告诉它哪些像素点亮。

## 2. 涉及的 STM32 基础

I²C 的 SDA/SCL 是开漏总线：设备可以主动拉低，但靠上拉电阻回到高电平，多个设备才能安全共线。SCL 高时 SDA 高→低是 START，低→高是 STOP；数据通常在 SCL 高电平被采样。SDA 由主机发送时设为开漏输出，读 ACK/数据时释放为输入。

SSD1306 将 128×64 显存分成 8 个 page，每页 8 行。软件 I²C 是 CPU 用 GPIO 一步步翻电平；它不占硬件 I²C 外设，但传输会同步占用 CPU。

## 3. 代码逐段讲解

`IIC_Init()` 把 PB0/PB1 设为开漏输出并拉高；`IIC_Start/Stop()` 生成总线起止条件；`IIC_SendByte()` 高位先发 8 位；`IIC_WaitAck()` 释放 SDA 后读取 ACK（低电平表示应答）；`IIC_ReadByte()` 收 8 位后由主机发 ACK 或 NACK。`IIC_Delay()` 的空循环只是粗略定时，不是精确的总线频率配置。

OLED 用地址 `0x78`（7 位地址 `0x3C` 左移一位后的写地址）。`OLED_WriteByte()` 先发地址，再发控制字节（命令 `0x00` 或显存数据 `0x40`）和一个字节数据。`OLED_SetPosition()` 选择 page 与列；`OLED_FlushDirty()` 只把被标记过的列段写回屏幕。帧缓冲是 8×128 字节，每个 bit 表示一个像素；批量绘制可合并刷新。

ASCII 字库包含 95 个 5×7 字符，实际可打印范围 0x20–0x7E，索引为 `字符 - 0x20`。中文字符由 `uint16_t` Unicode 码点数组传入；`OLED_FindGlyph()` 在按序排列的 `hwfs9.Map` 中二分查找，再取同下标的 `Glyphs` 元数据和点阵。每个字形记录宽高、偏移、每行字节数和 bitmap；OLED 按行列逐 bit 绘制。

仪表盘 5 行、默认 12px 行距，每 500ms 检查一次；只有格式化后的行内容变化才重绘。MPU、RPM、角度等从遥测缓存读取，避免重复消费编码器计数。`OLED_Task()` 另有三页旧式轮播（每页停留 2 秒），但 `OLED_DASHBOARD_MODE` 默认是 1，正常模式实际调用仪表盘而非旧轮播。

## 4. 调试与验证

先用逻辑分析仪确认 PB0/PB1 有 START、地址、ACK 和 STOP；地址无应答时检查 OLED 供电、地线、上拉与 0x3C 地址。随后依次测试 ASCII 数字/负号/小数点、单个中文码点、仪表盘长负数和行间距。显示可疑时先核对点阵宽高和 `nBytes`，再检查 page/列位置。

## 5. 常见坑 / 踩坑现场

- 项目曾有错误的短 ASCII 表，数字 8/9、冒号、负号、小数点会越界；现改为标准 95 字符表。源码中有注释仍把末端写成 `0x7F`，实际判断是 `< 0x7F`，DEL 不属于可打印字符。
- 软件 I²C 设置 `GPIO_NOPULL`，依赖模块/板上的外部上拉。没有上拉时总线高电平会不可靠。
- `OLED_Task()` 的 500ms 节流只限制刷新频率，不会让一次 I²C 绘制变成非阻塞；绘制仍会占住主循环。
- `hwfs12.h` 是旧版较大字号字库；当前显示使用 `hwfs9.h` 的 27 个字形。字库点阵数据不要逐字节抄写，理解索引、位图和元数据即可。

### 源码索引

- [soft_iic.c：GPIO 模拟总线](../../projects/balance_f103_model_D1/BSP/soft_iic.c#L1-L112)
- [soft_iic.h：SDA 方向切换](../../projects/balance_f103_model_D1/BSP/soft_iic.h#L1-L9)
- [oled.c：传输、显存和脏区](../../projects/balance_f103_model_D1/BSP/oled.c#L1-L199)
- [oled.c：Unicode/ASCII 绘制](../../projects/balance_f103_model_D1/BSP/oled.c#L200-L426)
- [oled.c：仪表盘与节流](../../projects/balance_f103_model_D1/BSP/oled.c#L427-L716)
- [oled_font.h：字形数据结构](../../projects/balance_f103_model_D1/BSP/oled_font.h#L1-L55)
- [hwfs9.h：27 项 Map/Glyphs 元数据](../../projects/balance_f103_model_D1/BSP/hwfs9.h#L1-L476)
